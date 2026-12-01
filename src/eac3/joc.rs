//! Bounded E-AC-3 JOC signalling and EMDF decoding.
//!
//! ETSI TS 103 420 carries the OAMD and JOC payloads in an EMDF container. The
//! container is carried in an E-AC-3 reserved-data region; deployed streams place
//! it in an audio-block `skipfld`. The E-AC-3 DSP parser passes those declared
//! bytes directly to this module, avoiding any scan of coded audio data.

// Integer fields are narrowed only after `BitCursor::read` has bounded them to
// the bit width stated at each call site (at most 16 bits for narrowed values).
#![allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]

use std::fmt;

use super::{
    joc_sparse_tables::{
        JOC_HUFF_CODE_5CH_POS_INDEX_SPARSE, JOC_HUFF_CODE_7CH_POS_INDEX_SPARSE,
        JOC_HUFF_CODE_COARSE_COEFF_SPARSE, JOC_HUFF_CODE_FINE_COEFF_SPARSE,
    },
    joc_tables::{JOC_HUFF_CODE_COARSE_GENERIC, JOC_HUFF_CODE_FINE_GENERIC},
};

const EMDF_SYNCWORD: u32 = 0x5838;
const EMDF_SYNC_HEADER_BYTES: usize = 4;
const MAX_EMDF_PAYLOADS: usize = 16;
const MAX_VARIABLE_BITS_GROUPS: usize = 4;
const OAMD_PAYLOAD_ID: u32 = 11;
const JOC_PAYLOAD_ID: u32 = 14;
const MAX_JOC_OBJECTS: u8 = 16;
const JOC_BAND_COUNTS: [usize; 8] = [1, 3, 5, 7, 9, 12, 15, 23];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub struct JocSignal {
    pub(super) complexity_index: u8,
}

#[derive(Clone, Debug, PartialEq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub struct JocMetadata {
    pub(super) complexity_index: u8,
    pub(super) group_id: u32,
    pub(super) oamd_payload: Vec<u8>,
    pub(super) joc_payload: Vec<u8>,
    pub(super) downmix_config: u8,
    pub(super) num_objects: u8,
    pub(super) extension_config: u8,
    pub(super) sequence_count: u16,
    pub(super) num_channels: u8,
    pub(super) clip_gain: f32,
    pub(super) object_updates: Vec<JocObjectUpdate>,
    /// Padding bits left after `joc_data()` (0..=7).
    pub(super) joc_padding_bits: u8,
}

impl JocMetadata {
    /// Bits of the JOC payload the parse did not consume: its 0..=7
    /// zero padding bits.
    #[doc(hidden)]
    pub fn joc_padding_bits(&self) -> u8 {
        self.joc_padding_bits
    }

    /// `joc_clipgain` (clause 6.3.3.2).
    #[doc(hidden)]
    pub fn clip_gain(&self) -> f32 {
        self.clip_gain
    }

    /// The OAMD payload bytes (EMDF payload id 11).
    #[doc(hidden)]
    pub fn oamd_payload(&self) -> &[u8] {
        &self.oamd_payload
    }

    /// `joc_num_objects`, `joc_num_channels`, `joc_dmx_config_idx`,
    /// `joc_seq_count`, `complexity_index_type_a`.
    #[doc(hidden)]
    pub fn header(&self) -> (u8, u8, u8, u16, u8) {
        (
            self.num_objects,
            self.num_channels,
            self.downmix_config,
            self.sequence_count,
            self.complexity_index,
        )
    }

    /// Per object: `None` when no side information was sent.
    #[doc(hidden)]
    pub fn object_parameters(&self) -> Vec<Option<JocObjectParameters<'_>>> {
        self.object_updates
            .iter()
            .map(|update| match update {
                JocObjectUpdate::Reuse => None,
                JocObjectUpdate::Parameters {
                    num_bands,
                    slope,
                    coefficients,
                    ..
                } => Some(JocObjectParameters {
                    bands: *num_bands,
                    steep: *slope,
                    points: coefficients.len() / (num_bands * usize::from(self.num_channels)),
                    coefficients,
                }),
            })
            .collect()
    }

    /// The JOC payload bytes (EMDF payload id 14).
    #[doc(hidden)]
    pub fn joc_payload(&self) -> &[u8] {
        &self.joc_payload
    }

    /// Synthetic 5.X metadata: object `n` is reconstructed from JOC
    /// channel `routing[n] % 5` alone (order L, R, C, Ls, Rs) with unit
    /// gain in every parameter band, and `oamd_payload` carries the
    /// object properties. For tests, benches and fuzz harnesses.
    #[doc(hidden)]
    pub fn synthetic(sequence_count: u16, oamd_payload: Vec<u8>, routing: &[usize]) -> Self {
        Self {
            complexity_index: 1,
            group_id: 0,
            oamd_payload,
            joc_payload: Vec::new(),
            downmix_config: 0,
            num_objects: routing.len().min(255) as u8,
            extension_config: 0,
            sequence_count,
            num_channels: 5,
            clip_gain: 1.0,
            joc_padding_bits: 0,
            object_updates: routing
                .iter()
                .map(|&channel| {
                    let mut coefficients = vec![0.0; 5];
                    coefficients[channel % 5] = 1.0;
                    JocObjectUpdate::Parameters {
                        num_bands: 1,
                        slope: false,
                        offsets: Vec::new(),
                        coefficients,
                    }
                })
                .collect(),
        }
    }
}

/// The side information of one object in one frame, for inspection
/// tools.
#[derive(Clone, Copy, Debug, PartialEq)]
#[doc(hidden)]
pub struct JocObjectParameters<'a> {
    /// `joc_num_bands`.
    pub bands: usize,
    /// `joc_slope_idx == 1`.
    pub steep: bool,
    /// `joc_num_dpoints`.
    pub points: usize,
    /// Dequantized coefficients, `[data point][channel][band]`.
    pub coefficients: &'a [f32],
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum JocObjectUpdate {
    /// No side information was sent for this object; retain the previous frame's
    /// reconstruction matrix.
    Reuse,
    Parameters {
        num_bands: usize,
        slope: bool,
        /// QMF timeslot offsets for steep transitions. Empty for smooth updates.
        offsets: Vec<u8>,
        /// Dequantized coefficients in `[data_point][channel][parameter_band]`
        /// order.
        coefficients: Vec<f32>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub enum JocParseError {
    Truncated(&'static str),
    Invalid(&'static str),
    Limit(&'static str),
    Unsupported(&'static str),
}

impl fmt::Display for JocParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated(context) => write!(formatter, "truncated {context}"),
            Self::Invalid(context) => write!(formatter, "invalid {context}"),
            Self::Limit(context) => write!(formatter, "{context} exceeds parser limit"),
            Self::Unsupported(context) => write!(formatter, "unsupported {context}"),
        }
    }
}

/// Parse the extension type A fields carried in E-AC-3 `addbsi`.
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub fn parse_ec3_extension_type_a(addbsi: &[u8]) -> Result<Option<JocSignal>, JocParseError> {
    let Some(&flags) = addbsi.first() else {
        return Ok(None);
    };
    if flags & 1 == 0 {
        return Ok(None);
    }
    if flags >> 1 != 0 {
        return Err(JocParseError::Invalid(
            "E-AC-3 extension type A reserved bits",
        ));
    }

    let complexity_index = *addbsi
        .get(1)
        .ok_or(JocParseError::Truncated("E-AC-3 extension type A"))?;
    if complexity_index > MAX_JOC_OBJECTS {
        return Err(JocParseError::Invalid(
            "E-AC-3 extension type A complexity index",
        ));
    }

    Ok(Some(JocSignal { complexity_index }))
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct EmdfPayloadConfig {
    sample_offset: Option<u16>,
    duration: Option<u32>,
    group_id: Option<u32>,
    codec_data: Option<u8>,
    discard_unknown: bool,
    frame_aligned: Option<bool>,
    create_duplicate: bool,
    remove_duplicate: bool,
    priority: Option<u8>,
    processing_allowed: Option<u8>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct EmdfPayload {
    id: u32,
    config: EmdfPayloadConfig,
    data: Vec<u8>,
}

#[allow(clippy::too_many_lines)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub fn parse_joc_emdf(container: &[u8], signal: JocSignal) -> Result<JocMetadata, JocParseError> {
    if container.len() < EMDF_SYNC_HEADER_BYTES {
        return Err(JocParseError::Truncated("EMDF synchronization header"));
    }
    if u16::from_be_bytes([container[0], container[1]]) != EMDF_SYNCWORD as u16 {
        return Err(JocParseError::Invalid("EMDF syncword"));
    }
    // The container may be followed by other reserved data in the same
    // field; it cannot run past it.
    let declared_body_len = usize::from(u16::from_be_bytes([container[2], container[3]]));
    if declared_body_len > container.len() - EMDF_SYNC_HEADER_BYTES {
        return Err(JocParseError::Invalid("EMDF container length"));
    }

    let mut bits = BitCursor::new(
        &container[EMDF_SYNC_HEADER_BYTES..EMDF_SYNC_HEADER_BYTES + declared_body_len],
    );
    let mut version = bits.read(2, "EMDF version")?;
    if version == 3 {
        version = version
            .checked_add(read_variable_bits(&mut bits, 2, "extended EMDF version")?)
            .ok_or(JocParseError::Limit("EMDF version"))?;
    }
    // TS 102 366 Annex H defines version zero; accepting later versions here
    // would make the following field walk ambiguous.
    if version != 0 {
        return Err(JocParseError::Invalid("unsupported EMDF version"));
    }

    let mut key_id = bits.read(3, "EMDF key id")?;
    if key_id == 7 {
        key_id = key_id
            .checked_add(read_variable_bits(&mut bits, 3, "extended EMDF key id")?)
            .ok_or(JocParseError::Limit("EMDF key id"))?;
    }
    let _ = key_id;

    let mut payloads = Vec::new();
    loop {
        let mut payload_id = bits.read(5, "EMDF payload id")?;
        if payload_id == 0 {
            break;
        }
        if payload_id == 0x1f {
            payload_id = payload_id
                .checked_add(read_variable_bits(
                    &mut bits,
                    5,
                    "extended EMDF payload id",
                )?)
                .ok_or(JocParseError::Limit("EMDF payload id"))?;
        }
        if payloads.len() >= MAX_EMDF_PAYLOADS {
            return Err(JocParseError::Limit("EMDF payload count"));
        }

        let config = parse_payload_config(&mut bits)?;
        let payload_size = usize::try_from(read_variable_bits(&mut bits, 8, "EMDF payload size")?)
            .map_err(|_| JocParseError::Limit("EMDF payload size"))?;
        if payload_size > declared_body_len
            || payload_size
                .checked_mul(8)
                .is_none_or(|payload_bits| payload_bits > bits.remaining())
        {
            return Err(JocParseError::Truncated("EMDF payload"));
        }

        let mut data = Vec::with_capacity(payload_size);
        for _ in 0..payload_size {
            data.push(bits.read(8, "EMDF payload byte")? as u8);
        }
        payloads.push(EmdfPayload {
            id: payload_id,
            config,
            data,
        });
    }

    parse_protection_and_padding(&mut bits)?;

    let mut oamd = None;
    let mut joc = None;
    for payload in payloads {
        match payload.id {
            OAMD_PAYLOAD_ID if oamd.is_none() => oamd = Some(payload),
            JOC_PAYLOAD_ID if joc.is_none() => joc = Some(payload),
            _ => {}
        }
    }
    let oamd = oamd.ok_or(JocParseError::Invalid("missing OAMD payload"))?;
    let joc = joc.ok_or(JocParseError::Invalid("missing JOC payload"))?;
    // Table 56 fixes the payload configuration (group id present and
    // equal for the two payloads, no duration, frame-aligned, priority
    // 0). Only what decoding depends on is enforced: two payloads that
    // name different groups do not belong together. Deployed streams
    // deviate in the transcoding fields (frame alignment, priority).
    let oamd_group = oamd.config.group_id;
    let joc_group = joc.config.group_id;
    if let (Some(oamd_group), Some(joc_group)) = (oamd_group, joc_group)
        && oamd_group != joc_group
    {
        return Err(JocParseError::Invalid("OAMD/JOC group id mismatch"));
    }
    let joc_group = joc_group.or(oamd_group).unwrap_or(0);

    let decoded = parse_joc_payload(&joc.data)?;
    Ok(JocMetadata {
        complexity_index: signal.complexity_index,
        group_id: joc_group,
        oamd_payload: oamd.data,
        joc_payload: joc.data,
        downmix_config: decoded.downmix_config,
        num_objects: decoded.num_objects,
        extension_config: decoded.extension_config,
        sequence_count: decoded.sequence_count,
        num_channels: decoded.num_channels,
        clip_gain: decoded.clip_gain,
        object_updates: decoded.object_updates,
        joc_padding_bits: decoded.padding_bits,
    })
}

fn parse_payload_config(bits: &mut BitCursor<'_>) -> Result<EmdfPayloadConfig, JocParseError> {
    let sample_offset_exists = bits.read_flag("EMDF sample-offset flag")?;
    let sample_offset = if sample_offset_exists {
        let value = bits.read(11, "EMDF sample offset")? as u16;
        if bits.read(1, "EMDF sample-offset reserved bit")? != 0 {
            return Err(JocParseError::Invalid("EMDF sample-offset reserved bit"));
        }
        Some(value)
    } else {
        None
    };

    let duration = if bits.read_flag("EMDF duration flag")? {
        Some(read_variable_bits_limited(bits, 11, 2, "EMDF duration")?)
    } else {
        None
    };
    let group_id = if bits.read_flag("EMDF group-id flag")? {
        Some(read_variable_bits(bits, 2, "EMDF group id")?)
    } else {
        None
    };
    let codec_data = if bits.read_flag("EMDF codec-data flag")? {
        Some(bits.read(8, "EMDF codec data")? as u8)
    } else {
        None
    };
    let discard_unknown = bits.read_flag("EMDF discard-unknown flag")?;

    let mut frame_aligned = None;
    let mut create_duplicate = false;
    let mut remove_duplicate = false;
    let mut priority = None;
    let mut processing_allowed = None;
    if !discard_unknown {
        if !sample_offset_exists {
            let aligned = bits.read_flag("EMDF frame-aligned flag")?;
            frame_aligned = Some(aligned);
            if aligned {
                create_duplicate = bits.read_flag("EMDF create-duplicate flag")?;
                remove_duplicate = bits.read_flag("EMDF remove-duplicate flag")?;
            }
        }
        if sample_offset_exists || frame_aligned == Some(true) {
            priority = Some(bits.read(5, "EMDF priority")? as u8);
            processing_allowed = Some(bits.read(2, "EMDF processing allowance")? as u8);
        }
    }

    Ok(EmdfPayloadConfig {
        sample_offset,
        duration,
        group_id,
        codec_data,
        discard_unknown,
        frame_aligned,
        create_duplicate,
        remove_duplicate,
        priority,
        processing_allowed,
    })
}

fn parse_protection_and_padding(bits: &mut BitCursor<'_>) -> Result<(), JocParseError> {
    let primary_code = bits.read(2, "EMDF primary protection length")?;
    let secondary_code = bits.read(2, "EMDF secondary protection length")?;
    let primary_bits = match primary_code {
        1 => 8,
        2 => 32,
        3 => 128,
        _ => return Err(JocParseError::Invalid("EMDF primary protection length")),
    };
    let secondary_bits = match secondary_code {
        0 => 0,
        1 => 8,
        2 => 32,
        3 => 128,
        _ => unreachable!("2-bit value"),
    };
    bits.skip(primary_bits, "EMDF primary protection data")?;
    bits.skip(secondary_bits, "EMDF secondary protection data")?;
    // The protection data is not verified (the keyed algorithm is not
    // public); whatever follows inside the declared length is padding.
    Ok(())
}

#[derive(Clone, Debug, PartialEq)]
struct ParsedJocFrame {
    downmix_config: u8,
    num_objects: u8,
    extension_config: u8,
    sequence_count: u16,
    num_channels: u8,
    clip_gain: f32,
    object_updates: Vec<JocObjectUpdate>,
    padding_bits: u8,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct JocObjectInfo {
    num_bands: usize,
    sparse: bool,
    quant_index: u8,
    slope: bool,
    num_data_points: usize,
    offsets: Vec<u8>,
}

fn parse_joc_payload(payload: &[u8]) -> Result<ParsedJocFrame, JocParseError> {
    let mut bits = BitCursor::new(payload);
    let downmix_config = bits.read(3, "JOC downmix configuration")? as u8;
    let num_channels = match downmix_config {
        0 | 3 => 5,
        1 | 2 | 4 => 7,
        _ => return Err(JocParseError::Invalid("reserved JOC downmix configuration")),
    };
    let num_objects_bits = bits.read(6, "JOC object count")? as u8;
    if num_objects_bits >= MAX_JOC_OBJECTS {
        return Err(JocParseError::Invalid("JOC object count"));
    }
    let extension_config = bits.read(3, "JOC extension configuration")? as u8;
    if extension_config != 0 {
        return Err(JocParseError::Unsupported("JOC extension configuration"));
    }

    let clip_gain_x = bits.read(3, "JOC clip-gain exponent")? as i32;
    let clip_gain_y = bits.read(5, "JOC clip-gain mantissa")? as u8;
    if clip_gain_x < 4 {
        return Err(JocParseError::Invalid("JOC clip gain"));
    }
    let clip_gain = (1.0 + f32::from(clip_gain_y) / 32.0) * 2.0_f32.powi(clip_gain_x - 4);
    let sequence_count = bits.read(10, "JOC sequence count")? as u16;

    let num_objects = num_objects_bits + 1;
    let mut object_info = Vec::with_capacity(usize::from(num_objects));
    for _ in 0..num_objects {
        if !bits.read_flag("JOC object-present flag")? {
            object_info.push(None);
            continue;
        }

        let band_index = bits.read(3, "JOC parameter-band count")? as usize;
        let num_bands = JOC_BAND_COUNTS[band_index];
        let sparse = bits.read_flag("JOC sparse-coding flag")?;
        let quant_index = bits.read(1, "JOC quantizer index")? as u8;
        let slope = bits.read_flag("JOC interpolation slope")?;
        let num_data_points = bits.read(1, "JOC data-point count")? as usize + 1;
        let mut offsets = Vec::with_capacity(if slope { num_data_points } else { 0 });
        if slope {
            for _ in 0..num_data_points {
                offsets.push(bits.read(5, "JOC data-point offset")? as u8 + 1);
            }
        }
        object_info.push(Some(JocObjectInfo {
            num_bands,
            sparse,
            quant_index,
            slope,
            num_data_points,
            offsets,
        }));
    }

    let mut object_updates = Vec::with_capacity(usize::from(num_objects));
    for info in object_info {
        let Some(info) = info else {
            object_updates.push(JocObjectUpdate::Reuse);
            continue;
        };
        let coefficients = if info.sparse {
            decode_sparse_coefficients(&mut bits, &info, num_channels)?
        } else {
            decode_dense_coefficients(&mut bits, &info, num_channels)?
        };
        object_updates.push(JocObjectUpdate::Parameters {
            num_bands: info.num_bands,
            slope: info.slope,
            offsets: info.offsets,
            coefficients,
        });
    }

    if bits.remaining() > 7 {
        return Err(JocParseError::Invalid("JOC trailing data"));
    }
    let padding_bits = bits.remaining() as u8;
    while bits.remaining() > 0 {
        if bits.read(1, "JOC padding")? != 0 {
            return Err(JocParseError::Invalid("non-zero JOC padding"));
        }
    }

    Ok(ParsedJocFrame {
        downmix_config,
        num_objects,
        extension_config,
        sequence_count,
        num_channels,
        clip_gain,
        object_updates,
        padding_bits,
    })
}

fn decode_dense_coefficients(
    bits: &mut BitCursor<'_>,
    info: &JocObjectInfo,
    num_channels: u8,
) -> Result<Vec<f32>, JocParseError> {
    let table = match info.quant_index {
        0 => JOC_HUFF_CODE_COARSE_GENERIC,
        1 => JOC_HUFF_CODE_FINE_GENERIC,
        _ => unreachable!("quantizer index is one bit"),
    };
    let nquant = quantizer_steps(info.quant_index);
    let offset = nquant / 2;
    let capacity = info
        .num_data_points
        .checked_mul(usize::from(num_channels))
        .and_then(|count| count.checked_mul(info.num_bands))
        .ok_or(JocParseError::Limit("JOC coefficient count"))?;
    let mut coefficients = Vec::with_capacity(capacity);

    for _ in 0..info.num_data_points {
        for _ in 0..num_channels {
            let mut previous = offset;
            for parameter_band in 0..info.num_bands {
                let delta = decode_huffman(bits, table)?;
                let base = if parameter_band == 0 {
                    offset
                } else {
                    previous
                };
                previous = (base + delta) % nquant;
                coefficients.push(dequantize(previous, nquant, info.quant_index));
            }
        }
    }
    Ok(coefficients)
}

fn decode_sparse_coefficients(
    bits: &mut BitCursor<'_>,
    info: &JocObjectInfo,
    num_channels: u8,
) -> Result<Vec<f32>, JocParseError> {
    let position_table = match num_channels {
        5 => JOC_HUFF_CODE_5CH_POS_INDEX_SPARSE,
        7 => JOC_HUFF_CODE_7CH_POS_INDEX_SPARSE,
        _ => return Err(JocParseError::Invalid("JOC sparse channel count")),
    };
    let vector_table = match info.quant_index {
        0 => JOC_HUFF_CODE_COARSE_COEFF_SPARSE,
        1 => JOC_HUFF_CODE_FINE_COEFF_SPARSE,
        _ => unreachable!("quantizer index is one bit"),
    };
    let nquant = quantizer_steps(info.quant_index);
    let offset = if info.quant_index == 0 { 50 } else { 100 };
    let channels = usize::from(num_channels);
    let per_point = channels
        .checked_mul(info.num_bands)
        .ok_or(JocParseError::Limit("JOC sparse coefficient count"))?;
    let capacity = info
        .num_data_points
        .checked_mul(per_point)
        .ok_or(JocParseError::Limit("JOC sparse coefficient count"))?;
    let mut coefficients = Vec::with_capacity(capacity);

    for _ in 0..info.num_data_points {
        let first_channel = bits.read(3, "JOC sparse channel index")? as u8;
        if first_channel >= num_channels {
            return Err(JocParseError::Invalid("JOC sparse channel index"));
        }
        let mut channel_deltas = Vec::with_capacity(info.num_bands);
        channel_deltas.push(first_channel);
        for _ in 1..info.num_bands {
            channel_deltas.push(
                u8::try_from(decode_huffman(bits, position_table)?)
                    .expect("sparse position symbols fit u8"),
            );
        }

        let mut vector = Vec::with_capacity(info.num_bands);
        for _ in 0..info.num_bands {
            vector.push(decode_huffman(bits, vector_table)?);
        }

        let mut quantized = vec![offset; per_point];
        for parameter_band in 0..info.num_bands {
            let active_channel = if parameter_band == 0 {
                usize::from(first_channel)
            } else {
                (usize::from(channel_deltas[parameter_band - 1])
                    + usize::from(channel_deltas[parameter_band]))
                    % channels
            };
            let index = active_channel * info.num_bands + parameter_band;
            let base = if parameter_band == 0 {
                offset
            } else {
                quantized[index - 1]
            };
            quantized[index] = (base + vector[parameter_band]) % nquant;
        }
        coefficients.extend(
            quantized
                .into_iter()
                .map(|value| dequantize(value, nquant, info.quant_index)),
        );
    }
    Ok(coefficients)
}

fn decode_huffman(bits: &mut BitCursor<'_>, table: &[[i16; 2]]) -> Result<u16, JocParseError> {
    let mut node = 0_usize;
    for _ in 0..=table.len() {
        let branch = usize::from(bits.read_flag("JOC Huffman codeword")?);
        let next = *table
            .get(node)
            .and_then(|branches| branches.get(branch))
            .ok_or(JocParseError::Invalid("JOC Huffman tree node"))?;
        if next < 0 {
            return u16::try_from(-i32::from(next) - 1)
                .map_err(|_| JocParseError::Invalid("JOC Huffman symbol"));
        }
        if next == 0 {
            return Err(JocParseError::Invalid("JOC Huffman tree cycle"));
        }
        node = usize::try_from(next).map_err(|_| JocParseError::Invalid("JOC Huffman node"))?;
    }
    Err(JocParseError::Invalid("JOC Huffman codeword length"))
}

fn quantizer_steps(quant_index: u8) -> u16 {
    if quant_index == 0 { 96 } else { 192 }
}

fn dequantize(value: u16, nquant: u16, quant_index: u8) -> f32 {
    let centered = i16::try_from(i32::from(value) - i32::from(nquant / 2))
        .expect("JOC quantized coefficient range fits i16");
    f32::from(centered) * 820.0 / (4096.0 * f32::from(1 + quant_index))
}

fn read_variable_bits(
    bits: &mut BitCursor<'_>,
    width: usize,
    context: &'static str,
) -> Result<u32, JocParseError> {
    read_variable_bits_limited(bits, width, MAX_VARIABLE_BITS_GROUPS, context)
}

fn read_variable_bits_limited(
    bits: &mut BitCursor<'_>,
    width: usize,
    max_groups: usize,
    context: &'static str,
) -> Result<u32, JocParseError> {
    let mut value = 0_u32;
    for group in 0..max_groups {
        value = value
            .checked_add(bits.read(width, context)?)
            .ok_or(JocParseError::Limit(context))?;
        if !bits.read_flag(context)? {
            return Ok(value);
        }
        if group + 1 == max_groups {
            return Err(JocParseError::Limit(context));
        }
        value = value
            .checked_shl(u32::try_from(width).expect("field width fits u32"))
            .and_then(|shifted| shifted.checked_add(1_u32 << width))
            .ok_or(JocParseError::Limit(context))?;
    }
    unreachable!("variable-bit loop returns from every final-group path")
}

#[derive(Clone, Copy)]
struct BitCursor<'a> {
    data: &'a [u8],
    position: usize,
}

impl<'a> BitCursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, position: 0 }
    }

    fn remaining(self) -> usize {
        self.data.len() * 8 - self.position
    }

    fn read(&mut self, width: usize, context: &'static str) -> Result<u32, JocParseError> {
        if width > 32 {
            return Err(JocParseError::Limit(context));
        }
        let end = self
            .position
            .checked_add(width)
            .ok_or(JocParseError::Limit(context))?;
        if end > self.data.len() * 8 {
            return Err(JocParseError::Truncated(context));
        }

        let value = read_bits_at(self.data, self.position, width)
            .ok_or(JocParseError::Truncated(context))?;
        self.position = end;
        Ok(value)
    }

    fn read_flag(&mut self, context: &'static str) -> Result<bool, JocParseError> {
        Ok(self.read(1, context)? != 0)
    }

    fn skip(&mut self, width: usize, context: &'static str) -> Result<(), JocParseError> {
        let end = self
            .position
            .checked_add(width)
            .ok_or(JocParseError::Limit(context))?;
        if end > self.data.len() * 8 {
            return Err(JocParseError::Truncated(context));
        }
        self.position = end;
        Ok(())
    }
}

fn read_bits_at(data: &[u8], start_bit: usize, width: usize) -> Option<u32> {
    if width > 32 || start_bit.checked_add(width)? > data.len().checked_mul(8)? {
        return None;
    }
    let mut value = 0_u32;
    for bit in start_bit..start_bit + width {
        value = (value << 1) | u32::from((data[bit / 8] >> (7 - bit % 8)) & 1);
    }
    Some(value)
}

/// Synthetic JOC payloads and EMDF containers: the writer behind the
/// tests of the whole object-audio chain (no encoder for this side
/// information exists in the crate; the payloads are assembled from the
/// clause 6.2 syntax and the Annex A code tables).
// internal — exposed for tests/fuzz/benches; not part of the stable API
#[doc(hidden)]
pub mod synth {
    use super::{
        EMDF_SYNCWORD, JOC_BAND_COUNTS, JOC_HUFF_CODE_5CH_POS_INDEX_SPARSE,
        JOC_HUFF_CODE_7CH_POS_INDEX_SPARSE, JOC_HUFF_CODE_COARSE_COEFF_SPARSE,
        JOC_HUFF_CODE_COARSE_GENERIC, JOC_HUFF_CODE_FINE_COEFF_SPARSE, JOC_HUFF_CODE_FINE_GENERIC,
        JOC_PAYLOAD_ID, OAMD_PAYLOAD_ID,
    };

    /// The side information of one object in one frame.
    #[derive(Clone, Debug)]
    pub struct TestJocObject {
        /// `joc_num_bands_idx` (0..=7: 1, 3, 5, 7, 9, 12, 15 or 23 bands).
        pub bands_idx: usize,
        /// `joc_num_quant_idx`: the 192-step quantizer when set.
        pub fine: bool,
        /// `b_joc_sparse`: one channel per band (the largest coefficient
        /// of each band is kept).
        pub sparse: bool,
        /// `joc_offset_ts` of each data point for a steep transition;
        /// `None` for linear interpolation.
        pub steep_offsets: Option<Vec<u8>>,
        /// One or two data points, each `[channel][band]` flattened.
        pub points: Vec<Vec<f32>>,
    }

    impl TestJocObject {
        /// A one-band, one-data-point, smoothly interpolated matrix row:
        /// one coefficient per downmix channel.
        pub fn broadband(coefficients: &[f32]) -> Self {
            Self {
                bands_idx: 0,
                fine: true,
                sparse: false,
                steep_offsets: None,
                points: vec![coefficients.to_vec()],
            }
        }
    }

    #[derive(Default)]
    struct BitWriter {
        bits: Vec<bool>,
    }

    impl BitWriter {
        fn write(&mut self, value: u32, width: usize) {
            for shift in (0..width).rev() {
                self.bits.push((value >> shift) & 1 != 0);
            }
        }

        /// `variable_bits(width)` of TS 102 366 clause H.2.2.2.1.
        fn write_variable(&mut self, value: u32, width: usize) {
            // Number of groups: the largest count whose offset fits.
            let mut groups = 1;
            let mut offset = 0_u64;
            loop {
                let next = offset + (1_u64 << (width * groups));
                if u64::from(value) < next {
                    break;
                }
                offset = next;
                groups += 1;
            }
            let encoded = u64::from(value) - offset;
            for group in (0..groups).rev() {
                let part = (encoded >> (width * group)) & ((1 << width) - 1);
                self.write(part as u32, width);
                self.write(u32::from(group != 0), 1);
            }
        }

        fn into_bytes(mut self) -> Vec<u8> {
            while !self.bits.len().is_multiple_of(8) {
                self.bits.push(false);
            }
            self.bits
                .as_chunks::<8>()
                .0
                .iter()
                .map(|byte| {
                    byte.iter()
                        .fold(0_u8, |value, bit| (value << 1) | u8::from(*bit))
                })
                .collect()
        }
    }

    /// The codeword of every symbol of a clause 6.6.3 code tree.
    fn codewords(table: &[[i16; 2]]) -> Vec<Vec<bool>> {
        let mut codes = Vec::new();
        let mut stack = vec![(0_usize, Vec::new())];
        while let Some((node, prefix)) = stack.pop() {
            for (bit, &next) in table[node].iter().enumerate() {
                let mut code: Vec<bool> = prefix.clone();
                code.push(bit != 0);
                if next > 0 {
                    stack.push((next as usize, code));
                } else if next < 0 {
                    let symbol = (-i32::from(next) - 1) as usize;
                    if codes.len() <= symbol {
                        codes.resize(symbol + 1, Vec::new());
                    }
                    codes[symbol] = code;
                }
            }
        }
        codes
    }

    fn write_symbol(writer: &mut BitWriter, codes: &[Vec<bool>], symbol: usize) {
        writer.bits.extend_from_slice(&codes[symbol]);
    }

    /// A `joc()` payload (clause 6.2) for `objects` (`None`: no side
    /// information for that object in this frame).
    pub fn joc_payload(
        downmix_config: u32,
        sequence_count: u32,
        objects: &[Option<TestJocObject>],
    ) -> Vec<u8> {
        let channels: usize = if matches!(downmix_config, 0 | 3) {
            5
        } else {
            7
        };
        let mut writer = BitWriter::default();
        writer.write(downmix_config, 3);
        writer.write(objects.len().clamp(1, 16) as u32 - 1, 6);
        writer.write(0, 3); // joc_ext_config_idx
        writer.write(4, 3); // joc_clipgain_x_bits: unity
        writer.write(0, 5); // joc_clipgain_y_bits
        writer.write(sequence_count & 0x3ff, 10);
        for object in objects {
            let Some(object) = object else {
                writer.write(0, 1);
                continue;
            };
            writer.write(1, 1); // b_joc_obj_present
            writer.write(object.bands_idx as u32, 3);
            writer.write(u32::from(object.sparse), 1);
            writer.write(u32::from(object.fine), 1);
            writer.write(u32::from(object.steep_offsets.is_some()), 1);
            writer.write(object.points.len() as u32 - 1, 1);
            if let Some(offsets) = &object.steep_offsets {
                for &offset in offsets.iter().take(object.points.len()) {
                    writer.write(u32::from(offset.clamp(1, 32)) - 1, 5);
                }
            }
        }
        for object in objects.iter().flatten() {
            let bands = JOC_BAND_COUNTS[object.bands_idx];
            let steps: i32 = if object.fine { 192 } else { 96 };
            // Pseudocode 5 inverted.
            let scale = 4096.0 * if object.fine { 2.0 } else { 1.0 } / 820.0;
            let quantize = |value: f32| -> i32 {
                ((value * scale).round() as i32 + steps / 2).clamp(0, steps - 1)
            };
            for point in &object.points {
                if object.sparse {
                    let position_codes = codewords(if channels == 5 {
                        JOC_HUFF_CODE_5CH_POS_INDEX_SPARSE
                    } else {
                        JOC_HUFF_CODE_7CH_POS_INDEX_SPARSE
                    });
                    let vector_codes = codewords(if object.fine {
                        JOC_HUFF_CODE_FINE_COEFF_SPARSE
                    } else {
                        JOC_HUFF_CODE_COARSE_COEFF_SPARSE
                    });
                    let offset: i32 = if object.fine { 100 } else { 50 };
                    // The channel each band keeps.
                    let active: Vec<usize> = (0..bands)
                        .map(|band| {
                            (0..channels)
                                .max_by(|&a, &b| {
                                    point[a * bands + band]
                                        .abs()
                                        .total_cmp(&point[b * bands + band].abs())
                                })
                                .unwrap_or(0)
                        })
                        .collect();
                    // Pseudocode 2: the transmitted index of a band adds
                    // to the transmitted index of the band before.
                    let mut indices = vec![active[0]];
                    writer.write(active[0] as u32, 3);
                    for band in 1..bands {
                        let index =
                            (active[band] + channels - indices[band - 1] % channels) % channels;
                        indices.push(index);
                        write_symbol(&mut writer, &position_codes, index);
                    }
                    let mut previous = vec![offset; channels];
                    for band in 0..bands {
                        let target = quantize(point[active[band] * bands + band]);
                        let base = if band == 0 {
                            offset
                        } else {
                            previous[active[band]]
                        };
                        let symbol = (target - base).rem_euclid(steps);
                        write_symbol(&mut writer, &vector_codes, symbol as usize);
                        previous.fill(offset);
                        previous[active[band]] = target;
                    }
                } else {
                    let codes = codewords(if object.fine {
                        JOC_HUFF_CODE_FINE_GENERIC
                    } else {
                        JOC_HUFF_CODE_COARSE_GENERIC
                    });
                    for channel in 0..channels {
                        let mut previous = steps / 2;
                        for band in 0..bands {
                            let target = quantize(point[channel * bands + band]);
                            let symbol = (target - previous).rem_euclid(steps);
                            write_symbol(&mut writer, &codes, symbol as usize);
                            previous = target;
                        }
                    }
                }
            }
        }
        writer.into_bytes()
    }

    /// An EMDF container (TS 102 366 clause H.2) holding one OAMD and
    /// one JOC payload with the Table 56 payload configuration.
    pub fn emdf_container(group_id: u32, oamd: &[u8], joc: &[u8]) -> Vec<u8> {
        let mut body = BitWriter::default();
        body.write(0, 2); // emdf_version
        body.write(0, 3); // key_id
        for (id, data) in [(OAMD_PAYLOAD_ID, oamd), (JOC_PAYLOAD_ID, joc)] {
            body.write(id, 5);
            body.write(0, 1); // smploffste
            body.write(0, 1); // duratione
            body.write(1, 1); // groupide
            body.write_variable(group_id, 2);
            body.write(1, 1); // codecdatae
            body.write(0, 8);
            body.write(0, 1); // discard_unknown_payload
            body.write(1, 1); // payload_frame_aligned
            body.write(0, 1); // create_duplicate
            body.write(0, 1); // remove_duplicate
            body.write(0, 5); // priority
            body.write(0, 2); // proc_allowed
            body.write_variable(data.len() as u32, 8);
            for &byte in data {
                body.write(u32::from(byte), 8);
            }
        }
        body.write(0, 5); // container end
        body.write(1, 2); // 8-bit primary protection
        body.write(0, 2); // no secondary protection
        body.write(0, 8);
        let body = body.into_bytes();
        let mut container = Vec::with_capacity(4 + body.len());
        container.extend_from_slice(&(EMDF_SYNCWORD as u16).to_be_bytes());
        container.extend_from_slice(&(body.len() as u16).to_be_bytes());
        container.extend(body);
        container
    }

    /// The `addbsi` bytes of clause 8.3: `flag_ec3_extension_type_a`
    /// and `complexity_index_type_a`.
    pub fn extension_type_a(complexity_index: u8) -> Vec<u8> {
        vec![1, complexity_index]
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)] // Synthetic bitstreams decode to exact table values.
mod tests {
    use super::*;

    #[test]
    fn parses_extension_type_a_signal() {
        assert_eq!(parse_ec3_extension_type_a(&[]), Ok(None));
        assert_eq!(parse_ec3_extension_type_a(&[0, 16]), Ok(None));
        assert_eq!(
            parse_ec3_extension_type_a(&[1, 16]),
            Ok(Some(JocSignal {
                complexity_index: 16
            }))
        );
        assert!(parse_ec3_extension_type_a(&[1]).is_err());
        assert!(parse_ec3_extension_type_a(&[1, 17]).is_err());
        assert!(parse_ec3_extension_type_a(&[0x81, 16]).is_err());
    }

    #[test]
    fn parses_joc_emdf_from_declared_skip_field_bytes() {
        let emdf = make_test_emdf(3, 7, 0, &[0xaa, 0xbb]);
        let metadata = parse_joc_emdf(
            &emdf,
            JocSignal {
                complexity_index: 8,
            },
        )
        .expect("parse synthetic EMDF");

        assert_eq!(metadata.complexity_index, 8);
        assert_eq!(metadata.group_id, 3);
        assert_eq!(metadata.oamd_payload, [0x40, 0xaa, 0xbb]);
        assert!(metadata.joc_payload.len() >= 4);
        assert_eq!(metadata.downmix_config, 0);
        assert_eq!(metadata.num_objects, 7);
        assert_eq!(metadata.extension_config, 0);
        assert_eq!(metadata.sequence_count, 0x155);
        assert_eq!(metadata.num_channels, 5);
        assert_eq!(metadata.clip_gain, 1.0);
        assert_eq!(metadata.object_updates.len(), 7);
        assert!(metadata.object_updates.iter().all(|update| matches!(
            update,
            JocObjectUpdate::Parameters {
                num_bands: 1,
                slope: false,
                offsets,
                coefficients,
            } if offsets.is_empty() && coefficients.len() == 5
        )));
    }

    #[test]
    fn rejects_non_emdf_skip_field_data() {
        let emdf = make_test_emdf(1, 1, 0, &[]);
        let mut skip_field = vec![0; 3];
        skip_field.extend(emdf);
        assert!(matches!(
            parse_joc_emdf(
                &skip_field,
                JocSignal {
                    complexity_index: 1
                }
            ),
            Err(JocParseError::Invalid("EMDF syncword"))
        ));
    }

    #[test]
    fn rejects_mismatched_oamd_and_joc_groups() {
        let emdf = make_test_emdf_with_groups(2, 3, 2, 0, &[]);
        assert!(matches!(
            parse_joc_emdf(
                &emdf,
                JocSignal {
                    complexity_index: 2
                }
            ),
            Err(JocParseError::Invalid("OAMD/JOC group id mismatch"))
        ));
    }

    #[test]
    fn arbitrary_skip_field_bytes_are_bounded_and_panic_free() {
        let signal = JocSignal {
            complexity_index: MAX_JOC_OBJECTS,
        };
        let mut state = 0x4d59_5df4_u32;

        // `skipl` is nine bits, so 511 bytes is the largest declared
        // E-AC-3 skip-field payload this parser can receive.
        for length in 0..=511 {
            let mut data = vec![0_u8; length];
            for byte in &mut data {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                *byte = state as u8;
            }
            let _ = parse_ec3_extension_type_a(&data);
            let _ = parse_joc_emdf(&data, signal);
        }
    }

    const SIGNAL: JocSignal = JocSignal {
        complexity_index: 3,
    };

    /// The synthetic writer and the parser agree on the clause 6.2
    /// syntax, the Annex A codes and the clause 6.6.2 / 6.6.4 decoding:
    /// dense matrices in both quantizers, two data points, steep
    /// offsets, an object without side information.
    #[test]
    fn dense_side_information_round_trips_through_the_container() {
        use super::synth::{TestJocObject, emdf_container, joc_payload};
        // 12 bands, coefficients on the quantizer grids.
        let fine: Vec<f32> = (0..5 * 12)
            .map(|index| (index as f32 * 7.0 % 41.0 - 20.0) * 820.0 / 8192.0)
            .collect();
        let coarse_a: Vec<f32> = (0..5 * 3)
            .map(|index| (index as f32 * 5.0 % 23.0 - 11.0) * 820.0 / 4096.0)
            .collect();
        let coarse_b: Vec<f32> = coarse_a.iter().map(|value| -value).collect();
        let objects = [
            Some(TestJocObject {
                bands_idx: 5,
                fine: true,
                sparse: false,
                steep_offsets: None,
                points: vec![fine.clone()],
            }),
            None,
            Some(TestJocObject {
                bands_idx: 1,
                fine: false,
                sparse: false,
                steep_offsets: Some(vec![4, 19]),
                points: vec![coarse_a.clone(), coarse_b.clone()],
            }),
        ];
        let joc = joc_payload(3, 77, &objects);
        // Reserved data may follow the container inside the skip field.
        let mut field = emdf_container(1, &[0x40], &joc);
        field.extend_from_slice(&[0xde, 0xad]);
        let metadata = parse_joc_emdf(&field, SIGNAL).expect("parse");
        assert_eq!(metadata.header(), (3, 5, 3, 77, 3));
        assert!(metadata.joc_padding_bits() < 8);
        let parameters = metadata.object_parameters();
        let first = parameters[0].expect("object 0 present");
        assert_eq!((first.bands, first.steep, first.points), (12, false, 1));
        for (got, want) in first.coefficients.iter().zip(&fine) {
            assert!((got - want).abs() < 1.0e-5, "{got} vs {want}");
        }
        assert!(parameters[1].is_none());
        let third = parameters[2].expect("object 2 present");
        assert_eq!((third.bands, third.steep, third.points), (3, true, 2));
        for (got, want) in third
            .coefficients
            .iter()
            .zip(coarse_a.iter().chain(&coarse_b))
        {
            assert!((got - want).abs() < 1.0e-5, "{got} vs {want}");
        }
        assert!(matches!(
            &metadata.object_updates[2],
            JocObjectUpdate::Parameters { offsets, .. } if offsets == &[4, 19]
        ));

        // A container that claims more bytes than the field holds.
        let short = &field[..field.len() - 6];
        assert!(parse_joc_emdf(short, SIGNAL).is_err());
    }

    /// Sparse side information (pseudocode 2): one channel per band
    /// carries the coefficient; every other channel takes the `offset`
    /// value of the pseudocode, which is two (coarse) or four (fine)
    /// quantizer steps above zero.
    #[test]
    fn sparse_side_information_round_trips() {
        use super::synth::{TestJocObject, emdf_container, joc_payload};
        for (fine, channels, config) in [(false, 5, 0), (true, 5, 3), (false, 7, 1), (true, 7, 2)] {
            let bands = 7;
            let step = 820.0 / 4096.0 / if fine { 2.0 } else { 1.0 };
            // Band b keeps channel (2 b + 1) mod channels.
            let mut point = vec![0.0_f32; channels * bands];
            for band in 0..bands {
                point[(2 * band + 1) % channels * bands + band] = (band as f32 * 3.0 + 9.0) * step;
            }
            let joc = joc_payload(
                config,
                1,
                &[Some(TestJocObject {
                    bands_idx: 3,
                    fine,
                    sparse: true,
                    steep_offsets: None,
                    points: vec![point.clone()],
                })],
            );
            let metadata =
                parse_joc_emdf(&emdf_container(0, &[0x40], &joc), SIGNAL).expect("parse sparse");
            assert_eq!(usize::from(metadata.num_channels), channels);
            let parameters = metadata.object_parameters()[0].expect("present");
            let rest = if fine { 4.0 } else { 2.0 } * step;
            for channel in 0..channels {
                for band in 0..bands {
                    let got = parameters.coefficients[channel * bands + band];
                    let want = if channel == (2 * band + 1) % channels {
                        point[channel * bands + band]
                    } else {
                        rest
                    };
                    assert!(
                        (got - want).abs() < 1.0e-5,
                        "fine={fine} ch{channel} band{band}: {got} vs {want}"
                    );
                }
            }
        }
    }

    /// Table 56 fixes the EMDF payload configuration; streams in the
    /// field deviate in the transcoding fields, which decoding does not
    /// depend on.
    #[test]
    fn payload_configuration_deviations_are_tolerated() {
        let mut body = TestBitWriter::default();
        body.write(0, 2); // emdf_version
        body.write(0, 3); // key_id
        let joc = super::synth::joc_payload(0, 0, &[None]);
        for (id, data) in [
            (OAMD_PAYLOAD_ID, &[0x40_u8][..]),
            (JOC_PAYLOAD_ID, &joc[..]),
        ] {
            body.write(id, 5);
            body.write(0, 1); // no sample offset
            body.write(0, 1); // no duration
            body.write(1, 1); // group id
            body.write_variable(2, 2);
            body.write(0, 1); // no codec data
            body.write(0, 1); // retain unknown payload
            body.write(0, 1); // not frame aligned: no priority fields
            body.write_variable(data.len() as u32, 8);
            for byte in data {
                body.write(u32::from(*byte), 8);
            }
        }
        body.write(0, 5); // container end
        body.write(2, 2); // 32-bit primary protection
        body.write(1, 2); // 8-bit secondary protection
        body.write(0xdead_beef, 32);
        body.write(0x7f, 8);
        body.write(0b101, 3); // stray bits before the byte boundary
        let body = body.into_bytes();
        let mut container = (EMDF_SYNCWORD as u16).to_be_bytes().to_vec();
        container.extend_from_slice(&(body.len() as u16).to_be_bytes());
        container.extend(body);
        let metadata = parse_joc_emdf(&container, SIGNAL).expect("parse");
        assert_eq!(metadata.group_id, 2);
        assert_eq!(metadata.num_objects, 1);
    }

    fn make_test_emdf(
        group_id: u32,
        num_objects: u8,
        downmix_config: u8,
        oamd_tail: &[u8],
    ) -> Vec<u8> {
        make_test_emdf_with_groups(group_id, group_id, num_objects, downmix_config, oamd_tail)
    }

    fn make_test_emdf_with_groups(
        oamd_group: u32,
        joc_group: u32,
        num_objects: u8,
        downmix_config: u8,
        oamd_tail: &[u8],
    ) -> Vec<u8> {
        let mut body = TestBitWriter::default();
        body.write(0, 2); // emdf_version
        body.write(0, 3); // key_id

        let mut oamd = vec![0x40];
        oamd.extend_from_slice(oamd_tail);
        write_payload(&mut body, OAMD_PAYLOAD_ID, oamd_group, &oamd);

        let mut joc = TestBitWriter::default();
        joc.write(u32::from(downmix_config), 3);
        joc.write(u32::from(num_objects.saturating_sub(1)), 6);
        joc.write(0, 3); // extension config
        joc.write(4, 3); // clip-gain x
        joc.write(0, 5); // clip-gain y
        joc.write(0x155, 10); // sequence count
        for _ in 0..num_objects {
            joc.write(1, 1); // object update is present
            joc.write(0, 3); // one parameter band
            joc.write(0, 1); // dense matrix
            joc.write(0, 1); // coarse quantizer
            joc.write(0, 1); // smooth interpolation
            joc.write(0, 1); // one data point
        }
        // Symbol zero is the root's zero branch in both generic tables.
        for _ in 0..usize::from(num_objects) * 5 {
            joc.write(0, 1);
        }
        let joc = joc.into_bytes();
        write_payload(&mut body, JOC_PAYLOAD_ID, joc_group, &joc);

        body.write(0, 5); // container end
        body.write(1, 2); // 8-bit primary protection
        body.write(0, 2); // no secondary protection
        body.write(0xa5, 8);
        let body = body.into_bytes();

        let mut container = Vec::with_capacity(EMDF_SYNC_HEADER_BYTES + body.len());
        container.extend_from_slice(&(EMDF_SYNCWORD as u16).to_be_bytes());
        container.extend_from_slice(
            &u16::try_from(body.len())
                .expect("synthetic body fits EMDF length")
                .to_be_bytes(),
        );
        container.extend(body);
        container
    }

    fn write_payload(writer: &mut TestBitWriter, id: u32, group_id: u32, data: &[u8]) {
        writer.write(id, 5);
        writer.write(0, 1); // no sample offset
        writer.write(0, 1); // no duration
        writer.write(1, 1); // group id exists
        writer.write_variable(group_id, 2);
        writer.write(1, 1); // codec data exists
        writer.write(0, 8); // codec data
        writer.write(0, 1); // retain unknown payload
        writer.write(1, 1); // frame aligned
        writer.write(0, 1); // do not create duplicate
        writer.write(0, 1); // do not remove duplicate
        writer.write(0, 5); // highest priority
        writer.write(0, 2); // processing not allowed
        writer.write_variable(
            u32::try_from(data.len()).expect("synthetic payload length fits u32"),
            8,
        );
        for byte in data {
            writer.write(u32::from(*byte), 8);
        }
    }

    #[derive(Default)]
    struct TestBitWriter {
        bits: Vec<bool>,
    }

    impl TestBitWriter {
        fn write(&mut self, value: u32, width: usize) {
            assert!(width <= 32);
            for shift in (0..width).rev() {
                self.bits.push((value >> shift) & 1 != 0);
            }
        }

        fn write_variable(&mut self, value: u32, width: usize) {
            assert!(value < 1_u32 << width, "test helper only needs one group");
            self.write(value, width);
            self.write(0, 1);
        }

        fn into_bytes(mut self) -> Vec<u8> {
            while !self.bits.len().is_multiple_of(8) {
                self.bits.push(false);
            }
            self.bits
                .as_chunks::<8>()
                .0
                .iter()
                .map(|bits| {
                    bits.iter()
                        .fold(0_u8, |byte, bit| (byte << 1) | u8::from(*bit))
                })
                .collect()
        }
    }
}
