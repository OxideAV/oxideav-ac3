//! Stateful interpolation of decoded JOC reconstruction matrices.
//!
//! This implements ETSI TS 103 420 V1.2.1 clauses 6.5 and 6.6.5.

use std::fmt;

use super::{
    joc::{JocMetadata, JocObjectUpdate},
    joc_qmf::{QMF_SUBBANDS, QMF_TIMESLOTS_PER_EAC3_FRAME},
};

const MAX_JOC_OBJECTS: usize = 16;
const MAX_JOC_CHANNELS: usize = 7;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub enum JocReconstructionError {
    Invalid(&'static str),
    Limit(&'static str),
}

impl fmt::Display for JocReconstructionError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(context) => write!(formatter, "invalid {context}"),
            Self::Limit(context) => write!(formatter, "{context} exceeds reconstruction limit"),
        }
    }
}

/// How the coefficients of one object move through a frame (clause
/// 6.6.5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Interpolation {
    /// No side information: the matrix of the frame before.
    Hold,
    /// Linear, towards one data point at the frame's end or two at its
    /// middle and end.
    Smooth { points: usize },
    /// A switch at each data point's time slot offset.
    Steep { points: usize, offsets: [u8; 2] },
}

/// The coefficients of one object / channel pair over the 64 subbands:
/// where the frame starts and the one or two data points.
#[derive(Clone)]
struct MatrixRow {
    from: [f32; QMF_SUBBANDS],
    first: [f32; QMF_SUBBANDS],
    second: [f32; QMF_SUBBANDS],
    /// Every coefficient of the frame is zero.
    zero: bool,
}

/// One E-AC-3 frame of reconstruction coefficients. The clause 6.6.5
/// interpolation is evaluated per time slot on request.
pub(super) struct JocMatrixFrame {
    num_objects: usize,
    num_channels: usize,
    /// `[object][channel]`.
    rows: Vec<MatrixRow>,
    interpolation: Vec<Interpolation>,
}

impl JocMatrixFrame {
    pub(super) fn num_objects(&self) -> usize {
        self.num_objects
    }

    pub(super) fn num_channels(&self) -> usize {
        self.num_channels
    }

    #[cfg(test)]
    pub(super) fn coefficient(
        &self,
        object: usize,
        timeslot: usize,
        channel: usize,
        subband: usize,
    ) -> f32 {
        let mut row = [0.0; QMF_SUBBANDS];
        self.subbands(object, timeslot, channel, &mut row);
        row[subband]
    }

    /// The coefficients of one object / timeslot / channel over the 64
    /// subbands (pseudocode 6).
    pub(super) fn subbands(
        &self,
        object: usize,
        timeslot: usize,
        channel: usize,
        out: &mut [f32; QMF_SUBBANDS],
    ) {
        let row = &self.rows[object * self.num_channels + channel];
        let blend = |from: &[f32; QMF_SUBBANDS],
                     to: &[f32; QMF_SUBBANDS],
                     ratio: f32,
                     out: &mut [f32; QMF_SUBBANDS]| {
            for ((value, &from), &to) in out.iter_mut().zip(from).zip(to) {
                *value = (to - from).mul_add(ratio, from);
            }
        };
        match self.interpolation[object] {
            Interpolation::Hold => *out = row.from,
            Interpolation::Smooth { points: 1 } => blend(
                &row.from,
                &row.first,
                timeslot_ratio(timeslot + 1, QMF_TIMESLOTS_PER_EAC3_FRAME),
                out,
            ),
            Interpolation::Smooth { .. } => {
                let midpoint = QMF_TIMESLOTS_PER_EAC3_FRAME / 2;
                if timeslot < midpoint {
                    blend(
                        &row.from,
                        &row.first,
                        timeslot_ratio(timeslot + 1, midpoint),
                        out,
                    );
                } else {
                    blend(
                        &row.first,
                        &row.second,
                        timeslot_ratio(
                            timeslot - midpoint + 1,
                            QMF_TIMESLOTS_PER_EAC3_FRAME - midpoint,
                        ),
                        out,
                    );
                }
            }
            Interpolation::Steep { points, offsets } => {
                *out = if timeslot < usize::from(offsets[0]) {
                    row.from
                } else if points == 1 || timeslot < usize::from(offsets[1]) {
                    row.first
                } else {
                    row.second
                };
            }
        }
    }

    /// Whether `channel` contributes nothing to `object` in this frame.
    pub(super) fn is_zero(&self, object: usize, channel: usize) -> bool {
        self.rows[object * self.num_channels + channel].zero
    }
}

pub(super) struct JocMatrixDecoder {
    previous: Vec<f32>,
    last_sequence: Option<u16>,
    previous_shape: Option<(usize, usize)>,
}

impl Default for JocMatrixDecoder {
    fn default() -> Self {
        Self {
            previous: vec![0.0; MAX_JOC_OBJECTS * MAX_JOC_CHANNELS * QMF_SUBBANDS],
            last_sequence: None,
            previous_shape: None,
        }
    }
}

impl JocMatrixDecoder {
    pub(super) fn reset(&mut self) {
        self.previous.fill(0.0);
        self.last_sequence = None;
        self.previous_shape = None;
    }

    pub(super) fn interpolate(
        &mut self,
        metadata: &JocMetadata,
    ) -> Result<JocMatrixFrame, JocReconstructionError> {
        let num_objects = usize::from(metadata.num_objects);
        let num_channels = usize::from(metadata.num_channels);
        if !(1..=MAX_JOC_OBJECTS).contains(&num_objects) {
            return Err(JocReconstructionError::Limit("JOC object count"));
        }
        if !matches!(num_channels, 5 | 7) {
            return Err(JocReconstructionError::Invalid("JOC channel count"));
        }
        if metadata.object_updates.len() != num_objects {
            return Err(JocReconstructionError::Invalid("JOC object-update count"));
        }
        // Validate everything before any state moves.
        for update in &metadata.object_updates {
            let JocObjectUpdate::Parameters {
                num_bands,
                slope,
                offsets,
                coefficients,
            } = update
            else {
                continue;
            };
            let values_per_point = num_channels * *num_bands;
            if band_map(*num_bands).is_none()
                || values_per_point == 0
                || coefficients.len() % values_per_point != 0
            {
                return Err(JocReconstructionError::Invalid(
                    "JOC data-point coefficient count",
                ));
            }
            let num_data_points = coefficients.len() / values_per_point;
            if !matches!(num_data_points, 1 | 2) {
                return Err(JocReconstructionError::Invalid("JOC data-point count"));
            }
            validate_offsets(*slope, offsets, num_data_points)?;
        }

        let expected_sequence = self
            .last_sequence
            .map(|sequence| if sequence == 1023 { 1 } else { sequence + 1 });
        let shape = (num_objects, num_channels);
        if metadata.sequence_count == 0
            || expected_sequence.is_some_and(|expected| expected != metadata.sequence_count)
            || self
                .previous_shape
                .is_some_and(|previous| previous != shape)
        {
            self.previous.fill(0.0);
        }
        self.last_sequence = Some(metadata.sequence_count);
        self.previous_shape = Some(shape);

        let mut frame = self.hold_frame(num_objects, num_channels);
        for (object, update) in metadata.object_updates.iter().enumerate() {
            let JocObjectUpdate::Parameters {
                num_bands,
                slope,
                offsets,
                coefficients,
            } = update
            else {
                continue;
            };
            let Some(bands) = band_map(*num_bands) else {
                continue;
            };
            let values_per_point = num_channels * *num_bands;
            let points = coefficients.len() / values_per_point;
            frame.interpolation[object] = if *slope {
                Interpolation::Steep {
                    points,
                    offsets: [offsets[0], offsets.get(1).copied().unwrap_or(0)],
                }
            } else {
                Interpolation::Smooth { points }
            };
            for channel in 0..num_channels {
                let row = &mut frame.rows[object * num_channels + channel];
                let first = &coefficients[channel * *num_bands..][..*num_bands];
                for (value, &band) in row.first.iter_mut().zip(bands) {
                    *value = first[usize::from(band)];
                }
                if points == 2 {
                    let second =
                        &coefficients[values_per_point + channel * *num_bands..][..*num_bands];
                    for (value, &band) in row.second.iter_mut().zip(bands) {
                        *value = second[usize::from(band)];
                    }
                } else {
                    row.second = row.first;
                }
                row.zero = row
                    .from
                    .iter()
                    .chain(&row.first)
                    .chain(&row.second)
                    .all(|&value| value == 0.0);
                let previous = Self::previous_index(object, channel, 0);
                self.previous[previous..previous + QMF_SUBBANDS].copy_from_slice(&row.second);
            }
        }
        Ok(frame)
    }

    /// One frame of the matrices the last frame ended on: the stand-in
    /// for a frame whose side information is missing. The frame still
    /// counts in the sequence (clause 6.3.3.3), so the stream that
    /// resumes after it is not taken for a splice.
    pub(super) fn hold(&mut self) -> JocMatrixFrame {
        self.last_sequence = self
            .last_sequence
            .map(|sequence| if sequence == 1023 { 1 } else { sequence + 1 });
        let (num_objects, num_channels) = self.previous_shape.unwrap_or((0, 5));
        self.hold_frame(num_objects, num_channels)
    }

    /// A frame in which every object keeps the matrix it ended on.
    fn hold_frame(&self, num_objects: usize, num_channels: usize) -> JocMatrixFrame {
        let mut rows = Vec::with_capacity(num_objects * num_channels);
        for object in 0..num_objects {
            for channel in 0..num_channels {
                let previous = Self::previous_index(object, channel, 0);
                let mut from = [0.0; QMF_SUBBANDS];
                from.copy_from_slice(&self.previous[previous..previous + QMF_SUBBANDS]);
                rows.push(MatrixRow {
                    from,
                    first: from,
                    second: from,
                    zero: from.iter().all(|&value| value == 0.0),
                });
            }
        }
        JocMatrixFrame {
            num_objects,
            num_channels,
            rows,
            interpolation: vec![Interpolation::Hold; num_objects],
        }
    }

    fn previous_index(object: usize, channel: usize, subband: usize) -> usize {
        ((object * MAX_JOC_CHANNELS + channel) * QMF_SUBBANDS) + subband
    }
}

fn validate_offsets(
    slope: bool,
    offsets: &[u8],
    num_data_points: usize,
) -> Result<(), JocReconstructionError> {
    if !slope {
        if !offsets.is_empty() {
            return Err(JocReconstructionError::Invalid(
                "smooth JOC data-point offsets",
            ));
        }
        return Ok(());
    }
    if offsets.len() != num_data_points
        || offsets
            .iter()
            .any(|&offset| usize::from(offset) > QMF_TIMESLOTS_PER_EAC3_FRAME)
        || offsets.windows(2).any(|pair| pair[0] > pair[1])
    {
        return Err(JocReconstructionError::Invalid(
            "steep JOC data-point offsets",
        ));
    }
    Ok(())
}

fn timeslot_ratio(numerator: usize, denominator: usize) -> f32 {
    let numerator = u8::try_from(numerator).expect("JOC frame has only 24 QMF timeslots");
    let denominator = u8::try_from(denominator).expect("JOC frame has only 24 QMF timeslots");
    f32::from(numerator) / f32::from(denominator)
}

/// Table 54 for one `joc_num_bands`: the parameter band of every
/// subband.
fn band_map(num_bands: usize) -> Option<&'static [u8; QMF_SUBBANDS]> {
    static MAPS: std::sync::OnceLock<Vec<(usize, [u8; QMF_SUBBANDS])>> = std::sync::OnceLock::new();
    MAPS.get_or_init(|| {
        [1, 3, 5, 7, 9, 12, 15, 23]
            .into_iter()
            .map(|bands| {
                let mut map = [0_u8; QMF_SUBBANDS];
                for (subband, band) in map.iter_mut().enumerate() {
                    *band = parameter_band_for_subband(bands, subband).unwrap_or(0) as u8;
                }
                (bands, map)
            })
            .collect()
    })
    .iter()
    .find(|(bands, _)| *bands == num_bands)
    .map(|(_, map)| map)
}

fn parameter_band_for_subband(num_bands: usize, subband: usize) -> Option<usize> {
    if subband >= QMF_SUBBANDS {
        return None;
    }
    let parameter_band = match num_bands {
        1 => 0,
        3 => match subband {
            0..=2 => 0,
            3..=13 => 1,
            _ => 2,
        },
        5 => match subband {
            0 => 0,
            1..=2 => 1,
            3..=8 => 2,
            9..=22 => 3,
            _ => 4,
        },
        7 => match subband {
            0 => 0,
            1 => 1,
            2..=3 => 2,
            4..=7 => 3,
            8..=13 => 4,
            14..=22 => 5,
            _ => 6,
        },
        9 => match subband {
            0 => 0,
            1 => 1,
            2 => 2,
            3..=4 => 3,
            5..=6 => 4,
            7..=8 => 5,
            9..=13 => 6,
            14..=22 => 7,
            _ => 8,
        },
        12 => match subband {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            4..=5 => 4,
            6..=7 => 5,
            8..=10 => 6,
            11..=13 => 7,
            14..=17 => 8,
            18..=22 => 9,
            23..=34 => 10,
            _ => 11,
        },
        15 => match subband {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            4 => 4,
            5 => 5,
            6 => 6,
            7 => 7,
            8 => 8,
            9..=10 => 9,
            11..=13 => 10,
            14..=17 => 11,
            18..=22 => 12,
            23..=34 => 13,
            _ => 14,
        },
        23 => match subband {
            0..=11 => subband,
            12..=13 => 12,
            14..=15 => 13,
            16..=17 => 14,
            18..=19 => 15,
            20..=22 => 16,
            23..=25 => 17,
            26..=29 => 18,
            30..=34 => 19,
            35..=40 => 20,
            41..=47 => 21,
            _ => 22,
        },
        _ => return None,
    };
    Some(parameter_band)
}

#[cfg(test)]
#[allow(clippy::float_cmp)] // Tests intentionally exercise exact hold/step cases.
mod tests {
    use super::*;

    fn metadata(sequence_count: u16, update: JocObjectUpdate) -> JocMetadata {
        JocMetadata {
            complexity_index: 1,
            group_id: 0,
            oamd_payload: Vec::new(),
            joc_payload: Vec::new(),
            downmix_config: 0,
            num_objects: 1,
            extension_config: 0,
            sequence_count,
            num_channels: 5,
            clip_gain: 1.0,
            joc_padding_bits: 0,
            object_updates: vec![update],
        }
    }

    #[test]
    fn smooth_update_reaches_target_and_reuse_holds_it() {
        let mut decoder = JocMatrixDecoder::default();
        let first = decoder
            .interpolate(&metadata(
                0,
                JocObjectUpdate::Parameters {
                    num_bands: 1,
                    slope: false,
                    offsets: Vec::new(),
                    coefficients: vec![1.0, 2.0, 3.0, 4.0, 5.0],
                },
            ))
            .expect("interpolate first frame");
        assert_eq!(first.num_objects(), 1);
        assert_eq!(first.num_channels(), 5);
        assert!((first.coefficient(0, 0, 0, 0) - 1.0 / 24.0).abs() < 1.0e-6);
        assert_eq!(first.coefficient(0, 23, 0, 63), 1.0);
        assert_eq!(first.coefficient(0, 23, 4, 31), 5.0);

        let reused = decoder
            .interpolate(&metadata(1, JocObjectUpdate::Reuse))
            .expect("reuse matrix");
        assert_eq!(reused.coefficient(0, 0, 0, 0), 1.0);
        assert_eq!(reused.coefficient(0, 23, 4, 63), 5.0);
    }

    #[test]
    fn steep_two_point_update_switches_at_signalled_offsets() {
        let mut decoder = JocMatrixDecoder::default();
        let frame = decoder
            .interpolate(&metadata(
                0,
                JocObjectUpdate::Parameters {
                    num_bands: 1,
                    slope: true,
                    offsets: vec![3, 17],
                    coefficients: vec![1.0, 1.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0, 2.0],
                },
            ))
            .expect("interpolate steep frame");
        assert_eq!(frame.coefficient(0, 2, 0, 0), 0.0);
        assert_eq!(frame.coefficient(0, 3, 0, 0), 1.0);
        assert_eq!(frame.coefficient(0, 16, 0, 0), 1.0);
        assert_eq!(frame.coefficient(0, 17, 0, 0), 2.0);
    }

    #[test]
    fn parameter_band_mapping_matches_table_54_boundaries() {
        assert_eq!(parameter_band_for_subband(12, 0), Some(0));
        assert_eq!(parameter_band_for_subband(12, 5), Some(4));
        assert_eq!(parameter_band_for_subband(12, 22), Some(9));
        assert_eq!(parameter_band_for_subband(12, 23), Some(10));
        assert_eq!(parameter_band_for_subband(12, 63), Some(11));
        assert_eq!(parameter_band_for_subband(23, 47), Some(21));
        assert_eq!(parameter_band_for_subband(23, 48), Some(22));
        assert_eq!(parameter_band_for_subband(2, 0), None);
        assert_eq!(parameter_band_for_subband(12, 64), None);
    }
}
