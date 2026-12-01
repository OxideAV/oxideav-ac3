//! Object Audio Metadata (OAMD) decoding for E-AC-3 JOC.
//!
//! The syntax and state transitions follow ETSI TS 103 420 V1.2.1,
//! clauses 5.3 through 5.6. This module resolves reuse and differential
//! coding into complete per-update object states; rendering remains a
//! separate policy.

// Narrowing conversions below all follow fixed-width (at most 16-bit) syntax
// fields read through `BitCursor`; floating conversions are of at most 6 bits.
#![allow(clippy::cast_possible_truncation)]

use std::fmt;

use super::joc_layout::JocSpeaker;

const MAX_OAMD_OBJECTS: usize = 128;
const MAX_OAMD_ELEMENTS: usize = 31;
const MAX_VARIABLE_BITS_GROUPS: usize = 4;
const OBJECT_ELEMENT_ID: u8 = 1;
const TRIM_ELEMENT_ID: u8 = 2;
const EXTENDED_OBJECT_ELEMENT_ID: u8 = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum OamdObjectKind {
    Lfe,
    Bed,
    Isf,
    Dynamic,
}

impl OamdObjectKind {
    fn has_fixed_render_info(self) -> bool {
        !matches!(self, Self::Dynamic)
    }
}

#[allow(clippy::struct_excessive_bools)]
#[derive(Clone, Debug, PartialEq)]
pub(super) struct OamdObjectState {
    pub(super) active: bool,
    /// `None` represents the specified minus-infinity gain.
    pub(super) gain_db: Option<f32>,
    pub(super) priority: f32,
    /// Normalized room- or screen-relative `(x, y, z)` coordinates.
    pub(super) position: [f32; 3],
    pub(super) size: [f32; 3],
    pub(super) screen_reference: bool,
    pub(super) channel_lock: bool,
    pub(super) zone_constraints: u8,
    pub(super) elevation_enabled: bool,
    pub(super) raw_position: [i16; 3],
    /// Extended-precision position terms (`ext_prec_pos3D_*`, fifths of
    /// a standard-precision step; Tables 44 to 46).
    pub(super) fine_position: [i8; 3],
    /// `distance_factor` (Table 15; infinity for `b_object_at_infinity`)
    /// when `b_object_distance_specified`: the object lies outside the
    /// room, on the ray from the room centre through `position`.
    pub(super) distance: Option<f32>,
    /// `screen_factor` and `depth_factor` of a screen-anchored object.
    pub(super) screen_factors: Option<(f32, f32)>,
    /// `object_divergence` (clause 5.2.7), 0 when none is signalled.
    pub(super) divergence: f32,
}

impl OamdObjectState {
    /// Initial state of an object. A bed object is speaker-anchored
    /// (clause 5.2.1.4): its position is the room position of its
    /// speaker label and never changes.
    fn default_for(kind: OamdObjectKind, label: Option<JocSpeaker>) -> Self {
        let position = match (kind, label) {
            (OamdObjectKind::Lfe, _) => [-1.0, 1.0, -1.0],
            (OamdObjectKind::Bed, Some(speaker)) => speaker.room_position(),
            _ => [0.5, 0.5, 0.0],
        };
        Self {
            active: true,
            gain_db: Some(0.0),
            priority: 1.0,
            position,
            size: [0.0; 3],
            screen_reference: false,
            channel_lock: false,
            zone_constraints: 0,
            elevation_enabled: true,
            raw_position: [31, 31, 0],
            fine_position: [0; 3],
            distance: None,
            screen_factors: None,
            divergence: 0.0,
        }
    }

    /// The position the object is rendered at inside the room. An
    /// object placed outside the room (clause 5.2.1.2, figure 3) is
    /// heard from the point where the ray from the room centre through
    /// its coded position leaves the room.
    pub(super) fn room_position(&self) -> [f32; 3] {
        if self.distance.is_none() {
            return self.position;
        }
        const CENTRE: [f32; 3] = [0.5, 0.5, 0.0];
        let direction = [
            self.position[0] - CENTRE[0],
            self.position[1] - CENTRE[1],
            self.position[2] - CENTRE[2],
        ];
        // Largest step along the ray that stays inside x, y in 0..=1 and
        // z in -1..=1.
        let mut reach = f32::INFINITY;
        for (axis, &step) in direction.iter().enumerate() {
            if step.abs() > 1.0e-6 {
                let half_extent = if axis == 2 { 1.0 } else { 0.5 };
                reach = reach.min(half_extent / step.abs());
            }
        }
        if !reach.is_finite() {
            return self.position;
        }
        [
            CENTRE[0] + direction[0] * reach,
            CENTRE[1] + direction[1] * reach,
            CENTRE[2] + direction[2] * reach,
        ]
    }

    /// Recompute `position` from the standard- and extended-precision
    /// terms (clauses 5.6.1.1.8 to 5.6.1.1.14).
    fn update_position(&mut self) {
        let fine = |axis: usize, scale: f32| f32::from(self.fine_position[axis]) / (scale * 5.0);
        self.position = [
            (f32::from(self.raw_position[0]) / 62.0 + fine(0, 62.0)).clamp(0.0, 1.0),
            (f32::from(self.raw_position[1]) / 62.0 + fine(1, 62.0)).clamp(0.0, 1.0),
            (f32::from(self.raw_position[2]) / 15.0 + fine(2, 15.0)).clamp(-1.0, 1.0),
        ];
    }

    pub(super) fn linear_gain(&self) -> f32 {
        self.gain_db
            .map_or(0.0, |decibels| 10.0_f32.powf(decibels / 20.0))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct OamdTiming {
    pub(super) start_sample: u16,
    pub(super) ramp_duration: u16,
}

#[derive(Clone, Debug, PartialEq)]
pub(super) struct OamdUpdateBlock {
    pub(super) timing: OamdTiming,
    pub(super) objects: Vec<OamdObjectState>,
}

#[derive(Clone, Debug, PartialEq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub struct OamdFrame {
    pub(super) kinds: Vec<OamdObjectKind>,
    /// Speaker label of each bed object (`None` for every other kind).
    pub(super) labels: Vec<Option<JocSpeaker>>,
    pub(super) starting_objects: Vec<OamdObjectState>,
    pub(super) updates: Vec<OamdUpdateBlock>,
    /// `warp_mode` of the trim element, when one was sent.
    pub(super) warp_mode: Option<u8>,
    /// `global_trim_mode` of the trim element, when one was sent.
    pub(super) global_trim_mode: Option<u8>,
    /// Bits left unread in the object element (0..=7 on a well-formed
    /// payload: its zero padding).
    pub(super) object_element_residue: usize,
}

/// A plain copy of one object's properties at one update, for
/// inspection tools.
#[derive(Clone, Debug, PartialEq)]
#[doc(hidden)]
pub struct ObjectSnapshot {
    /// `"lfe"`, `"bed"`, `"isf"` or `"dynamic"`.
    pub kind: &'static str,
    /// Speaker label of a bed object.
    pub label: Option<JocSpeaker>,
    pub active: bool,
    /// `None` is minus infinity.
    pub gain_db: Option<f32>,
    pub position: [f32; 3],
    pub size: [f32; 3],
    pub channel_lock: bool,
    pub zone_constraints: u8,
    pub elevation_enabled: bool,
    /// `distance_factor` of an object outside the room.
    pub distance: Option<f32>,
    pub divergence: f32,
    pub screen_reference: bool,
}

impl OamdFrame {
    /// Number of update blocks of the frame.
    #[doc(hidden)]
    pub fn update_count(&self) -> usize {
        self.updates.len()
    }

    /// `(start_sample, ramp_duration)` of update block `update`.
    #[doc(hidden)]
    pub fn update_timing(&self, update: usize) -> (u16, u16) {
        let timing = self.updates[update].timing;
        (timing.start_sample, timing.ramp_duration)
    }

    /// Bits the object element's parse left unread (its zero padding:
    /// 0..=7 on a well-formed payload).
    #[doc(hidden)]
    pub fn object_element_residue(&self) -> usize {
        self.object_element_residue
    }

    /// `(warp_mode, global_trim_mode)` of the trim element, when the
    /// payload has one.
    #[doc(hidden)]
    pub fn trim(&self) -> Option<(u8, u8)> {
        self.warp_mode.zip(self.global_trim_mode)
    }

    /// The objects as update block `update` leaves them.
    #[doc(hidden)]
    pub fn snapshot(&self, update: usize) -> Vec<ObjectSnapshot> {
        self.updates[update]
            .objects
            .iter()
            .zip(&self.kinds)
            .zip(&self.labels)
            .map(|((state, kind), label)| ObjectSnapshot {
                kind: match kind {
                    OamdObjectKind::Lfe => "lfe",
                    OamdObjectKind::Bed => "bed",
                    OamdObjectKind::Isf => "isf",
                    OamdObjectKind::Dynamic => "dynamic",
                },
                label: *label,
                active: state.active,
                gain_db: state.gain_db,
                position: state.position,
                size: state.size,
                channel_lock: state.channel_lock,
                zone_constraints: state.zone_constraints,
                elevation_enabled: state.elevation_enabled,
                distance: state.distance,
                divergence: state.divergence,
                screen_reference: state.screen_reference,
            })
            .collect()
    }

    pub(super) fn joc_object_indices(&self) -> impl Iterator<Item = usize> + '_ {
        self.kinds
            .iter()
            .enumerate()
            .filter_map(|(index, kind)| (!matches!(kind, OamdObjectKind::Lfe)).then_some(index))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub enum OamdParseError {
    Truncated(&'static str),
    Invalid(&'static str),
    Limit(&'static str),
    Unsupported(&'static str),
}

impl fmt::Display for OamdParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated(context) => write!(formatter, "truncated {context}"),
            Self::Invalid(context) => write!(formatter, "invalid {context}"),
            Self::Limit(context) => write!(formatter, "{context} exceeds parser limit"),
            Self::Unsupported(context) => write!(formatter, "unsupported {context}"),
        }
    }
}

#[derive(Default)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub struct OamdDecoder {
    kinds: Vec<OamdObjectKind>,
    labels: Vec<Option<JocSpeaker>>,
    objects: Vec<OamdObjectState>,
}

impl OamdDecoder {
    #[doc(hidden)]
    pub fn reset(&mut self) {
        self.kinds.clear();
        self.labels.clear();
        self.objects.clear();
    }

    #[allow(clippy::too_many_lines)]
    #[doc(hidden)]
    pub fn decode(&mut self, payload: &[u8]) -> Result<OamdFrame, OamdParseError> {
        let mut bits = BitCursor::new(payload);
        let mut version = bits.read(2, "OAMD version")?;
        if version == 3 {
            version = version
                .checked_add(bits.read(3, "extended OAMD version")?)
                .ok_or(OamdParseError::Limit("OAMD version"))?;
        }
        if version != 0 {
            return Err(OamdParseError::Unsupported("OAMD version"));
        }

        let mut object_count_bits = bits.read(5, "OAMD object count")?;
        if object_count_bits == 0x1f {
            object_count_bits = object_count_bits
                .checked_add(bits.read(7, "extended OAMD object count")?)
                .ok_or(OamdParseError::Limit("OAMD object count"))?;
        }
        let object_count = usize::try_from(object_count_bits)
            .ok()
            .and_then(|count| count.checked_add(1))
            .ok_or(OamdParseError::Limit("OAMD object count"))?;
        if object_count > MAX_OAMD_OBJECTS {
            return Err(OamdParseError::Limit("OAMD object count"));
        }

        let (kinds, labels) = parse_program_assignment(&mut bits, object_count)?;
        let same_program =
            self.kinds == kinds && self.labels == labels && self.objects.len() == object_count;
        let default_objects = || -> Vec<OamdObjectState> {
            kinds
                .iter()
                .zip(&labels)
                .map(|(&kind, &label)| OamdObjectState::default_for(kind, label))
                .collect()
        };
        let alternate_data = bits.read_flag("OAMD alternate-object-data flag")?;
        let mut element_count = bits.read(4, "OAMD element count")?;
        if element_count == 0x0f {
            element_count = element_count
                .checked_add(bits.read(5, "extended OAMD element count")?)
                .ok_or(OamdParseError::Limit("OAMD element count"))?;
        }
        let element_count = usize::try_from(element_count)
            .map_err(|_| OamdParseError::Limit("OAMD element count"))?;
        if element_count > MAX_OAMD_ELEMENTS {
            return Err(OamdParseError::Limit("OAMD element count"));
        }

        let frame_start = if same_program {
            self.objects.clone()
        } else {
            default_objects()
        };
        let mut parsed: Option<ObjectElement> = None;
        let mut warp_mode = None;
        let mut global_trim_mode = None;
        let mut object_element_residue = 0;

        for _ in 0..element_count {
            let element_id = bits.read(4, "OAMD element id")? as u8;
            let size_bits = read_variable_bits_max(&mut bits, 4, "OAMD element size")?;
            let element_bytes = usize::try_from(size_bits)
                .ok()
                .and_then(|size| size.checked_add(1))
                .ok_or(OamdParseError::Limit("OAMD element size"))?;
            let element_bits = element_bytes
                .checked_mul(8)
                .ok_or(OamdParseError::Limit("OAMD element size"))?;
            let element_end = bits
                .position
                .checked_add(element_bits)
                .ok_or(OamdParseError::Limit("OAMD element position"))?;
            if element_end > bits.limit {
                return Err(OamdParseError::Truncated("OAMD element"));
            }

            let mut element = BitCursor {
                data: payload,
                position: bits.position,
                limit: element_end,
            };
            bits.position = element_end;
            // Table 27: only the default alternate-data type is defined;
            // an element of any other type is skipped like an unknown
            // element (every element is length-delimited).
            if alternate_data && element.read(4, "OAMD alternate-object-data id")? != 0 {
                continue;
            }
            let _discard_unknown = element.read_flag("OAMD discard-unknown-element flag")?;

            match element_id {
                OBJECT_ELEMENT_ID => {
                    if parsed.is_some() {
                        return Err(OamdParseError::Invalid("duplicate OAMD object element"));
                    }
                    parsed = Some(parse_object_element(&mut element, &kinds, &frame_start)?);
                    object_element_residue = element.limit - element.position;
                }
                // The trim and extended elements refine the rendering;
                // a reserved value or a truncation inside one of them
                // leaves the object properties as they are.
                TRIM_ELEMENT_ID => {
                    if let Ok((warp, global)) = parse_trim_element(&mut element) {
                        warp_mode = Some(warp);
                        global_trim_mode = Some(global);
                    }
                }
                EXTENDED_OBJECT_ELEMENT_ID => {
                    if let Some(object_element) = parsed.as_mut() {
                        let _ = parse_extended_object_element(&mut element, &kinds, object_element);
                    }
                }
                _ => {}
            }
        }

        let updates = parsed
            .ok_or(OamdParseError::Invalid("missing OAMD object element"))?
            .updates;
        self.objects = updates
            .last()
            .map_or(frame_start.clone(), |update| update.objects.clone());
        self.kinds.clone_from(&kinds);
        self.labels.clone_from(&labels);

        Ok(OamdFrame {
            kinds,
            labels,
            starting_objects: frame_start,
            updates,
            warp_mode,
            global_trim_mode,
            object_element_residue,
        })
    }
}

/// Speaker labels of the `bed_channel_assignment[]` array elements
/// (Table 12), by array index.
const STANDARD_BED_LABELS: [&[JocSpeaker]; 10] = [
    &[JocSpeaker::Lfe], // RC_LFE2
    &[JocSpeaker::LeftWide, JocSpeaker::RightWide],
    &[JocSpeaker::TopBackLeft, JocSpeaker::TopBackRight],
    &[JocSpeaker::TopSideLeft, JocSpeaker::TopSideRight],
    &[JocSpeaker::TopFrontLeft, JocSpeaker::TopFrontRight],
    &[JocSpeaker::LeftBack, JocSpeaker::RightBack],
    &[JocSpeaker::LeftSurround, JocSpeaker::RightSurround],
    &[JocSpeaker::Lfe],
    &[JocSpeaker::Center],
    &[JocSpeaker::Left, JocSpeaker::Right],
];

/// Speaker labels of the `nonstd_bed_channel_assignment[]` array
/// elements (Table 13), by array index.
const NONSTANDARD_BED_LABELS: [JocSpeaker; 17] = [
    JocSpeaker::Lfe, // RC_LFE2
    JocSpeaker::RightWide,
    JocSpeaker::LeftWide,
    JocSpeaker::TopBackRight,
    JocSpeaker::TopBackLeft,
    JocSpeaker::TopSideRight,
    JocSpeaker::TopSideLeft,
    JocSpeaker::TopFrontRight,
    JocSpeaker::TopFrontLeft,
    JocSpeaker::RightBack,
    JocSpeaker::LeftBack,
    JocSpeaker::RightSurround,
    JocSpeaker::LeftSurround,
    JocSpeaker::Lfe,
    JocSpeaker::Center,
    JocSpeaker::Right,
    JocSpeaker::Left,
];

type ProgramAssignment = (Vec<OamdObjectKind>, Vec<Option<JocSpeaker>>);

fn parse_program_assignment(
    bits: &mut BitCursor<'_>,
    object_count: usize,
) -> Result<ProgramAssignment, OamdParseError> {
    let dynamic_only = bits.read_flag("OAMD dynamic-only-program flag")?;
    let mut kinds = Vec::with_capacity(object_count);
    let mut labels = Vec::with_capacity(object_count);
    if dynamic_only {
        if bits.read_flag("OAMD LFE-present flag")? {
            // TS 103 420 places the optional LFE first and excludes it from
            // the JOC matrix; deployed EC-3/JOC streams rely on this ordering.
            kinds.push(OamdObjectKind::Lfe);
        }
        kinds.resize(object_count, OamdObjectKind::Dynamic);
        labels.resize(object_count, None);
        return Ok((kinds, labels));
    }

    let mut push_bed = |kinds: &mut Vec<OamdObjectKind>, speaker: JocSpeaker| {
        kinds.push(if speaker == JocSpeaker::Lfe {
            OamdObjectKind::Lfe
        } else {
            OamdObjectKind::Bed
        });
        labels.push(Some(speaker));
    };
    let content = bits.read(4, "OAMD content description")? as u8;
    if content & 0b1000 != 0 {
        let _distribute = bits.read_flag("OAMD bed-channel-distribution flag")?;
        let multiple_beds = bits.read_flag("OAMD multiple-bed-instances flag")?;
        let bed_count = if multiple_beds {
            bits.read(3, "OAMD bed-instance count")? as usize + 2
        } else {
            1
        };
        for _ in 0..bed_count {
            if bits.read_flag("OAMD LFE-only-bed flag")? {
                push_bed(&mut kinds, JocSpeaker::Lfe);
                continue;
            }
            // Tables 12 / 13 list the labels from the highest array
            // index (the first transmitted bit) down, and the bed
            // objects follow in that order: the clause 5.2.1.4 example
            // of a 5.1 bed is (L, R, C, LFE, Ls, Rs).
            if bits.read_flag("OAMD standard-bed-assignment flag")? {
                let assignment = bits.read(10, "OAMD standard-bed assignment")?;
                for (index, speakers) in STANDARD_BED_LABELS.iter().enumerate().rev() {
                    if assignment & (1 << index) != 0 {
                        for &speaker in *speakers {
                            push_bed(&mut kinds, speaker);
                        }
                    }
                }
            } else {
                let assignment = bits.read(17, "OAMD nonstandard-bed assignment")?;
                for (index, &speaker) in NONSTANDARD_BED_LABELS.iter().enumerate().rev() {
                    if assignment & (1 << index) != 0 {
                        push_bed(&mut kinds, speaker);
                    }
                }
            }
        }
    }
    if content & 0b0100 != 0 {
        let format = bits.read(3, "OAMD intermediate-spatial-format index")? as usize;
        let count = *[4_usize, 8, 10, 14, 15, 30]
            .get(format)
            .ok_or(OamdParseError::Invalid(
                "OAMD intermediate-spatial-format index",
            ))?;
        kinds.extend(std::iter::repeat_n(OamdObjectKind::Isf, count));
    }
    if content & 0b0010 != 0 {
        let mut dynamic_count = bits.read(5, "OAMD dynamic-object count")?;
        if dynamic_count == 0x1f {
            dynamic_count = dynamic_count
                .checked_add(bits.read(7, "extended OAMD dynamic-object count")?)
                .ok_or(OamdParseError::Limit("OAMD dynamic-object count"))?;
        }
        let count = usize::try_from(dynamic_count)
            .ok()
            .and_then(|count| count.checked_add(1))
            .ok_or(OamdParseError::Limit("OAMD dynamic-object count"))?;
        kinds.extend(std::iter::repeat_n(OamdObjectKind::Dynamic, count));
    }
    if content & 1 != 0 {
        let reserved_bytes = bits.read(4, "OAMD reserved-data size")? as usize + 1;
        bits.skip(reserved_bytes * 8, "OAMD program-assignment reserved data")?;
    }
    if kinds.len() != object_count {
        return Err(OamdParseError::Invalid(
            "OAMD program-assignment object count",
        ));
    }
    labels.resize(object_count, None);
    Ok((kinds, labels))
}

/// The parsed object element: the update blocks and, per object and
/// block, whether the object was signalled as not active (the extended
/// element's syntax depends on it).
struct ObjectElement {
    updates: Vec<OamdUpdateBlock>,
    /// `[object][block]`.
    inactive: Vec<Vec<bool>>,
}

fn parse_object_element(
    bits: &mut BitCursor<'_>,
    kinds: &[OamdObjectKind],
    starting_objects: &[OamdObjectState],
) -> Result<ObjectElement, OamdParseError> {
    let sample_offset = match bits.read(2, "OAMD sample-offset code")? {
        0 => 0,
        1 => [8_u16, 16, 18, 24][bits.read(2, "OAMD sample-offset index")? as usize],
        2 => bits.read(5, "OAMD sample offset")? as u16,
        _ => return Err(OamdParseError::Invalid("OAMD sample-offset code")),
    };
    let block_count = bits.read(3, "OAMD update-block count")? as usize + 1;
    let mut timings = Vec::with_capacity(block_count);
    for _ in 0..block_count {
        let block_offset = bits.read(6, "OAMD block-offset factor")? as u16 * 32;
        let ramp_duration = match bits.read(2, "OAMD ramp-duration code")? {
            0 => 0,
            1 => 512,
            2 => 1536,
            _ if bits.read_flag("OAMD indexed-ramp-duration flag")? => {
                const DURATIONS: [u16; 16] = [
                    32, 64, 128, 256, 320, 480, 1000, 1001, 1024, 1600, 1601, 1602, 1920, 2000,
                    2002, 2048,
                ];
                DURATIONS[bits.read(4, "OAMD ramp-duration index")? as usize]
            }
            _ => bits.read(11, "OAMD ramp duration")? as u16,
        };
        timings.push(OamdTiming {
            start_sample: sample_offset
                .checked_add(block_offset)
                .ok_or(OamdParseError::Limit("OAMD update start sample"))?,
            ramp_duration,
        });
    }

    if !bits.read_flag("OAMD reserved-data-not-present flag")? {
        // Reserved: read and ignored.
        let _reserved = bits.read(5, "OAMD object-element reserved data")?;
    }

    let mut updates: Vec<OamdUpdateBlock> = timings
        .into_iter()
        .map(|timing| OamdUpdateBlock {
            timing,
            objects: starting_objects.to_vec(),
        })
        .collect();
    let mut inactive_flags = vec![vec![false; block_count]; kinds.len()];
    let mut previous_object_gain = vec![Some(0.0_f32); block_count];

    for (object, &kind) in kinds.iter().enumerate() {
        for block in 0..block_count {
            let mut state = if block == 0 {
                starting_objects[object].clone()
            } else {
                updates[block - 1].objects[object].clone()
            };
            let inactive = bits.read_flag("OAMD object-not-active flag")?;
            inactive_flags[object][block] = inactive;
            if inactive {
                // Both status indices are 0: the Table 28 and Table 29
                // defaults.
                state.active = false;
                state.gain_db = None;
                state.priority = 0.0;
                if !kind.has_fixed_render_info() {
                    reset_render_info(&mut state);
                }
            } else {
                state.active = true;
                let basic_status = if block == 0 {
                    1
                } else {
                    bits.read(2, "OAMD basic-info status")? as u8
                };
                parse_basic_info(bits, basic_status, &mut state, previous_object_gain[block])?;

                if !kind.has_fixed_render_info() {
                    let render_status = if block == 0 {
                        1
                    } else {
                        bits.read(2, "OAMD render-info status")? as u8
                    };
                    parse_render_info(bits, render_status, block, &mut state)?;
                }
            }
            previous_object_gain[block] = state.gain_db;

            if bits.read_flag("OAMD additional-table-data flag")? {
                let bytes = bits.read(4, "OAMD additional-table-data size")? as usize + 1;
                bits.skip(bytes * 8, "OAMD additional table data")?;
            }
            // The extended-precision terms and the divergence belong to
            // one update block: they are zero unless the extended
            // element of this payload sets them.
            if !kind.has_fixed_render_info() {
                state.fine_position = [0; 3];
                state.divergence = 0.0;
                state.update_position();
            }
            updates[block].objects[object] = state;
        }
    }
    Ok(ObjectElement {
        updates,
        inactive: inactive_flags,
    })
}

fn parse_basic_info(
    bits: &mut BitCursor<'_>,
    status: u8,
    state: &mut OamdObjectState,
    previous_object_gain: Option<f32>,
) -> Result<(), OamdParseError> {
    let flags = match status {
        0 => {
            state.gain_db = None;
            state.priority = 0.0;
            return Ok(());
        }
        1 => 0b11,
        2 => return Ok(()),
        3 => bits.read(2, "OAMD mixed-basic-info flags")? as u8,
        _ => unreachable!("two-bit status"),
    };
    if flags & 0b10 != 0 {
        state.gain_db = match bits.read(2, "OAMD object-gain index")? {
            0 => Some(0.0),
            1 => None,
            2 => {
                let word = bits.read(6, "OAMD object gain")? as i16;
                Some(f32::from(if word <= 14 { 15 - word } else { 14 - word }))
            }
            3 => previous_object_gain.or(Some(0.0)),
            _ => unreachable!("two-bit index"),
        };
    }
    if flags & 1 != 0 {
        state.priority = if bits.read_flag("OAMD default-object-priority flag")? {
            1.0
        } else {
            f32::from(bits.read(5, "OAMD object priority")? as u8) / 32.0
        };
    }
    Ok(())
}

fn parse_render_info(
    bits: &mut BitCursor<'_>,
    status: u8,
    block: usize,
    state: &mut OamdObjectState,
) -> Result<(), OamdParseError> {
    // Table 31: array element 3 (the first transmitted flag) announces
    // the position, 2 the zone constraints, 1 the size, 0 the screen
    // reference.
    let flags = match status {
        0 => {
            reset_render_info(state);
            return Ok(());
        }
        1 => 0b1111,
        2 => return Ok(()),
        3 => bits.read(4, "OAMD mixed-render-info flags")? as u8,
        _ => unreachable!("two-bit status"),
    };

    if flags & 0b1000 != 0 {
        let differential = block != 0 && bits.read_flag("OAMD differential-position flag")?;
        if differential {
            let x = state.raw_position[0] + read_signed(bits, 3, "OAMD differential X")?;
            let y = state.raw_position[1] + read_signed(bits, 3, "OAMD differential Y")?;
            let z = state.raw_position[2] + read_signed(bits, 3, "OAMD differential Z")?;
            state.raw_position = [x.clamp(0, 62), y.clamp(0, 62), z.clamp(-15, 15)];
        } else {
            let x = bits.read(6, "OAMD position X")? as i16;
            let y = bits.read(6, "OAMD position Y")? as i16;
            let sign = if bits.read_flag("OAMD position-Z sign")? {
                1
            } else {
                -1
            };
            let z = sign * bits.read(4, "OAMD position Z")? as i16;
            state.raw_position = [x.min(62), y.min(62), z.clamp(-15, 15)];
        }
        state.distance = if bits.read_flag("OAMD object-distance-specified flag")? {
            Some(if bits.read_flag("OAMD object-at-infinity flag")? {
                f32::INFINITY
            } else {
                // Table 15.
                const DISTANCE_FACTORS: [f32; 16] = [
                    1.1, 1.3, 1.6, 2.0, 2.5, 3.2, 4.0, 5.0, 6.3, 7.9, 10.0, 12.6, 15.8, 20.0, 25.1,
                    50.1,
                ];
                DISTANCE_FACTORS[bits.read(4, "OAMD distance-factor index")? as usize]
            })
        } else {
            None
        };
    }
    if flags & 0b0100 != 0 {
        // Table 20: indices 6 and 7 are reserved; they are kept as "no
        // constraint".
        let index = bits.read(3, "OAMD zone-constraints index")? as u8;
        state.zone_constraints = if index > 5 { 0 } else { index };
        state.elevation_enabled = bits.read_flag("OAMD elevation-enabled flag")?;
    }
    if flags & 0b0010 != 0 {
        state.size = match bits.read(2, "OAMD object-size index")? {
            1 => {
                let size = f32::from(bits.read(5, "OAMD object size")? as u8) / 31.0;
                [size; 3]
            }
            2 => [
                f32::from(bits.read(5, "OAMD object width")? as u8) / 31.0,
                f32::from(bits.read(5, "OAMD object depth")? as u8) / 31.0,
                f32::from(bits.read(5, "OAMD object height")? as u8) / 31.0,
            ],
            // 0 is a point object; 3 is reserved (Table 17) and carries
            // no further bits.
            _ => [0.0; 3],
        };
    }
    if flags & 1 != 0 {
        state.screen_reference = bits.read_flag("OAMD screen-reference flag")?;
        state.screen_factors = if state.screen_reference {
            let screen_factor = (bits.read(3, "OAMD screen factor")? as f32 + 1.0) / 8.0;
            // Table 16.
            let depth_factor =
                [0.25_f32, 0.5, 1.0, 2.0][bits.read(2, "OAMD depth-factor index")? as usize];
            Some((screen_factor, depth_factor))
        } else {
            None
        };
    }
    state.channel_lock = bits.read_flag("OAMD object-snap flag")?;
    Ok(())
}

fn reset_render_info(state: &mut OamdObjectState) {
    state.position = [0.5, 0.5, 0.0];
    state.raw_position = [31, 31, 0];
    state.fine_position = [0; 3];
    state.distance = None;
    state.size = [0.0; 3];
    state.zone_constraints = 0;
    state.elevation_enabled = true;
    state.screen_reference = false;
    state.screen_factors = None;
    state.channel_lock = false;
}

/// `trim_element()` (clause 5.5.12): `(warp_mode, global_trim_mode)`.
///
/// The per-configuration trim values of `global_trim_mode == 2` are not
/// read: the syntax loops over `NUM_TRIM_CONFIGS`, a constant TS 103 420
/// does not define. The element is length-delimited, so the rest of the
/// payload is unaffected.
fn parse_trim_element(bits: &mut BitCursor<'_>) -> Result<(u8, u8), OamdParseError> {
    let warp_mode = bits.read(2, "OAMD trim warp mode")? as u8;
    let _reserved = bits.read(2, "OAMD trim reserved bits")?;
    let global_mode = bits.read(2, "OAMD global-trim mode")? as u8;
    Ok((warp_mode, global_mode))
}

/// `extended_object_element()` (clauses 5.5.13 to 5.5.15): object
/// divergence and extended-precision positions, per object and update
/// block. Only dynamic objects that are active in a block carry bits.
fn parse_extended_object_element(
    bits: &mut BitCursor<'_>,
    kinds: &[OamdObjectKind],
    element: &mut ObjectElement,
) -> Result<(), OamdParseError> {
    let blocks = element.updates.len();
    if bits.read_flag("OAMD divergence-block flag")? {
        for (object, &kind) in kinds.iter().enumerate() {
            for block in 0..blocks {
                let previous = if block == 0 {
                    0.0
                } else {
                    element.updates[block - 1].objects[object].divergence
                };
                let mut divergence = 0.0;
                if !element.inactive[object][block]
                    && kind == OamdObjectKind::Dynamic
                    && bits.read_flag("OAMD object-divergence flag")?
                {
                    divergence = match bits.read(2, "OAMD divergence mode")? {
                        // Table 41.
                        0 => [0.500_755_f32, 0.608_529, 0.704_833, 1.0]
                            [bits.read(2, "OAMD divergence table index")? as usize],
                        1 => previous,
                        _ => DIVERGENCE_CODES[bits.read(6, "OAMD divergence code")? as usize],
                    };
                }
                element.updates[block].objects[object].divergence = divergence;
            }
        }
    }
    if bits.read_flag("OAMD extended-precision-position-block flag")? {
        for (object, &kind) in kinds.iter().enumerate() {
            for block in 0..blocks {
                if element.inactive[object][block]
                    || kind != OamdObjectKind::Dynamic
                    || !bits.read_flag("OAMD extended-precision-position flag")?
                {
                    continue;
                }
                // Table 43: element 2 (the first transmitted flag) is X.
                let presence = bits.read(3, "OAMD extended-precision presence")?;
                let state = &mut element.updates[block].objects[object];
                for axis in 0..3 {
                    if presence & (0b100 >> axis) != 0 {
                        // Tables 44 to 46.
                        state.fine_position[axis] = [1_i8, 2, -1, -2]
                            [bits.read(2, "OAMD extended-precision term")? as usize];
                    }
                }
                state.update_position();
            }
        }
    }
    Ok(())
}

/// Table 42: `object_divergence` by `object_div_code` (code 0 is
/// reserved and kept as no divergence).
const DIVERGENCE_CODES: [f32; 64] = [
    0.0, 0.0, 0.004_026, 0.007_16, 0.012_731, 0.020_173, 0.028_485, 0.040_21, 0.050_582, 0.063_601,
    0.079_914, 0.100_299, 0.125_666, 0.140_532, 0.157_027, 0.175_282, 0.195_417, 0.217_536,
    0.241_718, 0.268_002, 0.296_377, 0.326_766, 0.359_017, 0.392_895, 0.428_081, 0.464_184,
    0.500_755, 0.537_316, 0.573_389, 0.608_529, 0.642_346, 0.674_524, 0.704_833, 0.733_123,
    0.759_32, 0.783_416, 0.805_451, 0.825_506, 0.843_686, 0.860_112, 0.874_914, 0.888_222,
    0.900_168, 0.910_875, 0.920_461, 0.929_035, 0.936_698, 0.943_544, 0.949_656, 0.955_112,
    0.959_98, 0.964_322, 0.968_195, 0.974_729, 0.979_923, 0.984_05, 0.987_33, 0.989_935, 0.992_874,
    0.994_955, 0.996_817, 0.998_21, 0.998_993, 1.0,
];

fn read_signed(
    bits: &mut BitCursor<'_>,
    width: usize,
    context: &'static str,
) -> Result<i16, OamdParseError> {
    let value = bits.read(width, context)? as i16;
    let sign_bit = 1_i16 << (width - 1);
    Ok(if value & sign_bit != 0 {
        value - (1_i16 << width)
    } else {
        value
    })
}

fn read_variable_bits_max(
    bits: &mut BitCursor<'_>,
    width: usize,
    context: &'static str,
) -> Result<u32, OamdParseError> {
    let mut value = bits.read(width, context)?;
    let mut groups = 1;
    let mut more = bits.read_flag(context)?;
    while more {
        if groups >= MAX_VARIABLE_BITS_GROUPS {
            return Err(OamdParseError::Limit(context));
        }
        value = value
            .checked_shl(width as u32)
            .and_then(|shifted| shifted.checked_add(1 << width))
            .and_then(|shifted| shifted.checked_add(bits.read(width, context).ok()?))
            .ok_or(OamdParseError::Limit(context))?;
        groups += 1;
        more = bits.read_flag(context)?;
    }
    Ok(value)
}

#[derive(Clone, Copy)]
struct BitCursor<'a> {
    data: &'a [u8],
    position: usize,
    limit: usize,
}

impl<'a> BitCursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            position: 0,
            limit: data.len() * 8,
        }
    }

    fn read(&mut self, width: usize, context: &'static str) -> Result<u32, OamdParseError> {
        if width > 32 {
            return Err(OamdParseError::Limit(context));
        }
        let end = self
            .position
            .checked_add(width)
            .ok_or(OamdParseError::Limit(context))?;
        if end > self.limit {
            return Err(OamdParseError::Truncated(context));
        }
        let mut value = 0_u32;
        for bit in self.position..end {
            value = (value << 1) | u32::from((self.data[bit / 8] >> (7 - bit % 8)) & 1);
        }
        self.position = end;
        Ok(value)
    }

    fn read_flag(&mut self, context: &'static str) -> Result<bool, OamdParseError> {
        Ok(self.read(1, context)? != 0)
    }

    fn skip(&mut self, width: usize, context: &'static str) -> Result<(), OamdParseError> {
        let end = self
            .position
            .checked_add(width)
            .ok_or(OamdParseError::Limit(context))?;
        if end > self.limit {
            return Err(OamdParseError::Truncated(context));
        }
        self.position = end;
        Ok(())
    }
}

/// Synthetic OAMD payloads: the writer behind the unit tests of the
/// parser and renderer, the renderer throughput example and the
/// structure-aware fuzz harness (no JOC bitstream is available to the
/// project, so object metadata has to be made here).
// internal — exposed for tests/fuzz/benches; not part of the stable API
#[doc(hidden)]
pub mod synth {
    use super::OBJECT_ELEMENT_ID;

    /// Render information of one dynamic test object (one update block,
    /// zero-dB gain).
    #[derive(Clone, Copy, Debug)]
    pub struct TestObject {
        /// Raw `pos3D_X/Y` (0..=62) and signed `pos3D_Z` (−15..=15).
        pub position: [i16; 3],
        /// `zone_constraints_idx` (0..=5).
        pub zone_constraints: u32,
        /// `b_enable_elevation`.
        pub elevation: bool,
        /// `object_size_bits` (0..=31) for all three axes.
        pub size: u32,
        /// `b_object_snap` (channel lock).
        pub snap: bool,
    }

    impl TestObject {
        /// A point object at `position` without constraints.
        pub fn at(position: [i16; 3]) -> Self {
            Self {
                position,
                zone_constraints: 0,
                elevation: true,
                size: 0,
                snap: false,
            }
        }
    }

    /// The program assignment of a test payload.
    #[derive(Clone, Copy, Debug)]
    pub enum TestProgram {
        /// `b_dyn_object_only_program` with an optional leading LFE.
        Dynamic { lfe: bool },
        /// One standard bed (`bed_channel_assignment[]` mask) followed by
        /// the dynamic objects.
        Bed { assignment: u32, objects: usize },
    }

    /// Timing of the one update block of a test payload.
    #[derive(Clone, Copy, Debug, Default)]
    pub struct TestTiming {
        /// `sample_offset` (0..=31).
        pub sample_offset: u32,
        /// `block_offset_factor` (0..=63, units of 32 samples).
        pub block_offset_factor: u32,
        /// `ramp_duration_code` 0 = none, 1 = 512, 2 = 1536 samples; any
        /// other value is sent as an explicit `ramp_duration_bits`
        /// duration (0..=2047).
        pub ramp: u32,
    }

    /// An element that follows the object element in a test payload.
    #[derive(Clone, Debug)]
    pub enum TestElement {
        /// `trim_element()` with these `warp_mode` and
        /// `global_trim_mode` codes and no per-object flags.
        Trim {
            warp_mode: u32,
            global_trim_mode: u32,
        },
        /// `extended_object_element()`: per dynamic object, an optional
        /// `object_div_code` and optional extended-precision codes
        /// (`ext_prec_pos3D_X/Y/Z`, 0..=3 each).
        Extended {
            divergence: Vec<Option<u32>>,
            fine_position: Vec<Option<[u32; 3]>>,
        },
        /// An element of any id with a raw body.
        Raw { id: u32, body: Vec<u8> },
    }

    /// A one-update-block payload: `fixed` objects without render
    /// information (LFE / bed) followed by `objects`, all ramping over
    /// `ramp_code` (0 = none, 1 = 512, 2 = 1536 samples).
    pub fn payload(
        program: TestProgram,
        fixed: usize,
        objects: &[TestObject],
        ramp_code: u32,
    ) -> Vec<u8> {
        payload_with(
            program,
            fixed,
            objects,
            TestTiming {
                ramp: ramp_code.min(2),
                ..TestTiming::default()
            },
            &[],
        )
    }

    /// [`payload`] with explicit update timing and trailing elements.
    pub fn payload_with(
        program: TestProgram,
        fixed: usize,
        objects: &[TestObject],
        timing: TestTiming,
        elements: &[TestElement],
    ) -> Vec<u8> {
        // The unescaped 5-bit count fields carry at most 31 objects.
        let fixed = fixed.min(31);
        let objects = &objects[..objects.len().min(31 - fixed)];
        if fixed + objects.len() == 0 {
            return Vec::new();
        }
        let mut object = TestBitWriter::default();
        if timing.sample_offset == 0 {
            object.write(0, 2); // sample offset zero
        } else {
            object.write(2, 2);
            object.write(timing.sample_offset.min(31), 5);
        }
        object.write(0, 3); // one update block
        object.write(timing.block_offset_factor.min(63), 6);
        if timing.ramp <= 2 {
            object.write(timing.ramp, 2);
        } else {
            object.write(3, 2);
            object.write(0, 1); // explicit duration
            object.write(timing.ramp.min(2047), 11);
        }
        object.write(1, 1); // reserved data absent
        for _ in 0..fixed {
            write_basic_info(&mut object);
            object.write(0, 1); // no additional table data
        }
        for test in objects {
            write_basic_info(&mut object);
            object.write(u32::from(test.position[0].unsigned_abs()), 6);
            object.write(u32::from(test.position[1].unsigned_abs()), 6);
            object.write(u32::from(test.position[2] >= 0), 1);
            object.write(u32::from(test.position[2].unsigned_abs()), 4);
            object.write(0, 1); // no distance
            object.write(test.zone_constraints, 3);
            object.write(u32::from(test.elevation), 1);
            if test.size == 0 {
                object.write(0, 2); // point object
            } else {
                object.write(1, 2);
                object.write(test.size, 5);
            }
            object.write(0, 1); // room coordinates
            object.write(u32::from(test.snap), 1);
            object.write(0, 1); // no additional table data
        }

        let mut payload = TestBitWriter::default();
        payload.write(0, 2); // version zero
        let count = fixed + objects.len();
        payload.write(count as u32 - 1, 5);
        match program {
            TestProgram::Dynamic { lfe } => {
                payload.write(1, 1); // dynamic-only program
                payload.write(u32::from(lfe), 1);
            }
            TestProgram::Bed {
                assignment,
                objects,
            } => {
                payload.write(0, 1);
                payload.write(if objects > 0 { 0b1010 } else { 0b1000 }, 4);
                payload.write(0, 1); // no bed-channel distribution
                payload.write(0, 1); // one bed instance
                payload.write(0, 1); // not LFE-only
                payload.write(1, 1); // standard assignment
                payload.write(assignment, 10);
                if objects > 0 {
                    payload.write((objects.clamp(1, 31) - 1) as u32, 5);
                }
            }
        }
        payload.write(0, 1); // no alternate data
        payload.write(1 + elements.len().min(14) as u32, 4);
        write_element(&mut payload, u32::from(OBJECT_ELEMENT_ID), object);
        for element in elements.iter().take(14) {
            let mut body = TestBitWriter::default();
            let id = match element {
                TestElement::Trim {
                    warp_mode,
                    global_trim_mode,
                } => {
                    body.write(*warp_mode, 2);
                    body.write(0, 2); // reserved
                    body.write(*global_trim_mode, 2);
                    body.write(0, 1); // no per-object trim flags
                    u32::from(super::TRIM_ELEMENT_ID)
                }
                TestElement::Extended {
                    divergence,
                    fine_position,
                } => {
                    let any_divergence = divergence.iter().any(Option::is_some);
                    body.write(u32::from(any_divergence), 1);
                    if any_divergence {
                        for index in 0..objects.len() {
                            match divergence.get(index).copied().flatten() {
                                Some(code) => {
                                    body.write(1, 1);
                                    body.write(2, 2); // object_div_code follows
                                    body.write(code.min(63), 6);
                                }
                                None => body.write(0, 1),
                            }
                        }
                    }
                    let any_fine = fine_position.iter().any(Option::is_some);
                    body.write(u32::from(any_fine), 1);
                    if any_fine {
                        for index in 0..objects.len() {
                            match fine_position.get(index).copied().flatten() {
                                Some(codes) => {
                                    body.write(1, 1);
                                    body.write(0b111, 3);
                                    for code in codes {
                                        body.write(code.min(3), 2);
                                    }
                                }
                                None => body.write(0, 1),
                            }
                        }
                    }
                    u32::from(super::EXTENDED_OBJECT_ELEMENT_ID)
                }
                TestElement::Raw { id, body: bytes } => {
                    for &byte in bytes {
                        body.write(u32::from(byte), 8);
                    }
                    *id & 15
                }
            };
            write_element(&mut payload, id, body);
        }
        payload.into_bytes()
    }

    /// `oa_element_md()`: id, size, the discard flag, the body and its
    /// zero padding to a whole number of bytes.
    fn write_element(payload: &mut TestBitWriter, id: u32, body: TestBitWriter) {
        payload.write(id, 4);
        // The element holds the one-bit discard flag and the body.
        let bytes = (1 + body.bits.len()).div_ceil(8);
        payload.write_variable(bytes as u32 - 1);
        payload.write(0, 1); // retain unknown element
        let padding = bytes * 8 - 1 - body.bits.len();
        payload.bits.extend(body.bits);
        payload.write(0, padding);
    }

    fn write_basic_info(bits: &mut TestBitWriter) {
        bits.write(0, 1); // active
        bits.write(0, 2); // zero-dB gain
        bits.write(1, 1); // default priority
    }

    #[derive(Default)]
    struct TestBitWriter {
        bits: Vec<bool>,
    }

    impl TestBitWriter {
        fn write(&mut self, value: u32, width: usize) {
            for shift in (0..width).rev() {
                self.bits.push((value >> shift) & 1 != 0);
            }
        }

        /// `variable_bits_max(4, ..)` (clause 5.5.1), one or two groups.
        fn write_variable(&mut self, value: u32) {
            if value < 16 {
                self.write(value, 4);
                self.write(0, 1);
            } else {
                // At most 32 objects of at most 35 bits: well under 272.
                let rest = (value - 16).min(255);
                self.write(rest >> 4, 4);
                self.write(1, 1);
                self.write(rest & 15, 4);
                self.write(0, 1);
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
}

#[cfg(test)]
#[allow(clippy::float_cmp)] // Synthetic integer coordinates have exact decoded values.
mod tests {
    use super::*;

    #[test]
    fn parses_dynamic_objects_with_leading_lfe_and_full_updates() {
        let payload = make_dynamic_test_payload();
        let mut decoder = OamdDecoder::default();
        let frame = decoder.decode(&payload).expect("decode synthetic OAMD");

        assert_eq!(frame.kinds.len(), 3);
        assert_eq!(frame.kinds[0], OamdObjectKind::Lfe);
        assert_eq!(frame.kinds[1..], [OamdObjectKind::Dynamic; 2]);
        assert_eq!(frame.joc_object_indices().collect::<Vec<_>>(), [1, 2]);
        assert_eq!(frame.updates.len(), 1);
        assert_eq!(frame.updates[0].timing.start_sample, 0);
        assert_eq!(frame.updates[0].timing.ramp_duration, 1536);
        assert_eq!(frame.updates[0].objects[1].position, [0.0, 0.5, 0.0]);
        assert_eq!(frame.updates[0].objects[2].position, [1.0, 0.5, 0.0]);
        assert_eq!(frame.updates[0].objects[1].linear_gain(), 1.0);
    }

    /// Table 12 / clause 5.2.1.4: a standard bed lists its labels from
    /// the highest array element down and every bed object is anchored
    /// at its speaker.
    #[test]
    fn standard_bed_assignment_yields_speaker_labels_and_positions() {
        use super::synth::{TestObject, TestProgram, payload};
        // Elements 9 (L/R), 8 (C), 7 (LFE), 6 (Ls/Rs) and 4 (Tfl/Tfr).
        let assignment = 0b11_1101_0000;
        let payload = payload(
            TestProgram::Bed {
                assignment,
                objects: 1,
            },
            8,
            &[TestObject::at([62, 0, 15])],
            0,
        );
        let mut decoder = OamdDecoder::default();
        let frame = decoder.decode(&payload).expect("decode bed OAMD");
        let labels: Vec<_> = frame.labels.iter().flatten().copied().collect();
        assert_eq!(
            labels,
            [
                JocSpeaker::Left,
                JocSpeaker::Right,
                JocSpeaker::Center,
                JocSpeaker::Lfe,
                JocSpeaker::LeftSurround,
                JocSpeaker::RightSurround,
                JocSpeaker::TopFrontLeft,
                JocSpeaker::TopFrontRight,
            ]
        );
        assert_eq!(frame.kinds[3], OamdObjectKind::Lfe);
        assert_eq!(frame.kinds[8], OamdObjectKind::Dynamic);
        assert_eq!(frame.labels[8], None);
        assert_eq!(frame.joc_object_indices().count(), 8);
        let last = &frame.updates[0].objects;
        assert_eq!(last[6].position, JocSpeaker::TopFrontLeft.room_position());
        assert_eq!(last[2].position, [0.5, 0.0, 0.0]);
        assert_eq!(last[8].position, [1.0, 0.0, 1.0]);
    }

    /// A trim element with a reserved `warp_mode` (as a professionally
    /// encoded stream sends it) or with the custom trim mode, and
    /// elements of unknown ids, leave the object properties usable.
    #[test]
    fn reserved_trim_values_and_unknown_elements_do_not_reject_the_payload() {
        use super::synth::{TestElement, TestObject, TestProgram, TestTiming, payload_with};
        let objects = [TestObject::at([31, 0, 0]); 15];
        for elements in [
            vec![TestElement::Trim {
                warp_mode: 3,
                global_trim_mode: 0,
            }],
            vec![TestElement::Trim {
                warp_mode: 1,
                global_trim_mode: 2,
            }],
            vec![
                TestElement::Raw {
                    id: 9,
                    body: vec![0xff; 5],
                },
                TestElement::Trim {
                    warp_mode: 0,
                    global_trim_mode: 3,
                },
                TestElement::Raw {
                    id: 0,
                    body: vec![0xa5],
                },
            ],
        ] {
            let payload = payload_with(
                TestProgram::Dynamic { lfe: true },
                1,
                &objects,
                TestTiming::default(),
                &elements,
            );
            let frame = OamdDecoder::default()
                .decode(&payload)
                .expect("payload with trim / unknown elements");
            assert_eq!(frame.kinds.len(), 16);
            assert_eq!(frame.joc_object_indices().count(), 15);
            assert!(frame.object_element_residue < 8);
            assert_eq!(frame.updates[0].objects[1].position, [0.5, 0.0, 0.0]);
            let trim = elements.iter().find_map(|element| match element {
                TestElement::Trim {
                    warp_mode,
                    global_trim_mode,
                } => Some((*warp_mode as u8, *global_trim_mode as u8)),
                _ => None,
            });
            assert_eq!(
                frame.warp_mode.zip(frame.global_trim_mode),
                trim,
                "trim element fields"
            );
        }
    }

    /// Clauses 5.5.13 to 5.5.15 and Tables 42 / 44: the extended element
    /// adds fifths of a position step and the object divergence.
    #[test]
    fn extended_element_refines_positions_and_carries_divergence() {
        use super::synth::{TestElement, TestObject, TestProgram, TestTiming, payload_with};
        let objects = [TestObject::at([10, 20, 5]), TestObject::at([62, 0, -15])];
        let payload = payload_with(
            TestProgram::Dynamic { lfe: true },
            1,
            &objects,
            TestTiming::default(),
            &[TestElement::Extended {
                divergence: vec![Some(26), None],
                // Codes 0, 1, 3 are +1, +2 and -2 fifths.
                fine_position: vec![Some([0, 1, 3]), Some([1, 2, 0])],
            }],
        );
        let frame = OamdDecoder::default().decode(&payload).expect("decode");
        let first = &frame.updates[0].objects[1];
        assert!((first.position[0] - (10.0 + 0.2) / 62.0).abs() < 1.0e-6);
        assert!((first.position[1] - (20.0 + 0.4) / 62.0).abs() < 1.0e-6);
        assert!((first.position[2] - (5.0 - 0.4) / 15.0).abs() < 1.0e-6);
        assert!((first.divergence - 0.500_755).abs() < 1.0e-6);
        // The second object sits on the room boundary: the terms that
        // point outwards are clamped (clauses 5.6.1.1.8 to 5.6.1.1.11).
        let second = &frame.updates[0].objects[2];
        assert_eq!(second.position[0], 1.0);
        assert_eq!(second.position[1], 0.0);
        assert!((second.position[2] - (-15.0 + 0.2) / 15.0).abs() < 1.0e-6);
        assert_eq!(second.divergence, 0.0);

        // Without the element the same objects are on the coarse grid.
        let plain = payload_with(
            TestProgram::Dynamic { lfe: true },
            1,
            &objects,
            TestTiming::default(),
            &[],
        );
        let frame = OamdDecoder::default().decode(&plain).expect("decode");
        assert_eq!(
            frame.updates[0].objects[1].position,
            [10.0 / 62.0, 20.0 / 62.0, 5.0 / 15.0]
        );
    }

    /// Clause 5.3.2 / Tables 22 to 25: `start_sample` is the sample
    /// offset plus 32 times the block offset factor.
    #[test]
    fn update_timing_fields_are_decoded() {
        use super::synth::{TestObject, TestProgram, TestTiming, payload_with};
        let payload = payload_with(
            TestProgram::Dynamic { lfe: false },
            0,
            &[TestObject::at([0, 0, 0])],
            TestTiming {
                sample_offset: 16,
                block_offset_factor: 40,
                ramp: 700,
            },
            &[],
        );
        let frame = OamdDecoder::default().decode(&payload).expect("decode");
        assert_eq!(frame.updates[0].timing.start_sample, 16 + 40 * 32);
        assert_eq!(frame.updates[0].timing.ramp_duration, 700);
    }

    /// Clause 5.2.1.2 / figure 3: an object with a distance lies outside
    /// the room on the ray from the room centre through its coded
    /// position; it is rendered where that ray leaves the room.
    #[test]
    fn an_object_outside_the_room_is_heard_from_the_boundary() {
        let mut state = OamdObjectState::default_for(OamdObjectKind::Dynamic, None);
        state.position = [0.75, 0.5, 0.0];
        assert_eq!(state.room_position(), [0.75, 0.5, 0.0]);
        state.distance = Some(2.0);
        assert_eq!(state.room_position(), [1.0, 0.5, 0.0]);
        state.position = [0.6, 0.9, 0.5];
        state.distance = Some(f32::INFINITY);
        let projected = state.room_position();
        assert!((projected[0] - 0.625).abs() < 1.0e-6);
        assert!((projected[1] - 1.0).abs() < 1.0e-6);
        assert!((projected[2] - 0.625).abs() < 1.0e-6);
        // At the room centre there is no direction to project along.
        state.position = [0.5, 0.5, 0.0];
        assert_eq!(state.room_position(), [0.5, 0.5, 0.0]);
    }

    fn make_dynamic_test_payload() -> Vec<u8> {
        let mut object = TestBitWriter::default();
        object.write(0, 2); // sample offset zero
        object.write(0, 3); // one update block
        object.write(0, 6); // block offset zero
        object.write(2, 2); // 1536-sample ramp
        object.write(1, 1); // reserved data absent

        // Object zero: LFE, with basic information but no render information.
        write_basic_info(&mut object);
        object.write(0, 1); // no additional table data
        for x in [0, 62] {
            write_basic_info(&mut object);
            object.write(x, 6);
            object.write(31, 6);
            object.write(1, 1); // positive Z
            object.write(0, 4);
            object.write(0, 1); // no distance
            object.write(0, 3); // no zone constraints
            object.write(1, 1); // elevation enabled
            object.write(0, 2); // point object
            object.write(0, 1); // room coordinates
            object.write(0, 1); // no channel lock
            object.write(0, 1); // no additional table data
        }
        let object_data = object.into_bytes();

        let mut payload = TestBitWriter::default();
        payload.write(0, 2); // version zero
        payload.write(2, 5); // three OAMD objects
        payload.write(1, 1); // dynamic-only program
        payload.write(1, 1); // leading LFE
        payload.write(0, 1); // no alternate data
        payload.write(1, 4); // one element
        payload.write(u32::from(OBJECT_ELEMENT_ID), 4);
        payload.write_variable(
            u32::try_from(object_data.len()).expect("test element size"),
            4,
        );
        payload.write(0, 1); // retain unknown element
        for byte in object_data {
            payload.write(u32::from(byte), 8);
        }
        payload.write(0, 7); // element padding after the one-bit discard flag
        payload.into_bytes()
    }

    fn write_basic_info(bits: &mut TestBitWriter) {
        bits.write(0, 1); // active
        bits.write(0, 2); // zero-dB gain
        bits.write(1, 1); // default priority
    }

    #[derive(Default)]
    struct TestBitWriter {
        bits: Vec<bool>,
    }

    impl TestBitWriter {
        fn write(&mut self, value: u32, width: usize) {
            for shift in (0..width).rev() {
                self.bits.push((value >> shift) & 1 != 0);
            }
        }

        fn write_variable(&mut self, value: u32, width: usize) {
            assert!(value < 1 << width);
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
                .map(|byte| {
                    byte.iter()
                        .fold(0_u8, |value, bit| (value << 1) | u8::from(*bit))
                })
                .collect()
        }
    }
}
