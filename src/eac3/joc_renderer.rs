//! Speaker renderer for reconstructed E-AC-3 JOC objects.
//!
//! ETSI TS 103 420 specifies how to recover object essences and their
//! rendering metadata, but deliberately leaves adaptation to a playback
//! speaker layout to the renderer. Two policies live here:
//!
//! * [`JocLayout::Stereo`] — an equal-power stereo pan: the room/screen X
//!   coordinate pans between L/R and object width spreads a point source
//!   toward both speakers;
//! * every other [`JocLayout`] — the layered equal-power balance panner
//!   of [`super::joc_layout`], driven by the full OAMD object state
//!   (position, size, channel lock, zone constraints) and evaluated on a
//!   32-sample grid with linear interpolation in between.
//!
//! Bed objects (speaker-anchored, clause 5.2.1.4) play from their own
//! speaker when the layout has it and are panned at the speaker's
//! Table B.10 position otherwise.

use std::fmt;

use super::{
    chanmap::ChannelLocation,
    joc::JocMetadata,
    joc_layout::{JocLayout, JocSpeaker, MAX_LAYOUT_CHANNELS, PanSource, Panner},
    joc_qmf::{
        Complex32, QMF_RECONSTRUCTION_DELAY, QMF_SUBBANDS, QMF_TIMESLOTS_PER_EAC3_FRAME,
        QmfAnalysis, QmfSynthesis,
    },
    joc_reconstruct::{JocMatrixDecoder, JocMatrixFrame, JocReconstructionError},
    oamd::{OamdDecoder, OamdFrame, OamdObjectKind, OamdObjectState, OamdParseError},
};

const SAMPLES_PER_JOC_FRAME: usize = QMF_SUBBANDS * QMF_TIMESLOTS_PER_EAC3_FRAME;
const MAX_JOC_OBJECTS: usize = 16;
const LFE_STEREO_GAIN: f32 = 0.5;
/// Spacing of the panning-gain grid: one filter-bank time slot. The
/// gains run linearly between its knots.
const GAIN_GRID: usize = QMF_SUBBANDS;
const GAIN_KNOTS: usize = SAMPLES_PER_JOC_FRAME / GAIN_GRID + 1;
/// First surround channel of the JOC downmix order `L, R, C, Ls, Rs`.
const FIRST_SURROUND: usize = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub enum JocRenderError {
    Invalid(&'static str),
    Unsupported(&'static str),
    Matrix(JocReconstructionError),
    Oamd(OamdParseError),
}

impl fmt::Display for JocRenderError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(context) => write!(formatter, "invalid {context}"),
            Self::Unsupported(context) => write!(formatter, "unsupported {context}"),
            Self::Matrix(error) => write!(formatter, "JOC matrix: {error}"),
            Self::Oamd(error) => write!(formatter, "OAMD: {error}"),
        }
    }
}

impl From<JocReconstructionError> for JocRenderError {
    fn from(error: JocReconstructionError) -> Self {
        Self::Matrix(error)
    }
}

impl From<OamdParseError> for JocRenderError {
    fn from(error: OamdParseError) -> Self {
        Self::Oamd(error)
    }
}

/// The rendering properties of one object at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
struct ObjectProps {
    /// In-room position (clause 4.2.1 scale).
    position: [f32; 3],
    size: [f32; 3],
    /// Linear object gain; 0 for an inactive object.
    gain: f32,
    zone_constraints: u8,
    elevation_enabled: bool,
    channel_lock: bool,
}

impl ObjectProps {
    fn of(state: &OamdObjectState) -> Self {
        let gain = if state.active {
            state.linear_gain()
        } else {
            0.0
        };
        Self {
            position: state.room_position(),
            size: state.size,
            gain: if gain.is_finite() { gain } else { 0.0 },
            zone_constraints: state.zone_constraints,
            elevation_enabled: state.elevation_enabled,
            channel_lock: state.channel_lock,
        }
    }
}

/// The interpolation an object's properties are in: from `from` at
/// `start` to `to` at `start + duration` (clause 5.3.2), on the
/// renderer's sample clock.
#[derive(Clone, Copy, Debug)]
struct PropertyTrack {
    from: ObjectProps,
    to: ObjectProps,
    start: i64,
    duration: u32,
}

impl PropertyTrack {
    /// The properties at `time`: coordinates, size and gain are
    /// interpolated, the discrete properties switch at the ramp's
    /// midpoint.
    fn at(&self, time: i64) -> ObjectProps {
        let elapsed = time - self.start;
        if self.duration == 0 || elapsed >= i64::from(self.duration) {
            return self.to;
        }
        if elapsed <= 0 {
            return self.from;
        }
        let alpha = elapsed as f32 / self.duration as f32;
        let lerp = |a: f32, b: f32| a + (b - a) * alpha;
        let lerp3 =
            |a: [f32; 3], b: [f32; 3]| [lerp(a[0], b[0]), lerp(a[1], b[1]), lerp(a[2], b[2])];
        let discrete = if alpha >= 0.5 { &self.to } else { &self.from };
        ObjectProps {
            position: lerp3(self.from.position, self.to.position),
            size: lerp3(self.from.size, self.to.size),
            gain: lerp(self.from.gain, self.to.gain),
            zone_constraints: discrete.zone_constraints,
            elevation_enabled: discrete.elevation_enabled,
            channel_lock: discrete.channel_lock,
        }
    }
}

/// One OAMD update block waiting for the renderer's clock to reach it.
struct PendingUpdate {
    time: i64,
    duration: u32,
    /// Target properties of every OAMD object.
    props: Vec<ObjectProps>,
}

// internal — exposed for tests/fuzz; not part of the stable API
#[doc(hidden)]
pub struct JocRenderer {
    panner: Panner,
    matrices: JocMatrixDecoder,
    oamd: OamdDecoder,
    analyses: Vec<QmfAnalysis>,
    syntheses: Vec<QmfSynthesis>,
    lfe_delay: Vec<f32>,
    delay_position: usize,
    shape: Option<(usize, usize)>,
    /// Sample clock: the time of the first input sample of the next
    /// frame. The output runs `QMF_RECONSTRUCTION_DELAY` samples behind.
    clock: i64,
    /// Object kinds and bed labels the tracks were built for.
    program: Option<(Vec<OamdObjectKind>, Vec<Option<JocSpeaker>>)>,
    /// One track per OAMD object (empty until the first OAMD payload).
    tracks: Vec<PropertyTrack>,
    pending: std::collections::VecDeque<PendingUpdate>,
    /// Per OAMD object: the properties its cached gains were computed
    /// for, and those gains.
    gain_cache: Vec<(Option<ObjectProps>, [f32; MAX_LAYOUT_CHANNELS])>,
    /// `[OAMD object][channel]` gains at the first knot of the next
    /// frame (the last knot of the frame before).
    boundary_gains: Vec<[f32; MAX_LAYOUT_CHANNELS]>,
    boundary_valid: bool,
    /// `[object][sample]` reconstructed object essences of the last
    /// rendered frame (delayed by the QMF pair).
    object_pcm: Vec<f32>,
    /// OAMD of the last rendered frame.
    last_oamd: Option<OamdFrame>,
    /// Why the last frame's OAMD payload was not used, if it was not.
    last_oamd_error: Option<OamdParseError>,
    knots: Vec<[f32; MAX_LAYOUT_CHANNELS]>,
    inputs: Vec<[Complex32; QMF_SUBBANDS]>,
    /// `[channel][sample]` mix scratch.
    planar: Vec<f32>,
    /// The downmix is one "with 90 degree phase shift" (Table 47,
    /// `joc_dmx_config_idx` 3 and 4): see [`Self::synthesize`].
    surround_quadrature: bool,
}

impl Default for JocRenderer {
    fn default() -> Self {
        Self::with_layout(JocLayout::Stereo)
    }
}

impl JocRenderer {
    /// A renderer for `layout`.
    #[doc(hidden)]
    pub fn with_layout(layout: JocLayout) -> Self {
        Self {
            panner: Panner::new(layout),
            matrices: JocMatrixDecoder::default(),
            oamd: OamdDecoder::default(),
            analyses: Vec::new(),
            syntheses: Vec::new(),
            lfe_delay: vec![0.0; QMF_RECONSTRUCTION_DELAY],
            delay_position: 0,
            shape: None,
            clock: 0,
            program: None,
            tracks: Vec::new(),
            pending: std::collections::VecDeque::new(),
            gain_cache: Vec::new(),
            boundary_gains: Vec::new(),
            boundary_valid: false,
            object_pcm: Vec::new(),
            last_oamd: None,
            last_oamd_error: None,
            knots: Vec::new(),
            inputs: Vec::new(),
            planar: Vec::new(),
            surround_quadrature: false,
        }
    }

    /// The object essences the last [`render`](Self::render) call
    /// reconstructed: `objects × 1536` samples, object after object.
    #[doc(hidden)]
    pub fn last_object_pcm(&self) -> &[f32] {
        &self.object_pcm
    }

    /// The object metadata of the last rendered frame.
    #[doc(hidden)]
    pub fn last_oamd(&self) -> Option<&OamdFrame> {
        self.last_oamd.as_ref()
    }

    /// The parse error of the last frame's OAMD payload, when it had
    /// one (the objects then keep their previous properties).
    #[doc(hidden)]
    pub fn last_oamd_error(&self) -> Option<OamdParseError> {
        self.last_oamd_error
    }

    /// Whether object properties have been received since the last
    /// reset: a frame without usable metadata can then be rendered by
    /// [`render_held`](Self::render_held).
    #[doc(hidden)]
    pub fn is_engaged(&self) -> bool {
        self.shape.is_some() && !self.tracks.is_empty()
    }

    /// The layout this renderer produces.
    #[doc(hidden)]
    pub fn layout(&self) -> JocLayout {
        self.panner.layout()
    }

    #[doc(hidden)]
    pub fn reset(&mut self) {
        self.matrices.reset();
        self.oamd.reset();
        self.analyses.clear();
        self.syntheses.clear();
        self.lfe_delay.fill(0.0);
        self.delay_position = 0;
        self.shape = None;
        self.clock = 0;
        self.program = None;
        self.tracks.clear();
        self.pending.clear();
        self.gain_cache.clear();
        self.boundary_valid = false;
        self.last_oamd = None;
        self.last_oamd_error = None;
    }

    /// Render one 1,536-sample, bitstream-order E-AC-3 frame to interleaved
    /// stereo. Only valid on a [`JocLayout::Stereo`] renderer.
    #[doc(hidden)]
    pub fn render_stereo(
        &mut self,
        metadata: &JocMetadata,
        pcm: &[f32],
        source_channels: usize,
        acmod: u8,
        lfeon: bool,
    ) -> Result<Vec<f32>, JocRenderError> {
        if self.layout() != JocLayout::Stereo {
            return Err(JocRenderError::Invalid("JOC renderer layout"));
        }
        self.render(metadata, pcm, source_channels, acmod, lfeon)
    }

    /// Render one 1,536-sample, bitstream-order E-AC-3 frame to the
    /// renderer's layout, interleaved in [`JocLayout::speakers`] order.
    /// For the five-channel JOC configurations the input (bitstream)
    /// order is `L, C, R, Ls, Rs, (LFE)`.
    ///
    /// The output runs 577 samples (the analysis / synthesis filter-bank
    /// pair) behind the input.
    #[doc(hidden)]
    pub fn render(
        &mut self,
        metadata: &JocMetadata,
        pcm: &[f32],
        source_channels: usize,
        acmod: u8,
        lfeon: bool,
    ) -> Result<Vec<f32>, JocRenderError> {
        self.render_program(metadata, pcm, source_channels, acmod, lfeon, &[])
    }

    /// [`render`](Self::render) for a program extended by dependent
    /// substreams: `extra` names the channels that follow the `acmod`
    /// channels and the LFE in `pcm`. The seven-channel JOC
    /// configurations take their sixth and seventh downmix channel from
    /// there.
    #[doc(hidden)]
    pub fn render_program(
        &mut self,
        metadata: &JocMetadata,
        pcm: &[f32],
        source_channels: usize,
        acmod: u8,
        lfeon: bool,
        extra: &[ChannelLocation],
    ) -> Result<Vec<f32>, JocRenderError> {
        let num_objects = usize::from(metadata.num_objects);
        let num_channels = usize::from(metadata.num_channels);
        let sources = downmix_sources(metadata.downmix_config, acmod, lfeon, extra)?;
        if sources.len() != num_channels {
            return Err(JocRenderError::Invalid("JOC downmix channel count"));
        }
        if source_channels != 5 + usize::from(lfeon) + extra.len() {
            return Err(JocRenderError::Invalid("JOC source channel count"));
        }
        if pcm.len() != SAMPLES_PER_JOC_FRAME * source_channels {
            return Err(JocRenderError::Invalid("JOC PCM frame length"));
        }
        if !(1..=MAX_JOC_OBJECTS).contains(&num_objects) {
            return Err(JocRenderError::Invalid("JOC object count"));
        }

        // Object properties first: a payload that cannot be used leaves
        // every stream state untouched.
        let oamd = match self.oamd.decode(&metadata.oamd_payload) {
            Ok(frame) => {
                self.last_oamd_error = None;
                Some(frame)
            }
            Err(error) => {
                self.last_oamd_error = Some(error);
                None
            }
        };
        if let Some(frame) = &oamd {
            if frame
                .kinds
                .iter()
                .any(|kind| matches!(kind, OamdObjectKind::Isf))
            {
                // The intermediate spatial format's stacked-ring geometry
                // is not defined by TS 103 420.
                return Err(JocRenderError::Unsupported(
                    "intermediate-spatial-format OAMD program assignment",
                ));
            }
            if frame.joc_object_indices().count() != num_objects {
                return Err(JocRenderError::Invalid("OAMD/JOC object mapping"));
            }
        } else if !self.is_engaged()
            || self.shape != Some((num_channels, num_objects))
            || self.program.as_ref().is_none_or(|(kinds, _)| {
                kinds
                    .iter()
                    .filter(|kind| !matches!(kind, OamdObjectKind::Lfe))
                    .count()
                    != num_objects
            })
        {
            // No earlier properties to hold the objects at.
            return Err(JocRenderError::Oamd(
                self.last_oamd_error
                    .unwrap_or(OamdParseError::Invalid("OAMD payload")),
            ));
        }

        self.ensure_shape((num_channels, num_objects));
        let matrices = match self.matrices.interpolate(metadata) {
            Ok(matrices)
                if matrices.num_channels() == num_channels
                    && matrices.num_objects() == num_objects =>
            {
                matrices
            }
            other => {
                // Nothing of this frame is usable: start over rather
                // than keep half-updated state.
                self.reset();
                return Err(other
                    .err()
                    .map_or(JocRenderError::Invalid("JOC matrix shape"), Into::into));
            }
        };
        if let Some(frame) = oamd {
            self.schedule(&frame);
            self.last_oamd = Some(frame);
        }
        self.surround_quadrature = matches!(metadata.downmix_config, 3 | 4);
        Ok(self.synthesize(&matrices, pcm, source_channels, &sources, lfeon))
    }

    /// Render a frame that carries no usable object metadata with the
    /// reconstruction matrices and object properties of the frame
    /// before, so that a damaged frame does not interrupt the object
    /// presentation. Fails when nothing has been rendered yet or the
    /// program's shape differs.
    #[doc(hidden)]
    pub fn render_held(
        &mut self,
        pcm: &[f32],
        source_channels: usize,
        acmod: u8,
        lfeon: bool,
        extra: &[ChannelLocation],
    ) -> Result<Vec<f32>, JocRenderError> {
        let Some((num_channels, _)) = self.shape.filter(|_| self.is_engaged()) else {
            return Err(JocRenderError::Invalid("no JOC state to hold"));
        };
        let sources = held_sources(num_channels, acmod, lfeon, extra)?;
        if source_channels != 5 + usize::from(lfeon) + extra.len()
            || pcm.len() != SAMPLES_PER_JOC_FRAME * source_channels
        {
            return Err(JocRenderError::Invalid("JOC PCM frame length"));
        }
        let matrices = self.matrices.hold();
        if Some((matrices.num_channels(), matrices.num_objects())) != self.shape {
            return Err(JocRenderError::Invalid("no JOC state to hold"));
        }
        Ok(self.synthesize(&matrices, pcm, source_channels, &sources, lfeon))
    }

    /// Queue the update blocks of one OAMD payload on the sample clock
    /// (clause 5.3.2: `start_sample` counts from the frame's first
    /// sample).
    fn schedule(&mut self, frame: &OamdFrame) {
        let same_program = self
            .program
            .as_ref()
            .is_some_and(|(kinds, labels)| *kinds == frame.kinds && *labels == frame.labels);
        if !same_program {
            // A new object list: nothing to interpolate from.
            self.program = Some((frame.kinds.clone(), frame.labels.clone()));
            self.tracks.clear();
            self.pending.clear();
            self.gain_cache.clear();
            self.boundary_valid = false;
        }
        for update in &frame.updates {
            let time = self.clock + i64::from(update.timing.start_sample);
            let props: Vec<ObjectProps> = update.objects.iter().map(ObjectProps::of).collect();
            if self.tracks.is_empty() {
                // The first properties of a program take effect at once.
                self.tracks = props
                    .iter()
                    .map(|&props| PropertyTrack {
                        from: props,
                        to: props,
                        start: time,
                        duration: 0,
                    })
                    .collect();
                self.gain_cache = vec![(None, [0.0; MAX_LAYOUT_CHANNELS]); props.len()];
                self.boundary_gains = vec![[0.0; MAX_LAYOUT_CHANNELS]; props.len()];
                self.boundary_valid = false;
                continue;
            }
            let entry = PendingUpdate {
                time,
                duration: u32::from(update.timing.ramp_duration),
                props,
            };
            // Update blocks arrive in time order except when an earlier
            // frame scheduled one far into the next frame.
            let position = self
                .pending
                .iter()
                .position(|queued| queued.time > entry.time)
                .unwrap_or(self.pending.len());
            self.pending.insert(position, entry);
        }
    }

    /// Start every update block due at `time`.
    fn apply_due(&mut self, time: i64) {
        while self
            .pending
            .front()
            .is_some_and(|update| update.time <= time)
        {
            let Some(update) = self.pending.pop_front() else {
                break;
            };
            if update.props.len() != self.tracks.len() {
                continue;
            }
            for (track, &to) in self.tracks.iter_mut().zip(&update.props) {
                *track = PropertyTrack {
                    from: track.at(update.time),
                    to,
                    start: update.time,
                    duration: update.duration,
                };
            }
        }
    }

    /// Panning gains of OAMD object `object` at `time`, object gain
    /// included.
    fn gains_at(&mut self, object: usize, time: i64) -> [f32; MAX_LAYOUT_CHANNELS] {
        let props = self.tracks[object].at(time);
        let cache = &mut self.gain_cache[object];
        if cache.0 == Some(props) {
            return cache.1;
        }
        let mut gains = [0.0; MAX_LAYOUT_CHANNELS];
        if props.gain != 0.0 {
            let (kinds, labels) = self.program.as_ref().expect("tracks imply a program");
            match (kinds[object], labels[object]) {
                // The LFE object is the bypassed LFE channel: only its
                // gain matters, carried in slot 0.
                (OamdObjectKind::Lfe, _) => gains[0] = 1.0,
                (OamdObjectKind::Bed, Some(speaker)) => {
                    speaker_gains(&self.panner, speaker, &mut gains);
                }
                _ => self.panner.gains(
                    &PanSource {
                        position: props.position,
                        size: props.size,
                        zone_constraints: props.zone_constraints,
                        elevation_enabled: props.elevation_enabled,
                        channel_lock: props.channel_lock,
                    },
                    &mut gains,
                ),
            }
            for value in &mut gains {
                *value *= props.gain;
            }
        }
        *cache = (Some(props), gains);
        gains
    }

    /// Filter-bank analysis, clause 6.6.6 reconstruction, synthesis and
    /// the mix of the object essences into the layout.
    ///
    /// In the downmixes "with 90 degree phase shift" (Table 47) the
    /// surround pair leads the front channels by a quarter cycle at
    /// every frequency, while the transmitted reconstruction
    /// coefficients combine front and surround channels as if they were
    /// in phase. TS 103 420 does not say what a decoder does with the
    /// shift; observed on a professionally encoded stream of that
    /// configuration, an object's front and surround copies are in
    /// exact quadrature in every subband, and its matrix rows satisfy
    /// "sum of coefficient × downmix gain = 1" only for a coherent sum.
    /// The surround pair is therefore rotated back by a quarter cycle —
    /// each complex subband sample multiplied by −i — before the matrix.
    /// (In the lowest subband, below about 190 Hz, a rotation of the
    /// complex sample is only approximately a phase shift of the real
    /// signal.)
    fn synthesize(
        &mut self,
        matrices: &JocMatrixFrame,
        pcm: &[f32],
        source_channels: usize,
        sources: &[usize],
        lfeon: bool,
    ) -> Vec<f32> {
        let num_objects = matrices.num_objects();
        let mut object_pcm = std::mem::take(&mut self.object_pcm);
        object_pcm.clear();
        object_pcm.resize(num_objects * SAMPLES_PER_JOC_FRAME, 0.0_f32);
        let mut inputs = std::mem::take(&mut self.inputs);
        inputs.clear();
        inputs.resize(sources.len(), [Complex32::default(); QMF_SUBBANDS]);
        for timeslot in 0..QMF_TIMESLOTS_PER_EAC3_FRAME {
            for ((input, analysis), &source_channel) in
                inputs.iter_mut().zip(&mut self.analyses).zip(sources)
            {
                let mut block = [0.0_f32; QMF_SUBBANDS];
                let first = timeslot * QMF_SUBBANDS * source_channels + source_channel;
                for (value, sample) in block
                    .iter_mut()
                    .zip(pcm[first..].iter().step_by(source_channels))
                {
                    *value = *sample;
                }
                *input = analysis.process(&block);
            }
            if self.surround_quadrature {
                for input in inputs.iter_mut().skip(FIRST_SURROUND).take(2) {
                    for value in input.iter_mut() {
                        *value = Complex32 {
                            re: value.im,
                            im: -value.re,
                        };
                    }
                }
            }

            for (object, synthesis) in self.syntheses.iter_mut().enumerate() {
                // Each subband sums its channels in ascending order; the
                // channel loop is outermost so the subband loop runs over
                // independent accumulators.
                let mut reconstructed = [Complex32::default(); QMF_SUBBANDS];
                let mut silent = true;
                let mut coefficients = [0.0_f32; QMF_SUBBANDS];
                for (channel, input) in inputs.iter().enumerate() {
                    if matrices.is_zero(object, channel) {
                        continue;
                    }
                    silent = false;
                    matrices.subbands(object, timeslot, channel, &mut coefficients);
                    for ((value, sample), &coefficient) in
                        reconstructed.iter_mut().zip(input).zip(&coefficients)
                    {
                        value.re = sample.re.mul_add(coefficient, value.re);
                        value.im = sample.im.mul_add(coefficient, value.im);
                    }
                }
                if silent && synthesis.is_silent() {
                    continue;
                }
                let output = synthesis.process(&reconstructed);
                let start = object * SAMPLES_PER_JOC_FRAME + timeslot * QMF_SUBBANDS;
                object_pcm[start..start + QMF_SUBBANDS].copy_from_slice(&output);
            }
        }
        self.inputs = inputs;

        // Panning gains on the 64-sample grid of the output timeline,
        // which runs `QMF_RECONSTRUCTION_DELAY` samples behind the
        // metadata clock.
        let channels = self.panner.channels();
        let oamd_objects = self.tracks.len();
        let mut knots = std::mem::take(&mut self.knots);
        knots.clear();
        knots.resize(oamd_objects * GAIN_KNOTS, [0.0; MAX_LAYOUT_CHANNELS]);
        let output_start = self.clock - QMF_RECONSTRUCTION_DELAY as i64;
        for knot in 0..GAIN_KNOTS {
            let time = output_start + (knot * GAIN_GRID) as i64;
            if knot == 0 && self.boundary_valid {
                for object in 0..oamd_objects {
                    knots[object * GAIN_KNOTS] = self.boundary_gains[object];
                }
                continue;
            }
            self.apply_due(time);
            for object in 0..oamd_objects {
                knots[object * GAIN_KNOTS + knot] = self.gains_at(object, time);
            }
        }
        for object in 0..oamd_objects {
            self.boundary_gains[object] = knots[object * GAIN_KNOTS + GAIN_KNOTS - 1];
        }
        self.boundary_valid = true;

        let stereo = self.layout() == JocLayout::Stereo;
        // The objects are summed per speaker, then interleaved.
        let mut planar = std::mem::take(&mut self.planar);
        planar.clear();
        planar.resize(channels * SAMPLES_PER_JOC_FRAME, 0.0_f32);
        let (kinds, _) = self.program.as_ref().expect("rendering implies a program");
        let mut joc_object = 0;
        for (object, kind) in kinds.iter().enumerate() {
            let knots = &knots[object * GAIN_KNOTS..(object + 1) * GAIN_KNOTS];
            if matches!(kind, OamdObjectKind::Lfe) {
                continue;
            }
            // One essence per non-LFE object (checked when the metadata
            // came in; a mismatch here plays nothing).
            let Some(essence) = object_pcm
                .get(joc_object * SAMPLES_PER_JOC_FRAME..(joc_object + 1) * SAMPLES_PER_JOC_FRAME)
            else {
                break;
            };
            joc_object += 1;
            mix_object(essence, knots, &mut planar);
        }
        let mut output = vec![0.0_f32; SAMPLES_PER_JOC_FRAME * channels];
        for (channel, samples) in planar
            .as_chunks::<SAMPLES_PER_JOC_FRAME>()
            .0
            .iter()
            .enumerate()
        {
            for (out, &value) in output[channel..].iter_mut().step_by(channels).zip(samples) {
                *out = value;
            }
        }
        self.planar = planar;

        if lfeon {
            // E-AC-3 keeps the LFE after the full-bandwidth channels of
            // the independent substream: slot 5 of a 3/2 program. It
            // bypasses the JOC decoder (Table 47, note) and is delayed to
            // stay aligned with the objects; the LFE object's gain
            // applies to it.
            let lfe_object = kinds
                .iter()
                .position(|kind| matches!(kind, OamdObjectKind::Lfe));
            let lfe_channel = self.panner.lfe_channel();
            for (sample, mixed) in output.chunks_exact_mut(channels).enumerate() {
                let delay = self.delay_position;
                let delayed = self.lfe_delay[delay];
                self.lfe_delay[delay] = pcm[sample * source_channels + 5];
                self.delay_position = (delay + 1) % QMF_RECONSTRUCTION_DELAY;
                let gain = lfe_object.map_or(1.0, |object| {
                    let knot = sample / GAIN_GRID;
                    let fraction = (sample % GAIN_GRID) as f32 / GAIN_GRID as f32;
                    let from = knots[object * GAIN_KNOTS + knot][0];
                    let to = knots[object * GAIN_KNOTS + knot + 1][0];
                    from + (to - from) * fraction
                });
                let value = delayed * gain;
                if stereo {
                    mixed[0] = value.mul_add(LFE_STEREO_GAIN, mixed[0]);
                    mixed[1] = value.mul_add(LFE_STEREO_GAIN, mixed[1]);
                } else if let Some(channel) = lfe_channel {
                    mixed[channel] += value;
                }
            }
        }

        self.knots = knots;
        self.object_pcm = object_pcm;
        self.clock += SAMPLES_PER_JOC_FRAME as i64;
        output
    }

    /// Route a decoded channel program (no object metadata) to the
    /// renderer's layout: every coded channel is treated as a bed object
    /// at its own speaker. `pcm` is interleaved in bitstream order — the
    /// `acmod` channels, the LFE when `lfeon`, then one channel per
    /// entry of `extra` (dependent-substream extensions).
    #[doc(hidden)]
    pub fn render_channel_bed(
        &self,
        pcm: &[f32],
        source_channels: usize,
        acmod: u8,
        lfeon: bool,
        extra: &[ChannelLocation],
    ) -> Vec<f32> {
        let channels = self.panner.channels();
        if source_channels == 0 {
            return Vec::new();
        }
        let frames = pcm.len() / source_channels;
        let mut sources: Vec<BedSource> = match acmod & 7 {
            0 | 2 => vec![
                BedSource::Speaker(JocSpeaker::Left),
                BedSource::Speaker(JocSpeaker::Right),
            ],
            1 => vec![BedSource::Speaker(JocSpeaker::Center)],
            3 => vec![
                BedSource::Speaker(JocSpeaker::Left),
                BedSource::Speaker(JocSpeaker::Center),
                BedSource::Speaker(JocSpeaker::Right),
            ],
            4 => vec![
                BedSource::Speaker(JocSpeaker::Left),
                BedSource::Speaker(JocSpeaker::Right),
                BedSource::Position(REAR_CENTRE),
            ],
            5 => vec![
                BedSource::Speaker(JocSpeaker::Left),
                BedSource::Speaker(JocSpeaker::Center),
                BedSource::Speaker(JocSpeaker::Right),
                BedSource::Position(REAR_CENTRE),
            ],
            6 => vec![
                BedSource::Speaker(JocSpeaker::Left),
                BedSource::Speaker(JocSpeaker::Right),
                BedSource::Speaker(JocSpeaker::LeftSurround),
                BedSource::Speaker(JocSpeaker::RightSurround),
            ],
            _ => vec![
                BedSource::Speaker(JocSpeaker::Left),
                BedSource::Speaker(JocSpeaker::Center),
                BedSource::Speaker(JocSpeaker::Right),
                BedSource::Speaker(JocSpeaker::LeftSurround),
                BedSource::Speaker(JocSpeaker::RightSurround),
            ],
        };
        if lfeon {
            sources.push(BedSource::Speaker(JocSpeaker::Lfe));
        }
        sources.extend(
            extra
                .iter()
                .map(|&location| BedSource::from_location(location)),
        );
        sources.truncate(source_channels);

        let matrix: Vec<[f32; MAX_LAYOUT_CHANNELS]> = sources
            .iter()
            .map(|source| source.gains(&self.panner))
            .collect();
        let mut output = vec![0.0_f32; frames * channels];
        for (input, mixed) in pcm
            .chunks_exact(source_channels)
            .zip(output.chunks_exact_mut(channels))
        {
            for (&value, gains) in input.iter().zip(&matrix) {
                for (out, &gain) in mixed.iter_mut().zip(gains) {
                    *out = value.mul_add(gain, *out);
                }
            }
        }
        output
    }

    fn ensure_shape(&mut self, shape: (usize, usize)) {
        if self.shape == Some(shape) {
            return;
        }
        let (num_channels, num_objects) = shape;
        self.matrices.reset();
        self.analyses = vec![QmfAnalysis::default(); num_channels];
        self.syntheses = vec![QmfSynthesis::default(); num_objects];
        self.lfe_delay.fill(0.0);
        self.delay_position = 0;
        self.shape = Some(shape);
    }
}

/// Add one object essence to the planar (`[channel][sample]`) output
/// with gains that run linearly between the knots of the gain grid.
fn mix_object(essence: &[f32], knots: &[[f32; MAX_LAYOUT_CHANNELS]], planar: &mut [f32]) {
    // The gain ramp of a segment as a fraction of its length.
    const RAMP: [f32; GAIN_GRID] = {
        let mut ramp = [0.0; GAIN_GRID];
        let mut index = 0;
        while index < GAIN_GRID {
            ramp[index] = index as f32 / GAIN_GRID as f32;
            index += 1;
        }
        ramp
    };
    for (channel, mixed) in planar
        .as_chunks_mut::<SAMPLES_PER_JOC_FRAME>()
        .0
        .iter_mut()
        .enumerate()
    {
        for (segment, (samples, out)) in essence
            .as_chunks::<GAIN_GRID>()
            .0
            .iter()
            .zip(mixed.as_chunks_mut::<GAIN_GRID>().0)
            .enumerate()
        {
            let (start, end) = (knots[segment][channel], knots[segment + 1][channel]);
            if start == 0.0 && end == 0.0 {
                continue;
            }
            let slope = end - start;
            for ((out, &value), &fraction) in out.iter_mut().zip(samples).zip(&RAMP) {
                *out += value * slope.mul_add(fraction, start);
            }
        }
    }
}

/// Index, in the decoder's bitstream-order program, of every JOC
/// downmix channel (Tables 47 and 53: `L, R, C, Ls, Rs`, then the pair
/// the configuration adds).
fn downmix_sources(
    downmix_config: u8,
    acmod: u8,
    lfeon: bool,
    extra: &[ChannelLocation],
) -> Result<Vec<usize>, JocRenderError> {
    if acmod != 7 {
        return Err(JocRenderError::Unsupported(
            "JOC base presentation other than 3/2",
        ));
    }
    // The 3/2 program is coded L, C, R, Ls, Rs, (LFE).
    let mut sources = vec![0, 2, 1, 3, 4];
    let pair = match downmix_config {
        0 | 3 => return Ok(sources),
        // 7.X: the back pair.
        1 => [
            ChannelLocation::LeftRearSurround,
            ChannelLocation::RightRearSurround,
        ],
        // 5.X + 2: the top front pair.
        2 | 4 => [
            ChannelLocation::VerticalHeightLeft,
            ChannelLocation::VerticalHeightRight,
        ],
        _ => {
            return Err(JocRenderError::Unsupported(
                "reserved JOC downmix configuration",
            ));
        }
    };
    let first_extra = 5 + usize::from(lfeon);
    for wanted in pair {
        let index = extra
            .iter()
            .position(|&location| location == wanted)
            .ok_or(JocRenderError::Unsupported(
                "JOC downmix channel missing from the program",
            ))?;
        sources.push(first_extra + index);
    }
    Ok(sources)
}

/// [`downmix_sources`] when only the channel count of the configuration
/// is known (a held frame): the pair is whichever one the program has.
fn held_sources(
    num_channels: usize,
    acmod: u8,
    lfeon: bool,
    extra: &[ChannelLocation],
) -> Result<Vec<usize>, JocRenderError> {
    if num_channels == 5 {
        return downmix_sources(0, acmod, lfeon, extra);
    }
    downmix_sources(1, acmod, lfeon, extra).or_else(|_| downmix_sources(2, acmod, lfeon, extra))
}

/// Room position of a single rear-centre source (mono surround, Cs).
const REAR_CENTRE: [f32; 3] = [0.5, 1.0, 0.0];

/// Where a coded channel of a channel-based program plays.
#[derive(Clone, Copy, Debug)]
enum BedSource {
    Speaker(JocSpeaker),
    Position([f32; 3]),
}

impl BedSource {
    /// Table E2.5 channel locations. The locations with a TS 103 420
    /// speaker label map to it; the others are placed in the room by
    /// their name (this renderer's choice).
    fn from_location(location: ChannelLocation) -> Self {
        match location {
            ChannelLocation::Left => Self::Speaker(JocSpeaker::Left),
            ChannelLocation::Center => Self::Speaker(JocSpeaker::Center),
            ChannelLocation::Right => Self::Speaker(JocSpeaker::Right),
            ChannelLocation::LeftSurround | ChannelLocation::LeftSurroundDirect => {
                Self::Speaker(JocSpeaker::LeftSurround)
            }
            ChannelLocation::RightSurround | ChannelLocation::RightSurroundDirect => {
                Self::Speaker(JocSpeaker::RightSurround)
            }
            ChannelLocation::LeftCenter => Self::Position([0.25, 0.0, 0.0]),
            ChannelLocation::RightCenter => Self::Position([0.75, 0.0, 0.0]),
            ChannelLocation::LeftRearSurround => Self::Speaker(JocSpeaker::LeftBack),
            ChannelLocation::RightRearSurround => Self::Speaker(JocSpeaker::RightBack),
            ChannelLocation::CenterSurround => Self::Position(REAR_CENTRE),
            ChannelLocation::TopSurround => Self::Position([0.5, 0.5, 1.0]),
            ChannelLocation::LeftWide => Self::Speaker(JocSpeaker::LeftWide),
            ChannelLocation::RightWide => Self::Speaker(JocSpeaker::RightWide),
            ChannelLocation::VerticalHeightLeft => Self::Speaker(JocSpeaker::TopFrontLeft),
            ChannelLocation::VerticalHeightRight => Self::Speaker(JocSpeaker::TopFrontRight),
            ChannelLocation::VerticalHeightCenter => Self::Position([0.5, 0.0, 1.0]),
            ChannelLocation::TopSurroundLeft => Self::Speaker(JocSpeaker::TopSideLeft),
            ChannelLocation::TopSurroundRight => Self::Speaker(JocSpeaker::TopSideRight),
            ChannelLocation::Lfe2 | ChannelLocation::Lfe => Self::Speaker(JocSpeaker::Lfe),
        }
    }

    fn gains(self, panner: &Panner) -> [f32; MAX_LAYOUT_CHANNELS] {
        let mut gains = [0.0; MAX_LAYOUT_CHANNELS];
        match self {
            Self::Speaker(speaker) => speaker_gains(panner, speaker, &mut gains),
            Self::Position(position) => panner.gains(&PanSource::point(position), &mut gains),
        }
        gains
    }
}

/// A speaker-anchored source: its own speaker when the layout has it,
/// a point source at the speaker's room position otherwise. An LFE
/// source is dropped by a layout without an LFE channel.
fn speaker_gains(panner: &Panner, speaker: JocSpeaker, gains: &mut [f32; MAX_LAYOUT_CHANNELS]) {
    if let Some(channel) = panner.channel_of(speaker) {
        gains.fill(0.0);
        gains[channel] = 1.0;
    } else if speaker == JocSpeaker::Lfe {
        gains.fill(0.0);
    } else {
        panner.gains(&PanSource::point(speaker.room_position()), gains);
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)] // Endpoint panning has exact values.
mod tests {
    use super::*;

    // --- Layout rendering ------------------------------------------------

    use super::super::oamd::synth::{TestObject, TestProgram, payload};

    const FRAME: usize = SAMPLES_PER_JOC_FRAME;

    /// JOC metadata reconstructing object `n` from JOC channel
    /// `routing[n]` alone (order L, R, C, Ls, Rs) with unit gain.
    fn routed_metadata(sequence: u16, oamd_payload: &[u8], routing: &[usize]) -> JocMetadata {
        JocMetadata::synthetic(sequence, oamd_payload.to_vec(), routing)
    }

    /// Bitstream-order (L, C, R, Ls, Rs, LFE) test program: one tone per
    /// channel, continuous across frames.
    fn program_sample(channel: usize, time: usize) -> f32 {
        let frequency = [440.0, 660.0, 1000.0, 1500.0, 2300.0, 60.0][channel];
        let phase = 2.0 * std::f32::consts::PI * frequency * time as f32 / 48_000.0;
        0.25 * phase.sin()
    }

    fn program_frame(frame: usize, silent: &[usize]) -> Vec<f32> {
        let mut pcm = vec![0.0; FRAME * 6];
        for sample in 0..FRAME {
            for channel in 0..6 {
                if !silent.contains(&channel) {
                    pcm[sample * 6 + channel] = program_sample(channel, frame * FRAME + sample);
                }
            }
        }
        pcm
    }

    /// Render `frames` frames and return the last one.
    fn render_frames(
        layout: JocLayout,
        oamd_payload: &[u8],
        routing: &[usize],
        silent: &[usize],
        frames: usize,
    ) -> Vec<f32> {
        let mut renderer = JocRenderer::with_layout(layout);
        let mut last = Vec::new();
        for frame in 0..frames {
            let metadata = routed_metadata(frame as u16, oamd_payload, routing);
            last = renderer
                .render(&metadata, &program_frame(frame, silent), 6, 7, true)
                .expect("render frame");
            assert_eq!(last.len(), FRAME * usize::from(layout.channel_count()));
        }
        last
    }

    /// Residual of output channel `out` of the frame `frame` against the
    /// delayed bitstream channel `source` (or silence), relative to the
    /// source tone's power.
    fn residual(
        rendered: &[f32],
        channels: usize,
        out: usize,
        source: Option<(usize, f32)>,
        frame: usize,
    ) -> f32 {
        let mut error = 0.0_f32;
        for sample in 0..FRAME {
            let time = frame * FRAME + sample;
            let want = source.map_or(0.0, |(channel, gain)| {
                gain * program_sample(channel, time - QMF_RECONSTRUCTION_DELAY)
            });
            let got = rendered[sample * channels + out];
            error += (got - want) * (got - want);
        }
        // Mean power of a 0.25-amplitude tone.
        error / (FRAME as f32 * 0.25 * 0.25 * 0.5)
    }

    fn channel_of(layout: JocLayout, speaker: JocSpeaker) -> usize {
        layout
            .speakers()
            .iter()
            .position(|&candidate| candidate == speaker)
            .expect("speaker in layout")
    }

    /// Two dynamic objects on speaker positions of a 7.1.4 layout: each
    /// object's essence comes out of exactly that speaker, the LFE is
    /// bypassed to the LFE channel, everything else stays silent.
    #[test]
    fn dynamic_objects_reach_their_speakers_in_7_1_4() {
        let layout = JocLayout::Surround714;
        let oamd = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[
                TestObject::at([0, 0, 15]),  // top front left
                TestObject::at([62, 62, 0]), // right back
            ],
            0,
        );
        // Object 0 <- L (JOC channel 0), object 1 <- R (JOC channel 1).
        // The other bitstream channels carry tones the matrix ignores.
        let rendered = render_frames(layout, &oamd, &[0, 1], &[], 4);
        let channels = usize::from(layout.channel_count());
        let expect = [
            (JocSpeaker::TopFrontLeft, 0), // bitstream L
            (JocSpeaker::RightBack, 2),    // bitstream R
            (JocSpeaker::Lfe, 5),
        ];
        for (index, &speaker) in layout.speakers().iter().enumerate() {
            let source = expect
                .iter()
                .find(|(want, _)| *want == speaker)
                .map(|&(_, channel)| (channel, 1.0));
            let error = residual(&rendered, channels, index, source, 3);
            assert!(error < 1.0e-3, "{speaker}: residual {error}");
        }
    }

    /// The same object lands on different speakers as the layout shrinks.
    #[test]
    fn one_object_across_every_layout_keeps_its_power() {
        let oamd = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([0, 31, 15])], // left wall, mid depth, ceiling
            0,
        );
        for layout in JocLayout::ALL {
            let rendered = render_frames(layout, &oamd, &[0], &[5], 4);
            let channels = usize::from(layout.channel_count());
            let mut power = vec![0.0_f32; channels];
            for frame in rendered.chunks_exact(channels) {
                for (sum, value) in power.iter_mut().zip(frame) {
                    *sum += value * value;
                }
            }
            let total: f32 = power.iter().sum::<f32>() / (FRAME as f32 * 0.25 * 0.25 * 0.5);
            assert!((total - 1.0).abs() < 0.02, "{layout}: total power {total}");
            let loudest = power
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .map(|(index, _)| layout.speakers()[index])
                .expect("channels");
            let want: &[JocSpeaker] = match layout {
                JocLayout::Stereo => &[JocSpeaker::Left],
                JocLayout::Surround51 | JocLayout::Surround71 => {
                    &[JocSpeaker::Left, JocSpeaker::LeftSurround]
                }
                JocLayout::Surround512 | JocLayout::Surround712 | JocLayout::Surround916 => {
                    &[JocSpeaker::TopSideLeft]
                }
                _ => &[JocSpeaker::TopFrontLeft, JocSpeaker::TopBackLeft],
            };
            assert!(want.contains(&loudest), "{layout}: loudest {loudest}");
            // Nothing on the right half of the room.
            for (index, speaker) in layout.speakers().iter().enumerate() {
                if speaker.room_position()[0] > 0.5 && *speaker != JocSpeaker::Lfe {
                    assert!(
                        power[index] < 1.0e-3,
                        "{layout}: {speaker} {}",
                        power[index]
                    );
                }
            }
        }
    }

    /// A 5.1 bed program is the identity on a 5.1 layout and keeps every
    /// bed channel on its own speaker of a larger one.
    #[test]
    fn bed_objects_play_from_their_own_speakers() {
        // Elements 9 (L/R), 8 (C), 7 (LFE), 6 (Ls/Rs): objects in order
        // L, R, C, LFE, Ls, Rs — the JOC objects are the five non-LFE ones.
        let oamd = payload(
            TestProgram::Bed {
                assignment: 0b11_1100_0000,
                objects: 0,
            },
            6,
            &[],
            0,
        );
        // JOC channel order L, R, C, Ls, Rs.
        let routing = [0, 1, 2, 3, 4];
        // Bitstream channel feeding each speaker.
        let expect = [
            (JocSpeaker::Left, 0),
            (JocSpeaker::Center, 1),
            (JocSpeaker::Right, 2),
            (JocSpeaker::LeftSurround, 3),
            (JocSpeaker::RightSurround, 4),
            (JocSpeaker::Lfe, 5),
        ];
        for layout in [JocLayout::Surround51, JocLayout::Surround916] {
            let rendered = render_frames(layout, &oamd, &routing, &[], 4);
            let channels = usize::from(layout.channel_count());
            for (index, &speaker) in layout.speakers().iter().enumerate() {
                let source = expect
                    .iter()
                    .find(|(want, _)| *want == speaker)
                    .map(|&(_, channel)| (channel, 1.0));
                let error = residual(&rendered, channels, index, source, 3);
                assert!(error < 1.0e-3, "{layout} {speaker}: residual {error}");
            }
        }

        // Stereo: bed objects pan by the X of their speaker.
        let rendered = render_frames(JocLayout::Stereo, &oamd, &routing, &[1, 2, 3, 4, 5], 4);
        assert!(residual(&rendered, 2, 0, Some((0, 1.0)), 3) < 1.0e-3);
        assert!(residual(&rendered, 2, 1, None, 3) < 1.0e-3);
    }

    /// Channel lock and zone constraints reach the panner.
    #[test]
    fn channel_lock_and_zone_constraints_steer_the_object() {
        let layout = JocLayout::Surround714;
        let channels = usize::from(layout.channel_count());
        let mut object = TestObject::at([12, 4, 0]); // near the left front
        object.snap = true;
        let oamd = payload(TestProgram::Dynamic { lfe: true }, 1, &[object], 0);
        let rendered = render_frames(layout, &oamd, &[0], &[5], 4);
        let left = channel_of(layout, JocSpeaker::Left);
        assert!(residual(&rendered, channels, left, Some((0, 1.0)), 3) < 1.0e-3);

        // Screen zone only, elevation off: a source at the back top
        // collapses onto the front right speaker.
        let mut object = TestObject::at([62, 62, 15]);
        object.zone_constraints = 4;
        object.elevation = false;
        let oamd = payload(TestProgram::Dynamic { lfe: true }, 1, &[object], 0);
        let rendered = render_frames(layout, &oamd, &[0], &[5], 4);
        let right = channel_of(layout, JocSpeaker::Right);
        assert!(residual(&rendered, channels, right, Some((0, 1.0)), 3) < 1.0e-3);
    }

    /// A frame-long OAMD ramp moves the object smoothly: the total power
    /// stays put while the energy crosses from one speaker to the other.
    #[test]
    fn position_ramp_crossfades_between_speakers() {
        let layout = JocLayout::Surround51;
        let channels = usize::from(layout.channel_count());
        let left = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([0, 0, 0])],
            0,
        );
        let right = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([62, 0, 0])],
            2, // 1536-sample ramp
        );
        let mut renderer = JocRenderer::with_layout(layout);
        let mut frames = Vec::new();
        for frame in 0..6 {
            let oamd = if frame < 3 { &left } else { &right };
            let metadata = routed_metadata(frame as u16, oamd, &[0]);
            frames.push(
                renderer
                    .render(&metadata, &program_frame(frame, &[5]), 6, 7, true)
                    .expect("render"),
            );
        }
        let power_of = |frame: &[f32], out: usize, range: std::ops::Range<usize>| -> f32 {
            range
                .map(|sample| frame[sample * channels + out].powi(2))
                .sum()
        };
        let (l, c, r) = (
            channel_of(layout, JocSpeaker::Left),
            channel_of(layout, JocSpeaker::Center),
            channel_of(layout, JocSpeaker::Right),
        );
        // Before the ramp: all left. Two frames later: all right.
        assert!(power_of(&frames[2], l, 0..FRAME) > 20.0);
        assert!(power_of(&frames[2], r, 0..FRAME) < 1.0e-3);
        assert!(power_of(&frames[5], r, 0..FRAME) > 20.0);
        assert!(power_of(&frames[5], l, 0..FRAME) < 1.0e-3);
        // During the ramp (delayed by the QMF latency) the centre speaker
        // carries the object as it passes the middle of the screen.
        let middle = QMF_RECONSTRUCTION_DELAY + FRAME / 2;
        let window = middle - 64..middle + 64;
        let centre = power_of(&frames[3], c, window.clone());
        assert!(centre > 10.0 * power_of(&frames[3], l, window.clone()));
        assert!(centre > 10.0 * power_of(&frames[3], r, window));
        // No discontinuity: the largest sample-to-sample step of the
        // ramp frame stays in the range of the tone itself.
        let tone_step = 0.25 * 2.0 * std::f32::consts::PI * 440.0 / 48_000.0;
        for out in [l, c, r] {
            for sample in 1..FRAME {
                let step = (frames[3][sample * channels + out]
                    - frames[3][(sample - 1) * channels + out])
                    .abs();
                assert!(
                    step < 2.0 * tone_step,
                    "channel {out} sample {sample}: {step}"
                );
            }
        }
    }

    fn power_of(frame: &[f32], channels: usize, out: usize) -> f32 {
        frame
            .chunks_exact(channels)
            .map(|sample| sample[out] * sample[out])
            .sum()
    }

    /// Clause 5.3.2: an update block may start late in a frame and ramp
    /// into the next one. The move starts where it is signalled and
    /// crosses the frame boundary without a step.
    #[test]
    fn an_oamd_ramp_may_cross_the_frame_boundary() {
        use super::super::oamd::synth::{TestTiming, payload_with};
        let layout = JocLayout::Surround51;
        let channels = usize::from(layout.channel_count());
        let at = |x: i16, timing: TestTiming| {
            payload_with(
                TestProgram::Dynamic { lfe: true },
                1,
                &[TestObject::at([x, 0, 0])],
                timing,
                &[],
            )
        };
        let still = TestTiming::default();
        // Frame 3: start at sample 1024, ramp over 1536 samples — the
        // move ends at sample 1024 of frame 4.
        let late = TestTiming {
            sample_offset: 0,
            block_offset_factor: 32,
            ramp: 2,
        };
        let mut renderer = JocRenderer::with_layout(layout);
        let mut frames = Vec::new();
        for frame in 0..7 {
            let oamd = match frame {
                0..=2 => at(0, still),
                3 => at(62, late),
                // Frame 4 repeats nothing new: the same target, reached
                // by a ramp that takes over from the running one.
                4 => at(
                    62,
                    TestTiming {
                        sample_offset: 0,
                        block_offset_factor: 0,
                        ramp: 1024,
                    },
                ),
                _ => at(62, still),
            };
            let metadata = routed_metadata(frame as u16, &oamd, &[0]);
            frames.push(
                renderer
                    .render(&metadata, &program_frame(frame, &[5]), 6, 7, true)
                    .expect("a ramp across the frame boundary renders"),
            );
        }
        let (l, c, r) = (
            channel_of(layout, JocSpeaker::Left),
            channel_of(layout, JocSpeaker::Center),
            channel_of(layout, JocSpeaker::Right),
        );
        // Output sample n of frame 3 is metadata time n − 577: the ramp
        // starts at output sample 1601 of frame 4's predecessor, i.e.
        // 65 samples into frame 4. Frame 3 is still all left.
        assert!(power_of(&frames[3], channels, l) > 20.0);
        assert!(power_of(&frames[3], channels, r) < 1.0e-3);
        // Frame 4 carries the first 1471 samples of the move, frame 5
        // its end; frame 6 is all right.
        assert!(power_of(&frames[4], channels, c) > 1.0);
        assert!(power_of(&frames[4], channels, l) > power_of(&frames[4], channels, r));
        assert!(power_of(&frames[6], channels, r) > 20.0);
        assert!(power_of(&frames[6], channels, l) < 1.0e-3);
        assert!(power_of(&frames[6], channels, c) < 1.0e-3);
        // The middle of the move (metadata sample 1024 + 768 of frame 3)
        // is output sample 1792 + 577 − 1536 = 833 of frame 4: centre.
        let window = |frame: &[f32], out: usize| -> f32 {
            (833 - 48..833 + 48)
                .map(|sample| frame[sample * channels + out].powi(2))
                .sum()
        };
        assert!(window(&frames[4], c) > 20.0 * window(&frames[4], l));
        assert!(window(&frames[4], c) > 20.0 * window(&frames[4], r));
        // No step anywhere, the frame boundaries included.
        let tone_step = 0.25 * 2.0 * std::f32::consts::PI * 440.0 / 48_000.0;
        for out in [l, c, r] {
            let joined: Vec<f32> = frames[3..6]
                .iter()
                .flat_map(|frame| frame.chunks_exact(channels).map(move |sample| sample[out]))
                .collect();
            for pair in joined.windows(2) {
                assert!((pair[1] - pair[0]).abs() < 2.0 * tone_step);
            }
        }
    }

    /// A stream joined in its middle never shows `joc_seq_count == 0`:
    /// rendering starts with the first frame all the same, and a gap in
    /// the count (a splice) does not stop it.
    #[test]
    fn a_stream_joined_mid_sequence_renders() {
        let layout = JocLayout::Surround714;
        let channels = usize::from(layout.channel_count());
        let oamd = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([62, 62, 0])],
            2,
        );
        let mut renderer = JocRenderer::with_layout(layout);
        let mut last = Vec::new();
        for (frame, sequence) in [500_u16, 501, 502, 503, 900, 901, 902, 903]
            .into_iter()
            .enumerate()
        {
            let metadata = routed_metadata(sequence, &oamd, &[0]);
            last = renderer
                .render(&metadata, &program_frame(frame, &[5]), 6, 7, true)
                .expect("render without an initialization frame");
            if frame == 3 {
                // The first properties of a stream apply at once (there
                // is nothing to ramp from): the object is on its
                // speaker, not on its way from the room centre.
                let rb = channel_of(layout, JocSpeaker::RightBack);
                assert!(residual(&last, channels, rb, Some((0, 1.0)), 3) < 1.0e-3);
            }
        }
        let rb = channel_of(layout, JocSpeaker::RightBack);
        assert!(residual(&last, channels, rb, Some((0, 1.0)), 7) < 1.0e-3);
    }

    /// A frame whose OAMD payload cannot be parsed keeps the objects
    /// where they were; a frame with no metadata at all is rendered
    /// with the matrices of the frame before.
    #[test]
    fn damaged_metadata_holds_the_object_presentation() {
        let layout = JocLayout::Surround714;
        let channels = usize::from(layout.channel_count());
        let oamd = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([0, 0, 15])],
            0,
        );
        let tfl = channel_of(layout, JocSpeaker::TopFrontLeft);
        let mut renderer = JocRenderer::with_layout(layout);
        // Nothing to hold before the first good frame.
        assert!(
            renderer
                .render_held(&program_frame(0, &[]), 6, 7, true, &[])
                .is_err()
        );
        assert!(
            renderer
                .render(
                    &routed_metadata(0, &[0xff; 3], &[0]),
                    &program_frame(0, &[]),
                    6,
                    7,
                    true
                )
                .is_err()
        );
        for frame in 0..8 {
            let pcm = program_frame(frame, &[]);
            let rendered = match frame {
                // A payload with an unsupported OAMD version.
                4 => {
                    let rendered = renderer
                        .render(&routed_metadata(4, &[0xff; 3], &[0]), &pcm, 6, 7, true)
                        .expect("held properties");
                    assert!(renderer.last_oamd_error().is_some());
                    rendered
                }
                5 | 6 => renderer
                    .render_held(&pcm, 6, 7, true, &[])
                    .expect("held matrices"),
                _ => {
                    let rendered = renderer
                        .render(
                            &routed_metadata(frame as u16, &oamd, &[0]),
                            &pcm,
                            6,
                            7,
                            true,
                        )
                        .expect("render");
                    assert!(renderer.last_oamd_error().is_none());
                    rendered
                }
            };
            if frame >= 3 {
                let error = residual(&rendered, channels, tfl, Some((0, 1.0)), frame);
                assert!(error < 1.0e-3, "frame {frame}: residual {error}");
                let lfe = channel_of(layout, JocSpeaker::Lfe);
                assert!(residual(&rendered, channels, lfe, Some((5, 1.0)), frame) < 1.0e-3);
            }
        }
    }

    /// The seven-channel downmix configurations (Table 47) take their
    /// sixth and seventh channel from the dependent substream's
    /// extension of the program.
    #[test]
    fn seven_channel_downmix_reads_the_extension_channels() {
        use super::super::joc::{
            parse_ec3_extension_type_a, parse_joc_emdf,
            synth::{TestJocObject, emdf_container, extension_type_a, joc_payload},
        };
        let layout = JocLayout::Surround714;
        let channels = usize::from(layout.channel_count());
        let signal = parse_ec3_extension_type_a(&extension_type_a(3))
            .expect("signal")
            .expect("extension present");
        for (config, pair, target) in [
            (
                1,
                [
                    ChannelLocation::LeftRearSurround,
                    ChannelLocation::RightRearSurround,
                ],
                JocSpeaker::LeftBack,
            ),
            (
                2,
                [
                    ChannelLocation::VerticalHeightLeft,
                    ChannelLocation::VerticalHeightRight,
                ],
                JocSpeaker::TopFrontLeft,
            ),
        ] {
            let position = target.room_position();
            let object = TestObject::at([
                (position[0] * 62.0) as i16,
                (position[1] * 62.0) as i16,
                (position[2] * 15.0) as i16,
            ]);
            let oamd = payload(TestProgram::Dynamic { lfe: true }, 1, &[object, object], 0);
            let mut renderer = JocRenderer::with_layout(layout);
            let mut last = Vec::new();
            for frame in 0..4 {
                // Object 0 from the sixth downmix channel, object 1 from
                // nothing.
                let joc = joc_payload(
                    config,
                    frame as u32,
                    &[
                        Some(TestJocObject::broadband(&[
                            0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0,
                        ])),
                        Some(TestJocObject::broadband(&[0.0; 7])),
                    ],
                );
                let metadata =
                    parse_joc_emdf(&emdf_container(0, &oamd, &joc), signal).expect("metadata");
                // 3/2 + LFE + the pair: the sixth downmix channel is
                // program channel 6, carrying the 440 Hz tone.
                let mut pcm = vec![0.0_f32; FRAME * 8];
                for sample in 0..FRAME {
                    pcm[sample * 8 + 6] = program_sample(0, frame * FRAME + sample);
                }
                last = renderer
                    .render_program(&metadata, &pcm, 8, 7, true, &pair)
                    .expect("seven-channel configuration");
                // Without the pair in the program there is nothing to
                // reconstruct from.
                assert!(
                    JocRenderer::with_layout(layout)
                        .render_program(&metadata, &pcm[..FRAME * 6], 6, 7, true, &[])
                        .is_err()
                );
            }
            let out = channel_of(layout, target);
            let error = residual(&last, channels, out, Some((0, 1.0)), 3);
            assert!(error < 2.0e-3, "config {config}: residual {error}");
        }
    }

    /// Downmix configuration 3 ("5.X with 90 degree phase shift"): an
    /// object that the downmix carries in a front channel and, a quarter
    /// cycle ahead, in a surround channel is reconstructed coherently —
    /// at its own level, not 3 dB below it.
    #[test]
    fn quadrature_surrounds_are_aligned_before_the_matrix() {
        use super::super::joc::{
            parse_ec3_extension_type_a, parse_joc_emdf,
            synth::{TestJocObject, emdf_container, extension_type_a, joc_payload},
        };
        let layout = JocLayout::Surround714;
        let channels = usize::from(layout.channel_count());
        let signal = parse_ec3_extension_type_a(&extension_type_a(2))
            .expect("signal")
            .expect("extension present");
        // The object sits on the top front right speaker.
        let oamd = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([62, 0, 15])],
            0,
        );
        let amplitude = 0.25_f32;
        let power = |config: u32, lead: f32| -> f32 {
            let mut renderer = JocRenderer::with_layout(layout);
            let mut last = Vec::new();
            for frame in 0..5 {
                // Half the object in R, half in Rs, each restored with a
                // coefficient of one (downmix order L, R, C, Ls, Rs).
                let joc = joc_payload(
                    config,
                    frame as u32,
                    &[Some(TestJocObject::broadband(&[0.0, 1.0, 0.0, 0.0, 1.0]))],
                );
                let metadata =
                    parse_joc_emdf(&emdf_container(0, &oamd, &joc), signal).expect("metadata");
                // Bitstream order L, C, R, Ls, Rs, LFE.
                let mut pcm = vec![0.0_f32; FRAME * 6];
                for sample in 0..FRAME {
                    let phase =
                        std::f32::consts::TAU * 1000.0 * (frame * FRAME + sample) as f32 / 48_000.0;
                    pcm[sample * 6 + 2] = 0.5 * amplitude * phase.sin();
                    pcm[sample * 6 + 4] = 0.5 * amplitude * (phase + lead).sin();
                }
                last = renderer
                    .render(&metadata, &pcm, 6, 7, true)
                    .expect("render");
            }
            let out = channel_of(layout, JocSpeaker::TopFrontRight);
            power_of(&last, channels, out) / FRAME as f32
        };
        let full = amplitude * amplitude / 2.0;
        let quarter = std::f32::consts::FRAC_PI_2;
        // Configuration 3 with the surround copy a quarter cycle ahead:
        // the full object.
        let aligned = power(3, quarter);
        assert!((aligned / full - 1.0).abs() < 0.02, "aligned {aligned}");
        // The same downmix read as configuration 0 adds the two copies
        // in quadrature: half the power.
        let unaligned = power(0, quarter);
        assert!(
            (unaligned / full - 0.5).abs() < 0.02,
            "unaligned {unaligned}"
        );
        // Configuration 0 with in-phase copies is the full object, and
        // the direction of the rotation matters: a surround copy that
        // lags instead cancels under configuration 3.
        assert!((power(0, 0.0) / full - 1.0).abs() < 0.02);
        assert!(power(3, -quarter) / full < 1.0e-3);
    }

    /// One renderer fed frames whose object counts, OAMD programs and
    /// validity change from call to call, errors ignored (as a caller
    /// that never resets would): no panic, and whatever renders has the
    /// layout's shape.
    #[test]
    fn inconsistent_frame_sequences_never_break_the_renderer() {
        let pcm = program_frame(0, &[]);
        let mut state = 0x2545_f491_u32;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state as usize
        };
        for layout in [JocLayout::Stereo, JocLayout::Surround714] {
            let channels = usize::from(layout.channel_count());
            let mut renderer = JocRenderer::with_layout(layout);
            let mut rendered = 0;
            for round in 0..600 {
                let joc_objects = 1 + next() % 4;
                // The OAMD program may describe another object count.
                let oamd_objects = if next() % 3 == 0 {
                    1 + next() % 4
                } else {
                    joc_objects
                };
                let objects = vec![TestObject::at([20, 40, 3]); oamd_objects];
                let mut oamd = payload(
                    TestProgram::Dynamic {
                        lfe: next() % 2 == 0,
                    },
                    usize::from(next() % 2 == 0),
                    &objects,
                    (next() % 3) as u32,
                );
                if next() % 4 == 0 {
                    oamd = vec![0xff; 1 + next() % 5];
                }
                let routing: Vec<usize> = (0..joc_objects).collect();
                let mut metadata = routed_metadata((round % 7) as u16, &oamd, &routing);
                if next() % 9 == 0 {
                    // A JOC frame the matrix decoder rejects.
                    metadata.num_objects = (joc_objects + 1) as u8;
                }
                let result = match next() % 5 {
                    0 => renderer.render_held(&pcm, 6, 7, true, &[]),
                    _ => renderer.render(&metadata, &pcm, 6, 7, true),
                };
                if let Ok(samples) = result {
                    assert_eq!(samples.len(), FRAME * channels);
                    assert!(samples.iter().all(|sample| sample.is_finite()));
                    rendered += 1;
                }
            }
            assert!(rendered > 100, "{layout}: only {rendered} frames rendered");
        }
    }

    /// `render_stereo` is the stereo renderer's entry point only, and is
    /// the general entry point on a stereo renderer.
    #[test]
    fn stereo_only_entry_point_rejects_other_layouts() {
        let oamd = payload(
            TestProgram::Dynamic { lfe: true },
            1,
            &[TestObject::at([0, 0, 0])],
            0,
        );
        let metadata = routed_metadata(0, &oamd, &[0]);
        let pcm = program_frame(0, &[]);
        let mut renderer = JocRenderer::with_layout(JocLayout::Surround51);
        assert!(matches!(
            renderer.render_stereo(&metadata, &pcm, 6, 7, true),
            Err(JocRenderError::Invalid("JOC renderer layout"))
        ));
        let mut stereo = JocRenderer::default();
        let by_layout = JocRenderer::with_layout(JocLayout::Stereo)
            .render(&metadata, &pcm, 6, 7, true)
            .expect("render");
        assert_eq!(
            stereo.render_stereo(&metadata, &pcm, 6, 7, true),
            Ok(by_layout)
        );
    }

    /// Corrupted OAMD payloads (bit flips of valid dynamic and bed
    /// programs) either fail to parse or render to finite samples of
    /// the right shape, in every layout.
    #[test]
    fn corrupted_oamd_payloads_never_break_the_renderer() {
        let mut object = TestObject::at([40, 9, -7]);
        object.size = 19;
        object.zone_constraints = 3;
        let seeds = [
            payload(
                TestProgram::Dynamic { lfe: true },
                1,
                &[object, TestObject::at([3, 60, 15])],
                2,
            ),
            payload(
                TestProgram::Bed {
                    assignment: 0b11_1111_0110,
                    objects: 2,
                },
                14,
                &[object, TestObject::at([62, 0, 0])],
                1,
            ),
        ];
        let mut state = 0x9e37_79b9_u32;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state
        };
        let pcm = program_frame(0, &[]);
        let mut rendered = 0;
        for round in 0..160 {
            let mut bytes = seeds[round % seeds.len()].clone();
            for _ in 0..(round % 4) {
                let bit = next() as usize % (bytes.len() * 8);
                bytes[bit / 8] ^= 1 << (bit % 8);
            }
            let layout = JocLayout::ALL[round % JocLayout::ALL.len()];
            let channels = usize::from(layout.channel_count());
            for objects in [2_usize, 15] {
                let routing: Vec<usize> = (0..objects).map(|object| object % 5).collect();
                let mut renderer = JocRenderer::with_layout(layout);
                for sequence in 0..2 {
                    let metadata = routed_metadata(sequence, &bytes, &routing);
                    if let Ok(samples) = renderer.render(&metadata, &pcm, 6, 7, true) {
                        assert_eq!(samples.len(), FRAME * channels);
                        assert!(samples.iter().all(|sample| sample.is_finite()));
                        rendered += 1;
                    }
                }
            }
        }
        // The uncorrupted rounds alone render.
        assert!(rendered >= 80, "only {rendered} renders succeeded");
    }

    /// A channel program without objects is routed channel by channel.
    #[test]
    fn channel_bed_routing_places_coded_channels() {
        let renderer = JocRenderer::with_layout(JocLayout::Surround714);
        let layout = renderer.layout();
        let channels = usize::from(layout.channel_count());
        // One frame of 3/2 + LFE, value = channel index + 1.
        let pcm: Vec<f32> = (0..6).map(|channel| channel as f32 + 1.0).collect();
        let out = renderer.render_channel_bed(&pcm, 6, 7, true, &[]);
        assert_eq!(out.len(), channels);
        let at = |speaker| out[channel_of(layout, speaker)];
        assert_eq!(at(JocSpeaker::Left), 1.0);
        assert_eq!(at(JocSpeaker::Center), 2.0);
        assert_eq!(at(JocSpeaker::Right), 3.0);
        assert_eq!(at(JocSpeaker::LeftSurround), 4.0);
        assert_eq!(at(JocSpeaker::RightSurround), 5.0);
        assert_eq!(at(JocSpeaker::Lfe), 6.0);
        assert_eq!(at(JocSpeaker::LeftBack), 0.0);
        assert_eq!(at(JocSpeaker::TopFrontLeft), 0.0);

        // A 7.1 program (5.1 + Lrs/Rrs extension) fills the back pair.
        let pcm: Vec<f32> = (0..8).map(|channel| channel as f32 + 1.0).collect();
        let out = renderer.render_channel_bed(
            &pcm,
            8,
            7,
            true,
            &[
                ChannelLocation::LeftRearSurround,
                ChannelLocation::RightRearSurround,
            ],
        );
        assert_eq!(out[channel_of(layout, JocSpeaker::LeftBack)], 7.0);
        assert_eq!(out[channel_of(layout, JocSpeaker::RightBack)], 8.0);
        // On 5.1 the same back pair folds onto the surround pair.
        let small = JocRenderer::with_layout(JocLayout::Surround51);
        let out = small.render_channel_bed(
            &pcm,
            8,
            7,
            true,
            &[
                ChannelLocation::LeftRearSurround,
                ChannelLocation::RightRearSurround,
            ],
        );
        assert_eq!(
            out[channel_of(JocLayout::Surround51, JocSpeaker::LeftSurround)],
            4.0 + 7.0
        );

        // 3/1: the mono surround splits with equal power.
        let pcm = [0.0, 0.0, 0.0, 1.0];
        let out = small.render_channel_bed(&pcm, 4, 5, false, &[]);
        let half = std::f32::consts::FRAC_1_SQRT_2;
        let ls = out[channel_of(JocLayout::Surround51, JocSpeaker::LeftSurround)];
        let rs = out[channel_of(JocLayout::Surround51, JocSpeaker::RightSurround)];
        assert!((ls - half).abs() < 1.0e-6 && (rs - half).abs() < 1.0e-6);
        // Hostile shapes do not panic.
        assert!(small.render_channel_bed(&[], 0, 7, true, &[]).is_empty());
        let _ = small.render_channel_bed(&[1.0; 7], 3, 7, true, &[]);
        let _ = small.render_channel_bed(&[1.0; 40], 20, 0, false, &[]);
    }
}
