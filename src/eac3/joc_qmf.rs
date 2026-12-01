//! Complex 64-band quadrature mirror filter bank from ETSI TS 103 420,
//! clauses 7.2 through 7.4.

// Modulation indices are bounded by the fixed 64/128-point transforms. The
// final f64-to-f32 conversion intentionally stores single-precision DSP tables.
#![allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]

use std::{f64::consts::PI, sync::OnceLock};

use super::joc_qmf_table::QMF_WINDOW;

pub(super) const QMF_SUBBANDS: usize = 64;
pub(super) const QMF_TIMESLOTS_PER_EAC3_FRAME: usize = 24;
/// Integer delay of the analysis/synthesis pair. Keep metadata and
/// bypassed channels on the same timeline as reconstructed objects.
pub(super) const QMF_RECONSTRUCTION_DELAY: usize = 577;
const QMF_FILTER_LENGTH: usize = 640;
const QMF_MODULATION_SIZE: usize = QMF_SUBBANDS * 2;
const QMF_SYNTHESIS_STATE_LENGTH: usize = QMF_FILTER_LENGTH * 2;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Complex32 {
    pub(super) re: f32,
    pub(super) im: f32,
}

/// Length of the complex FFT both modulations reduce to.
const FFT_SIZE: usize = QMF_SUBBANDS;
const FFT_STAGES: usize = 6;

/// Rotations of the fast modulation, split into real and imaginary
/// parts.
struct ModulationTables {
    /// `e^{-2πi n / 64}` for the butterflies, `n` in `0..32`.
    fft_cos: [f32; FFT_SIZE / 2],
    fft_sin: [f32; FFT_SIZE / 2],
    /// Bit-reversed index of every FFT input.
    bit_reverse: [usize; FFT_SIZE],
    /// `e^{iπ j / 128}`: the half-bin shift of the folded input.
    shift_cos: [f32; FFT_SIZE],
    shift_sin: [f32; FFT_SIZE],
    /// `e^{-iπ (k + ½) / 128}`: the analysis phase of subband `k`.
    analysis_cos: [f32; QMF_SUBBANDS],
    analysis_sin: [f32; QMF_SUBBANDS],
    /// `e^{-iπ (k + ½) · 127.5 / 64} / 64`: the synthesis phase and
    /// scale of subband `k`.
    synthesis_cos: [f32; QMF_SUBBANDS],
    synthesis_sin: [f32; QMF_SUBBANDS],
}

fn modulation_tables() -> &'static ModulationTables {
    static TABLES: OnceLock<ModulationTables> = OnceLock::new();
    TABLES.get_or_init(|| {
        let n = QMF_SUBBANDS as f64;
        let mut tables = ModulationTables {
            fft_cos: [0.0; FFT_SIZE / 2],
            fft_sin: [0.0; FFT_SIZE / 2],
            bit_reverse: [0; FFT_SIZE],
            shift_cos: [0.0; FFT_SIZE],
            shift_sin: [0.0; FFT_SIZE],
            analysis_cos: [0.0; QMF_SUBBANDS],
            analysis_sin: [0.0; QMF_SUBBANDS],
            synthesis_cos: [0.0; QMF_SUBBANDS],
            synthesis_sin: [0.0; QMF_SUBBANDS],
        };
        for index in 0..FFT_SIZE / 2 {
            let phase = -2.0 * PI * index as f64 / n;
            tables.fft_cos[index] = phase.cos() as f32;
            tables.fft_sin[index] = phase.sin() as f32;
        }
        for index in 0..FFT_SIZE {
            tables.bit_reverse[index] = index.reverse_bits() >> (usize::BITS as usize - FFT_STAGES);
            let shift = PI * index as f64 / (2.0 * n);
            tables.shift_cos[index] = shift.cos() as f32;
            tables.shift_sin[index] = shift.sin() as f32;
            let centre = index as f64 + 0.5;
            let analysis = -PI * centre / (2.0 * n);
            tables.analysis_cos[index] = analysis.cos() as f32;
            tables.analysis_sin[index] = analysis.sin() as f32;
            let synthesis = -PI * centre * (2.0 * n - 0.5) / n;
            tables.synthesis_cos[index] = (synthesis.cos() / n) as f32;
            tables.synthesis_sin[index] = (synthesis.sin() / n) as f32;
        }
        tables
    })
}

/// In-place 64-point complex DFT with the negative exponent
/// (`X[n] = Σ x[j] e^{-2πi n j / 64}`), unnormalised.
fn fft_64(tables: &ModulationTables, re: &mut [f32; FFT_SIZE], im: &mut [f32; FFT_SIZE]) {
    for (index, &reversed) in tables.bit_reverse.iter().enumerate() {
        if index < reversed {
            re.swap(index, reversed);
            im.swap(index, reversed);
        }
    }
    let mut half = 1;
    while half < FFT_SIZE {
        let stride = FFT_SIZE / (2 * half);
        for start in (0..FFT_SIZE).step_by(2 * half) {
            for offset in 0..half {
                let (cos, sin) = (
                    tables.fft_cos[offset * stride],
                    tables.fft_sin[offset * stride],
                );
                let (low, high) = (start + offset, start + offset + half);
                let rotated_re = re[high] * cos - im[high] * sin;
                let rotated_im = re[high] * sin + im[high] * cos;
                re[high] = re[low] - rotated_re;
                im[high] = im[low] - rotated_im;
                re[low] += rotated_re;
                im[low] += rotated_im;
            }
        }
        half *= 2;
    }
}

/// Time slots a filter state slides through its buffer before the live
/// part is moved back to the buffer's end.
const SLIDE_SLOTS: usize = 24;

#[derive(Clone)]
pub(super) struct QmfAnalysis {
    /// The 640-sample state `qana_filt` (newest sample first) lives at
    /// `start..start + 640`; it slides towards the buffer's start by 64
    /// samples per time slot.
    buffer: Vec<f32>,
    start: usize,
}

impl Default for QmfAnalysis {
    fn default() -> Self {
        let slack = SLIDE_SLOTS * QMF_SUBBANDS;
        Self {
            buffer: vec![0.0; QMF_FILTER_LENGTH + slack],
            start: slack,
        }
    }
}

impl QmfAnalysis {
    /// Transform 64 consecutive time-domain samples into one complex QMF
    /// timeslot (clause 7.2). Input order is chronological.
    ///
    /// The modulation `Q[k] = Σ_j u[j] e^{iπ (k + ½)(j − ½) / 64}` over
    /// the 128 folded samples is evaluated with one 64-point complex
    /// FFT. Splitting `j` into `j` and `j + 64` gives
    /// `Q[k] = c_k Σ_{j<64} (u[j] ± i·u[j+64]) e^{iπ (k + ½) j / 64}`
    /// with `c_k = e^{-iπ (k + ½) / 128}`, the sign following the
    /// parity of `k`. With `y[j] = (u[j] + i·u[j+64]) e^{iπ j / 128}`
    /// and `Y[n] = Σ_j y[j] e^{2πi n j / 64}`, the even subbands are
    /// `Q[2n] = c_k Y[n]` and the odd ones `Q[k] = c_k conj(Y[(127 − k) / 2])`.
    pub(super) fn process(&mut self, pcm: &[f32; QMF_SUBBANDS]) -> [Complex32; QMF_SUBBANDS] {
        // Pseudocodes 8 and 9: shift 64 samples out, the new ones in.
        if self.start == 0 {
            let slack = SLIDE_SLOTS * QMF_SUBBANDS;
            self.buffer
                .copy_within(..QMF_FILTER_LENGTH - QMF_SUBBANDS, slack + QMF_SUBBANDS);
            self.start = slack + QMF_SUBBANDS;
        }
        self.start -= QMF_SUBBANDS;
        let state = &mut self.buffer[self.start..self.start + QMF_FILTER_LENGTH];
        for (destination, sample) in state[..QMF_SUBBANDS].iter_mut().zip(pcm.iter().rev()) {
            *destination = *sample;
        }

        let mut folded = [0.0_f32; QMF_MODULATION_SIZE];
        for (state, window) in state
            .as_chunks::<QMF_MODULATION_SIZE>()
            .0
            .iter()
            .zip(QMF_WINDOW.as_chunks::<QMF_MODULATION_SIZE>().0)
        {
            for ((value, &state), &window) in folded.iter_mut().zip(state).zip(window) {
                *value += state * window;
            }
        }

        let tables = modulation_tables();
        // The FFT has the negative exponent: transform the conjugate and
        // conjugate the result.
        let mut re = [0.0_f32; FFT_SIZE];
        let mut im = [0.0_f32; FFT_SIZE];
        for index in 0..FFT_SIZE {
            let (first, second) = (folded[index], folded[index + FFT_SIZE]);
            let (cos, sin) = (tables.shift_cos[index], tables.shift_sin[index]);
            re[index] = first * cos - second * sin;
            im[index] = -(first * sin + second * cos);
        }
        fft_64(tables, &mut re, &mut im);
        let mut output = [Complex32::default(); QMF_SUBBANDS];
        for (subband, value) in output.iter_mut().enumerate() {
            // `Y[n] = re[n] − i·im[n]`.
            let (y_re, y_im) = if subband % 2 == 0 {
                (re[subband / 2], -im[subband / 2])
            } else {
                let index = (QMF_MODULATION_SIZE - 1 - subband) / 2;
                (re[index], im[index])
            };
            let (cos, sin) = (tables.analysis_cos[subband], tables.analysis_sin[subband]);
            *value = Complex32 {
                re: y_re * cos - y_im * sin,
                im: y_re * sin + y_im * cos,
            };
        }
        output
    }
}

#[derive(Clone)]
pub(super) struct QmfSynthesis {
    /// The 1280-sample state `qsyn_filt` lives at `start..start + 1280`;
    /// it slides towards the buffer's start by 128 samples per slot.
    buffer: Vec<f32>,
    start: usize,
    /// No non-zero sample has entered the state since it was cleared.
    silent: bool,
}

impl Default for QmfSynthesis {
    fn default() -> Self {
        let slack = SLIDE_SLOTS * QMF_MODULATION_SIZE;
        Self {
            buffer: vec![0.0; QMF_SYNTHESIS_STATE_LENGTH + slack],
            start: slack,
            silent: true,
        }
    }
}

impl QmfSynthesis {
    pub(super) fn is_silent(&self) -> bool {
        self.silent
            || self
                .state()
                .iter()
                .all(|sample| sample.abs() <= f32::EPSILON)
    }

    fn state(&self) -> &[f32] {
        &self.buffer[self.start..self.start + QMF_SYNTHESIS_STATE_LENGTH]
    }

    /// Transform one complex QMF timeslot into 64 chronological PCM
    /// samples (clause 7.3).
    ///
    /// The matrix is the one of the equation above pseudocode 14,
    /// `N[j][k] = e^{iπ (k + ½)(j − 2n + ½) / n} / n`; the expanded
    /// exponent inside pseudocode 14 disagrees with it, and only the
    /// equation composes with the analysis matrix into a reconstructing
    /// bank.
    ///
    /// The modulation `q[j] = Re Σ_k P[k] e^{iπ (k + ½) j / 64}` with
    /// `P[k] = Q[k] e^{-iπ (k + ½) · 127.5 / 64} / 64` is the inverse of
    /// the analysis reduction: with `Y[n] = conj(P[2n])` for `n < 32`
    /// and `Y[n] = P[127 − 2n]` for `n ≥ 32`, and
    /// `z[j] = e^{-iπ j / 128} Σ_n Y[n] e^{-2πi n j / 64}`, the 128 new
    /// state samples are `q[j] = Re z[j]` and `q[j + 64] = Im z[j]`.
    pub(super) fn process(&mut self, qmf: &[Complex32; QMF_SUBBANDS]) -> [f32; QMF_SUBBANDS] {
        // Pseudocode 13: shift 128 samples out.
        if self.start == 0 {
            let slack = SLIDE_SLOTS * QMF_MODULATION_SIZE;
            self.buffer.copy_within(
                ..QMF_SYNTHESIS_STATE_LENGTH - QMF_MODULATION_SIZE,
                slack + QMF_MODULATION_SIZE,
            );
            self.start = slack + QMF_MODULATION_SIZE;
        }
        self.start -= QMF_MODULATION_SIZE;

        let tables = modulation_tables();
        let mut re = [0.0_f32; FFT_SIZE];
        let mut im = [0.0_f32; FFT_SIZE];
        for (subband, value) in qmf.iter().enumerate() {
            let (cos, sin) = (tables.synthesis_cos[subband], tables.synthesis_sin[subband]);
            let p_re = value.re * cos - value.im * sin;
            let p_im = value.re * sin + value.im * cos;
            if subband % 2 == 0 {
                re[subband / 2] = p_re;
                im[subband / 2] = -p_im;
            } else {
                let index = (QMF_MODULATION_SIZE - 1 - subband) / 2;
                re[index] = p_re;
                im[index] = p_im;
            }
        }
        fft_64(tables, &mut re, &mut im);
        let mut modulated = [0.0_f32; QMF_MODULATION_SIZE];
        for index in 0..FFT_SIZE {
            // Multiply by `e^{-iπ j / 128}`.
            let (cos, sin) = (tables.shift_cos[index], tables.shift_sin[index]);
            modulated[index] = re[index] * cos + im[index] * sin;
            modulated[index + FFT_SIZE] = im[index] * cos - re[index] * sin;
        }
        let state = &mut self.buffer[self.start..self.start + QMF_SYNTHESIS_STATE_LENGTH];
        state[..QMF_MODULATION_SIZE].copy_from_slice(&modulated);
        self.silent = false;

        // Pseudocodes 15 to 17.
        let mut output = [0.0_f32; QMF_SUBBANDS];
        for tap_group in 0..QMF_FILTER_LENGTH / QMF_MODULATION_SIZE {
            let first_window = &QMF_WINDOW[tap_group * QMF_MODULATION_SIZE..][..QMF_SUBBANDS];
            let second_window =
                &QMF_WINDOW[tap_group * QMF_MODULATION_SIZE + QMF_SUBBANDS..][..QMF_SUBBANDS];
            let first_state = &state[tap_group * QMF_SUBBANDS * 4..][..QMF_SUBBANDS];
            let second_state =
                &state[tap_group * QMF_SUBBANDS * 4 + QMF_SUBBANDS * 3..][..QMF_SUBBANDS];
            for ((((value, &state_a), &window_a), &state_b), &window_b) in output
                .iter_mut()
                .zip(first_state)
                .zip(first_window)
                .zip(second_state)
                .zip(second_window)
            {
                *value += state_a * window_a + state_b * window_b;
            }
        }
        output
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Clause 7.2 step 5 as written: `Q = M·u`.
    fn direct_analysis(u: &[f64; QMF_MODULATION_SIZE]) -> Vec<(f64, f64)> {
        (0..QMF_SUBBANDS)
            .map(|subband| {
                let (mut re, mut im) = (0.0, 0.0);
                for (index, &value) in u.iter().enumerate() {
                    let phase =
                        PI * (subband as f64 + 0.5) * (index as f64 - 0.5) / QMF_SUBBANDS as f64;
                    re += value * phase.cos();
                    im += value * phase.sin();
                }
                (re, im)
            })
            .collect()
    }

    /// Clause 7.3 step 2 as written: the real part of `N·Q`, with the
    /// matrix of the equation above pseudocode 14.
    fn direct_synthesis(q: &[(f64, f64)]) -> Vec<f64> {
        (0..QMF_MODULATION_SIZE)
            .map(|index| {
                let mut value = 0.0;
                for (subband, &(re, im)) in q.iter().enumerate() {
                    let phase = PI
                        * (subband as f64 + 0.5)
                        * (index as f64 - 2.0 * QMF_SUBBANDS as f64 + 0.5)
                        / QMF_SUBBANDS as f64;
                    value += (re * phase.cos() - im * phase.sin()) / QMF_SUBBANDS as f64;
                }
                value
            })
            .collect()
    }

    /// The FFT-based modulations are the matrix products of clauses 7.2
    /// and 7.3 to single-precision rounding.
    #[test]
    fn fast_modulation_equals_the_matrix_products() {
        let mut seed = 0x1234_abcd_u32;
        let mut noise = move || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1 << 23) as f32 - 1.0
        };
        // Analysis: feed 64 new samples into an empty state. The folded
        // vector is then the window times the reversed input in its
        // first 64 entries.
        let mut pcm = [0.0_f32; QMF_SUBBANDS];
        for value in &mut pcm {
            *value = noise();
        }
        let mut analysis = QmfAnalysis::default();
        let fast = analysis.process(&pcm);
        let mut folded = [0.0_f64; QMF_MODULATION_SIZE];
        for index in 0..QMF_SUBBANDS {
            folded[index] = f64::from(pcm[QMF_SUBBANDS - 1 - index]) * f64::from(QMF_WINDOW[index]);
        }
        for (subband, &(re, im)) in direct_analysis(&folded).iter().enumerate() {
            assert!(
                (f64::from(fast[subband].re) - re).abs() < 2.0e-6
                    && (f64::from(fast[subband].im) - im).abs() < 2.0e-6,
                "analysis subband {subband}: {:?} vs ({re}, {im})",
                fast[subband]
            );
        }

        // Synthesis: one timeslot into an empty state; the state's first
        // 128 samples are the modulation output.
        let mut bands = [Complex32::default(); QMF_SUBBANDS];
        for value in &mut bands {
            *value = Complex32 {
                re: noise(),
                im: noise(),
            };
        }
        let mut synthesis = QmfSynthesis::default();
        let _ = synthesis.process(&bands);
        let wide: Vec<(f64, f64)> = bands
            .iter()
            .map(|value| (f64::from(value.re), f64::from(value.im)))
            .collect();
        for (index, &want) in direct_synthesis(&wide).iter().enumerate() {
            assert!(
                (f64::from(synthesis.state()[index]) - want).abs() < 2.0e-6,
                "synthesis sample {index}: {} vs {want}",
                synthesis.state()[index]
            );
        }
    }

    #[test]
    fn analysis_and_synthesis_are_a_near_perfect_delayed_round_trip() {
        const BLOCKS: usize = 96;
        let mut seed = 0x5eed_1234_u32;
        let mut input = Vec::with_capacity(BLOCKS * QMF_SUBBANDS);
        for _ in 0..input.capacity() {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let signed_seed = i32::from_ne_bytes(seed.to_ne_bytes());
            input.push((signed_seed as f32 / i32::MAX as f32) * 0.25);
        }

        let mut analysis = QmfAnalysis::default();
        let mut synthesis = QmfSynthesis::default();
        let mut output = Vec::with_capacity(input.len());
        for pcm in input.as_chunks::<QMF_SUBBANDS>().0 {
            output.extend(synthesis.process(&analysis.process(pcm)));
        }

        let mut best = (0_usize, f64::NEG_INFINITY, 0.0_f64);
        for delay in 0..=QMF_SYNTHESIS_STATE_LENGTH {
            let source = &input[..input.len() - delay];
            let decoded = &output[delay..];
            let dot: f64 = source
                .iter()
                .zip(decoded)
                .map(|(&left, &right)| f64::from(left) * f64::from(right))
                .sum();
            let source_energy: f64 = source.iter().map(|&sample| f64::from(sample).powi(2)).sum();
            let decoded_energy: f64 = decoded
                .iter()
                .map(|&sample| f64::from(sample).powi(2))
                .sum();
            let correlation = dot.abs() / (source_energy * decoded_energy).sqrt();
            if correlation > best.1 {
                best = (delay, correlation, dot / source_energy);
            }
        }

        assert!(
            best.1 > 0.999,
            "QMF round-trip correlation is too low: delay={}, correlation={}, gain={}",
            best.0,
            best.1,
            best.2,
        );
        assert_eq!(best.0, QMF_RECONSTRUCTION_DELAY);
        assert!(
            (best.2.abs() - 1.0).abs() < 0.01,
            "QMF round-trip gain is not unity: delay={}, correlation={}, gain={}",
            best.0,
            best.1,
            best.2,
        );
    }

    /// Multiplying every subband sample by −i delays the real signal by
    /// a quarter cycle (the operation the renderer uses to re-align a
    /// phase-shifted surround pair) — exactly enough above the lowest
    /// subband, approximately inside it.
    #[test]
    fn rotating_the_subband_samples_shifts_the_phase_by_a_quarter_cycle() {
        const BLOCKS: usize = 80;
        for (frequency, tolerance) in [(1000.0_f64, 0.01), (5321.0, 0.01), (120.0, 0.35)] {
            let mut analysis = QmfAnalysis::default();
            let mut synthesis = QmfSynthesis::default();
            let mut output = Vec::with_capacity(BLOCKS * QMF_SUBBANDS);
            for block in 0..BLOCKS {
                let mut pcm = [0.0_f32; QMF_SUBBANDS];
                for (index, value) in pcm.iter_mut().enumerate() {
                    let time = (block * QMF_SUBBANDS + index) as f64;
                    *value = (2.0 * PI * frequency * time / 48_000.0).sin() as f32;
                }
                let mut bands = analysis.process(&pcm);
                for value in &mut bands {
                    *value = Complex32 {
                        re: value.im,
                        im: -value.re,
                    };
                }
                output.extend(synthesis.process(&bands));
            }
            // Past the start-up: the input delayed by the filter-bank
            // pair and shifted by −90° is −cos.
            let mut error = 0.0_f64;
            let mut power = 0.0_f64;
            for (time, &value) in output.iter().enumerate().skip(2000) {
                let phase =
                    2.0 * PI * frequency * (time - QMF_RECONSTRUCTION_DELAY) as f64 / 48_000.0;
                let want = -phase.cos();
                error += (f64::from(value) - want).powi(2);
                power += want * want;
            }
            assert!(
                error / power < tolerance,
                "{frequency} Hz: relative error {}",
                error / power
            );
        }
    }
}
