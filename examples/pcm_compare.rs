//! Compare two raw interleaved 32-bit float PCM files channel by
//! channel: best alignment, gain, correlation and signal-to-difference
//! ratio over the whole file, then the frames (1536 samples) where the
//! two differ most.
//!
//! `cargo run --release --example pcm_compare -- <a.f32> <b.f32> <channels> [worst-frames]`
//!
//! Typical use: `a` from `decode_pcm`, `b` from a black-box decoder
//! (`ffmpeg -i in.ec3 -f f32le -c:a pcm_f32le b.f32`).

fn load(path: &str) -> Vec<f32> {
    std::fs::read(path)
        .expect("read")
        .as_chunks::<4>()
        .0
        .iter()
        .map(|bytes| f32::from_le_bytes(*bytes))
        .collect()
}

fn channel(data: &[f32], channels: usize, index: usize) -> Vec<f64> {
    data.chunks_exact(channels)
        .map(|frame| f64::from(frame[index]))
        .collect()
}

/// (signal power of `b`, difference power) of `a[lag..]` against `b`.
fn difference(a: &[f64], b: &[f64], lag: isize) -> (f64, f64, f64, f64, usize) {
    let (mut signal, mut noise, mut dot, mut power_a) = (0.0, 0.0, 0.0, 0.0);
    let mut count = 0;
    for (index, &reference) in b.iter().enumerate() {
        let shifted = index as isize + lag;
        if shifted < 0 || shifted as usize >= a.len() {
            continue;
        }
        let value = a[shifted as usize];
        signal += reference * reference;
        power_a += value * value;
        dot += value * reference;
        noise += (value - reference) * (value - reference);
        count += 1;
    }
    (signal, noise, dot, power_a, count)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 3 {
        eprintln!("usage: pcm_compare <a.f32> <b.f32> <channels> [worst-frames]");
        std::process::exit(2);
    }
    let channels: usize = args[2].parse().expect("channels");
    let worst: usize = args.get(3).map_or(8, |n| n.parse().expect("count"));
    let (a, b) = (load(&args[0]), load(&args[1]));
    println!(
        "a: {} sample frames, b: {} sample frames",
        a.len() / channels,
        b.len() / channels
    );
    for index in 0..channels {
        let (ca, cb) = (channel(&a, channels, index), channel(&b, channels, index));
        // Lag search over the loudest stretch of the reference (a quiet
        // lead-in carries only decoder-private dither).
        const PROBE: usize = 32_768;
        let mut loudest = (0_usize, -1.0_f64);
        for (number, block) in cb.chunks(PROBE).enumerate() {
            let energy: f64 = block.iter().map(|v| v * v).sum();
            if energy > loudest.1 {
                loudest = (number * PROBE, energy);
            }
        }
        let probe = &cb[loudest.0..(loudest.0 + PROBE).min(cb.len())];
        let mut best = (0_isize, f64::INFINITY);
        for lag in -2048_isize..=2048 {
            let mut noise = 0.0;
            for (index, &reference) in probe.iter().enumerate() {
                let shifted = (loudest.0 + index) as isize + lag;
                let value = if shifted < 0 || shifted as usize >= ca.len() {
                    0.0
                } else {
                    ca[shifted as usize]
                };
                noise += (value - reference) * (value - reference);
            }
            if noise < best.1 {
                best = (lag, noise);
            }
        }
        let lag = best.0;
        let (signal, noise, dot, power_a, count) = difference(&ca, &cb, lag);
        let snr = if noise > 0.0 {
            10.0 * (signal / noise).log10()
        } else {
            f64::INFINITY
        };
        let correlation = if signal > 0.0 && power_a > 0.0 {
            dot / (signal * power_a).sqrt()
        } else {
            f64::NAN
        };
        let gain_db = if signal > 0.0 && power_a > 0.0 {
            10.0 * (power_a / signal).log10()
        } else {
            f64::NAN
        };
        println!(
            "ch {index}: lag {lag:+} level b {:.1} dBFS, a-b gain {gain_db:+.3} dB, correlation {correlation:.6}, SNR {snr:.1} dB over {count} samples",
            10.0 * (signal / count.max(1) as f64).log10()
        );
        // Per-frame signal-to-difference ratio.
        let mut frames = Vec::new();
        for (number, reference) in cb.chunks(1536).enumerate() {
            let start = number as isize * 1536 + lag;
            if start < 0 || start as usize + reference.len() > ca.len() {
                continue;
            }
            let ours = &ca[start as usize..start as usize + reference.len()];
            let signal: f64 = reference.iter().map(|v| v * v).sum();
            let noise: f64 = ours
                .iter()
                .zip(reference)
                .map(|(x, y)| (x - y) * (x - y))
                .sum();
            frames.push((number, signal, noise));
        }
        // Rank by absolute difference power: a loud difference matters
        // whatever the frame's own level.
        frames.sort_by(|x, y| y.2.partial_cmp(&x.2).unwrap_or(std::cmp::Ordering::Equal));
        let below = |floor: f64| {
            frames
                .iter()
                .filter(|(_, signal, noise)| {
                    *noise > 0.0
                        && 10.0 * (signal / noise).log10() < floor
                        && *signal / 1536.0 > 1e-8
                })
                .count()
        };
        println!(
            "      frames below 60 / 40 / 20 dB SNR (level > -80 dBFS): {} / {} / {} of {}",
            below(60.0),
            below(40.0),
            below(20.0),
            frames.len()
        );
        for (number, signal, noise) in frames.iter().take(worst) {
            println!(
                "      frame {number:5}: signal {:7.1} dBFS, difference {:7.1} dBFS",
                10.0 * (signal / 1536.0).max(1e-30).log10(),
                10.0 * (noise / 1536.0).max(1e-30).log10()
            );
        }
    }
}
