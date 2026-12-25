//! The syncframe of issue #21 (768 bytes, 2/0, 48 kHz, 192 kb/s) and
//! channels that block-switch independently.
//!
//! The frame turns coupling off in block 2 and on again in block 4, and
//! in block 2 the left channel alone is block-switched (`blksw = [1,
//! 0]`). `issue21_frame_ffmpeg.f32` is what the ffmpeg binary (9.0.1,
//! run as an opaque process: `ffmpeg -f ac3 -i frame.ac3 -f f32le`)
//! decodes it to. This decoder agrees with it everywhere except the
//! right channel of block 2 — and there the reference output is this
//! decoder's with one substitution: the overlap tail added to the
//! right channel is the *left* channel's. §7.9.4 overlaps each channel
//! with its own delay buffer, so that block is pinned to the
//! substitution rather than to the reference as it stands.
//!
//! The same behaviour is isolated on streams from the in-tree encoder
//! by flipping one channel's `blksw` bit: no bit of the other channel
//! changes, so its decode must not change either.

use std::process::Command;

use oxideav_ac3::{audblk, bsi, syncinfo};
use oxideav_core::{AudioFrame, CodecId, CodecParameters, Error, Frame, SampleFormat};

const BLOCK: usize = 256;
const BLOCKS: usize = 6;

const FRAME: &[u8] = include_bytes!("fixtures/issue21_frame.ac3");
const REFERENCE: &[u8] = include_bytes!("fixtures/issue21_frame_ffmpeg.f32");

fn f32s(bytes: &[u8]) -> Vec<f32> {
    bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|b| f32::from_le_bytes(*b))
        .collect()
}

/// Decode stereo syncframes with one decoder state.
fn decode(frames: &[Vec<u8>]) -> Vec<f32> {
    let mut state = audblk::Ac3State::new();
    let mut pcm = Vec::new();
    for f in frames {
        let si = syncinfo::parse(f).expect("syncinfo");
        let b = bsi::parse(&f[5..]).expect("bsi");
        assert_eq!(b.nchans, 2);
        let mut out = vec![0f32; BLOCK * BLOCKS * 2];
        let _ = audblk::decode_frame(&mut state, &si, &b, f, &mut out);
        pcm.extend_from_slice(&out);
    }
    pcm
}

fn side_info(f: &[u8]) -> [audblk::AudBlkSideInfo; BLOCKS] {
    let si = syncinfo::parse(f).unwrap();
    let b = bsi::parse(&f[5..]).unwrap();
    audblk::parse_frame_side_info(&si, &b, f).unwrap()
}

/// One channel of one block (blocks counted from the stream start).
fn block(pcm: &[f32], blk: usize, ch: usize) -> Vec<f32> {
    (0..BLOCK)
        .map(|n| pcm[(blk * BLOCK + n) * 2 + ch])
        .collect()
}

fn snr_db(reference: &[f32], test: &[f32]) -> f64 {
    let (mut sig, mut err) = (0f64, 0f64);
    for (r, t) in reference.iter().zip(test) {
        sig += f64::from(*r).powi(2);
        err += (f64::from(*r) - f64::from(*t)).powi(2);
    }
    10.0 * (sig / err.max(1e-30)).log10()
}

/// The overlap tails (both channels) that block `blk` of the last frame
/// of `frames` is added to: the frame is cut short until that block is
/// the first one lost, and a lost block plays out exactly the tail.
fn overlap_tails(frames: &[Vec<u8>], blk: usize) -> [Vec<f32>; 2] {
    let full = decode(frames);
    let at = (frames.len() - 1) * BLOCKS + blk;
    let (head, last) = frames.split_at(frames.len() - 1);
    for len in (16..last[0].len()).rev() {
        let mut cut = head.to_vec();
        cut.push(last[0][..len].to_vec());
        let pcm = decode(&cut);
        let before_ok =
            blk == 0 || (0..2).all(|ch| block(&pcm, at - 1, ch) == block(&full, at - 1, ch));
        let after_silent =
            blk + 1 == BLOCKS || (0..2).all(|ch| block(&pcm, at + 1, ch).iter().all(|v| *v == 0.0));
        let lost = (0..2).any(|ch| block(&pcm, at, ch) != block(&full, at, ch));
        if before_ok && after_silent && lost {
            return [block(&pcm, at, 0), block(&pcm, at, 1)];
        }
    }
    panic!("no truncation loses block {blk} first");
}

/// The right channel of block `at` with the left channel's overlap tail
/// in place of its own.
fn right_with_left_tail(pcm: &[f32], at: usize, tails: &[Vec<f32>; 2]) -> Vec<f32> {
    block(pcm, at, 1)
        .iter()
        .zip(tails[1].iter().zip(&tails[0]))
        .map(|(v, (own, left))| v - own + left)
        .collect()
}

#[test]
fn issue21_frame_syntax() {
    let side = side_info(FRAME);
    let strategy: Vec<(bool, bool)> = side.iter().map(|s| (s.cplstre, s.cplinu)).collect();
    assert_eq!(
        strategy,
        [
            (true, true),
            (false, false),
            (true, false),
            (false, false),
            (true, true),
            (false, false)
        ]
    );
    assert_eq!(side[2].blksw[..2], [true, false]);
    assert_eq!(side[2].dithflag[..2], [false, true]);
    assert_eq!(side[2].chexpstr[..2], [3, 3]);
    assert_eq!(side[2].chbwcod[..2], [48, 48]);
    assert_eq!(side[3].chbwcod[..2], [48, 48]);
    assert_eq!((side[4].cplbegf, side[4].cplendf), (6, 12));
    for (blk, s) in side.iter().enumerate() {
        assert_eq!(s.blksw[..2] == [false, false], blk != 2, "block {blk}");
    }
}

/// Decoded alone, as in the report: no burst, and each block within the
/// dither of the reference decode (zero-bit mantissas are noise private
/// to a decoder, §7.3.4; the one block of one channel without any
/// matches to 95 dB).
#[test]
fn issue21_frame_matches_the_reference_decode() {
    let reference = f32s(REFERENCE);
    assert_eq!(reference.len(), BLOCK * BLOCKS * 2);
    let ours = decode(&[FRAME.to_vec()]);
    let peak = ours.iter().fold(0f32, |m, v| m.max(v.abs()));
    let ref_peak = reference.iter().fold(0f32, |m, v| m.max(v.abs()));
    assert!(
        (peak - ref_peak).abs() < 0.005,
        "peak {peak}, reference {ref_peak}"
    );
    assert!(peak < 0.2);
    for ch in 0..2 {
        for blk in 0..BLOCKS {
            if (ch, blk) == (1, 2) {
                continue;
            }
            // Left channel, block 3: long block, dither off, coded alone.
            let floor = if (ch, blk) == (0, 3) { 90.0 } else { 25.0 };
            let snr = snr_db(&block(&reference, blk, ch), &block(&ours, blk, ch));
            assert!(snr > floor, "ch {ch} block {blk}: {snr:.1} dB");
        }
    }
    // Block 2, right channel: the reference added the left channel's
    // overlap tail to it.
    let as_is = snr_db(&block(&reference, 2, 1), &block(&ours, 2, 1));
    let tails = overlap_tails(&[FRAME.to_vec()], 2);
    assert!(
        snr_db(&tails[0], &tails[1]) < 3.0,
        "the two tails are alike"
    );
    let substituted = right_with_left_tail(&ours, 2, &tails);
    let snr = snr_db(&block(&reference, 2, 1), &substituted);
    eprintln!("right channel, block 2: {as_is:.1} dB as decoded, {snr:.1} dB with the left tail");
    assert!(
        snr > 25.0,
        "block 2 right, left tail substituted: {snr:.1} dB"
    );
}

/// Stereo stream from the in-tree encoder: a click train on the left,
/// two tones on the right.
fn encode(options: &[(&str, &str)]) -> Vec<Vec<u8>> {
    let rate = 48_000u32;
    let mut params = CodecParameters::audio(CodecId::new(oxideav_ac3::CODEC_ID_STR));
    params.sample_rate = Some(rate);
    params.channels = Some(2);
    params.sample_format = Some(SampleFormat::S16);
    params.bit_rate = Some(256_000);
    for (key, value) in options {
        params.options.insert(key.to_string(), value.to_string());
    }
    let mut enc = oxideav_ac3::encoder::make_encoder(&params).expect("make_encoder");
    let n = BLOCK * BLOCKS * 12;
    let mut s16 = Vec::with_capacity(n * 4);
    for i in 0..n {
        let t = i as f32 / rate as f32;
        let tone = |f: f32| (std::f32::consts::TAU * f * t).sin();
        let l = if (2500..2530).contains(&(i % 5000)) {
            if i % 2 == 0 { 0.8 } else { -0.8 }
        } else {
            0.05 * tone(300.0)
        };
        let r = 0.3 * tone(1000.0) + 0.2 * tone(3300.0);
        for v in [l, r] {
            s16.extend_from_slice(&((v * 32767.0) as i16).to_le_bytes());
        }
    }
    enc.send_frame(&Frame::Audio(AudioFrame {
        samples: n as u32,
        pts: Some(0),
        data: vec![s16],
    }))
    .expect("send_frame");
    enc.flush().expect("flush");
    let mut out = Vec::new();
    loop {
        match enc.receive_packet() {
            Ok(pkt) => out.push(pkt.data),
            Err(Error::NeedMore) | Err(Error::Eof) => break,
            Err(e) => panic!("receive_packet: {e:?}"),
        }
    }
    out
}

/// `frame` with `blksw[ch]` of block `blk` inverted and nothing else
/// changed: the one bit whose flip yields exactly that side information.
fn flip_blksw(frame: &[u8], blk: usize, ch: usize) -> Vec<u8> {
    let mut want = side_info(frame);
    want[blk].blksw[ch] = !want[blk].blksw[ch];
    let audio = 40 + bsi::parse(&frame[5..]).unwrap().bits_consumed as usize;
    for bit in audio..(frame.len() - 2) * 8 {
        let mut flipped = frame.to_vec();
        flipped[bit / 8] ^= 0x80 >> (bit % 8);
        if side_info(&flipped) == want {
            return flipped;
        }
    }
    panic!("blksw[{ch}] of block {blk} not found");
}

/// (frame, block, channel) triples to flip: every block position, both
/// channels, long blocks and the encoder's own short ones.
fn flips(packets: &[Vec<u8>]) -> Vec<(usize, usize, usize)> {
    let mut list = Vec::new();
    for (fi, f) in packets.iter().enumerate().skip(2).take(8) {
        let side = side_info(f);
        for (blk, s) in side.iter().enumerate() {
            if s.blksw[0] || (fi + blk) % 3 == 0 {
                list.push((fi, blk, (fi + blk) % 2));
            }
        }
    }
    list
}

/// §7.9.4: a channel's transform and overlap depend on its own `blksw`
/// only. Switching the other channel's block type — with or without
/// coupling — leaves a channel's PCM bit for bit as it was.
#[test]
fn a_channel_does_not_depend_on_the_other_channels_block_switch() {
    for options in [&[][..], &[("cpl", "0")][..]] {
        let packets = encode(options);
        let plain = decode(&packets);
        let cases = flips(&packets);
        assert!(cases.len() >= 12, "{} cases", cases.len());
        let mut alone = [0usize; 2];
        for (fi, blk, ch) in cases {
            let was = side_info(&packets[fi])[blk].blksw;
            let mut changed = packets.clone();
            changed[fi] = flip_blksw(&packets[fi], blk, ch);
            alone[ch] += usize::from(was[0] == was[1]);
            let pcm = decode(&changed);
            let other = 1 - ch;
            let untouched =
                (0..plain.len() / 2).all(|i| plain[2 * i + other] == pcm[2 * i + other]);
            assert!(untouched, "frame {fi} block {blk}: channel {other} changed");
            let at = fi * BLOCKS + blk;
            assert_ne!(
                block(&plain, at, ch),
                block(&pcm, at, ch),
                "flip had no effect"
            );
        }
        assert!(
            alone[0] > 2 && alone[1] > 2,
            "mixed blocks per channel: {alone:?}"
        );
    }
}

fn ffmpeg_decode(tag: &str, es: &[u8]) -> Option<Vec<f32>> {
    let path = std::env::temp_dir().join(format!(
        "oxideav_ac3_issue21_{tag}_{}.ac3",
        std::process::id()
    ));
    std::fs::write(&path, es).ok()?;
    let out = Command::new("ffmpeg")
        .args(["-hide_banner", "-loglevel", "error", "-f", "ac3", "-i"])
        .arg(&path)
        .args(["-f", "f32le", "-acodec", "pcm_f32le", "-"])
        .output();
    let _ = std::fs::remove_file(&path);
    let out = out.ok()?;
    out.status.success().then(|| f32s(&out.stdout))
}

/// Against the ffmpeg binary, when present, on blocks where exactly one
/// channel is block-switched (CRC words are left stale: the reference
/// decodes such frames all the same). The left channel agrees whichever
/// channel is the short one. The right channel agrees either with this
/// decoder or with this decoder's output given the left channel's
/// overlap tail — the substitution seen on the issue's frame.
#[test]
fn mixed_block_switch_against_ffmpeg() {
    if ffmpeg_decode("probe", FRAME).is_none() {
        eprintln!("ffmpeg not found: comparison skipped");
        return;
    }
    let packets = encode(&[]);
    let mut substituted = 0;
    let mut checked = 0;
    for (fi, blk, ch) in flips(&packets) {
        let was = side_info(&packets[fi])[blk].blksw;
        if was[0] != was[1] {
            continue;
        }
        let mut changed = packets.clone();
        changed[fi] = flip_blksw(&packets[fi], blk, ch);
        let ours = decode(&changed);
        let Some(theirs) = ffmpeg_decode("flip", &changed.concat()) else {
            panic!("ffmpeg rejected the stream");
        };
        assert_eq!(ours.len(), theirs.len());
        let at = fi * BLOCKS + blk;
        let left = snr_db(&block(&theirs, at, 0), &block(&ours, at, 0));
        assert!(left > 30.0, "frame {fi} block {blk}: left {left:.1} dB");
        let right = snr_db(&block(&theirs, at, 1), &block(&ours, at, 1));
        let tails = overlap_tails(&changed[..=fi], blk);
        let model = right_with_left_tail(&ours, at, &tails);
        let right_model = snr_db(&block(&theirs, at, 1), &model);
        assert!(
            right.max(right_model) > 30.0,
            "frame {fi} block {blk} (blksw[{ch}] flipped): right {right:.1} dB, \
             {right_model:.1} dB with the left tail"
        );
        substituted += usize::from(right_model > right);
        checked += 1;
        // The blocks around it are ordinary.
        for near in [at - 1, at + 2] {
            for c in 0..2 {
                let snr = snr_db(&block(&theirs, near, c), &block(&ours, near, c));
                assert!(snr > 30.0, "block {near} ch {c}: {snr:.1} dB");
            }
        }
    }
    assert!(checked >= 8, "{checked} mixed blocks compared");
    eprintln!(
        "{substituted} of {checked} mixed blocks: reference right channel carries the left tail"
    );
}
