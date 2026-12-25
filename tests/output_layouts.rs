//! Requested output channel count against every source layout the
//! in-tree encoders produce: no request (the source layout), one
//! channel and two channels (§7.8 downmix).
//!
//! The decoder is deterministic, so a second decode of the same packets
//! without a request gives the very source channels the downmix was
//! computed from; the expected output is the §7.8.2 equation applied to
//! them in the test.

use oxideav_core::{
    AudioFrame, ChannelLayout, CodecId, CodecParameters, Error, Frame, Packet, SampleFormat,
    TimeBase,
};

const RATE: u32 = 48_000;
const FRAME: usize = 1536;

/// A source layout: encoder channel count (and layout where the count
/// is ambiguous), with the position of each role in the decoder's
/// pass-through output (WAVE order: FL, FR, FC, LFE, BL, BR).
#[derive(Clone, Copy, Debug)]
struct Source {
    name: &'static str,
    channels: u16,
    layout: Option<ChannelLayout>,
    bit_rate: u64,
    l: Option<usize>,
    r: Option<usize>,
    c: Option<usize>,
    ls: Option<usize>,
    rs: Option<usize>,
    /// The single surround of 2/1 and 3/1.
    s: Option<usize>,
}

const SOURCES: [Source; 7] = [
    Source {
        name: "1/0",
        channels: 1,
        layout: None,
        bit_rate: 96_000,
        l: None,
        r: None,
        c: Some(0),
        ls: None,
        rs: None,
        s: None,
    },
    Source {
        name: "2/0",
        channels: 2,
        layout: None,
        bit_rate: 192_000,
        l: Some(0),
        r: Some(1),
        c: None,
        ls: None,
        rs: None,
        s: None,
    },
    Source {
        name: "2/0 + LFE",
        channels: 3,
        layout: Some(ChannelLayout::Stereo21),
        bit_rate: 256_000,
        l: Some(0),
        r: Some(1),
        c: None,
        ls: None,
        rs: None,
        s: None,
    },
    Source {
        name: "3/0",
        channels: 3,
        layout: None,
        bit_rate: 256_000,
        l: Some(0),
        r: Some(1),
        c: Some(2),
        ls: None,
        rs: None,
        s: None,
    },
    Source {
        name: "2/2",
        channels: 4,
        layout: None,
        bit_rate: 320_000,
        l: Some(0),
        r: Some(1),
        c: None,
        ls: Some(2),
        rs: Some(3),
        s: None,
    },
    Source {
        name: "3/2",
        channels: 5,
        layout: None,
        bit_rate: 384_000,
        l: Some(0),
        r: Some(1),
        c: Some(2),
        ls: Some(3),
        rs: Some(4),
        s: None,
    },
    Source {
        name: "3/2 + LFE",
        channels: 6,
        layout: None,
        bit_rate: 448_000,
        l: Some(0),
        r: Some(1),
        c: Some(2),
        ls: Some(4),
        rs: Some(5),
        s: None,
    },
];

/// Half a second with a different pair of tones in every channel.
fn encode(eac3: bool, src: &Source) -> Vec<Vec<u8>> {
    let codec = if eac3 {
        oxideav_ac3::CODEC_ID_STR_EAC3
    } else {
        oxideav_ac3::CODEC_ID_STR
    };
    let mut params = CodecParameters::audio(CodecId::new(codec));
    params.sample_rate = Some(RATE);
    params.channels = Some(src.channels);
    params.channel_layout = src.layout;
    params.sample_format = Some(SampleFormat::S16);
    params.bit_rate = Some(src.bit_rate);
    let mut enc = if eac3 {
        oxideav_ac3::eac3::make_encoder(&params).expect("eac3 make_encoder")
    } else {
        oxideav_ac3::encoder::make_encoder(&params).expect("ac3 make_encoder")
    };
    let n = RATE as usize / 2;
    let mut s16 = Vec::with_capacity(n * src.channels as usize * 2);
    for i in 0..n {
        let t = i as f32 / RATE as f32;
        for ch in 0..src.channels {
            // The last channel of a layout with an LFE is the LFE.
            let lfe = (src.layout.is_some() || src.channels == 6) && ch + 1 == src.channels;
            let (f0, f1) = if lfe {
                (55.0, 70.0)
            } else {
                (330.0 * (1.0 + 0.31 * ch as f32), 2100.0 + 450.0 * ch as f32)
            };
            let v = 0.25 * (2.0 * std::f32::consts::PI * f0 * t).sin()
                + 0.1 * (2.0 * std::f32::consts::PI * f1 * t).sin();
            let q = (v * 32767.0) as i16;
            s16.extend_from_slice(&q.to_le_bytes());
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
    assert!(out.len() > 4, "encoder emitted {} syncframes", out.len());
    out
}

/// Decode to interleaved f32 with `requested` output channels; returns
/// the samples and the channel count the payload size implies.
fn decode(
    eac3: bool,
    packets: &[Vec<u8>],
    format: SampleFormat,
    requested: Option<u16>,
) -> (Vec<f32>, usize) {
    let codec = if eac3 {
        oxideav_ac3::CODEC_ID_STR_EAC3
    } else {
        oxideav_ac3::CODEC_ID_STR
    };
    let mut params = CodecParameters::audio(CodecId::new(codec));
    params.sample_rate = Some(RATE);
    params.channels = requested;
    params.sample_format = Some(format);
    let mut dec = if eac3 {
        oxideav_ac3::decoder::make_eac3_decoder(&params).expect("make_eac3_decoder")
    } else {
        oxideav_ac3::decoder::make_decoder(&params).expect("make_decoder")
    };
    let mut pcm = Vec::new();
    let mut frames = 0usize;
    let mut take = |af: AudioFrame| {
        assert_eq!(af.samples as usize, FRAME);
        frames += 1;
        match format {
            SampleFormat::F32 => pcm.extend(
                af.data[0]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|b| f32::from_le_bytes(*b)),
            ),
            _ => pcm.extend(
                af.data[0]
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| f32::from(i16::from_le_bytes(*b)) / 32767.0),
            ),
        }
    };
    for pkt in packets {
        dec.send_packet(&Packet::new(0, TimeBase::new(1, RATE as i64), pkt.clone()))
            .expect("send_packet");
        while let Ok(Frame::Audio(af)) = dec.receive_frame() {
            take(af);
        }
    }
    dec.flush().expect("flush");
    while let Ok(Frame::Audio(af)) = dec.receive_frame() {
        take(af);
    }
    assert_eq!(frames, packets.len(), "one frame per syncframe");
    let channels = pcm.len() / (frames * FRAME);
    assert_eq!(pcm.len(), frames * FRAME * channels);
    (pcm, channels)
}

fn peak(x: &[f32]) -> f32 {
    x.iter().fold(0f32, |m, v| m.max(v.abs()))
}

/// The first frame's `cmixlev` / `surmixlev` as gains (Tables 5.9 /
/// 5.10); 0.707 where the layout does not carry the word.
fn ac3_mix_levels(packet: &[u8]) -> (f32, f32) {
    let b = oxideav_ac3::bsi::parse(&packet[5..]).expect("bsi");
    let lev = |code: u8, table: &[f32; 4]| {
        if code == 0xFF {
            0.707
        } else {
            table[usize::from(code & 3)]
        }
    };
    (
        lev(b.cmixlev, &oxideav_ac3::tables::CENTER_MIX_LEVEL),
        lev(b.surmixlev, &oxideav_ac3::tables::SURROUND_MIX_LEVEL),
    )
}

/// §7.8.2 for one sample frame of the source channels: `([Lo, Ro], M)`.
fn equations(src: &Source, s: &[f32], clev: f32, slev: f32) -> ([f32; 2], f32) {
    let at = |pos: Option<usize>| pos.map_or(0.0, |p| s[p]);
    let gain = |pos: Option<usize>, k: f32| if pos.is_some() { k } else { 0.0 };
    if src.l.is_none() {
        // 1/0: the centre at -3 dB in each of two outputs (§7.8.1).
        return ([0.707 * at(src.c); 2], at(src.c));
    }
    let norm = |coeffs: &[f32]| {
        let sum: f32 = coeffs.iter().sum();
        if sum > 1.0 { 1.0 / sum } else { 1.0 }
    };
    let kc = gain(src.c, clev);
    let ks = gain(src.ls, slev);
    // A single surround enters each output at 0.7 slev, the mono sum at
    // 1.4 slev.
    let k1 = gain(src.s, 0.7 * slev);
    let k = norm(&[1.0, kc, ks, k1]);
    let lo = k * (at(src.l) + kc * at(src.c) + ks * at(src.ls) + k1 * at(src.s));
    let ro = k * (at(src.r) + kc * at(src.c) + ks * at(src.rs) + k1 * at(src.s));
    let km = norm(&[1.0, 1.0, 2.0 * kc, ks, ks, 2.0 * k1]);
    let m = km
        * (at(src.l)
            + at(src.r)
            + 2.0 * kc * at(src.c)
            + ks * (at(src.ls) + at(src.rs))
            + 2.0 * k1 * at(src.s));
    ([lo, ro], m)
}

fn check_layouts(eac3: bool) {
    for src in SOURCES {
        // The E-AC-3 encoder takes 1, 2 or 6 channels.
        if eac3 && !matches!(src.channels, 1 | 2 | 6) {
            continue;
        }
        let packets = encode(eac3, &src);
        check_source(eac3, &src, &packets);
    }
}

/// One source stream asked for its own layout, one channel and two.
fn check_source(eac3: bool, src: &Source, packets: &[Vec<u8>]) {
    {
        let (full, nch) = decode(eac3, packets, SampleFormat::F32, None);
        assert_eq!(nch, src.channels as usize, "{}: source layout", src.name);
        assert!(peak(&full) > 0.1, "{}: source decode is silent", src.name);
        // The E-AC-3 mix levels come from optional metadata; without it
        // both are 0.707.
        let (clev, slev) = if eac3 {
            (0.707, 0.707)
        } else {
            ac3_mix_levels(&packets[0])
        };
        // Where the equation is fully known from this side.
        let exact = !eac3 || src.channels <= 2;

        for requested in [1u16, 2] {
            let (out, got) = decode(eac3, packets, SampleFormat::F32, Some(requested));
            assert_eq!(
                got, requested as usize,
                "{}: {requested} channel(s) requested",
                src.name
            );
            assert!(
                peak(&out) > 0.05,
                "{}: {requested}-channel output is silent",
                src.name
            );
            // The S16 output has the same shape and carries the same
            // signal.
            let (s16, got16) = decode(eac3, packets, SampleFormat::S16, Some(requested));
            assert_eq!(got16, got, "{}: S16 width", src.name);
            for (a, b) in out.iter().zip(&s16) {
                assert!(
                    (a.clamp(-1.0, 1.0) - b).abs() < 2.0 / 32767.0,
                    "{}: S16 {b} for F32 {a}",
                    src.name
                );
            }
            if !exact {
                continue;
            }
            for (i, (s, o)) in full
                .chunks_exact(nch)
                .zip(out.chunks_exact(got))
                .enumerate()
            {
                let (stereo, mono) = equations(src, s, clev, slev);
                let want = if requested == 2 {
                    &stereo[..]
                } else {
                    std::slice::from_ref(&mono)
                };
                for (ch, (w, g)) in want.iter().zip(o).enumerate() {
                    assert!(
                        (w - g).abs() < 2e-5,
                        "{}: {requested} requested, sample {i} ch {ch}: {g}, expected {w}",
                        src.name
                    );
                }
            }
        }
    }
}

/// AC-3: mono, stereo, 2.1, 3/0, 2/2, 3/2 and 5.1 sources, each asked
/// for one and for two channels.
#[test]
fn ac3_every_layout_downmixes_to_the_requested_channels() {
    check_layouts(false);
}

/// E-AC-3: mono, stereo and 5.1 sources.
#[test]
fn eac3_every_layout_downmixes_to_the_requested_channels() {
    check_layouts(true);
}

/// The report's case on its own: two channels asked from a mono stream
/// are the mono signal at -3 dB in both (§7.8.1), not silence.
#[test]
fn stereo_from_a_mono_stream_is_the_centre_in_both_channels() {
    for eac3 in [false, true] {
        let packets = encode(eac3, &SOURCES[0]);
        let (mono, one) = decode(eac3, &packets, SampleFormat::F32, None);
        let (stereo, two) = decode(eac3, &packets, SampleFormat::F32, Some(2));
        assert_eq!((one, two), (1, 2));
        assert_eq!(stereo.len(), mono.len() * 2);
        assert!(peak(&mono) > 0.2);
        for (m, s) in mono.iter().zip(stereo.as_chunks::<2>().0) {
            assert!((s[0] - 0.707 * m).abs() < 1e-6 && s[0] == s[1]);
        }
    }
}

fn ffmpeg_present() -> bool {
    std::process::Command::new("ffmpeg")
        .args(["-version"])
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

/// Encode one tone per channel with the ffmpeg binary (an opaque
/// producer) in the named channel layout; the stream split into
/// syncframes.
fn ffmpeg_encode(layout: &str, channels: usize, bit_rate: &str) -> Option<Vec<Vec<u8>>> {
    let exprs: Vec<String> = (0..channels)
        .map(|ch| format!("0.2*sin(2*PI*{}*t)", 300 + 170 * ch))
        .collect();
    let lavfi = format!(
        "aevalsrc={}:channel_layout={layout}:sample_rate=48000:duration=0.5",
        exprs.join("|")
    );
    let out = std::process::Command::new("ffmpeg")
        .args(["-hide_banner", "-loglevel", "error", "-f", "lavfi", "-i"])
        .arg(&lavfi)
        .args(["-c:a", "ac3", "-b:a", bit_rate, "-f", "ac3", "-"])
        .output()
        .ok()?;
    if !out.status.success() {
        eprintln!(
            "ffmpeg could not encode {layout}: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        return None;
    }
    let mut packets = Vec::new();
    let mut rest = &out.stdout[..];
    while rest.len() >= 5 {
        let si = oxideav_ac3::syncinfo::parse(rest).ok()?;
        let len = si.frame_length as usize;
        if len > rest.len() {
            break;
        }
        packets.push(rest[..len].to_vec());
        rest = &rest[len..];
    }
    Some(packets)
}

/// Streams from an outside encoder, which also produces the two
/// single-surround layouts (2/1 and 3/1) and writes its own mix levels:
/// the report's mono stream, then each layout asked for one and two
/// channels.
#[test]
fn ffmpeg_encoded_layouts_downmix_to_the_requested_channels() {
    if !ffmpeg_present() {
        eprintln!("ffmpeg not found: skipped");
        return;
    }
    let base = Source {
        name: "",
        channels: 0,
        layout: None,
        bit_rate: 0,
        l: Some(0),
        r: Some(1),
        c: None,
        ls: None,
        rs: None,
        s: None,
    };
    // (ffmpeg layout, acmod, source description in pass-through order)
    let cases = [
        (
            "mono",
            1,
            Source {
                name: "ffmpeg 1/0",
                channels: 1,
                l: None,
                r: None,
                c: Some(0),
                ..base
            },
        ),
        (
            "stereo",
            2,
            Source {
                name: "ffmpeg 2/0",
                channels: 2,
                ..base
            },
        ),
        (
            "3.0",
            3,
            Source {
                name: "ffmpeg 3/0",
                channels: 3,
                c: Some(2),
                ..base
            },
        ),
        (
            "3.0(back)",
            4,
            Source {
                name: "ffmpeg 2/1",
                channels: 3,
                s: Some(2),
                ..base
            },
        ),
        (
            "4.0",
            5,
            Source {
                name: "ffmpeg 3/1",
                channels: 4,
                c: Some(2),
                s: Some(3),
                ..base
            },
        ),
        (
            "quad(side)",
            6,
            Source {
                name: "ffmpeg 2/2",
                channels: 4,
                ls: Some(2),
                rs: Some(3),
                ..base
            },
        ),
        (
            "5.1(side)",
            7,
            Source {
                name: "ffmpeg 3/2 + LFE",
                channels: 6,
                c: Some(2),
                ls: Some(4),
                rs: Some(5),
                ..base
            },
        ),
    ];
    let mut checked = 0;
    for (layout, acmod, src) in cases {
        let Some(packets) = ffmpeg_encode(layout, src.channels as usize, "448k") else {
            continue;
        };
        assert!(packets.len() > 4, "{layout}: {} syncframes", packets.len());
        let b = oxideav_ac3::bsi::parse(&packets[0][5..]).expect("bsi");
        assert_eq!(b.acmod, acmod, "{layout}: acmod");
        assert_eq!(u16::from(b.nchans), src.channels, "{layout}: channels");
        check_source(false, &src, &packets);
        checked += 1;
    }
    assert!(checked >= 5, "only {checked} layouts could be encoded");
}
