//! §7.7.1.2 dynamic range control over the whole spectrum of a channel.
//!
//! The `dynrng` word scales the block's reproduced audio. A channel in
//! coupling codes its own mantissas only up to the coupling begin
//! frequency and takes the rest from the coupling channel (§7.4, and
//! Annex E enhanced coupling); the gain covers that part as well.
//!
//! Both encoders write a constant `dynrng` word on request and make the
//! same coding decisions with or without it, so a stream pair differs
//! only in that word and the two decodes — whose dither sequences are
//! identical — differ by exactly its gain, sample for sample.

use oxideav_core::{
    AudioFrame, CodecId, CodecParameters, Error, Frame, Packet, SampleFormat, TimeBase,
};

const RATE: u32 = 48_000;

/// One second of tones spread over the band, most of the energy above
/// the lowest coupling begin frequency, a little noise on top.
fn encode(eac3: bool, channels: u16, bit_rate: u64, options: &[(&str, &str)]) -> Vec<Vec<u8>> {
    let codec = if eac3 {
        oxideav_ac3::CODEC_ID_STR_EAC3
    } else {
        oxideav_ac3::CODEC_ID_STR
    };
    let mut params = CodecParameters::audio(CodecId::new(codec));
    params.sample_rate = Some(RATE);
    params.channels = Some(channels);
    params.sample_format = Some(SampleFormat::S16);
    params.bit_rate = Some(bit_rate);
    for (key, value) in options {
        params.options.insert(key.to_string(), value.to_string());
    }
    let mut enc = if eac3 {
        oxideav_ac3::eac3::make_encoder(&params).expect("eac3 make_encoder")
    } else {
        oxideav_ac3::encoder::make_encoder(&params).expect("ac3 make_encoder")
    };
    let n = RATE as usize;
    let mut noise = 0x2468_ace1_u32;
    let mut s16 = Vec::with_capacity(n * channels as usize * 2);
    for i in 0..n {
        let t = i as f32 / RATE as f32;
        for ch in 0..channels {
            noise ^= noise << 13;
            noise ^= noise >> 17;
            noise ^= noise << 5;
            let hiss = (noise >> 8) as f32 / (1 << 23) as f32 - 1.0;
            let tone = |f: f32| (std::f32::consts::TAU * f * t).sin();
            let k = 1.0 + 0.07 * ch as f32;
            let v = 0.08 * tone(400.0 * k)
                + 0.12 * tone(5200.0 * k)
                + 0.12 * tone(8100.0 * k)
                + 0.10 * tone(11_300.0 * k)
                + 0.03 * hiss;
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
    assert!(out.len() > 4, "encoder emitted {} syncframes", out.len());
    out
}

fn decode(packets: &[Vec<u8>]) -> Vec<f32> {
    let mut params = CodecParameters::audio(CodecId::new(oxideav_ac3::CODEC_ID_STR));
    params.sample_rate = Some(RATE);
    params.sample_format = Some(SampleFormat::F32);
    let mut dec = oxideav_ac3::decoder::make_decoder(&params).expect("make_decoder");
    let mut pcm = Vec::new();
    for pkt in packets {
        dec.send_packet(&Packet::new(0, TimeBase::new(1, RATE as i64), pkt.clone()))
            .expect("send_packet");
        while let Ok(Frame::Audio(af)) = dec.receive_frame() {
            pcm.extend(
                af.data[0]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|b| f32::from_le_bytes(*b)),
            );
        }
    }
    dec.flush().expect("flush");
    while let Ok(Frame::Audio(af)) = dec.receive_frame() {
        pcm.extend(
            af.data[0]
                .as_chunks::<4>()
                .0
                .iter()
                .map(|b| f32::from_le_bytes(*b)),
        );
    }
    pcm
}

/// Decode the stream pair and require `scaled == gain * unity`.
fn assert_gain_is_exact(eac3: bool, channels: u16, bit_rate: u64, tools: &[(&str, &str)]) {
    // 0xc8 = X 110 (-6.02 dB) . Y 01000 -> -9.54 dB (Table 7.29).
    let gain = oxideav_ac3::drc::dynrng_to_linear(0xc8);
    let with = |word: &'static str| {
        let mut options = tools.to_vec();
        options.push(("dynrng", word));
        encode(eac3, channels, bit_rate, &options)
    };
    let unity_es = with("0");
    let scaled_es = with("0xc8");
    assert_eq!(unity_es.len(), scaled_es.len());
    let unity = decode(&unity_es);
    let scaled = decode(&scaled_es);
    assert_eq!(unity.len(), scaled.len());
    let peak = unity.iter().fold(0f32, |m, v| m.max(v.abs()));
    assert!(peak > 0.1, "silent decode");
    let worst = unity
        .iter()
        .zip(&scaled)
        .map(|(u, s)| (u * gain - s).abs())
        .fold(0f32, f32::max);
    assert!(
        worst < peak * 1e-5,
        "{} {channels} ch {tools:?}: dynrng gain off by up to {worst} (peak {peak})",
        if eac3 { "E-AC-3" } else { "AC-3" },
    );
}

/// The AC-3 encoder couples every layout with two or more channels:
/// each stream must really have coupled blocks for the check to mean
/// anything.
#[test]
fn ac3_dynrng_reaches_the_coupled_bins() {
    for (channels, bit_rate) in [(2u16, 128_000u64), (6, 384_000)] {
        let es = encode(false, channels, bit_rate, &[]);
        let coupled = es
            .iter()
            .filter(|f| {
                let si = oxideav_ac3::syncinfo::parse(f).unwrap();
                let b = oxideav_ac3::bsi::parse(&f[5..]).unwrap();
                let side = oxideav_ac3::audblk::parse_frame_side_info(&si, &b, f).unwrap();
                side[0].cplstre && side[0].cplinu
            })
            .count();
        assert!(
            coupled * 2 > es.len(),
            "{coupled}/{} frames coupled",
            es.len()
        );
        assert_gain_is_exact(false, channels, bit_rate, &[]);
    }
}

/// E-AC-3 with each high-band tool: standard coupling, enhanced
/// coupling, spectral extension, and spectral extension over coupling.
#[test]
fn eac3_dynrng_reaches_coupled_and_extended_bins() {
    let tools: [&[(&str, &str)]; 5] = [
        &[],
        &[("cpl", "1")],
        &[("ecpl", "1")],
        &[("spx", "1")],
        &[("spx", "1"), ("cpl", "1")],
    ];
    for set in tools {
        assert_gain_is_exact(true, 2, 96_000, set);
        assert_gain_is_exact(true, 6, 256_000, set);
    }
}
