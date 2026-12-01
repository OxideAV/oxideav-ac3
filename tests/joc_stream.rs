//! The whole object-audio chain (ETSI TS 103 420) on streams made here:
//! this crate's E-AC-3 encoder codes a 5.1 (or 7.1) downmix and carries,
//! in the skip field of every syncframe, an EMDF container with OAMD and
//! JOC payloads assembled from the specification's syntax. The decoder
//! has to find the container, reconstruct the objects from the downmix
//! in the filter-bank domain and place them in the selected layout.
//!
//! No tool outside the crate is involved. (A professionally encoded
//! stream is checked by `tests/joc_local_stream.rs` when one is present
//! on the machine.)

use std::collections::VecDeque;
use std::f32::consts::TAU;

use oxideav_ac3::decoder::{Eac3DecoderOptions, make_eac3_decoder_with_options};
use oxideav_ac3::eac3::encoder::{Eac3Ancillary, make_encoder_with_ancillary};
use oxideav_ac3::eac3::joc::synth::{TestJocObject, emdf_container, extension_type_a, joc_payload};
use oxideav_ac3::eac3::oamd::synth::{TestObject, TestProgram, payload};
use oxideav_ac3::eac3::{JocLayout, JocSpeaker};
use oxideav_core::{
    AudioFrame, CodecId, CodecParameters, CodecRegistry, Decoder, Error, Frame, Packet,
    SampleFormat, TimeBase,
};

const RATE: u32 = 48_000;
const FRAME: usize = 1536;
const FRAMES: usize = 40;
/// The move of object B happens at the start of this frame.
const SWITCH: usize = 20;

fn tone(frequency: f32, amplitude: f32, time: usize) -> f32 {
    amplitude * (TAU * frequency * time as f32 / RATE as f32).sin()
}

/// Mean power of a sine of `amplitude`.
fn tone_power(amplitude: f32) -> f32 {
    amplitude * amplitude / 2.0
}

/// Encode `pcm` (interleaved, `channels` wide, in the encoder's input
/// order: the coded order `L, C, R, Ls, Rs, LFE[, Lb, Rb]`) with one EMDF
/// container per syncframe.
fn encode(pcm: &[f32], channels: u16, bit_rate: u64, containers: Vec<Vec<u8>>) -> Vec<Vec<u8>> {
    let mut params = CodecParameters::audio(CodecId::new(oxideav_ac3::CODEC_ID_STR_EAC3));
    params.sample_rate = Some(RATE);
    params.channels = Some(channels);
    params.sample_format = Some(SampleFormat::S16);
    params.bit_rate = Some(bit_rate);
    let ancillary = Eac3Ancillary {
        addbsi: extension_type_a(3),
        skip_fields: VecDeque::from(containers),
    };
    let mut encoder = make_encoder_with_ancillary(&params, ancillary).expect("encoder");
    let mut s16 = Vec::with_capacity(pcm.len() * 2);
    for &value in pcm {
        let quantized = (value * 32767.0).clamp(-32768.0, 32767.0) as i16;
        s16.extend_from_slice(&quantized.to_le_bytes());
    }
    encoder
        .send_frame(&Frame::Audio(AudioFrame {
            samples: (pcm.len() / usize::from(channels)) as u32,
            pts: Some(0),
            data: vec![s16],
        }))
        .expect("send_frame");
    encoder.flush().expect("flush");
    let mut packets = Vec::new();
    loop {
        match encoder.receive_packet() {
            Ok(packet) => packets.push(packet.data),
            Err(Error::NeedMore | Error::Eof) => break,
            Err(error) => panic!("receive_packet: {error:?}"),
        }
    }
    packets
}

/// Decode every packet to interleaved f32.
fn decode(decoder: &mut dyn Decoder, packets: &[Vec<u8>]) -> Vec<f32> {
    let mut samples = Vec::new();
    let drain = |decoder: &mut dyn Decoder, samples: &mut Vec<f32>| {
        while let Ok(Frame::Audio(frame)) = decoder.receive_frame() {
            samples.extend(
                frame.data[0]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|bytes| f32::from_le_bytes(*bytes)),
            );
        }
    };
    for packet in packets {
        decoder
            .send_packet(&Packet::new(
                0,
                TimeBase::new(1, i64::from(RATE)),
                packet.clone(),
            ))
            .expect("send_packet");
        drain(decoder, &mut samples);
    }
    decoder.flush().expect("flush");
    drain(decoder, &mut samples);
    samples
}

fn f32_params() -> CodecParameters {
    let mut params = CodecParameters::audio(CodecId::new(oxideav_ac3::CODEC_ID_STR_EAC3));
    params.sample_rate = Some(RATE);
    params.sample_format = Some(SampleFormat::F32);
    params
}

fn layout_decoder(layout: JocLayout) -> Box<dyn Decoder> {
    make_eac3_decoder_with_options(
        &f32_params(),
        &Eac3DecoderOptions::new().with_joc_layout(layout),
    )
    .expect("decoder")
}

/// Mean power of every channel over the syncframes `frames`.
fn channel_power(pcm: &[f32], channels: usize, frames: std::ops::Range<usize>) -> Vec<f32> {
    let mut power = vec![0.0_f32; channels];
    let window = &pcm[frames.start * FRAME * channels..frames.end * FRAME * channels];
    for sample in window.chunks_exact(channels) {
        for (sum, value) in power.iter_mut().zip(sample) {
            *sum += value * value;
        }
    }
    let count = (window.len() / channels) as f32;
    power.iter().map(|sum| sum / count).collect()
}

/// The power of each speaker of `layout` must be `expected` (speakers
/// not listed: silent), within a tenth of the reference power.
fn assert_speaker_power(
    context: &str,
    layout: JocLayout,
    power: &[f32],
    expected: &[(JocSpeaker, f32)],
) {
    for (index, &name) in layout.speakers().iter().enumerate() {
        let want = expected
            .iter()
            .find(|(candidate, _)| *candidate == name)
            .map_or(0.0, |&(_, value)| value);
        let tolerance = 0.1 * want + 2.0e-5;
        assert!(
            (power[index] - want).abs() <= tolerance,
            "{context} {layout} {name}: power {} expected {want}",
            power[index]
        );
    }
}

const A: f32 = 0.25;
const B: f32 = 0.2;
const LFE: f32 = 0.15;

/// Two objects and an LFE in a 5.1 downmix:
///
/// * object A (440 Hz) sits front centre: it is the C channel;
/// * object B (1 kHz) is the Ls channel for the first half and the R
///   channel for the second; its metadata places it on the left wall at
///   the ceiling first, then front right;
/// * the LFE channel carries 50 Hz.
fn two_object_stream() -> Vec<Vec<u8>> {
    let mut pcm = vec![0.0_f32; FRAMES * FRAME * 6];
    for (time, sample) in pcm.as_chunks_mut::<6>().0.iter_mut().enumerate() {
        let b = tone(1000.0, B, time);
        sample[1] = tone(440.0, A, time);
        sample[5] = tone(50.0, LFE, time);
        if time < SWITCH * FRAME {
            sample[3] = b;
        } else {
            sample[2] = b;
        }
    }
    let containers = (0..FRAMES)
        .map(|frame| {
            let early = frame < SWITCH;
            let oamd = payload(
                TestProgram::Dynamic { lfe: true },
                1,
                &[
                    TestObject::at([31, 0, 0]),
                    if early {
                        TestObject::at([0, 31, 15])
                    } else {
                        TestObject::at([62, 0, 0])
                    },
                ],
                0,
            );
            // Downmix channel order L, R, C, Ls, Rs.
            let mut b = TestJocObject::broadband(if early {
                &[0.0, 0.0, 0.0, 1.0, 0.0]
            } else {
                &[0.0, 1.0, 0.0, 0.0, 0.0]
            });
            if frame == SWITCH {
                // Steep: the new row applies from the second time slot.
                b.steep_offsets = Some(vec![1]);
            }
            let joc = joc_payload(
                0,
                frame as u32,
                &[
                    Some(TestJocObject::broadband(&[0.0, 0.0, 1.0, 0.0, 0.0])),
                    Some(b),
                ],
            );
            emdf_container(1, &oamd, &joc)
        })
        .collect();
    let packets = encode(&pcm, 6, 640_000, containers);
    assert_eq!(packets.len(), FRAMES);
    packets
}

#[test]
fn objects_are_reconstructed_and_placed_in_every_layout() {
    let packets = two_object_stream();
    let (a, b, lfe) = (tone_power(A), tone_power(B), tone_power(LFE));
    // Well inside each half (the codec and the filter bank delay the
    // output by under a frame).
    let (first, second) = (4..SWITCH - 2, SWITCH + 4..FRAMES - 2);

    use JocSpeaker::{
        Center, Left, LeftSurround, Lfe, Right, TopBackLeft, TopFrontLeft, TopSideLeft,
    };
    type Expectation = Vec<(JocSpeaker, f32)>;
    let cases: [(JocLayout, Expectation, Expectation); 6] = [
        (
            // Height folds into the listener plane; the left wall at mid
            // depth is half way between L and Ls.
            JocLayout::Surround51,
            vec![(Center, a), (Lfe, lfe), (LeftSurround, b)],
            vec![(Center, a), (Lfe, lfe), (Right, b)],
        ),
        (
            JocLayout::Surround512,
            vec![(Center, a), (Lfe, lfe), (TopSideLeft, b)],
            vec![(Center, a), (Lfe, lfe), (Right, b)],
        ),
        (
            JocLayout::Surround514,
            vec![
                (Center, a),
                (Lfe, lfe),
                (TopFrontLeft, b / 2.0),
                (TopBackLeft, b / 2.0),
            ],
            vec![(Center, a), (Lfe, lfe), (Right, b)],
        ),
        (
            JocLayout::Surround714,
            vec![
                (Center, a),
                (Lfe, lfe),
                (TopFrontLeft, b / 2.0),
                (TopBackLeft, b / 2.0),
            ],
            vec![(Center, a), (Lfe, lfe), (Right, b)],
        ),
        (
            JocLayout::Surround916,
            vec![(Center, a), (Lfe, lfe), (TopSideLeft, b)],
            vec![(Center, a), (Lfe, lfe), (Right, b)],
        ),
        (
            // Stereo: the centre object splits with equal power, the
            // LFE is added to both sides at half amplitude; A, B and the
            // LFE are different tones, so their powers add.
            JocLayout::Stereo,
            vec![
                (Left, a / 2.0 + b + lfe / 4.0),
                (Right, a / 2.0 + lfe / 4.0),
            ],
            vec![
                (Left, a / 2.0 + lfe / 4.0),
                (Right, a / 2.0 + b + lfe / 4.0),
            ],
        ),
    ];
    for (layout, early, late) in cases {
        let channels = usize::from(layout.channel_count());
        let mut decoder: Box<dyn Decoder> = if layout == JocLayout::Stereo {
            let mut params = f32_params();
            params.channels = Some(2);
            make_eac3_decoder_with_options(
                &params,
                &Eac3DecoderOptions::new().with_joc_layout(layout),
            )
            .expect("stereo decoder")
        } else {
            layout_decoder(layout)
        };
        let pcm = decode(&mut *decoder, &packets);
        assert_eq!(pcm.len(), FRAMES * FRAME * channels, "{layout}");
        assert_speaker_power(
            "first half",
            layout,
            &channel_power(&pcm, channels, first.clone()),
            &early,
        );
        assert_speaker_power(
            "second half",
            layout,
            &channel_power(&pcm, channels, second.clone()),
            &late,
        );
        if layout != JocLayout::Stereo {
            let described = decoder.output_params().expect("fixed layout is described");
            assert_eq!(described.channels, Some(layout.channel_count()));
            assert_eq!(described.channel_layout, Some(layout.channel_layout()));
            assert_eq!(described.sample_rate, Some(RATE));
        }
    }
}

/// The registry path: `joc_layout` in the option bag selects the same
/// presentation as the typed options, and without it the stream decodes
/// as its plain 5.1 downmix.
#[test]
fn the_registry_option_selects_the_layout() {
    let packets = two_object_stream();
    let mut registry = CodecRegistry::new();
    oxideav_ac3::register_codecs(&mut registry);

    let mut params = f32_params();
    params.options.insert("joc_layout", "7.1.4");
    let mut by_option = registry.first_decoder(&params).expect("registry decoder");
    let rendered = decode(&mut *by_option, &packets);
    let mut typed = layout_decoder(JocLayout::Surround714);
    assert_eq!(rendered, decode(&mut *typed, &packets));
    let described = by_option.output_params().expect("described");
    assert_eq!(described.channels, Some(12));

    // No option: the channel-based decode, 5.1 in L, R, C, LFE, Ls, Rs
    // order — object B is simply where the downmix has it.
    let mut plain = registry
        .first_decoder(&f32_params())
        .expect("plain decoder");
    let core = decode(&mut *plain, &packets);
    assert_eq!(core.len(), FRAMES * FRAME * 6);
    let power = channel_power(&core, 6, 4..SWITCH - 2);
    let (a, b) = (tone_power(A), tone_power(B));
    assert!((power[2] - a).abs() < 0.1 * a);
    assert!((power[4] - b).abs() < 0.1 * b);
    assert!(power[0] < 1.0e-5 && power[1] < 1.0e-5 && power[5] < 1.0e-5);

    // A malformed layout name is rejected when the decoder is made.
    let mut params = f32_params();
    params.options.insert("joc_layout", "11.2");
    assert!(registry.first_decoder(&params).is_err());
}

/// A 7.1 program (independent 5.1 syncframe + dependent syncframe with
/// the back pair) and the 7.X downmix configuration: the container
/// rides the dependent syncframe (clause 8.2) and the sixth / seventh
/// downmix channels are the back pair.
#[test]
fn seven_one_downmix_with_metadata_in_the_dependent_substream() {
    const FRAMES_71: usize = 24;
    // Encoder input order L, C, R, Ls, Rs, LFE, Lb, Rb: object 0 is the
    // Rb channel (700 Hz), object 1 the L channel (300 Hz).
    let mut pcm = vec![0.0_f32; FRAMES_71 * FRAME * 8];
    for (time, sample) in pcm.as_chunks_mut::<8>().0.iter_mut().enumerate() {
        sample[7] = tone(700.0, A, time);
        sample[0] = tone(300.0, B, time);
    }
    let containers = (0..FRAMES_71)
        .map(|frame| {
            let oamd = payload(
                TestProgram::Dynamic { lfe: true },
                1,
                // Object 0 to the top front right, object 1 to the
                // right back corner of the listener plane.
                &[TestObject::at([62, 0, 15]), TestObject::at([62, 62, 0])],
                0,
            );
            // Downmix channel order L, R, C, Ls, Rs, Lb, Rb.
            let joc = joc_payload(
                1,
                frame as u32,
                &[
                    Some(TestJocObject::broadband(&[
                        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                    ])),
                    Some(TestJocObject::broadband(&[
                        1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    ])),
                ],
            );
            emdf_container(0, &oamd, &joc)
        })
        .collect();
    let packets = encode(&pcm, 8, 768_000, containers);
    assert_eq!(packets.len(), FRAMES_71);

    let layout = JocLayout::Surround714;
    let channels = usize::from(layout.channel_count());
    let rendered = decode(&mut *layout_decoder(layout), &packets);
    assert_eq!(rendered.len(), FRAMES_71 * FRAME * channels);
    let power = channel_power(&rendered, channels, 4..FRAMES_71 - 2);
    assert_speaker_power(
        "7.1 downmix",
        layout,
        &power,
        &[
            (JocSpeaker::TopFrontRight, tone_power(A)),
            (JocSpeaker::RightBack, tone_power(B)),
        ],
    );
}

/// `joc_dmx_config_idx` 3, "5.X with 90 degree phase shift": the
/// surround pair of the downmix runs a quarter cycle ahead of the front
/// channels. An object the downmix holds half in R and half in Rs comes
/// back at its full level.
#[test]
fn a_phase_shifted_downmix_reconstructs_objects_coherently() {
    const FRAMES_Q: usize = 24;
    let mut pcm = vec![0.0_f32; FRAMES_Q * FRAME * 6];
    for (time, sample) in pcm.as_chunks_mut::<6>().0.iter_mut().enumerate() {
        let phase = TAU * 1000.0 * time as f32 / RATE as f32;
        // Encoder input order L, C, R, Ls, Rs, LFE.
        sample[2] = 0.5 * A * phase.sin();
        sample[4] = 0.5 * A * phase.cos();
    }
    let containers = |config: u32| -> Vec<Vec<u8>> {
        (0..FRAMES_Q)
            .map(|frame| {
                let oamd = payload(
                    TestProgram::Dynamic { lfe: true },
                    1,
                    &[TestObject::at([0, 62, 15])],
                    0,
                );
                let joc = joc_payload(
                    config,
                    frame as u32,
                    &[Some(TestJocObject::broadband(&[0.0, 1.0, 0.0, 0.0, 1.0]))],
                );
                emdf_container(0, &oamd, &joc)
            })
            .collect()
    };
    let layout = JocLayout::Surround714;
    let channels = usize::from(layout.channel_count());
    let render = |config: u32| -> Vec<f32> {
        let packets = encode(&pcm, 6, 640_000, containers(config));
        let rendered = decode(&mut *layout_decoder(layout), &packets);
        channel_power(&rendered, channels, 4..FRAMES_Q - 2)
    };
    assert_speaker_power(
        "phase-shifted downmix",
        layout,
        &render(3),
        &[(JocSpeaker::TopBackLeft, tone_power(A))],
    );
    // Read as an in-phase downmix the two copies add in quadrature.
    assert_speaker_power(
        "in-phase reading",
        layout,
        &render(0),
        &[(JocSpeaker::TopBackLeft, tone_power(A) / 2.0)],
    );
}
