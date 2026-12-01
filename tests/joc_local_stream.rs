//! Checks on a professionally encoded E-AC-3 + JOC elementary stream
//! that lives on the developer's machine only.
//!
//! Point `OXIDEAV_AC3_LOCAL_JOC` at a `.ec3` file (5.1 or 7.1 with
//! object audio, 48 kHz) and run
//! `cargo test --release --test joc_local_stream -- --nocapture`.
//! Without the variable (or the file) every test returns at once: such
//! streams are not redistributable and none is in the repository. What
//! they taught is pinned, tool-free, by `tests/joc_stream.rs` and the
//! unit tests next to the parsers and the renderer.
//!
//! The assertions hold for any well-formed stream:
//!
//! * every access unit carries an EMDF container whose OAMD and JOC
//!   payloads parse to their end;
//! * every frame renders, to every layout;
//! * the panner preserves level: the power summed over the speakers of
//!   a layout equals the power summed over the reconstructed objects;
//! * an object alone near the ceiling plays from the top speakers of a
//!   layout that has four of them, an object alone in the listener
//!   plane from none; an object alone on the front centre plays from
//!   the centre speaker.

use oxideav_ac3::eac3::decoder::JocCarriageStatus;
use oxideav_ac3::eac3::joc_renderer::JocRenderer;
use oxideav_ac3::eac3::{Eac3DecoderState, JocLayout, JocSpeaker, decode_eac3_packet};

const FRAME: usize = 1536;

fn local_stream() -> Option<Vec<u8>> {
    let path = std::env::var_os("OXIDEAV_AC3_LOCAL_JOC")?;
    std::fs::read(path).ok()
}

/// The access units of an elementary stream: an independent syncframe
/// and the dependent syncframes after it.
fn access_units(data: &[u8]) -> Vec<&[u8]> {
    let frame_bytes =
        |at: usize| ((usize::from(data[at + 2]) & 7) << 8 | usize::from(data[at + 3])) * 2 + 2;
    let mut units = Vec::new();
    let mut pos = 0;
    while pos + 6 <= data.len() && data[pos] == 0x0b && data[pos + 1] == 0x77 {
        let mut end = pos + frame_bytes(pos);
        while end + 6 <= data.len()
            && data[end] == 0x0b
            && data[end + 1] == 0x77
            && data[end + 2] >> 6 == 1
        {
            end += frame_bytes(end);
        }
        if end > data.len() {
            break;
        }
        units.push(&data[pos..end]);
        pos = end;
    }
    units
}

/// Per frame: the power of every reconstructed object, of every output
/// speaker, and the position of every object at the frame's end.
struct Rendered {
    object_power: Vec<Vec<f64>>,
    speaker_power: Vec<Vec<f64>>,
    positions: Vec<Vec<[f32; 3]>>,
}

fn render(data: &[u8], layout: JocLayout) -> Rendered {
    let channels = layout.speakers().len();
    let mut state = Eac3DecoderState::default();
    let mut renderer = JocRenderer::with_layout(layout);
    let mut rendered = Rendered {
        object_power: Vec::new(),
        speaker_power: Vec::new(),
        positions: Vec::new(),
    };
    for (index, unit) in access_units(data).into_iter().enumerate() {
        let frame = decode_eac3_packet(&mut state, unit).expect("access unit decodes");
        assert_eq!(
            state.joc_status,
            JocCarriageStatus::Parsed,
            "access unit {index}: object-audio carriage"
        );
        let metadata = frame
            .joc_metadata()
            .expect("metadata of a parsed container");
        assert!(metadata.joc_padding_bits() < 8);
        let output = renderer
            .render_program(
                metadata,
                state.indep_pcm_f32(),
                frame.channels as usize,
                frame.acmod,
                frame.lfeon,
                &frame.dep_locations,
            )
            .unwrap_or_else(|error| panic!("access unit {index} renders to {layout}: {error}"));
        assert!(
            renderer.last_oamd_error().is_none(),
            "access unit {index}: OAMD payload"
        );
        assert_eq!(output.len(), FRAME * channels);
        assert!(output.iter().all(|sample| sample.is_finite()));
        let oamd = renderer.last_oamd().expect("OAMD of the frame");
        assert!(oamd.object_element_residue() < 8);
        rendered.positions.push(
            oamd.snapshot(oamd.update_count() - 1)
                .iter()
                .filter(|object| object.kind != "lfe")
                .map(|object| object.position)
                .collect(),
        );
        rendered.object_power.push(
            renderer
                .last_object_pcm()
                .as_chunks::<FRAME>()
                .0
                .iter()
                .map(|object| object.iter().map(|&v| f64::from(v) * f64::from(v)).sum())
                .collect(),
        );
        let mut power = vec![0.0_f64; channels];
        for sample in output.chunks_exact(channels) {
            for (sum, &value) in power.iter_mut().zip(sample) {
                *sum += f64::from(value) * f64::from(value);
            }
        }
        rendered.speaker_power.push(power);
    }
    assert_eq!(state.frames_zero_filled, 0, "concealed frames");
    rendered
}

#[test]
fn every_frame_carries_objects_and_renders_at_preserved_level() {
    let Some(data) = local_stream() else {
        return;
    };
    for layout in JocLayout::ALL {
        let rendered = render(&data, layout);
        let frames = rendered.object_power.len();
        assert!(frames > 0);
        let lfe = layout
            .speakers()
            .iter()
            .position(|&speaker| speaker == JocSpeaker::Lfe);
        let (mut objects, mut speakers) = (0.0_f64, 0.0_f64);
        for (object_power, speaker_power) in
            rendered.object_power.iter().zip(&rendered.speaker_power)
        {
            objects += object_power.iter().sum::<f64>();
            speakers += speaker_power
                .iter()
                .enumerate()
                .filter(|(index, _)| Some(*index) != lfe)
                .map(|(_, power)| power)
                .sum::<f64>();
        }
        let active = rendered
            .object_power
            .iter()
            .flat_map(|frame| frame.iter().enumerate())
            .filter(|(_, power)| **power / FRAME as f64 > 1.0e-7)
            .map(|(object, _)| object)
            .collect::<std::collections::BTreeSet<_>>();
        let ratio_db = 10.0 * (speakers / objects).log10();
        println!(
            "{layout}: {frames} frames, objects ever active {active:?}, speakers / objects power {ratio_db:+.2} dB"
        );
        // Objects that sound together are summed, so the totals agree
        // exactly only where one object plays at a time; a stereo fold
        // of several correlated objects can differ more.
        if layout != JocLayout::Stereo {
            assert!(
                ratio_db.abs() < 0.5,
                "{layout}: level changed by {ratio_db} dB"
            );
        }
    }
}

#[test]
fn single_objects_land_on_the_expected_speakers() {
    let Some(data) = local_stream() else {
        return;
    };
    for layout in [
        JocLayout::Surround51,
        JocLayout::Surround514,
        JocLayout::Surround714,
        JocLayout::Surround916,
    ] {
        let rendered = render(&data, layout);
        let speakers = layout.speakers();
        let is_top = |speaker: JocSpeaker| speaker.room_position()[2] > 0.5;
        let has_top = speakers.iter().any(|&speaker| is_top(speaker));
        let (mut overhead, mut plane, mut centre) = (0, 0, 0);
        // Frame n's output is 577 samples late: compare with the
        // position of the frame before as well.
        for frame in 2..rendered.object_power.len() {
            let power = &rendered.object_power[frame];
            let total: f64 = power.iter().sum();
            let Some((object, _)) = power
                .iter()
                .enumerate()
                .find(|(_, value)| **value > 0.999 * total && **value / FRAME as f64 > 1.0e-5)
            else {
                continue;
            };
            let (now, before) = (
                rendered.positions[frame][object],
                rendered.positions[frame - 1][object],
            );
            let speaker_power = &rendered.speaker_power[frame];
            let sum: f64 = speaker_power.iter().sum();
            let share = |wanted: &dyn Fn(JocSpeaker) -> bool| -> f64 {
                speakers
                    .iter()
                    .zip(speaker_power)
                    .filter(|(speaker, _)| wanted(**speaker))
                    .map(|(_, power)| power)
                    .sum::<f64>()
                    / sum
            };
            if now[2] > 0.9 && before[2] > 0.9 && has_top {
                assert!(
                    share(&is_top) > 0.8,
                    "{layout} frame {frame}: overhead object, top share {}",
                    share(&is_top)
                );
                overhead += 1;
            }
            if now[2] == 0.0 && before[2] == 0.0 {
                assert!(
                    share(&is_top) < 1.0e-3,
                    "{layout} frame {frame}: object in the listener plane on top speakers"
                );
                plane += 1;
            }
            let front_centre = |position: [f32; 3]| position == [0.5, 0.0, 0.0];
            if front_centre(now) && front_centre(before) {
                let on_centre = share(&|speaker| speaker == JocSpeaker::Center);
                assert!(
                    on_centre > 0.99,
                    "{layout} frame {frame}: front-centre object, centre share {on_centre}"
                );
                centre += 1;
            }
        }
        println!(
            "{layout}: frames with one object overhead {overhead}, in the listener plane {plane}, on the front centre {centre}"
        );
    }
}
