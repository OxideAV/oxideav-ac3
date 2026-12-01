//! Inspect the object-audio (JOC / OAMD, ETSI TS 103 420) content of an
//! E-AC-3 elementary stream: carriage statistics, the object list, the
//! per-object energy over time and the energy per output speaker of a
//! chosen layout.
//!
//! `cargo run --release --example joc_inspect -- <file.ec3> [layout] [window-frames]`
//!
//! `layout` is a `joc_layout` name (default `7.1.4`); the time lines
//! print one row per `window-frames` syncframes (default 16 ≈ 0.5 s).
//! A fourth argument names a file that receives the reconstructed
//! object essences as raw interleaved 32-bit float PCM (one channel
//! per object, delayed by the 577-sample filter-bank pair).

use std::collections::BTreeMap;

use oxideav_ac3::eac3::joc_renderer::JocRenderer;
use oxideav_ac3::eac3::{Eac3DecoderState, JocLayout, decode_eac3_packet};

fn db(energy: f64, count: usize) -> String {
    if energy <= 0.0 || count == 0 {
        return "  -inf".into();
    }
    format!("{:6.1}", 10.0 * (energy / count as f64).log10())
}

#[allow(clippy::too_many_lines)]
fn main() {
    let mut args = std::env::args().skip(1);
    let path = args
        .next()
        .expect("usage: joc_inspect <file.ec3> [layout] [window]");
    let layout: JocLayout = args
        .next()
        .map_or(JocLayout::Surround714, |name| name.parse().expect("layout"));
    let window: usize = args.next().map_or(16, |n| n.parse().expect("window"));
    let dump_path = args.next();
    let mut dump: Vec<u8> = Vec::new();
    let data = std::fs::read(path).expect("read");

    let mut state = Eac3DecoderState::default();
    let mut renderer = JocRenderer::with_layout(layout);
    let channels = layout.speakers().len();
    let mut pos = 0;
    let mut frames = 0_usize;
    let mut statuses: BTreeMap<String, usize> = BTreeMap::new();
    let mut shapes: BTreeMap<String, usize> = BTreeMap::new();
    let mut modes: BTreeMap<String, usize> = BTreeMap::new();
    let mut timings: BTreeMap<String, usize> = BTreeMap::new();
    let mut object_energy: Vec<f64> = Vec::new();
    let mut channel_energy = vec![0.0_f64; channels];
    let mut core_energy = [0.0_f64; 6];
    let mut window_frames = 0;
    let mut object_rows = Vec::new();
    let mut trajectory: Vec<(usize, Vec<f64>, Vec<[f32; 3]>)> = Vec::new();
    let mut channel_rows = Vec::new();
    let mut last_snapshot = None;
    let mut snapshot_changes = Vec::new();
    while pos + 6 <= data.len() {
        if data[pos] != 0x0b || data[pos + 1] != 0x77 {
            pos += 1;
            continue;
        }
        let words = ((usize::from(data[pos + 2]) & 7) << 8 | usize::from(data[pos + 3])) + 1;
        let len = words * 2;
        if pos + len > data.len() {
            break;
        }
        // One independent syncframe plus its dependent syncframes.
        let mut end = pos + len;
        while end + 6 <= data.len() && data[end] == 0x0b && data[end + 1] == 0x77 {
            let strmtyp = data[end + 2] >> 6;
            if strmtyp != 1 {
                break;
            }
            let words = ((usize::from(data[end + 2]) & 7) << 8 | usize::from(data[end + 3])) + 1;
            if end + words * 2 > data.len() {
                break;
            }
            end += words * 2;
        }
        let decoded = decode_eac3_packet(&mut state, &data[pos..end]);
        pos = end;
        frames += 1;
        let mut status = format!("{:?}", state.joc_status);
        if let Ok(frame) = &decoded {
            let pcm = state.indep_pcm_f32();
            let n = frame.channels as usize;
            for sample in pcm.chunks_exact(n) {
                for (energy, &value) in core_energy.iter_mut().zip(sample) {
                    *energy += f64::from(value) * f64::from(value);
                }
            }
            if let Some(metadata) = frame.joc_metadata() {
                let (objects, joc_channels, dmx, _, complexity) = metadata.header();
                *shapes
                    .entry(format!(
                        "objects={objects} channels={joc_channels} dmx_config={dmx} complexity_index={complexity} oamd={}B joc={}B",
                        metadata.oamd_payload().len(),
                        metadata.joc_payload().len()
                    ))
                    .or_default() += 1;
                for parameters in metadata.object_parameters() {
                    let key = match parameters {
                        None => "not present (reuse)".to_string(),
                        Some(parameters) => format!(
                            "bands={:2} {} points={}",
                            parameters.bands,
                            if parameters.steep { "steep " } else { "smooth" },
                            parameters.points
                        ),
                    };
                    *modes.entry(key).or_default() += 1;
                }
                match renderer.render(metadata, pcm, n, frame.acmod, frame.lfeon) {
                    Ok(output) => {
                        let object_pcm = renderer.last_object_pcm();
                        let count = usize::from(objects);
                        if dump_path.is_some() {
                            for sample in 0..1536 {
                                for object in 0..count {
                                    dump.extend_from_slice(
                                        &object_pcm[object * 1536 + sample].to_le_bytes(),
                                    );
                                }
                            }
                        }
                        object_energy.resize(count, 0.0);
                        for (energy, samples) in object_energy
                            .iter_mut()
                            .zip(object_pcm.as_chunks::<1536>().0)
                        {
                            *energy += samples
                                .iter()
                                .map(|&v| f64::from(v) * f64::from(v))
                                .sum::<f64>();
                        }
                        for sample in output.chunks_exact(channels) {
                            for (energy, &value) in channel_energy.iter_mut().zip(sample) {
                                *energy += f64::from(value) * f64::from(value);
                            }
                        }
                        if let Some(oamd) = renderer.last_oamd() {
                            for update in 0..oamd.update_count() {
                                let (start, ramp) = oamd.update_timing(update);
                                *timings
                                    .entry(format!(
                                        "updates={} start={start} ramp={ramp}",
                                        oamd.update_count()
                                    ))
                                    .or_default() += 1;
                                let snapshot = oamd.snapshot(update);
                                if last_snapshot.as_ref() != Some(&snapshot) {
                                    snapshot_changes.push((frames - 1, start, snapshot.clone()));
                                    last_snapshot = Some(snapshot);
                                }
                            }
                        }
                    }
                    Err(error) => status = format!("{status}, render: {error}"),
                }
            }
        } else if let Err(error) = &decoded {
            status = format!("{status}, decode: {error}");
        }
        *statuses.entry(status).or_default() += 1;
        window_frames += 1;
        if window_frames == window {
            let positions: Vec<[f32; 3]> = renderer.last_oamd().map_or(Vec::new(), |oamd| {
                oamd.snapshot(oamd.update_count() - 1)
                    .iter()
                    .filter(|object| object.kind != "lfe")
                    .map(|object| object.position)
                    .collect()
            });
            trajectory.push((frames, object_energy.clone(), positions));
            object_rows.push((frames, std::mem::take(&mut object_energy), core_energy));
            channel_rows.push((frames, channel_energy.clone()));
            channel_energy.fill(0.0);
            core_energy = [0.0; 6];
            window_frames = 0;
        }
    }

    if let Some(path) = dump_path {
        std::fs::write(path, &dump).expect("write object dump");
    }
    println!(
        "{frames} access units, {} zero-filled",
        state.frames_zero_filled
    );
    println!("\ncarriage / render status:");
    for (key, count) in &statuses {
        println!("{count:7}  {key}");
    }
    println!("\nJOC shapes:");
    for (key, count) in &shapes {
        println!("{count:7}  {key}");
    }
    println!("\nJOC object side-information modes (object-frames):");
    for (key, count) in &modes {
        println!("{count:7}  {key}");
    }
    println!("\nOAMD update timing (update blocks):");
    for (key, count) in &timings {
        println!("{count:7}  {key}");
    }
    println!(
        "\nOAMD object property changes ({}):",
        snapshot_changes.len()
    );
    for (frame, start, snapshot) in snapshot_changes.iter().take(40) {
        println!("frame {frame} sample {start}:");
        for (index, object) in snapshot.iter().enumerate() {
            println!(
                "   {index:2} {:7} {:4} active={} gain={:?} pos=({:.2},{:.2},{:.2}) size=({:.2},{:.2},{:.2}) snap={} zone={} elev={}",
                object.kind,
                object.label.map_or(String::new(), |l| l.to_string()),
                u8::from(object.active),
                object.gain_db,
                object.position[0],
                object.position[1],
                object.position[2],
                object.size[0],
                object.size[1],
                object.size[2],
                u8::from(object.channel_lock),
                object.zone_constraints,
                u8::from(object.elevation_enabled),
            );
        }
    }
    let samples = window * 1536;
    println!(
        "\ncore channel level (dBFS rms, bitstream order) then object level per {window}-frame window:"
    );
    for (frame, objects, core) in &object_rows {
        let core: Vec<String> = core.iter().map(|&e| db(e, samples)).collect();
        let objects: Vec<String> = objects.iter().map(|&e| db(e, samples)).collect();
        println!(
            "{:6.2}s | {} | {}",
            *frame as f64 * 1536.0 / 48000.0,
            core.join(""),
            objects.join("")
        );
    }
    println!("\nactive objects (level > -70 dBFS) and their position at the end of each window:");
    for (frame, energy, positions) in &trajectory {
        let mut row = String::new();
        for (index, (&energy, position)) in energy.iter().zip(positions).enumerate() {
            if energy > 0.0 && 10.0 * (energy / samples as f64).log10() > -70.0 {
                row.push_str(&format!(
                    "  obj{index} ({:.2},{:.2},{:.2})",
                    position[0], position[1], position[2]
                ));
            }
        }
        println!("{:6.2}s |{row}", *frame as f64 * 1536.0 / 48000.0);
    }
    println!("\n{layout} speaker level (dBFS rms) per window:");
    let labels: Vec<String> = layout
        .speakers()
        .iter()
        .map(|s| format!("{:>6}", s.label()))
        .collect();
    println!("        | {}", labels.join(""));
    for (frame, energy) in &channel_rows {
        let row: Vec<String> = energy.iter().map(|&e| db(e, samples)).collect();
        println!(
            "{:6.2}s | {}",
            *frame as f64 * 1536.0 / 48000.0,
            row.join("")
        );
    }
}
