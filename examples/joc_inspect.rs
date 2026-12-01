//! Inspect the object-audio (JOC / OAMD, ETSI TS 103 420) content of an
//! E-AC-3 elementary stream: carriage and parse statistics, the object
//! list with each object's activity and trajectory, and the level per
//! object and per output speaker of a chosen layout over time.
//!
//! `cargo run --release --example joc_inspect -- <file.ec3> [layout] [window-frames] [objects.f32]`
//!
//! `layout` is a `joc_layout` name (default `7.1.4`); the time lines
//! print one row per `window-frames` syncframes (default 16 ≈ 0.5 s).
//! A fourth argument names a file that receives the reconstructed
//! object essences as raw interleaved 32-bit float PCM (one channel
//! per object, delayed by the 577-sample filter-bank pair).

use std::collections::BTreeMap;

use oxideav_ac3::eac3::joc_renderer::JocRenderer;
use oxideav_ac3::eac3::{Eac3DecoderState, JocLayout, decode_eac3_packet};

const FRAME: usize = 1536;

fn db(energy: f64, count: usize) -> String {
    if energy <= 0.0 || count == 0 {
        return "  -inf".into();
    }
    format!("{:6.1}", 10.0 * (energy / count as f64).log10())
}

fn count(map: &mut BTreeMap<String, usize>, key: String) {
    *map.entry(key).or_default() += 1;
}

fn print_counts(title: &str, map: &BTreeMap<String, usize>) {
    println!("\n{title}:");
    for (key, count) in map {
        println!("{count:7}  {key}");
    }
}

/// What one object did over the stream.
#[derive(Default)]
struct ObjectSummary {
    kind: String,
    active_frames: usize,
    energy: f64,
    low: [f32; 3],
    high: [f32; 3],
    sized: bool,
    locked: bool,
    zoned: bool,
    outside: bool,
    diverged: bool,
    screen: bool,
}

#[allow(clippy::too_many_lines)]
fn main() {
    let mut args = std::env::args().skip(1);
    let path = args
        .next()
        .expect("usage: joc_inspect <file.ec3> [layout] [window] [objects.f32]");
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
    let mut statuses = BTreeMap::new();
    let mut residues = BTreeMap::new();
    let mut shapes = BTreeMap::new();
    let mut modes = BTreeMap::new();
    let mut programs = BTreeMap::new();
    let mut timings = BTreeMap::new();
    let mut payload_bytes = (usize::MAX, 0_usize, usize::MAX, 0_usize);
    let mut clip_gain = (f32::INFINITY, 0.0_f32);
    let mut summaries: Vec<ObjectSummary> = Vec::new();
    let mut object_energy: Vec<f64> = Vec::new();
    let mut channel_energy = vec![0.0_f64; channels];
    let mut core_energy = [0.0_f64; 16];
    let mut core_channels = 0;
    let mut window_frames = 0;
    let mut rows = Vec::new();
    while pos + 6 <= data.len() {
        if data[pos] != 0x0b || data[pos + 1] != 0x77 {
            pos += 1;
            continue;
        }
        let frame_bytes =
            |at: usize| ((usize::from(data[at + 2]) & 7) << 8 | usize::from(data[at + 3])) * 2 + 2;
        // One independent syncframe plus its dependent syncframes.
        let mut end = pos + frame_bytes(pos);
        if end > data.len() {
            break;
        }
        while end + 6 <= data.len()
            && data[end] == 0x0b
            && data[end + 1] == 0x77
            && data[end + 2] >> 6 == 1
            && end + frame_bytes(end) <= data.len()
        {
            end += frame_bytes(end);
        }
        let decoded = decode_eac3_packet(&mut state, &data[pos..end]);
        pos = end;
        frames += 1;
        let mut status = format!("{:?}", state.joc_status);
        match &decoded {
            Err(error) => status = format!("{status}, decode: {error}"),
            Ok(frame) => {
                let pcm = state.indep_pcm_f32();
                let n = frame.channels as usize;
                core_channels = core_channels.max(n.min(16));
                for sample in pcm.chunks_exact(n) {
                    for (energy, &value) in core_energy.iter_mut().zip(sample) {
                        *energy += f64::from(value) * f64::from(value);
                    }
                }
                if let Some(metadata) = frame.joc_metadata() {
                    let (objects, joc_channels, dmx, _, complexity) = metadata.header();
                    count(
                        &mut shapes,
                        format!(
                            "joc_num_objects={objects} joc_num_channels={joc_channels} joc_dmx_config_idx={dmx} complexity_index_type_a={complexity}"
                        ),
                    );
                    let (oamd_len, joc_len) =
                        (metadata.oamd_payload().len(), metadata.joc_payload().len());
                    payload_bytes = (
                        payload_bytes.0.min(oamd_len),
                        payload_bytes.1.max(oamd_len),
                        payload_bytes.2.min(joc_len),
                        payload_bytes.3.max(joc_len),
                    );
                    clip_gain = (
                        clip_gain.0.min(metadata.clip_gain()),
                        clip_gain.1.max(metadata.clip_gain()),
                    );
                    count(
                        &mut residues,
                        format!("JOC payload: {} padding bits", metadata.joc_padding_bits()),
                    );
                    for parameters in metadata.object_parameters() {
                        count(
                            &mut modes,
                            match parameters {
                                None => "not present (matrix reused)".to_string(),
                                Some(parameters) => format!(
                                    "bands={:2} {} points={}",
                                    parameters.bands,
                                    if parameters.steep { "steep " } else { "smooth" },
                                    parameters.points
                                ),
                            },
                        );
                    }
                    match renderer.render_program(
                        metadata,
                        pcm,
                        n,
                        frame.acmod,
                        frame.lfeon,
                        &frame.dep_locations,
                    ) {
                        Err(error) => status = format!("{status}, render: {error}"),
                        Ok(output) => {
                            let object_pcm = renderer.last_object_pcm();
                            let objects = usize::from(objects);
                            if dump_path.is_some() {
                                for sample in 0..FRAME {
                                    for object in 0..objects {
                                        dump.extend_from_slice(
                                            &object_pcm[object * FRAME + sample].to_le_bytes(),
                                        );
                                    }
                                }
                            }
                            object_energy.resize(objects, 0.0);
                            let mut frame_energy = vec![0.0_f64; objects];
                            for (energy, samples) in frame_energy
                                .iter_mut()
                                .zip(object_pcm.as_chunks::<FRAME>().0)
                            {
                                *energy = samples
                                    .iter()
                                    .map(|&v| f64::from(v) * f64::from(v))
                                    .sum::<f64>();
                            }
                            for (sum, energy) in object_energy.iter_mut().zip(&frame_energy) {
                                *sum += energy;
                            }
                            for sample in output.chunks_exact(channels) {
                                for (energy, &value) in channel_energy.iter_mut().zip(sample) {
                                    *energy += f64::from(value) * f64::from(value);
                                }
                            }
                            if let Some(error) = renderer.last_oamd_error() {
                                count(&mut residues, format!("OAMD payload: {error}"));
                            } else if let Some(oamd) = renderer.last_oamd() {
                                count(
                                    &mut residues,
                                    format!(
                                        "OAMD object element: {} padding bits",
                                        oamd.object_element_residue()
                                    ),
                                );
                                let last = oamd.snapshot(oamd.update_count() - 1);
                                let kinds: Vec<&str> =
                                    last.iter().map(|object| object.kind).collect();
                                let mut program = String::new();
                                let mut run = 0;
                                for (index, kind) in kinds.iter().enumerate() {
                                    run += 1;
                                    if kinds.get(index + 1) != Some(kind) {
                                        program.push_str(&format!("{run} x {kind}  "));
                                        run = 0;
                                    }
                                }
                                count(
                                    &mut programs,
                                    format!(
                                        "{program}trim element: {}",
                                        oamd.trim().map_or("none".to_string(), |(warp, global)| {
                                            format!("warp_mode={warp} global_trim_mode={global}")
                                        })
                                    ),
                                );
                                for update in 0..oamd.update_count() {
                                    let (start, ramp) = oamd.update_timing(update);
                                    count(
                                        &mut timings,
                                        format!(
                                            "blocks={} start_sample={start} ramp_duration={ramp}",
                                            oamd.update_count()
                                        ),
                                    );
                                }
                                // Per JOC object (the LFE object is the
                                // bypassed channel).
                                let dynamic: Vec<_> =
                                    last.iter().filter(|object| object.kind != "lfe").collect();
                                summaries.resize_with(dynamic.len(), ObjectSummary::default);
                                for ((summary, object), &energy) in
                                    summaries.iter_mut().zip(dynamic).zip(&frame_energy)
                                {
                                    summary.kind = match object.label {
                                        Some(label) => format!("{} {label}", object.kind),
                                        None => object.kind.to_string(),
                                    };
                                    // Louder than -70 dBFS over the frame.
                                    if energy / FRAME as f64 > 1.0e-7 {
                                        if summary.active_frames == 0 {
                                            summary.low = object.position;
                                            summary.high = object.position;
                                        }
                                        summary.active_frames += 1;
                                        summary.energy += energy;
                                        for axis in 0..3 {
                                            summary.low[axis] =
                                                summary.low[axis].min(object.position[axis]);
                                            summary.high[axis] =
                                                summary.high[axis].max(object.position[axis]);
                                        }
                                        summary.sized |= object.size != [0.0; 3];
                                        summary.locked |= object.channel_lock;
                                        summary.zoned |= object.zone_constraints != 0
                                            || !object.elevation_enabled;
                                        summary.outside |= object.distance.is_some();
                                        summary.diverged |= object.divergence != 0.0;
                                        summary.screen |= object.screen_reference;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        count(&mut statuses, status);
        window_frames += 1;
        if window_frames == window {
            let positions: Vec<[f32; 3]> = renderer.last_oamd().map_or(Vec::new(), |oamd| {
                oamd.snapshot(oamd.update_count() - 1)
                    .iter()
                    .filter(|object| object.kind != "lfe")
                    .map(|object| object.position)
                    .collect()
            });
            rows.push((
                frames,
                std::mem::take(&mut object_energy),
                core_energy,
                channel_energy.clone(),
                positions,
            ));
            channel_energy.fill(0.0);
            core_energy = [0.0; 16];
            window_frames = 0;
        }
    }
    if let Some(path) = dump_path {
        std::fs::write(path, &dump).expect("write object dump");
    }

    println!(
        "{frames} access units, {} concealed",
        state.frames_zero_filled
    );
    print_counts(
        "object-audio carriage / render status (access units)",
        &statuses,
    );
    print_counts("payload parse residue (access units)", &residues);
    print_counts("JOC configuration (access units)", &shapes);
    if payload_bytes.1 != 0 {
        println!(
            "         OAMD payload {}..{} bytes, JOC payload {}..{} bytes, joc_clipgain {}..{}",
            payload_bytes.0,
            payload_bytes.1,
            payload_bytes.2,
            payload_bytes.3,
            clip_gain.0,
            clip_gain.1
        );
    }
    print_counts("JOC side information per object (object-frames)", &modes);
    print_counts("OAMD program (access units)", &programs);
    print_counts("OAMD update blocks", &timings);

    println!("\nobjects (active = louder than -70 dBFS over a syncframe):");
    for (index, summary) in summaries.iter().enumerate() {
        if summary.active_frames == 0 {
            println!("  object {index:2} {:9} never active", summary.kind);
            continue;
        }
        let mut notes = Vec::new();
        for (flag, note) in [
            (summary.sized, "has size"),
            (summary.locked, "channel lock"),
            (summary.zoned, "zone constraints"),
            (summary.outside, "outside the room"),
            (summary.diverged, "divergence"),
            (summary.screen, "screen anchored"),
        ] {
            if flag {
                notes.push(note);
            }
        }
        println!(
            "  object {index:2} {:9} active in {:5} frames, {} dBFS, x {:.2}..{:.2} y {:.2}..{:.2} z {:.2}..{:.2} {}",
            summary.kind,
            summary.active_frames,
            db(summary.energy, summary.active_frames * FRAME),
            summary.low[0],
            summary.high[0],
            summary.low[1],
            summary.high[1],
            summary.low[2],
            summary.high[2],
            notes.join(", ")
        );
    }

    let samples = window * FRAME;
    println!(
        "\nper {window}-frame window: decoded channel level (dBFS, coded order) | object level | active objects with position at the window's end"
    );
    for (frame, objects, core, _, positions) in &rows {
        let core: Vec<String> = core[..core_channels]
            .iter()
            .map(|&e| db(e, samples))
            .collect();
        let levels: Vec<String> = objects.iter().map(|&e| db(e, samples)).collect();
        let mut active = String::new();
        for (index, (&energy, position)) in objects.iter().zip(positions).enumerate() {
            if energy / samples as f64 > 1.0e-7 {
                active.push_str(&format!(
                    "  #{index} ({:.2},{:.2},{:.2})",
                    position[0], position[1], position[2]
                ));
            }
        }
        println!(
            "{:6.2}s | {} | {} |{active}",
            *frame as f64 * FRAME as f64 / 48000.0,
            core.join(""),
            levels.join("")
        );
    }
    println!("\n{layout} speaker level (dBFS) per window:");
    let labels: Vec<String> = layout
        .speakers()
        .iter()
        .map(|s| format!("{:>6}", s.label()))
        .collect();
    println!("        | {}", labels.join(""));
    for (frame, _, _, energy, _) in &rows {
        let row: Vec<String> = energy.iter().map(|&e| db(e, samples)).collect();
        println!(
            "{:6.2}s | {}",
            *frame as f64 * FRAME as f64 / 48000.0,
            row.join("")
        );
    }
}
