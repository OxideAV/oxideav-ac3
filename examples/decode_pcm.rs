//! Decode an AC-3 / E-AC-3 elementary stream to raw interleaved 32-bit
//! float PCM through the registry decoder.
//!
//! `cargo run --release --example decode_pcm -- <in.ac3|in.ec3> <out.f32> [key=value ...]`
//!
//! Every `key=value` goes into the decoder's option bag, e.g.
//! `joc_layout=7.1.4` to render an object-audio (JOC) stream to that
//! speaker layout, or `channels=2` for the stereo downmix.

use oxideav_core::{
    CodecId, CodecParameters, CodecRegistry, Error, Frame, Packet, SampleFormat, TimeBase,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let (Some(input), Some(output)) = (args.next(), args.next()) else {
        return Err("usage: decode_pcm <in> <out.f32> [key=value ...]".into());
    };
    let data = std::fs::read(&input)?;
    let eac3 = data.len() > 5 && data[5] >> 3 > 10;
    let mut params = CodecParameters::audio(CodecId::new(if eac3 { "eac3" } else { "ac3" }));
    params.sample_format = Some(SampleFormat::F32);
    for pair in args {
        let (key, value) = pair.split_once('=').ok_or("options are key=value")?;
        if key == "channels" {
            params.channels = Some(value.parse()?);
        } else {
            params.options.insert(key, value);
        }
    }
    let mut registry = CodecRegistry::new();
    oxideav_ac3::register_codecs(&mut registry);
    let mut decoder = registry.first_decoder(&params)?;

    let mut pcm = Vec::new();
    let mut frames = 0_u64;
    let started = std::time::Instant::now();
    let mut drain =
        |decoder: &mut Box<dyn oxideav_core::Decoder>, pcm: &mut Vec<u8>| -> Result<(), Error> {
            loop {
                match decoder.receive_frame() {
                    Ok(Frame::Audio(frame)) => {
                        frames += u64::from(frame.samples);
                        pcm.extend_from_slice(&frame.data[0]);
                    }
                    Ok(_) => {}
                    Err(Error::NeedMore | Error::Eof) => return Ok(()),
                    Err(error) => return Err(error),
                }
            }
        };
    // The decoder frames the byte stream itself; feed it in chunks.
    for chunk in data.chunks(4096) {
        decoder.send_packet(&Packet::new(0, TimeBase::new(1, 48_000), chunk.to_vec()))?;
        drain(&mut decoder, &mut pcm)?;
    }
    decoder.flush()?;
    drain(&mut decoder, &mut pcm)?;
    let elapsed = started.elapsed().as_secs_f64();
    std::fs::write(&output, &pcm)?;
    let channels = (pcm.len() as u64 / 4).checked_div(frames).unwrap_or(0);
    let description = decoder.output_params();
    eprintln!(
        "{frames} sample frames x {channels} channels in {elapsed:.3} s ({:.1} x real time at 48 kHz); output_params: {}",
        frames as f64 / 48_000.0 / elapsed.max(1e-9),
        description.map_or("none (stream-defined shape)".to_string(), |p| format!(
            "{:?} channels, {:?}",
            p.channels, p.channel_layout
        )),
    );
    Ok(())
}
