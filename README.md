# oxideav-ac3

[![CI](https://github.com/OxideAV/oxideav-ac3/actions/workflows/ci.yml/badge.svg)](https://github.com/OxideAV/oxideav-ac3/actions/workflows/ci.yml) [![crates.io](https://img.shields.io/crates/v/oxideav-ac3.svg)](https://crates.io/crates/oxideav-ac3) [![docs.rs](https://docs.rs/oxideav-ac3/badge.svg)](https://docs.rs/oxideav-ac3) [![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Pure-Rust **AC-3 (Dolby Digital)** + **E-AC-3 (Enhanced AC-3 / Dolby
Digital Plus)** audio decoder + encoder — elementary streams per
ATSC A/52:2018 (= ETSI TS 102 366). Zero C dependencies.

Part of the [oxideav](https://github.com/OxideAV/oxideav-workspace)
framework but usable standalone.

[Engineering notes](ENGINEERING.md) cover the AC-3 and E-AC-3 pipelines, object rendering, measured interoperability and performance.

## Inspect a sync frame

For a raw elementary stream, `parse_sync_frame` identifies AC-3 or
E-AC-3 and reports the sample count and frame length. For PCM output,
register the codecs with `oxideav_ac3::register(&mut ctx)` and choose
the matching codec ID. Floating-point reconstruction can differ from
other decoders at the sample level.

```rust
fn main() -> std::io::Result<()> {
    let bytes = std::fs::read("input.ac3")?;
    if let Some(frame) = oxideav_ac3::container::parse_sync_frame(&bytes) {
        println!("{} bytes, {} samples at {} Hz", frame.len, frame.samples, frame.sample_rate);
    }
    Ok(())
}
```

## Installation

```toml
[dependencies]
oxideav-core = "0.1"
oxideav-ac3 = "0.0.12"
```

## Codec ID

- Codecs: `"ac3"` (decoder + encoder) and `"eac3"` (decoder + encoder);
  output sample format `S16` interleaved.

## Conformance corpus

With the separate OxideAV documentation checkout at `docs/` in the
workspace, run the 18 PCM comparisons and two framing checks explicitly.

```sh
cargo test -p oxideav-ac3 --test docs_corpus -- --ignored --nocapture
```

The tests read `docs/audio/ac3/fixtures/`. A missing or malformed
fixture fails the requested run. The default suite skips these tests.
Comparisons use per-channel PSNR thresholds because the decoder uses
floating-point arithmetic.

## License

MIT — see [LICENSE](LICENSE).
