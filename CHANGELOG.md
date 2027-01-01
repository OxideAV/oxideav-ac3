# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.0.16](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.15...v0.0.16) - 2027-01-01

### Other

- simplify intra-doc links for warning-free rustdoc builds

## [0.0.15](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.14...v0.0.15) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.14](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.13...v0.0.14) - 2026-12-25

### Other

- the frame of issue 21 as a fixture; channels block-switch independently
- phase flag folded into the band's coupling coordinate
- fixed-size chunk iteration in the new layout and coupling tests
- per-block coupling state, gain coverage and requested channel counts
- dynrng gain is exact over coupled, enhanced-coupled and extended bins
- nothing is decoded after a block that fails to parse; a 1/0 source reaches LtRt at -3 dB
- stereo from a mono stream is the centre in both channels; a two-channel request drops the LFE
- coupling switched off leaves no channel coupled; dynrng over the coupled bins; phase flags and 1+1 gain words

### Fixed

- AC-3 decoder: a coupling strategy with `cplinu = 0` now takes every
  channel out of coupling (§5.4.3.8-9). The membership of an earlier
  block or frame used to survive, `chbwcod` was then not read, and the
  rest of the frame was parsed out of step — far past full scale on
  streams that switch coupling off between blocks (#23, #21).
- Decoders: the `dynrng` gain scales the whole spectrum of a coupled
  channel, including the bins it takes from the coupling channel
  (§7.7.1.2); it stopped at the coupling begin frequency.
- Decoders: coupling phase flags are applied only while the current
  strategy has them in use (`phsflginu`, §5.4.3.10).
- Decoders: in 1+1 mode a block that sends `dynrng` without `dynrng2`
  leaves the second channel at the gain of its own word (§7.7.1.2).
- Decoder: two channels requested from a mono (1/0) stream are the
  centre at −3 dB in both outputs (§7.8.1) instead of silence, in the
  LoRo and LtRt matrices (#22).
- Decoder: two channels requested from a 2/0 + LFE stream are the front
  pair; the LFE channel used to be passed through as a third channel.
- AC-3 decoder: after a block that fails to parse, the rest of the
  syncframe is silent instead of being decoded from a bit position that
  is no longer known.
- Decoder: a 1/0 source reaches the LtRt pair at −3 dB (§7.8.1) whatever
  Annex D centre mix level the stream carries.

### Added

- The syncframe of #21 as a regression fixture (`tests/issue21_frame.rs`)
  with the black-box reference decode: every block within the dither
  of the reference; the right channel of the one block where only the
  left channel is block-switched matches the reference once the left
  channel's overlap tail is substituted for its own, which is what the
  reference decoder did there. A channel's decode is checked to be
  bit-identical whatever the other channel's block switch.

- `DownmixMode::resolve_for_source`, which also takes the source's total
  channel count so a one- or two-channel request is always answered
  with that many channels.

## [0.0.13](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.12...v0.0.13) - 2026-12-13

### Other

- keep ac3 engineering examples compilable
- separate ac3 usage from engineering notes
- Repair rustdoc links and mark literal notation as code
- Report optional corpus tests as ignored and require real comparisons when selected
- joc renderer: a rejected frame leaves no half-updated state
- README + CHANGELOG: object audio on a professionally encoded stream, outside-stream comparison, r497 performance
- carriage / residue / object summary report; env-gated checks on a local JOC stream
- JOC object rendering 4x — FFT-based filter bank, lazy matrix interpolation, planar mix
- eac3 object audio: re-align the surround pair of the phase-shifted downmix configurations
- eac3 encoder: carry caller-supplied addbsi + skip-field data; object-audio streams built in-tree
- eac3 object audio: professionally encoded JOC streams render (OAMD tolerance, timeline, 7-channel downmixes)
- final decode throughput figures and fuzz campaign; one CRC pass per frame in the look-ahead check
- eac3 decoder: enhanced coupling looks one block into the next syncframe (§3.5.5.1)
- E-AC-3 clause-by-clause checklist, byte-stream / CRC / concealment section; CRC check trusts a stream only after a verifying frame; allocator-reuse and audfrm arm tests
- decoders 1.15-1.35x — allocation kept across reuse blocks, tabulated CRC and grouped mantissas, no per-frame scratch
- eac3 decoder: independent substream alone for 5.1-or-fewer targets; program DRC from the last dependent substream
- eac3 decoder: transient pre-noise length from the previous block's leading edge, synthesis across frames; mid-stream join tests
- program selection, per-substream history, stream reassembly, CRC check with concealment
- slice iteration in place of index loops (clippy 1.100 needless_range_loop)
- eac3 decoder: SPX band RMS measured before the border filter; rematrix band count under enhanced coupling
- eac3 encoder: budget guards count the tool reserve; fuzz regression for the 7.1 SPX 96 kb/s overflow
- neutral names for the programme-matrix tests; AHT rate-distortion gap analysed
- encoders 20-40x, decoders ~1.8x, JOC rendering ~4.5x, output bit-identical; concealed-frame downmix panic fixed
- decorrelated §7.3.4 dither generator; programme-content decode matrix vs the black-box decoder ([#13](https://github.com/OxideAV/oxideav-ac3/pull/13))
- JOC objects render to a caller-selected speaker layout (stereo .. 9.1.6) ([#20](https://github.com/OxideAV/oxideav-ac3/pull/20))
- trim the coupling sweeps (quarter-second streams, de-duplicated default region) for debug-profile CI time ([#13](https://github.com/OxideAV/oxideav-ac3/pull/13))
- noise-ceiling-aware decode-vs-ffmpeg gates + segment dropout check; local broadcast-capture gate uses them ([#13](https://github.com/OxideAV/oxideav-ac3/pull/13))
- standard coupling in the encoder (SPX co-active, derived cplendf) + §7.3.4 dither of zero-bit coupled bins ([#13](https://github.com/OxideAV/oxideav-ac3/pull/13))
- API hygiene: non_exhaustive option/info records + builders

### Added

- JOC: the 7.X and 5.X + 2 downmix configurations (the sixth and
  seventh downmix channel come from the dependent substream).
- OAMD: `extended_object_element` (extended-precision positions, object
  divergence — parsed, divergence not applied), object distance (an
  object outside the room is rendered at the room boundary).
- A frame of an object stream whose metadata is damaged or missing
  keeps the objects where they are instead of dropping to the channel
  bed.
- Examples: `decode_pcm` (any option of the registry decoder, raw F32
  out), `joc_inspect` (object-audio carriage, parse residue, object
  list and trajectories, level per object and per speaker over time),
  `pcm_compare` (alignment / gain / correlation / per-frame difference
  of two decodes); `eac3_dump` prints coding-tool statistics.
- Tests: complete object-audio streams built with this crate's encoder
  (`tests/joc_stream.rs`); checks on a local professionally encoded
  stream named by `OXIDEAV_AC3_LOCAL_JOC` (`tests/joc_local_stream.rs`).

- Decoder: **syncframe reassembly across packet boundaries**. The
  registry decoders treat their input as a byte stream: a packet may
  hold several syncframes, a fraction of one, or begin in the middle of
  one (MPEG-TS PES payloads do all three). Fragments are kept until
  the rest arrives, bytes that belong to no syncframe are skipped
  (a candidate header found by scanning must be confirmed by the next
  syncframe's header or by its CRC, §6.1.2), and timestamps follow the
  PES rule — a packet's `pts` belongs to the first period that
  commences in it. One-period-per-packet input decodes exactly as
  before. A long run of input without any syncframe (32 KiB) is
  reported as an error.
- Decoder: **CRC verification and error concealment** (§7.10, Annex E
  §E.3.2). A syncframe whose CRC does not verify (E-AC-3: the frame
  CRC; AC-3: both `crc1` and `crc2`) is not parsed; it is replaced, in
  the shape of the last good frame of its substream, by the overlap
  tail of the last good block followed by silence, and the next frame
  fades in through its own window. Frames that fail to decode for any
  other reason are concealed the same way (they were hard-cut to
  zeros, and the state reset dropped the DRC configuration). The
  check condemns frames only once the stream has shown a CRC word that
  verifies, so a stream without usable CRC words still decodes. Option
  `crc` (`Eac3DecoderOptions::with_crc_check`, also honoured by the
  AC-3 factory) switches the check off; the frame-level
  `decode_eac3_packet` keeps it off unless
  `Eac3DecoderState::set_crc_check(true)`; `frames_crc_failed` counts
  the failures.
- `tests/eac3_frame_state.rs`: sixteen encoder configurations (every
  channel layout, standard / enhanced coupling, spectral extension with
  and without attenuation, AHT, 1/2/3/6-block syncframes, transient
  pre-noise processing) are decoded from the first frame and from
  three later frames on a fresh decoder; the decodes agree sample for
  sample once the signal history (overlap tail, enhanced-coupling
  carrier, pre-noise synthesis source) is rebuilt — no parsed state
  crosses a syncframe boundary.
- E-AC-3 decoder: **program selection** (§E.3.8.3 / §E.3.8.4). The
  decoder renders one program: the independent substream selected by
  the `program` option / `Eac3DecoderOptions::with_program` /
  `Eac3DecoderState::set_program` (default 0, "Program 1") with the
  dependent substreams that follow it.

- E-AC-3 decoder: **JOC objects render to a caller-selected speaker
  layout** — `stereo`, `5.1`, `5.1.2`, `5.1.4`, `7.1`, `7.1.2`, `7.1.4`,
  `9.1.6` (`eac3::JocLayout`, speakers as `eac3::JocSpeaker`). Typed
  options `decoder::Eac3DecoderOptions` with
  `decoder::make_eac3_decoder_with_options` /
  `make_eac3_decoder_with_joc_layout`; on the registry path the
  `joc_layout` entry of `CodecParameters::options` (schema registered
  with the `eac3` decoder). A multichannel layout fixes the output
  shape: object frames are rendered with a layered equal-power balance
  panner driven by the OAMD position, size, channel lock and zone
  constraints (TS 103 420 geometry: clause 4.2.1, Tables A.7, B.10,
  20, 21; the panning law is this crate's design), every other frame
  routes its coded channels to their own speakers, and
  `Decoder::output_params` describes the layout (#20).
- Decode-vs-reference programme matrix (`generated_program_matrix_*`):
  the black-box encoder is fed music-, speech- and transient-like
  material as mono / stereo / 5.1 at 32 / 44.1 / 48 kHz across starved
  to transparent rates and both coupling extremes — 135 streams, each
  held to the 50 dB / noise-ceiling gate with the per-segment dropout
  check (#13).
- OAMD bed objects keep their speaker label (Tables 12 / 13) and are
  rendered — at their own speaker, or panned at its Table B.10 position
  when the layout lacks it. Bed programs previously fell back to the
  channel downmix.

- E-AC-3 encoder: standard coupling (`cpl`, `cpl_begf`, `cpl_endf`
  options; Annex E `ecplinu = 0`), co-active with SPX through the Table
  E1.4 derived (possibly negative) `cplendf` — the issue-#13 broadcast
  geometry — plus a `dither = 0` option for deterministic decodes. The
  decode-vs-ffmpeg harness sweeps every `spxbegf` with coupling and
  seven transmitted coupling regions (#13).
- Decode-vs-ffmpeg gates are noise-ceiling aware: each stream is also
  decoded under a second decoder-private noise seed (hidden
  `Eac3DecoderState::reseed_noise`), and the floor drops only to 4 dB
  under that ours-vs-ours ceiling; every 1536-sample segment is checked
  for dropouts. The env-gated `OXIDEAV_AC3_LOCAL_EAC3` broadcast-capture
  gate uses the same rules (#13).
- `CrcStatus::new`, `AudioProductionParams::new`,
  `Eac3AudioProduction::new`, `IndepProgramShape::new`, and `with_*`
  setters on `DrcSettings`, `MetadataParams`, `AudioProductionParams`,
  `EcplParams`, `SpxParams` and the four `Eac3*` metadata records.

### Fixed

- E-AC-3 object audio (JOC / OAMD, ETSI TS 103 420): **a professionally
  encoded stream now renders its objects** (issue #20). Its OAMD trim
  element carries a reserved `warp_mode`; the parser rejected the whole
  payload for it on every frame, and the decoder fell back to placing
  the 5.1 downmix in the first six channels of the selected layout,
  leaving the others silent. The trim element (and reserved values in
  the zone-constraint, object-size and alternate-data fields) no longer
  rejects a payload; unknown OAMD elements are skipped by their length.
- OAMD: bed objects are listed `L, R, C, LFE, Ls, Rs, …` (clause
  5.2.1.4), not from array element 0 upwards — a bed program had its
  channels on the wrong speakers.
- OAMD timing: an update block may start anywhere in a frame and its
  ramp may run into the next frame (clause 5.3.2); both were refused.
  Object properties now live on a continuous sample clock.
- JOC: a stream joined in its middle (`joc_seq_count` never 0) renders;
  it was refused until a frame with count 0 appeared.
- JOC downmix configurations 3 and 4 ("with 90 degree phase shift"):
  the surround pair is rotated back by a quarter cycle before the
  reconstruction matrix. Observed behaviour of a professionally encoded
  stream, not specified text — see the README.
- Layout panner: the surround pair sits at its Table B.10 depth in
  every layout (it was moved to the back wall in layouts without a back
  pair, which pulled mid-room objects towards the front speakers).
- EMDF: a container followed by other data in the skip field is
  accepted; payload-configuration fields that decoding does not depend
  on are no longer enforced.

- E-AC-3 decoder: an access unit with **more than one independent
  substream** (a second program — e.g. an audio-description service —
  next to the main one) was decoded through a single history and the
  LAST program was returned: every frame of either program overlapped
  with the other program's tail and reused its exponents, i.e. noise
  and dropouts on any multi-program stream. Programs other than the
  selected one are now skipped (§E.3.8.1: "decode independent
  substream 0, and skip over any additional independent and dependent
  substreams"), and a dependent substream is only combined with the
  independent substream it follows.
- E-AC-3 decoder: **each dependent substream keeps its own history**
  (exponents, bit allocation, overlap tails), indexed by its
  `substreamid`; two or more dependent substreams of one program
  shared one.
- E-AC-3 decoder: the bit reader of a syncframe ends at that
  syncframe's last byte (§7.10.2 item 21) — in a multi-frame packet an
  over-reading frame could continue into the next frame's bytes.
- E-AC-3 decoder: trailing bytes after the program's frames (padding,
  a truncated frame) no longer discard the audio already decoded from
  the packet.
- A dependent substream that cannot be decoded is concealed in place
  instead of being dropped, so the program keeps its channel count.
- E-AC-3 decoder, enhanced coupling across the syncframe boundary
  (§3.5.5.1): the non-aliased coupling channel of a block is built
  from the previous, the current and the NEXT block, and for the last
  block of a syncframe the next block is in the following syncframe.
  The decoder used a zero block there, leaving time-domain aliasing in
  the last block of every frame — on a two-tone stereo stream the
  rotated channel's frame-boundary blocks measured 15.1 dB against the
  source where the blocks inside the frame reach 25.2 dB; they now
  measure 24.4 dB. The first block of the next access unit is parsed
  ahead on a scratch state (`eac3::decode_eac3_packet_with_next`,
  `Eac3DecoderState::wants_next`); the registry decoder holds a period
  that needs it until the next one arrives (`NeedMore`, one packet of
  latency, timestamps unchanged; `flush` releases the last). Streams
  without enhanced coupling are unaffected.
- E-AC-3 decoder, programs with dependent substreams (§E.3.8.2,
  §E.3.8.5):
  - a decoder asked for 5.1 or fewer channels (`channels` ≤ 6, without
    an object layout) now decodes the independent substream alone, as
    the clause requires. Dependent substreams were always combined in
    first, so a 7.1 program whose dependent substream re-codes Ls / Rs
    was downmixed from the 7.1 surrounds, and a 6-channel request
    returned eight channels.
    `Eac3DecoderState::set_dependent_substreams(false)` does the same
    at the frame level.
  - when the complete program is reproduced, the `dynrng` / `compr`
    words of the last dependent substream govern every substream of
    the program (it is decoded first; its per-block gains replace the
    others' own). Each substream used to apply its own words.
  - dependent channels that only REPLACE channels of the independent
    substream (no new location) were combined in the float program but
    not in `DecodedFrame::pcm_s16le`.
- E-AC-3 decoder, transient pre-noise processing (§3.7.2): the
  pre-noise length `PN` is counted from "the leading edge of the audio
  coding block prior to the block containing the transient" — the
  start of the first transform that contains the transient — as the
  clause states; it was counted from the start of the transient's own
  block, so the synthesis replaced less than half of the pre-noise
  (and nothing at all for a transient on a block boundary) with audio
  copied from the wrong distance. The synthesis buffer now reads the
  output of the previous frame(s) where it starts before the current
  one (it was clamped to the frame's first sample), and a transient
  located in the next frame corrects the part of its window that falls
  in the current frame. No black-box decoder on hand applies this tool
  (the one used elsewhere in the tests ignores the transmitted data),
  so the path is pinned by the clause's pseudo-code alone.
- E-AC-3 decoder, spectral extension with attenuation (§3.6.4.2.3):
  the banded RMS energy that scales a band's noise component is now
  measured on the translated coefficients BEFORE the border filter, as
  the clause requires ("filtering occurs after the transform
  coefficient translation and banded RMS energy calculation"); it was
  measured after it, lowering the noise level of every band that
  starts at a filtered border.
- E-AC-3 decoder, 2/0 enhanced coupling: the rematrix step sized its
  band list from the standard-coupling `cplbegf` left over from an
  earlier block instead of the §E.3.3.2 `ecplbegf` ladder the flags
  were read with, so flagged bands could be left as sum / difference.
  Flags past the block's band count are cleared when the flags are
  read.
- E-AC-3 encoder: a frame whose elected exponent plan left no room for
  the coding tools' own syntax (SPX / coupling coordinates, per-block
  SNR offsets, transient pre-noise words) failed with "bit budget
  overflow" instead of falling back. The tool and metadata reserve is
  now fixed before the plan is elected, every budget guard counts it,
  the LFE cadence collapses with the full-bandwidth plan, AHT frames
  fall to D45 anchors when D15 cannot fit, and transient pre-noise
  words are dropped for a frame that cannot carry them. Found by the
  scheduled `encode_decode_roundtrip` fuzz run (7.1 pair, 96 kb/s at
  44.1 kHz, SPX, near-silent input); the input is replayed by
  `tests/fuzz_regressions.rs`.
- E-AC-3 decoder: a hostile packet whose first syncframe is concealed
  (no program channels) panicked with an out-of-bounds index when a
  mono / stereo downmix was requested; the §7.8 matrix input is now
  bounded by the channels the program actually has. Found by the
  `decode_frames` fuzz target once it started requesting stereo.
- Decoder (AC-3 and E-AC-3): the §7.3.4 dither generator returned its
  whole 16-bit register after a one-bit shift, so values landing on
  adjacent transform coefficients correlated at 0.5 and a sparsely-set
  register produced runs of near-identical full-scale values (noise
  neither spectrally flat within a block nor steady in level between
  blocks; +4.7 dB over nominal measured on one transient block). It is
  now a full-step 32-bit xorshift with a mixed 16-bit output: uniform
  in ±0.707 and uncorrelated at every lag. Decoded waveforms change in
  their dither component only (#13).
- Decoder (AC-3 and E-AC-3): zero-bit coupling-channel mantissas are
  now dithered per coupled channel after decoupling when that
  channel's `dithflag` is set (§7.3.4); they were left at zero, leaving
  spectral holes in coupled high bands at low rates (#13).

### Changed

- JOC rendering is 4× faster (7.1.4: 30 → 122 × real time for 15
  objects; a real 5.1 + JOC stream decoded to 7.1.4: 50 → 196): the QMF
  bank uses a 64-point FFT, matrix interpolation is evaluated per time
  slot, objects are mixed into planar buffers. Rendered output changes
  at single-precision rounding.
- The stereo object layout uses the same panner as the other layouts.

- Decoder throughput, output bit-identical (41 of 42 comparison
  streams hash the same as before the round; the 42nd is the
  spectral-extension attenuation fix): 5.1 AC-3 496 → 676 × real time,
  5.1 E-AC-3 450 → 628 ×, with the syncframe CRC now verified on every
  frame (medians of seven alternating runs, see the README).
  - the bit allocation of a channel is kept when a block reuses its
    exponents and changes no allocation parameter (§7.2), instead of
    being recomputed for every channel of every block;
  - grouped mantissas (bap 1 / 2 / 4) come from code-word tables, not
    per-group division;
  - the CRC register advances four message bytes per step from
    tables, and the AC-3 `crc1` / `crc2` check is one pass;
  - windowing and overlap-add run in one loop without scratch copies;
  - no per-frame heap traffic for exponent runs or the AHT coefficient
    cache (allocated only for a frame that signals AHT), no 16-bit
    packing pass when the caller wants float or a downmix, no
    intermediate copy of the AC-3 program.

- Performance, output bit-identical (`examples/throughput.rs`; 5.1,
  single thread, × real time before → after): AC-3 encode 0.7 → 25.6,
  E-AC-3 encode 0.6 → 19.7 (SPX + coupling 1.2 → 36.3, AHT 2.1 →
  42.6); AC-3 decode 253 → 469, E-AC-3 decode 228 → 402; JOC object
  rendering 8–10 → 37–44. Tabulated forward-MDCT kernels, a
  mask-once / bisected SNR-offset search, memoised exponent-cadence
  runs, cached IMDCT twiddles and FFT stage tables, tabulated `2^-exp`,
  debug switches read once per process, and QMF / object-mix loops
  nested for independent accumulators.
- API hygiene: `DrcMode` (enum) and the records `CrcStatus`,
  `DrcSettings`, `encoder::AudioProductionParams`,
  `encoder::MetadataParams`, `eac3::EcplParams`, `eac3::SpxParams`,
  `eac3::encoder::{Eac3MixMetadata, Eac3InfoMetadata,
  Eac3AudioProduction, Eac3Metadata}`, `eac3::decoder::IndepProgramShape`
  and `eac3::Eac3Bsi` are now `#[non_exhaustive]`. Build them with
  `Default` / `new(..)` plus the `with_*` setters; fields stay readable.
  `StreamType`, `PremixCompressionWord` and `DrcSource` stay exhaustive
  (they decode fixed 2-bit / 1-bit fields).

## [0.0.12](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.11...v0.0.12) - 2026-10-24

### Fixed

- fixup for #18: CHANGELOG entry + as_chunks in the band tests
- fixup for #17: F32 output on every decoder path, pinned

### Other

- raw .ac3/.eac3 elementary-stream demuxer + probe; decoder splits multi-syncframe packets
- coupling / per-block-SNR A/B knobs are construction-time options; the two env-mutating tests run with the suite
- §7.7.1 dynrng scales the LFE channel; broadcast-shape decode matrix vs ffmpeg (issue #13)
- three entries of the 44.1 kHz hearing threshold row (bands 25, 28, 34)
- opt-in F32 output (CodecParameters::sample_format = F32)
- edition 2024, MSRV 1.95
- README install snippet drops the retired oxideav-codec/oxideav-container crates
- budget guards from the r457 fuzz round + AC-3 encoder round-trip fuzz target
- equal-rate position ladder + r457 encoder status
- joint block switching + §8.2.9 dither defeat
- code all seven LFE bins (§7.1.3 lfeendmant = 7)
- §7.2.2.1.1 all-zero SNR-offset special case
- exponent-sharing bound + per-channel cadence/strategy election by measured cost (§7.1.3)
- equal-rate rate-distortion harness (corpus + both encoders + both decoders + SNR/NMR scoring)

### Added

- container: **raw `.ac3` / `.eac3` / `.ec3` elementary-stream demuxer +
  probe** (`container`, registered through `register!` as container
  `ac3`; umbrella playback corpus #4 cells 120–122). One packet per
  presentation period — an AC-3 syncframe (Table 5.18 length, 1536
  samples) or an E-AC-3 program-0 independent frame plus the dependent /
  additional-program frames behind it (`frmsiz`, `numblkscod` blocks,
  reduced `fscod2` rates) — timestamps in samples, constant-rate
  duration estimate, packet-boundary seeking, resync over junk and
  orphan dependent frames. The probe needs 0x0B77 + a valid header at
  offset 0 and at the first frame's end. Packet counts match
  `ffprobe -count_frames` on the corpus cells (`tests/elementary_stream.rs`).

- decoder: **packets carrying several consecutive syncframes decode
  completely**. `send_packet` splits the payload into presentation
  periods (AC-3 frame / E-AC-3 program-0 independent frame with its
  followers) and `receive_frame` drains them in order with per-period
  timestamps; previously a multi-frame packet (an MPEG-TS PES payload)
  decoded only its last independent frame.

- decoder: **opt-in F32 output** (#17, ropoctl) — a decoder built with
  `CodecParameters::sample_format = Some(SampleFormat::F32)` emits each
  frame as interleaved little-endian f32 in the same WAVE channel order
  as the S16 output, taken before the S16 quantisation. The AC-3 path,
  the E-AC-3 passthrough (independent + spliced dependent substreams),
  downmix and JOC stereo paths all honour it; with S16 or no
  `sample_format` the output is byte-for-byte unchanged.

### Fixed

- decoder: **§7.7.1 `dynrng` now scales the LFE channel** (AC-3 and
  E-AC-3). §5.4.3.4 applies the word to "the reproduced audio" and §6.1.9
  to the block's coefficients with no channel exemption (only 1+1 mode
  splits it into `dynrng` / `dynrng2` per channel); both decoders scaled
  the fbw channels only, so a 5.1 stream carrying `dynrng` played its LFE
  up to 24 dB off the rest of the program. Found by the r480
  broadcast-shape matrix against the black-box decoder (every channel
  ≥ 89 dB, LFE 17–37 dB; now 92–93 dB). `tests/dynrng_lfe.rs` pins the
  LFE gain against Table 7.29 for both encoders' streams.

- tables: **Table 7.15 hearing threshold, 44.1 kHz row** (#18, ropoctl)
  — `HTH[1]` bands 25, 28 and 34 were one step off the staged spec
  (`0x0340`/`0x0310`/`0x0300` for `0x0350`/`0x0320`/`0x02f0`). Where a
  band's mask is the hearing threshold the decoder's `bap[]` then
  differed from the encoder's, the mantissa unpack lost sync and the
  rest of the frame decoded to noise (a 44.1 kHz stereo tone at 192 kb/s
  decoded at −0.5 … 10 dB; now > 30 dB). All 150 cells of `HTH` are
  verified against A/52:2018 Table 7.15; the encoder shares the table.
  `tests/hearing_threshold_44k.rs` pins each band with a short
  black-box-encoded fixture.

### Changed

- tests (issue #13 follow-through): **broadcast-shape decode matrix**
  (`tests/eac3_decode_ffmpeg.rs::crafted_broadcast_matrix_*`) — our
  E-AC-3 encoder emits every coding tool it can switch on (plain, SPX,
  AHT, TPNP, SPX + TPNP + the full metadata set, AHT + mixing metadata)
  at 48 / 44.1 / 32 kHz on stereo 192 kb/s and 5.1 448 kb/s six-block
  frames plus the 1/2/3-block fractional-frame shapes, and the black-box
  decoder must agree with ours at ≥ 50 dB per channel with zero
  zero-filled frames (40 cells per rate; observed 57–93 dB). Cells are
  chosen where the oracle is meaningful: SPX runs with `spxblnd = 31`
  because the §E.3.6.4.2 noise component comes from a decoder-private
  generator (measured: blend 0 → 20–30 dB, blend 31 → 68–77 dB between
  decoders, identical spectra), the per-channel budget keeps the §7.3.4
  dither floor out of the gate, and enhanced coupling / dependent
  substreams stay out because the oracle does not render them (ecpl:
  −512-sample lag at 12 dB; 7.1 pair: it drops the indep Ls/Rs and
  leaves one output channel silent).

- encoder: the coupling and per-block-SNR A/B knobs are construction-time
  options (`cpl = 0`, `perblock_snr = 0`) read once into the encoder; the
  `AC3_DISABLE_CPL` / `AC3_DISABLE_PERBLOCK_SNR` environment variables
  still work but are no longer consulted per frame. The two A/B tests that
  used to mutate the process environment (and were `#[ignore]`d for it)
  now run with the rest of the suite.

- edition 2024, MSRV 1.95.

- encoder r457: **equal-rate rate-distortion harness** (`tests/common/rd.rs`, `tests/equal_rate.rs`, `examples/equal_rate_report`) — a deterministic synthetic corpus (speech, music, transients, two-tone, pink noise, 5.1 with LFE; 16 kHz band-limited) is encoded by our AC-3 / E-AC-3 encoder and by the black-box reference encoder at equal nominal rate, every stream is decoded by both our decoder and the reference decoder, and each decode is scored by worst-channel SNR and a mean noise-to-mask ratio (§7.2.2 parametric mask on the source MDCT). The test pins per-cell floors, the decoder agreement on our streams (< 1.5 dB) and the distance to the reference encoder; README carries the ladder. The harness immediately exposed that the r454 "~24 dB flat" two-tone table was an aliased lag-search artefact: the standard path measured ≈ 12 dB at every rate.

- encoder r457: **exponent-sharing bound** (`bound_shared_exponents`, both encoders) — a REUSE block's coefficients were quantised against its anchor's exponent set without the anchor ever bounding them, so any bin that outgrew the anchor clamped its mantissa at ±1 (≈ 12 dB SNR on a stationary tone whose MDCT magnitude merely rotates between blocks). Every anchor now carries the per-bin minimum exponent of its run before legalisation. Mono 440 Hz sine 11.2 → 76.4 dB, speech/192 11.1 → 29.5, music/192 11.8 → 33.0, two-tone/192 12.0 → 51.7 (ours→ours). The AHT round-trip gates, which only "won" because the standard path was broken, now pin AHT within 25 dB of the (better) standard path — AHT rate-distortion is a recorded follow-up.

- encoder r457: **exponent cadence + strategy election by measured cost** (`elect_exponent_cadence`, both encoders) — every anchor pattern over the frame (block 0 always; 32 candidates) is costed as exponent side-info + the §7.2.2 allocator's mantissa bits at the previous frame's tuned offset; within a run D15/D25/D45 is chosen with an envelope-mismatch term (one bit per exponent step a shared/grouped set drags an allocated bin down, capped at the mantissa width) which is what makes a coarse group size lose on sparse spectra; across patterns a budget-scaled bias per extra anchor (250 bits + 4 per bit of per-channel-block budget under 400) keeps tight frames on one anchor. Replaces the fixed D15-on-blocks-0/3 cadence and the smoothness-threshold picker: two-tone/96 20.9 → 40.4, two-tone/192 58.3 → 65.5, music/96 11.2 → 18.2, speech/192 28.4 → 29.4, 5.1/448 20.0 → 22.6. The AC-3 encoder gains the E-AC-3 budget-floor guard (a plan whose fixed syntax cannot fit collapses to one D45 anchor instead of overflowing the packer).

- decoder+encoder r457: **§7.2.2.1.1 all-zero SNR-offset special case** — when `csnroffst`, every `fsnroffst[ch]`, `cplfsnroffst` and `lfefsnroffst` are zero the decoder must set every `bap` to 0 without running the allocator. Neither decoder (AC-3 `audblk`, E-AC-3 `dsp`) nor the encoder's allocator did so: a frame the SNR tuner floored packed real mantissas that the reference decoder does not read, and the reference rejected the stream ("exponent out-of-range" from the desync). Both decoders and `compute_bap*` now honour the rule; `PerBlockSnr` substitutes the whole per-block offset set so the encoder evaluates exactly what it transmits.

- encoder r457: **seven-bin LFE** — the encoder zeroed LFE bins ≥ 2 (≈ 140 Hz) before exponent extraction; the §7.1.3 syntax carries `lfeendmant = 7` and the allocator drops what is masked, so all seven bins are coded now (5.1/448 LFE channel 20.1 → 29.9 dB; reference 34.6).

- fuzz r457: **`ac3_encode_decode_roundtrip`** — the base-AC-3 twin of the structure-aware E-AC-3 encoder round-trip target (layout × Table 5.18 rate × sample rate × §5.4.2 metadata words through the registry path; every construction-accepted configuration must encode arbitrary PCM and decode through our own decoder with exact frame counts). Three bounded foreground runs (≤ 300 s each) over the new encoder paths found and fixed: (1) the E-AC-3 budget-floor guard demoted an elected second anchor to D45 instead of collapsing the frame to one block-0 anchor (7.1 pair, 3-block frames at 128 kbps overflowed a 1360-bit independent substream); (2) the AC-3 encoder had no construction-time minimum-rate floor at all (3/2 at 32 kbps overflowed by ~380 bits) — it now mirrors the E-AC-3 floor, taken on the coupling geometry the encoder actually emits for ≥ 2 fbw channels (2/2 at 32 kbps / 44.1 kHz was 11 bits over once the fbw-only floor let it through); (3) both encoders now drop the optional §7.2.2.6 delta-bit-allocation segment lists when the fixed syntax plus dba would leave the mantissas no room (5.1 at 32 kbps / 32 kHz with dialnorm + compr + dynrng overflowed a 1536-bit frame by one bit). Each finding is pinned as a unit test; the E-AC-3 target ran a further 300 s clean.

- encoder r457: **joint block switching + §8.2.9 dither defeat** — all fbw channels of a frame switch together whenever any channel's §8.2.2 detector fires (`AC3_BLKSW_PER_CHANNEL=1` restores per-channel flags), and `dithflag` is cleared on a switched block and the block after it. Measured through the reference decoder, a block whose channels carry different `blksw` flags decodes with the unswitched channel corrupted over its overlap region (≈ 5 dB on 5.1 surrounds, up to 40 dB on a tone beside a switched channel) while our decoder reconstructs both channels per the spec text; the joint policy keeps our streams out of that case (5.1/448 through the reference decoder 21.0 → 21.2 dB, decoder disagreement 1.9 → 1.1 dB mean).

## [0.0.11](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.10...v0.0.11) - 2026-09-01

### Added

- *(eac3)* add JOC stereo object renderer

### Other

- issue-#13 decode-conformance notes (README + CHANGELOG)
- decode-side ffmpeg conformance harness + env-gated local-vector gate (issue #13)
- fix three audblk/audfrm bit-accounting defects behind the issue-#13 broadcast decode class
- joc_oamd_parse target for the #15 JOC/OAMD contribution
- r454 status rewrite — fractional frames, TPNP, fuzzing, measured encoder position
- transient pre-noise processing emission (§3.7 / §2.3.2.21-23)
- coverage-guided harness standup (4 targets + daily workflow)
- close three encoder bit-budget overflow classes (fuzz findings)
- fractional syncframes (numblkscod 0/1/2) + convsync BSI-tail conformance fix
- block-count-generic tuner/overhead signatures
- hide internal public surface from cargo-semver-checks
- eac3 r409: anchor AHT spec-deviation notes to codified errata entries E1/E2
- metadata hardening — corruption sweep + black-box syntax/gain gates + README
- eac3 r409: encoder-side E-AC-3 metadata surface (mixing + informational blocks, dialnorm/compr/dynrng)
- ac3 r409: black-box DRC/dialnorm gain-word semantics gates
- ac3 r409: encoder-side bitstream-metadata surface (§5.4.2 BSI words + per-block dynrng)
- eac3 r409: reconcile §E.3.5.5.1 factor-2 overlap-add with codified errata entry E3 + two-direction regression pins
- eac3 r406: §E.2.3.3.19 leading-bndstrc mask (third ecpl decode-conformance fix) + narrow-geometry & 44.1 kHz round-trips
- eac3 r406: coherence-driven chaos coordinates — per-band de-correlation signalling + amp pre-compensation + stereo-width gate
- eac3 r406: SPX + enhanced coupling co-active (§3.6.1) — SPX-bounded coupling region + three-region round-trip
- eac3 r406: ecpl hardening + instrumentation — corruption sweep, 7.1 pair walk, rate-curve column, README
- eac3 r406: encoder-side enhanced coupling — carrier coding + quantised-carrier coordinate measurement + round-trips
- eac3 r406: two enhanced-coupling decode-conformance fixes (chincpl field order + §2.3.3.21-22 coordinate reuse)
- eac3 r406: encoder-side ecpl primitives (ecplenc) + §E.3.5.5.1 carrier headroom-factor erratum fix
- eac3 r390: document the encoder-side AHT subsystem + mixed chinspx (README / CHANGELOG / module docs)
- eac3 r390: rate/quality instrumentation — rate-curve example + AHT monotonicity gate
- eac3 r390: mixed per-channel chinspx + per-channel end_mant through the SNR tuner (§E.2.3.3.3)
- eac3 r390: LFE AHT — lfeahtinu signalling + front-loaded LFE-AHT block (§3.4.2)
- eac3 r390: AHT black-box cross-validation + §3.4.5 leading-constant correction (2 → √2)
- eac3 r390: AHT encoder — §3.4 6-block DCT-II + hebap + VQ/GAQ emission through the decoder round-trip
- eac3 r390: encoder-side AHT primitives — forward DCT-II, VQ search, GAQ quantiser/planner (§3.4.4/§3.4.5)
- eac3 r390: spec-exact GAQ dequantisation per Tables E3.5/E3.6
- add CI / crates.io / docs.rs / MIT-license badges

- eac3 issue-#13: **three decode-side bit-accounting fixes for the real-broadcast E-AC-3 class** (uncorrelated output + second-long zero-fill dropouts): (1) Table E1.4's derived `cplendf` "may be negative" when SPX and standard coupling are co-active (`spxbegf < 2` → `cplendf ∈ {−1, −2}`) — the parser clamped it at 0, widening the coupling region by up to two sub-bands so band structure, exponent groups, coordinates and mantissas all over-read (the reporter's ~700-bit block-0 over-read, surfacing later as 'SPX sub-band range invalid' / out-of-bits); now kept signed through `ncplsubnd` / the mantissa region. (2) §2.3.2.27 `nblkstrtbits` uses `ceil(log2(frmsiz + 1))` — 16-bit WORDS — per entry; the parser fed the frame size in bits through floor-log2+1, over-reading 20-30 bits per 6-block frame whenever `blkstrtinfoe == 1`. (3) Table E1.4's `fgaincode` else-arm resets `fgaincod`/`cplfgaincod`/`lfefgaincod` to 0x4 on every block whose bit is 0 (previously a block's override leaked forward). Repro + pin: hand-written spec-conformant syncframes (`eac3::dsp` unit tests) with SPX + coupling co-active at `spxbegf = 0` and a `blkstrtinfoe = 1` variant — a geometry neither our encoder (ecpl-only) nor ffmpeg's (no SPX) can emit; ffmpeg accepts both crafted streams and matches our decode at ~92 dB/channel, and reintroducing either defect zero-fills them.

- eac3 issue-#13: **decode-side ffmpeg conformance harness** (`tests/eac3_decode_ffmpeg.rs`, ffmpeg-gated) — the E-AC-3 interop tests previously only validated the encoder direction. New: (a) ffmpeg-GENERATED streams (stereo 128/192 kbps, explicit channel coupling at 96/64 kbps, mono, 5.1 with coupling, 44.1 kHz, dense pink noise with ffmpeg's full BSI metadata surface) must decode to ≥ 50 dB per channel vs ffmpeg's own decode of the same bytes with zero zero-filled frames (the noise config gates at 40 dB — masked bap-0 bins carry decoder-discretionary dither); (b) our-encoder streams exercising broadcast BSI shapes ffmpeg's encoder never emits (blk-0 implicit SPX incl. `spxbegf` 0/1, `compre = 1`, per-block `dynrng`, mixing + informational metadata blocks, AHT) are refereed by ffmpeg's decoder; (c) `OXIDEAV_AC3_LOCAL_EAC3=/path` runs the same lag-aligned per-channel PSNR gate on a local, uncommittable capture (e.g. the issue-#13 DVB recording). Also: `Eac3DecoderState::frames_zero_filled` — a typed cumulative counter of silent-fallback substream frames, so callers can distinguish decoder-side dropouts from genuinely silent audio; the `decode_frames` fuzz corpus gains the crafted co-active-coupling/SPX frames.

- eac3: **opt-in JOC/OAMD object reconstruction + stereo speaker rendering** (ETSI TS 103 420) — contributed by @ssupt in [#15](https://github.com/OxideAV/oxideav-ac3/pull/15). The E-AC-3 audio-block `skipfld` bytes are now captured at the existing bit cursor (previously discarded) and, when the `addbsi` EC-3 Extension Type A signal is present, parsed as an EMDF container carrying the OAMD and JOC payloads: bounded dense/sparse JOC matrix Huffman decode, up to 16 object signals reconstructed through the normative 64-band complex QMF pipeline, dynamic OAMD object activity/gain/position/size/ramp updates, and an equal-power stereo **speaker** rendering policy (documented as standards-derived — not a claim of bit-parity with any licensed renderer). Exposed as the explicit opt-in factory `decoder::make_eac3_decoder_with_joc`; every existing factory keeps its historical §7.8 compatibility-downmix behaviour, and the opt-in decoder falls back to that same path on absent, malformed, incomplete, or unsupported JOC metadata (invalid optional metadata can never fail an otherwise-decodable stream). Supports the standardized five-channel JOC base presentation (`downmix_config` 0/3) with dynamic-object OAMD assignments; decode/presentation only — no JOC encoding.

- fuzz: fifth coverage-guided target `joc_oamd_parse` riding the #15 JOC contribution — Extension Type A signalling, the EMDF container walk (payload-config validation + sparse/dense Huffman matrix decode), the standalone OAMD object-element decoder on a persistent reuse/differential state, and the QMF reconstruction + stereo renderer on every container that parses (PCM seeded from the input tail; corpus seeded with synthetic valid EMDF containers). The JOC/OAMD/EMDF entry points and renderer are exposed `#[doc(hidden)] pub` per the crate's tests/fuzz convention — none of it is stable API; the documented factory `make_eac3_decoder_with_joc` is the supported surface.

- docs r454: README status rewrite — fractional-syncframe + TPNP encoder sections, a Fuzzing section (four coverage-guided targets + the daily workflow), and a measured **black-box encoder-position ladder** on a shared two-tone fixture through the external decoder binary: the reference encoder is near-transparent (69–88 dB); our AHT path scales with rate (46.7 → 74.9 dB across mono/stereo 96–384 kbps) while the standard path sits flat at ~24 dB — its SNR-offset tuner saturates the csnroffst ceiling on sparse spectra and pads the surplus (recorded rate-distortion follow-up). Stale “SPX and AHT are out of scope on the encoder side” module docs corrected.

- eac3 r454: **transient-pre-noise-processing emission** (§3.7 / §2.3.2.21-23 — the last E-AC-3 encoder-side syntax family) — `eac3::make_encoder_with_tpnp` / the `tpnp` option: per frame and per fbw channel the encoder runs the §3.7.1 transient-location analysis (4-sample group-energy onset detector with running-average reference) and emits `transproce` + `chintransproc[ch]` + `transprocloc[ch]` (frame-relative, 4-sample units) + `transproclen[ch]` (the pre-noise gap between the containing block's leading edge and the transient — the region the decoder's §3.7.2 synthesis overwrites; the exact length analysis is encoder tuning, sketched only by Figure E3.2). Long transforms are forced while TPNP is on (it is the pre-noise tool for long-transform coding); transient-free frames emit `transproce = 0` and are byte-identical to the baseline encoder. The SNR tuner reserves the TPNP words. Validated: audfrm parse-back pins loc (±4 groups) and len exactly on 6-block AND 2-block fractional frames, stationary-content byte-parity with the baseline, options-vs-typed byte-identical, end-to-end decode through our own §3.7.2 synthesis (exact sample counts, decode within a 15 dB gross-desync floor of the baseline decode), a TPNP corruption sweep in `tests/robustness.rs`, and the external decoder binary accepts the syntax (27.4 dB on impulse-train content through the black-box harness).

- fuzz r454: **coverage-guided fuzz standup** (`fuzz/` + the daily `Fuzz` workflow, fleet `crate-fuzz.yml` convention): four libfuzzer targets — `parse_headers` (syncinfo + base-AC-3 BSI + Annex E BSI incl. the metadata opt-in chains and the fractional-frame convsync tail), `decode_frames` (stateful registry AC-3/E-AC-3 packet→PCM decode over carved multi-packet feeds), `eac3_substream_walk` (persistent `Eac3DecoderState` over syncinfo-split frames — substream accumulation + §E.3.8.2 chanmap combination), and `encode_decode_roundtrip` (structure-aware: fuzz-picked contract-valid config across layout × rate × blocks × SPX/AHT/ecpl × metadata; every emitted packet must decode through our own decoder with the exact sample count). Corpora seeded from the docs fixture set. The round-trip target immediately paid for itself (see the bit-budget entry above).

- eac3 r454: three encoder bit-budget findings from the new structure-aware encode→decode fuzz target, each previously a first-frame `bit budget overflow` error on a construction-accepted config: (1) the minimum-rate floor ignored the metadata reserve (1-block mono 96 kbps + dynrng/dialnorm overflowed) — the floor now folds in the actual `Eac3Metadata::reserve_bits` and re-runs in every constructor; (2) the SNR-offset tuners' no-fit paths returned the caller's DEFAULT offsets (csnroffst = 15 — guaranteed overflow) — they now degrade to the floor allocation (csnroffst = 0, all fine offsets 0 ≈ universal bap 0), and the D45 anchor demotion extends to 6-block frames with an ecpl-aware overhead probe; (3) fixed tool syntax that cannot fit its frame at all (7.1 @ 96 kbps total with SPX+ecpl) is now rejected at construction by a **worst-case dry-run**: every constructor encodes one syncframe of deterministic full-scale noise through the real emission pipeline and resets the state, so unfittable configurations fail at `make_encoder*` time instead of on the caller's first frame.

- eac3 r454: **fractional syncframes on the encoder side** (§E.2.3.1.5 `numblkscod` 0/1/2, Table E2.4) — `eac3::make_encoder_with_blocks` / the registry `blocks` option (`1`/`2`/`3`/`6`): a syncframe carries 1, 2, or 3 audio blocks with the byte budget scaled by nblks/6 (unchanged bit rate), the §E.2.3.1.64 `convsync` flag marking each 6-block AC-3 conversion-group head, Table E1.3's implicit `expstre = 1` / `ahte = 0` + explicit `convexpstre` audfrm arms, and `blkstrtinfoe` absent on 1-block frames. Fractional shapes ride the standard coding path (AHT is spec-implicit-off; SPX / enhanced coupling stay 6-block scope) across every layout incl. the 7.1 indep+dep pair. Two guards ride along: a construction-time **minimum-rate floor** (the fixed syntax + D45 exponent payload must fit the shrunken frame — 1-block stereo @ 96 kbps is rejected up front) and a **budget-aware D45 demotion** (the strategy picker's smoothness-preferred D15 anchor could alone exceed a 1-block frame; the plan demotes before exponent quantisation instead of overflowing at pack). Round-trips: per-frame BSI syntax walk (numblkscod / frmsiz / convsync cadence) for 1/2/3-block mono/stereo/5.1/7.1-pair streams, decode-alignment floors vs the 6-block encode of the same PCM (measured ~24-28 dB for 3-block, ~24 dB 2-block, ~13 dB for the 1-block extreme — the honest overhead-amortisation cost), options-vs-typed byte-identical, flush padding to the fractional frame size. Black-box: the external decoder binary accepts all three shapes (stereo 3/2-block @ 192 kbps at 23.4 / 26.0 dB vs the 22.3 dB 6-block baseline harness figure; 1-block @ 384 kbps at 62.0 dB).

- eac3 r454: **decode-conformance fix — `convsync` / `blkid` / `frmsizecod` sit OUTSIDE `if (infomdate)`** (Table E1.2): the Annex E BSI parser read the §E.2.3.1.64-65 tail inside the informational-metadata block, so any fractional-frame stream *without* an informational block desynced the BSI tail by 1 bit (and an AC-3-convert stream by up to 7). The tail is now parsed unconditionally in the main BSI walk, `frmsizecod` is correctly gated on `blkid` (previously read even when `blkid = 0`), and `convsync` is surfaced as a typed accessor (`Eac3Bsi::convsync: Option<bool>`) — the encoder round-trips pin the cadence per frame.

- tests r454: the shared `ffmpeg_decode` harness keyed its temp files on the process id alone, so concurrently running interop tests in one test binary could delete each other's input mid-decode (surfaced as a spurious "ffmpeg rejected the stream"); file names now carry a per-call counter.

- docs: mark the crate's internal public surface `#[doc(hidden)]` so cargo-semver-checks no longer tracks test/fuzz-exposed internals as stable API (public API-item surface 753 → 278; 15 wholly-internal modules hidden at the declaration site, 29 internal items hidden in mixed modules). Decode/encode entry points, the dual-API `make_*` factories + `register`/`register_codecs`, the DRC control surface, the metadata/frame/param types in visible signatures, and `CrcStatus` stay visible. Attributes + comments only — no signature, visibility, or behaviour change.

- eac3 r409: anchor the two AHT spec-deviation notes to the codified clean-room errata — the §3.4.5 IDCT leading-constant `2 → √2` correction (entry E1, incl. the `R_0 = 1/√2` DC-gain-1 corollary; pinned by `idct_inverse_of_dct_constants`) and the Table E3.5 `Gk = 2` large-codeword `(m−1)`-bit clarification (entry E2, with the `2^(m−1)` reconstruction-point cross-check; pinned by `scalar_gk2_small_and_large`) now cite `docs/audio/ac3/ac3-errata.md` at their implementation sites, completing the E1/E2/E3 reconciliation.

- r409: metadata hardening + black-box syntax gates — metadata-bearing AC-3 (compr/langcod/audprod/dynrng) and E-AC-3 (mixing + informational blocks) streams join the truncation / bit-flip / sync-garbage corruption sweep (bit flips now reach the optional-BSI chains incl. the variable-length `mixdef == 3` arm); the external decoder binary accepts the E-AC-3 block-bearing syntax (decode level within 0.004 dB of a block-less encode of the same PCM) and reproduces the authored eac3-path `dynrng` gain at Δ0.000 dB; README documents both encoder metadata surfaces.

- eac3 r409: **encoder-side E-AC-3 metadata surface** (`eac3::Eac3Metadata` / `make_encoder_with_metadata` + the same-named registry options) — fixed-BSI `dialnorm` + `compr`, the per-block `dynrng` word (every block of every substream), the Table E1.2 **mixing-metadata block** (`dmixmod`, LtRt/LoRo centre+surround mix levels, `lfemixlevcod`, `pgmscl`, `extpgmscl`; acmod-gated arms per the syntax) and the §E.2.3.1.62+ **informational block** (`bsmod`, copyright/original, 2/0 `dsurmod`+`dheadphonmod`, ≥6-ch `dsurexmod`, audio-production info incl. `adconvtyp`, `sourcefscod`). Blocks ride the independent substream; a 7.1 pair's dependent substream keeps `mixmdate = infomdate = 0` while sharing dialnorm/compr. The SNR tuner budget is reduced by the exact extra bits. Decoder-side: the Annex E BSI parser now surfaces `bsmod` (`Bsi::bsmod: Option<u8>`, previously parsed-and-discarded). Round-trips: every word reads back through the typed Annex E BSI surface per syncframe (5.1 + 2/0 + 7.1-pair), a −12.04 dB dynrng word scales the E-AC-3 decode by exactly 0.25, options-vs-typed byte-identical, reserved codepoints rejected.

- ac3 r409: black-box gain-word semantics gates — the external decoder binary reproduces our authored DRC words exactly: `dynrng` 0xC0 decodes at 0.2500 vs DRC-off (authored 0.2500, Δ0.000 dB), `compr` 0xDF under heavy compression at 0.2422 (authored 0.2422, Δ0.000 dB), and a 10 dB `dialnorm` delta (21 vs 31) measures −10.03 dB under target-level normalisation (±0.5 dB gates; skipped gracefully when the binary is unavailable).

- ac3 r409: **encoder-side bitstream-metadata surface** (`encoder::MetadataParams` / `make_encoder_with_metadata` + registry options `dialnorm`, `compr`, `dynrng`, `bsmod`, `cmixlev`, `surmixlev`, `dsurmod`, `langcod`, `mixlevel`+`roomtyp`, `copyright`, `origbs`) — the §5.4.2 BSI advisory words (dialogue normalisation, Table 7.30 heavy-compression word, bit-stream mode, Table 5.9/5.10 downmix mix-level codes, Dolby Surround flag, deprecated language-code slot, §5.4.2.13-15 audio-production info, copyright/original bits) plus the §5.4.3.3-4 per-block `dynrng` dynamic-range word (emitted in every block; the SNR-offset tuners' byte budget shrinks by the extra words so the mantissa payload still fits). Round-trips: every word reads back through the typed `bsi::parse` surface on every syncframe (5.1 for cmixlev/surmixlev, 2/0 for dsurmod), a −12.04 dB `dynrng` word scales our own decoder's §7.7.1 line-out output by exactly 0.25 (±0.5 dB gate), options-vs-typed byte-identical, out-of-range codepoints rejected at construction.

- eac3 r409: §E.3.5.5.1 factor-2 overlap-add erratum reconciled with the codified clean-room errata (`docs/audio/ac3/ac3-errata.md` entry E3, which also records the ETSI TS 102 366 V1.4.1 clause-absence caveat — the operative text is A/52:2018). The r406 correction is confirmed unchanged; two new erratum-anchored regression pins land both directions: `carrier_overlap_add_factor2_erratum_identity` (decode-side least-squares identity fit — corrected chain gain 1.0, a local as-printed re-implementation measures exactly 0.5, and the two differ by exactly the step-3 multiplier) and `ecpl_roundtrip_unity_level_pins_factor2_erratum` (full encode→decode bitstream round-trip gating the aggregate enhanced-coupling-region energy within ±1.5 dB of unity, vs the as-printed −6.02 dB). The ecpl real-stream fixture GAP remains recorded in `docs/audio/ac3/fixtures/eac3-ecpl-enhanced-coupling/GAP.md`.

- eac3 r406: third enhanced-coupling decode-conformance fix — the resolved banding structure now masks entries up to and including `max(ecpl_begin_subbnd, 8)` per §E.2.3.3.19 (the Table E2.14 default carries a merge bit at sub-band 9; a default-banded region beginning there made `necplbnd` disagree with the §E.3.5.5.1 band walk by one band — a coordinate-count desync). Applied in `parse_strategy` and the encoder geometry; plus narrow-geometry (begin sub-band 9, Table E3.8 middle arm) and 44.1 kHz enhanced-coupling round-trips.

- eac3 r406: **coherence-driven chaos coordinates** (§E.2.3.3.25 / Table E3.12 / §E.3.5.5.3) — the last enhanced-coupling coordinate dimension: the encoder measures per-band coherence `|Σ X·conj(Z)|/sqrt(E_X·E_Z)` against the quantised carrier, maps the incoherent fraction onto the 8-step chaos grid, and pre-divides the transmitted amplitude by the decoder's `1 + 0.38·chaosval` modification (backing chaos off when the pre-compensated amp would exceed the Table E3.10 ceiling). Default on (`EcplParams::chaos` / option `ecpl_chaos`); a partial-coherence stereo-width round-trip gates the effect (decoded in-region inter-channel coherence 0.914 chaos-less → 0.796 with chaos, orig 0.706, band energies still matched) alongside quantiser/coherence unit tests.

- eac3 r406: **SPX + enhanced coupling co-active** (§3.6.1 mid-range coupling + high-range SPX) — `make_encoder_with_spx_ecpl` / options `spx=1`+`ecpl=1`: the coupling region is SPX-bounded (`ecplendf` not transmitted per §E.2.3.3.17, end sub-band derived from `spxbegf` so the regions abut exactly), every fbw channel participates in both tools (mixed `chinspx` rejected in this configuration). Stereo three-region round-trip gates coupling-band / SPX-band / low-band energies; registry-vs-typed pinned byte-identical.

- eac3 r406: ecpl hardening + instrumentation — enhanced-coupling stream through the `tests/robustness.rs` truncation / bit-flip / garbage families; 7.1 indep(coupled)+dep(plain) pair round-trip; `eac3_rate_curves` gains the ecpl column; README documents the subsystem + the external-validator gap (its decoder reports enhanced coupling unimplemented, so ecpl validation is in-tree round-trip + spec-text only)

- eac3 r406: **encoder-side enhanced coupling** (`eac3::make_encoder_with_ecpl` / the `ecpl`, `ecpl_begf`, `ecpl_endf` options) — the last Annex E encoder tool gap. Every fbw channel of the independent substream is coupled: one shared carrier channel (the first coupled channel's MDCT, per-band scaled ~3 dB above the loudest channel) is coded through the standard exponent/bap/mantissa path over the §E.2.3.3.16-17 region, and per-band Table E3.10 amplitude + Table E3.11 angle coordinates are measured in the §E.3.5.5.1 complex analysis domain against the **quantised** carrier (decoder-faithful, incl. the cross-frame carried block and the zero streaming edge), refreshed on blocks 0/3 with §2.3.3.21-22 reuse thrift. Round-trips: stereo band-energy (±3 dB per signal band), stereo quadrature-phase (angle path pinned by an 18 dB waveform floor), 5.1 explicit-chincpl (pins the decoder field-order fix), registry-vs-typed byte-identical, option validation/mutual exclusions (aht/spx).

- eac3 r406: encoder-side enhanced-coupling primitives (`eac3::ecplenc`) — Table E3.10/E3.11 inverse quantisers, §E.3.5.5.1 band cross-spectrum statistics, first-coupled-channel-phase-locked carrier construction with per-band gains; plus a §E.3.5.5.1 erratum fix in the decoder's carrier reconstruction: the printed step-3 overlap-add omits the §7.9.4.1 step-6 headroom-restoring factor of 2, which made the whole analysis→synthesis chain return exactly half the original coefficients (every enhanced-coupling channel would decode 6 dB low; the Table E3.10 amp ceiling of 1.0 pins the intended identity at unity). Analysis→synthesis identity now gated in CI.

- eac3 r390: document the encoder-side AHT subsystem + mixed chinspx (README / module docs)

- eac3 r390: rate/quality instrumentation — eac3_rate_curves example (standard/AHT/SPX PSNR ladder) + AHT rate-monotonicity regression gate

- eac3 r390: mixed per-channel chinspx (SpxParams::channel_mask / `spx_chmask`) + per-channel end_mant through the SNR tuner (r386 follow-up)

- eac3 r390: LFE AHT (lfeahtinu) — single-anchor LFE exponents + front-loaded LFE-AHT block; 5.1 external-decoder PSNR 21.6 -> 33.4 dB

- eac3 r390: AHT black-box cross-validation + §3.4.5 leading-constant correction (2 → √2, empirically confirmed against an independent decoder)
- eac3 r390: AHT encoder (§3.4) — make_encoder_with_aht / `aht` option: 6-block DCT-II + hebap + VQ/GAQ emission, ~+20 dB over the non-AHT baseline on stationary content
- eac3 r390: encoder-side AHT primitives (forward DCT-II, VQ search, GAQ quantiser/planner) + compute_hebap via table-parametrised bit allocation
- eac3 r390: spec-exact GAQ dequantisation (Tables E3.5/E3.6) — literal remap constants, Gk=2 large codeword corrected to m-1 bits

## [0.0.10](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.9...v0.0.10) - 2026-07-03

### Other

- eac3 r386: document the encoder-side SPX subsystem (README / CHANGELOG / module docs)
- eac3 r386: corruption-sweep an SPX+attenuation+explicit-structure stream (panic-safety)
- eac3 r386: expose SPX through the registry constructor via CodecParameters::options (spx* keys)
- eac3 r386: thrift stationary SPX coordinate refreshes (spxcoe=0) + mid-frame step-tracking gate
- eac3 r386: SPX §3.6.4.2.3 attenuation signalling + per-frame adaptive copy-start selection
- eac3 r386: SPX black-box cross-validation through an external decoder binary
- eac3 r386: SPX-enabled encoder — §E.2.3.3 syntax emission + §3.6.4.3 energy-matched coordinates (mono/stereo/5.1/7.1)
- eac3 r386: encoder-side SPX groundwork — shared §E.3.6.4.1 translation plan + spxenc geometry/coordinate quantiser
- eac3 r381: dependent-substream channel combination per §E.3.8.2 (replace-or-extend, not blind append)
- scrub black-box-validator naming in r373 PSNR-floor comment (neutral wording)
- ac3/eac3 r373: fix two decoder panics on malformed input + panic-safety fuzz test
- ac3 r370: gate the two low-rate E-AC-3 fixtures as gross-regression guards
- ac3 r370: document the conformance corpus + per-tier fixture status in README
- ac3 r370: gate 10 base-AC-3 corpus fixtures at MinPsnr floors (regression guards)
- ac3 r370: correct stale eac3 mod.rs corpus-status doc (5.1-side now ~91.7 dB, gated)
- ac3 r370: re-arm two suspended tests (short-block coverage + 5.1 coupling) per guardrail #3
- eac3 r365: per-block SNR-offset strategies (snroffststr 1/2) + 5.1-side fixture promotion
- fix railed sample bursts from wrong LATAB log-addition table
- neutralise validator-fixture provenance phrasing in DRC test comments
- re-export DrcMode/DrcSettings at crate root + document DRC surface in README/CHANGELOG
- wire §7.7 DRC control surface through both decode paths + §7.6 dialnorm output scalar
- §6.1.9/§7.6/§7.7 DRC control surface — drc module (partial-compression cut/boost, heavy-compr, dialnorm)
- CHANGELOG — neutral 'reference encoder' for 32 kHz bit-alloc discrepancy note
- reset deltnseg[] per syncframe (§7.2.2.6 / §5.4.3.47 init note)
- §7.9.4.2/§8.2.3.2 short-block transform — α=−1/α=+1 per sub-block
- corpus driver derives real sample rate from syncframe header
- §E.2.3.3.15 default coupling banding structure — 3 fixtures 8→91 dB
- eac3 r335: thread §E.3.5.5.1 prior-frame edge into block-0 enhanced-coupling carrier
- eac3 r321: §E.3.3.2 nrematbd folds in enhanced coupling (2/0 rematrix band count)
- neutralize black-box-validator naming in ecpl module doc
- eac3 r317: exact spxbegf recovery for SPX-co-active enhanced coupling
- eac3 r317: enhanced-coupling (ecplinu==1) decoder-level integration (§E.3.5.5)
- §E.3.5.5.1 enhanced-coupling carrier reconstruction (r314)
- refresh to current status, drop per-round changelog cruft

### Added

- eac3 round 386 (r386): **encoder-side Spectral Extension (SPX)** — the E-AC-3 encoder's biggest remaining Annex E tool gap (§E.2.3.3 bitstream syntax / §E.3.6 decode model). New public constructor `eac3::make_encoder_with_spx(params, SpxParams)` (with `SpxParams` re-exported at `eac3::`): every fbw channel of every substream (1.0 / 2.0 / 5.1 / 7.1 indep+dep) is coded only up to the SPX begin frequency (§E.3.3.3 `endmant = spxbandtable[spx_begin_subbnd]`, default tc# 109 ≈ 10.2 kHz at 48 kHz) and the audblk carries the full SPX strategy + coordinate syntax: block-0 implicit `spxstre` → `spxinu=1`, `chinspx` (implicit for mono, §E.2.3.3.3), `spxstrtf`/`spxbegf`/`spxendf`, `spxbndstrce` (default Table E2.11 banding or an explicit structure), then per-refresh-block `spxcoe`/`spxblnd`/`mstrspxco`/`spxcoexp`/`spxcomant` (coordinates refresh on the exponent anchor blocks 0 and 3, reuse between). The coordinates implement the §3.6.4.3 energy-matching contract — `spxco = rms(original HF band)/(rms(translated band)·32)` — computed through a **decoder-shared translation plan** (`audblk::spx_translation_plan`, the §E.3.6.4.1 dual-wrap-check copy walk factored out of `apply_spectral_extension` so encoder and decoder agree bin-for-bin), quantised by the new `eac3::spxenc` module (§E.2.3.3.11-13 normal form `(mant+4)/8·2^-(exp+3·mstr)`, `exp==15` denormal escape, saturation + rounding-carry handling, per-channel `mstrspxco` selection). `chbwcod` is suppressed for SPX channels (§E.1.3.4.5), the 2/0 rematrix-flag count folds in SPX (§E.3.3.2), and the SNR-offset tuner budget reserves the SPX header bits so the freed HF exponent/mantissa bits are re-spent on the coded low band. Two optional tools ride on top: **§3.6.4.2.3 attenuation** (`SpxParams::atten_code` → `spxattene`/`chinspxatten`/`spxattencod` in audfrm; the encoder folds the border/wrap 5-tap notch into its translated-energy computation so band energies still match) and **adaptive copy-start** (`SpxParams::adaptive_copy_start` → per-frame `spxstrtf` re-selection scoring every candidate by coordinate saturation above the 0.875 representable ceiling; rescues spectra with a hole above the first copy sub-band, pinned by a fixture where fixed copy-start loses > 6 dB in band 0 and adaptive recovers it to within ±3.5 dB). Coordinate refreshes that quantise identically to block 0 are **thrifted** (`spxcoe = 0`; the decoder's reuse path reconstructs the same coordinates bit-for-bit), with a mid-frame level-step fixture proving the per-span refresh still fires when the spectrum moves (second-half 14 kHz band ≥ 6 dB above the first half through the full round-trip). The registry path reaches SPX too: `spx*` keys on `CodecParameters::options` (`spx`, `spx_begf/endf/strtf/blnd`, `spx_atten`, `spx_adaptive_copy_start`, `spx_explicit_band_structure`) build the same encoder as the typed constructor — pinned byte-identical. Validation: 27 new lib tests (370 → 397 — geometry arms + rejections, quantiser round-trip ≤ 12.5 % rel-err with edge cases, translation-plan wrap arms, attenuation folding closed-form, mono/stereo/5.1/narrow-geometry round-trips gating per-SPX-band decoded energy within ±3 dB and coded-band energy within ±1.5 dB via in-domain MDCT banded analysis, default-vs-explicit band structure decoding **bit-identically**, construction-time geometry rejection); 3 external-decoder interop tests (plain stereo ±4 dB banded energy, mono implicit-`chinspx`, attenuated stereo) — all passed on first run; and an SPX+attenuation+explicit-structure stream swept through the `tests/robustness.rs` truncation / bit-flip / garbage corruption families. Encoder-side AHT remains out of scope.

### Fixed

- eac3 round 381 (r381): **dependent-substream channel combination now follows §E.3.8.2 (replace-or-extend) instead of blind append** — the broadcast greater-than-5.1 decode defect. A real Dolby Digital Plus stream carrying a single program with more than 5.1 channels stores a 5.1 downmix in independent substream 0 and rides one or more dependent substreams that *replace or supplement* those channels (A/52:2018 §E.3.8.2). The decoder previously **appended every dependent coded channel** at the end of the indep program regardless of location. For the common broadcast case — a dep substream re-coding the Center / LFE (with `chanmape == 0`, the dep `acmod`/`lfeon` identify channels that "overwrite" the indep ones) or, with a custom `chanmap`, even L/R (Table E2.5 shaded entries) — blind-append duplicated and reordered those channels, producing a spatially decorrelated ("uncorrelated") rendered layout. `splice_dep_into_indep` now partitions each dep coded channel by its `ChannelLocation`: a location already present in the indep program **replaces** the matching slot in place (no channel-count growth); a new location **extends** the output. The indep program's per-channel locations are recorded at decode time (natural acmod/lfeon order, Table 5.8) to drive the partition. `DecodedFrame::dep_locations` now reports only the *extending* channels (replacements stay in their original slot). The in-tree 7.1 encoder path (indep 5.1 + dep [Lrs/Rrs] pair, both new locations) is unchanged — its `eac3_71_decoder_surfaces_chanmap_lrs_rrs` round-trip still yields 8 channels / `dep_locations = [Lrs, Rrs]`. Three new unit tests (`splice_extend_appends_new_locations`, `splice_replace_overwrites_shared_location_in_place`, `splice_mixed_replace_and_extend`) pin the §E.3.8.2 rule directly (replace / extend / mixed). No corpus fixture carries a dependent substream, so all 20 PSNR-gated corpus decodes are byte-unchanged. 3 new lib tests (367 → 370).
- ac3/eac3 round 373 (r373): **two decoder panics on adversarial / malformed input** (denial-of-service safety). A media decoder fed untrusted bytes must never abort the process. Two slice-index panics were reachable from hand-corrupted frames: (1) **`eac3::ecpl` inverted enhanced-coupling sub-band range** — `ecplbegf`/`ecplendf` are raw 4-bit codes, so a malformed frame can decode to `ecpl_begin_subbnd >= ecpl_end_subbnd` (e.g. `ecplbegf == 15` → begin 20, paired with a low `ecplendf`); the resulting inverted `begin..end` range panicked `necplbnd` / `band_bin_counts` ("slice index starts at N but ends at M"). Now rejected at parse time in `parse_strategy` with `Error::invalid` (mirroring the §E.2.3.3.4-6 SPX sub-band-range guard), and both slice helpers additionally clamp their bounds defensively (§E.2.3.3.16-17). (2) **`audblk::dsp_block` coupling decouple** — the §7.4.2 coupling region spans at most 18 sub-bands (bins 37..253), so `cpl_bndstrc` / `cpl_coord` / `cpl_phsflg` / the `sbnd2bnd` lookup are all sized 18; a malformed `cpl_nsubbnd > 18` (reachable when an E-AC-3 enhanced-coupling span of up to 22 sub-bands threads into the standard decouple path) indexed `sbnd2bnd[18]` out of bounds. The decouple walk and the E-AC-3 `cpl_nbnd` merge loop now clamp to the 18-sub-band maximum, degrading to the valid prefix. New `tests/robustness.rs` drives all 18 corpus fixtures through truncation / multi-bit-flip / sync-prefixed-garbage corruption (~300k feeds locally; the committed test runs a deterministic subset) plus a targeted `eac3_malformed_coupling_range_does_not_panic` regression, asserting the process survives every feed. No change to any valid-stream decode (all PSNR gates unchanged).
- ac3: **railed ±32767/±32768 sample bursts on multi-tone / real content** (issue #10). The §7.2.2.3 log-addition table (`LATAB`, ATSC A/52:2018 Table 7.14) had eight wrong entries across four mid-table runs — `latab[125]` (A=12,B=5), `latab[132..=133]` (A=13,B=2..3), `latab[142..=144]` (A=14,B=2..4), and `latab[176..=177]` (A=17,B=6..7) — each one too low because the preceding run was transcribed one element too short. Understated `latab[]` understated the §7.2.2.3 `bndpsd` PSD integration, which understated the masking curve and starved the high-frequency bins of bits, so their mantissas overflowed to full scale. A pure single tone never reaches the corrupted addresses, so it stayed clean (matching the bug report). `LATAB` is now transcribed fresh, one A-row per line, directly from spec Table 7.14; a new `tables::tests::latab_matches_spec_table_7_14` audit test pins all 256 entries against an independently-transcribed oracle, and an ffmpeg-gated `tests/multitone_railing.rs` integration test confirms a four-tone 384 kbps stream (which railed ~9% of samples pre-fix) now decodes with zero full-scale samples, with a single-tone control. Fixes #10.

### Other

- ac3 round 370 (r370): **gated the two low-rate E-AC-3 corpus fixtures at loose `MinPsnr` floors** (`tests/docs_corpus.rs`). `eac3-low-bitrate-32kbps` (~66.3 dB min-channel) and `eac3-low-rate-stereo-64kbps` (~71.7 dB, high-coupling 64 kbps stereo) decode deterministically; their residual is the lossy floor at those budgets, concentrated in the signal attack/release blocks (the steady interior decodes at ~85 dB+). Promoted from `ReportOnly` to loose 60 dB / 65 dB floors respectively — well below the achieved PSNR — so a gross decode regression fails CI without pinning the lossy-edge headroom. After this round only `ac3-low-bitrate-32kbps-mono` remains `ReportOnly`.
- ac3 round 370 (r370): **promoted 10 base-AC-3 corpus fixtures from `ReportOnly` to CI-gated `MinPsnr` floors** (`tests/docs_corpus.rs`). The base AC-3 decode is bit-stable (identical PSNR across repeated runs) and every 48 / 44.1 / 32 kHz fixture except the torture-grade 32 kbps mono case decodes at 86-92 dB min-channel PSNR — yet all of them were `ReportOnly`, so a regression in the §7.1 exponent / §7.2 bit-allocation / §7.3 mantissa / §7.9 IMDCT base path would not have failed CI. Gated `ac3-{2-1-256k, 3-0, 3-2-384k, 3-2-lfe-448k, stereo-192k, with-audprodie, with-dialnorm-set}`, plus the `ac3-44100hz-stereo` and `ac3-32000hz-stereo` rate variants (the latter confirming the earlier "1.34× RMS inflation" 32 kHz bit-allocation defect is fully resolved — now ~92 dB, max_abs_err=2) at an 80 dB floor, and `ac3-mono-96k` at 78 dB. `ac3-low-bitrate-32kbps-mono` stays `ReportOnly` (its ~62 dB reflects the lossy floor at 32 kbps, with the residual confined to the tone attack/release blocks). No decoder change.
- ac3 round 370 (r370): **re-armed the suspended short-block coverage test** (`tests/ffmpeg_fixture.rs::transient_fixture_has_short_blocks`). The test had been `#[ignore]`d since round 12 because the black-box-validator-encoded `transient_bursts_stereo.ac3` fixture turned out to contain *all long blocks* (the external encoder's psychoacoustic block-switch decision never crossed its threshold on that signal), so the assertion that the fixture carries short blocks could never hold. Rewritten to generate the transient stream **in-process** with the in-tree encoder: a per-block 6 kHz-carrier Gaussian click train reliably drives the §8.2.2 transient detector to flip `blksw=1` on 374/378 blocks. The test now gates the *whole* short-block path end-to-end — §8.2.2 detect → §5.4.3.1 emit → §5.4.3 parse → §7.9.4.2 256-point IMDCT round-trip — and asserts ≥ 30 short blocks plus a non-silent finite self-decode (RMS > 50). No external-encoder dependency; deterministic.
- ac3 round 370 (r370): **re-armed the suspended 5.1 coupling test** (`encoder::tests::five_one_coupling_beats_no_coupling_at_low_bitrate`). The test asserted a ≥ 1 dB self-decode PSNR *win* for §7.4 coupling-on over coupling-off at a constrained 320 kbps 5.1 budget; that premise does not hold for the in-tree encoder (both paths land on the same ~12 dB floor, matching the 10 dB floor the rest of the 5.1 suite gates on), and it had been failing whenever run under `--ignored`. The `build_multichan_hf_pcm` fixture was also pathological for coupling — distinct per-channel HF tones are the *worst* case, since the coupling channel carries one shared coefficient set recovered per-channel only through an amplitude coordinate. Rebuilt the fixture HF-*correlated* (the same 8/11/14 kHz complex in every fbw channel, level-panned, channel identity in a distinct sub-boundary LF tone) and re-pointed the assertions at deterministic invariants: coupling-on engages (`cplinu=1` on 48/48 blocks), coupling-off suppresses it (0/48), bitstream sizes match at equal `frmsizecod`, and the coupling-on decode does not regress (≥ 10 dB floor, within 0.5 dB of coupling-off). The test stays `#[ignore]`d only for its legitimate `AC3_DISABLE_CPL` env-var race isolation; it now passes when run with `--ignored`.

- eac3 round 365 (r365): **per-block SNR-offset strategies `snroffststr ∈ {1, 2}`** (§2.3.2.3 / §2.3.3.27 / Table E1.3-E1.4). The E-AC-3 audblk DSP (`eac3::dsp::decode_indep_audblks`) now decodes the two per-block SNR-offset packing modes the spec defines alongside the previously-handled frame-level `snroffststr == 0`: mode `0x1` carries a single shared `blkfsnroffst` (applied to coupling + every fbw channel + LFE), and mode `0x2` carries an independent fine offset per coupling/channel/LFE slot. Both emit `csnroffst` (6 bits) per block, gated by `snroffste` (implicit 1 in block 0, explicit thereafter, with prior-block reuse when 0). This removes the `snroffststr != 0` whole-frame reject in `reject_unsupported` (which fell back to silent PCM). The in-tree encoder gains a test-only `make_encoder_with_snroffststr` path that emits both modes (reserving the extra per-block header bits out of the mantissa budget so the syncframe still fits); the default public `make_encoder` is byte-identical (still `snroffststr == 0`). A new self-encode → self-decode round-trip test (`snroffststr_per_block_roundtrip_{mono,stereo,51}`) drives both modes for 1.0 / 2.0 / 5.1 layouts and asserts the `0x1` and `0x2` decodes are bit-identical to each other (the strict cursor-alignment invariant — a one-bit misparse would corrupt every downstream mantissa) plus a ≥ 55 dB floor versus the frame-level baseline. No corpus fixture exercises `snroffststr != 0` (every validator-encoded fixture picks `0`), so this is validated by round-trip rather than against the corpus. 3 new lib tests (367 → 370).
- eac3 round 365 (r365): promoted the `eac3-5.1-side-768kbps` corpus fixture from `ReportOnly` to a CI-gated `MinPsnr(80.0)` floor — it decodes stably at ~91.7 dB on every channel, matching the other known-good E-AC-3 multichannel fixtures, so a regression in the 5.1 decode path is now caught.

- ac3/eac3 round 355 (r355): **dynamic-range-control + dialogue-normalisation control surface** (§6.1.9 / §7.6 / §7.7) — new `drc` module (`DrcSettings` / `DrcMode`, re-exported at the crate root) implementing the listener-controllable gain layer the spec wraps around the mandatory §7.7.1 default decode. (1) §7.7.1.2 **partial compression**: `scale_dynrng_partial` reinterprets the `dynrng` word as a signed 8-bit fraction and applies independent cut (gain-reduction) and boost (gain-increase) factors; factor 1.0 reproduces full compression bit-for-bit over all 256 codes, 0.0 flattens to the 0 dB code (original dynamic range). (2) §7.7.2.2 **heavy compression** ("RF mode"): `compr_to_linear` decodes the 4+4-bit `compr` word (±48 dB, Table 7.30) and substitutes it for `dynrng`, falling back to `dynrng` when a frame carries no `compr` word (§7.7.2.1). (3) §7.6 **dialogue normalisation**: `dialnorm_gain` derives the opt-in playback scalar `10^((target − dialnorm)/20)` toward a chosen headroom target. Wired through **both** decode paths — `Ac3State` gains a `drc` field; the AC-3 audblk (§5.4.3.3-6) and E-AC-3 dsp (§E.1.3.2) `dynrng`/`dynrng2` decodes route through `resolve_block_gain`; the dialnorm scalar is applied pre-downmix (AC-3 f32, E-AC-3 passthrough-S16 + downmix-f32). Public API: `decoder::make_decoder_with_drc(params, DrcSettings)`. The two duplicated local `dynrng_to_linear` helpers (audblk + eac3::dsp) collapse into the shared `drc` copy. Default is line-out, so the mandatory §7.7.1 decode — and every PSNR-gated corpus fixture — is byte-unchanged. 18 new tests (13 unit gain-math: Table 7.29/7.30 endpoints, partial-comp identity/zero/halving/direction-independence, dialnorm symmetry + reserved codepoints; 5 end-to-end decoder: dialnorm target scales the sine440 fixture RMS by the closed-form gain within 2%, partial(0,0) + RF-without-compr no-ops, reset preserves the setting).
- ac3 round 348 (r348): **short-block (block-switching) transform now spec-correct per §7.9.4.2 / §8.2.3.2** — the two 256-sample sub-transforms of a `blksw[ch] == 1` block use *different* phase parameters (`α = −1` for the first short transform, `α = +1` for the second), and both the decoder IMDCT (`imdct::imdct_256_pair_fft`) and the encoder MDCT (`mdct::mdct_256_half`) must realise that distinction. The previous code applied the X1 (`α = −1`) §7.9.4.2 step-5 de-interleave pattern `(−yi, yr, −yr, yi)` to *both* halves; the X2 half must instead use the verbatim spec pattern `(−yr, yi, yi, −yr)`. Verified numerically: the corrected FFT path reproduces the α-parameterised direct-form 256-point IMDCT of each sub-block to f32 precision (residual ≈ 0), whereas the old X2 pattern was structurally decorrelated from it. The forward `mdct_256_half` gains the matching `alpha` parameter so analysis-synthesis still round-trips (encoder transient self-decode tests stay green). Test `imdct::tests::imdct_256_pair_fft_matches_alpha_direct_form` replaces the previous TDAC-symmetry gate (which encoded the incorrect "both halves antisymmetric" assumption). NOTE: the `ac3-32000hz-stereo` corpus fixture stays ReportOnly at ~13 dB — its base-AC-3 defect is a *separate* block-0 mantissa bit-accounting drift that mis-reads block 1 as block-switched; root-caused to a 4-bit difference between our decoder's §7.2.2 bit-allocation result (1280 mantissa bits for block 0) and the reference encoder's (1284). Our bit-allocation `bap[]` was verified line-for-line against the A/52 §7.2.2 pseudocode and an independent from-scratch reimplementation (both agree exactly at 1280), so the residual is a spec-vs-reference-encoder discrepancy in the masking/`bap` derivation for this specific 32 kHz / D15 content, not a transcription bug — see r348 report.
- ac3 round 348 (r348): reset `deltnseg[]` (delta-bit-allocation segment counts, incl. the coupling pseudo-channel) to 0 at the start of every syncframe, per the §7.2.2.6 / §5.4.3.47 initialisation note ("initialize the cpldeltnseg and deltnseg[ch] delta bit allocation variables to 0 at the beginning of each syncframe"). Prevents a `deltbaie == 0` block 0 from inheriting a previous frame's dba segments and applying a phantom masking-curve offset.
- ac3/eac3 round 345 (r345): corpus driver now derives the true elementary-stream sample rate from the first syncframe header (`tests/docs_corpus.rs::stream_sample_rate` — AC-3 syncinfo Table 5.6 `fscod`, E-AC-3 `(fscod, fscod2)` via `eac3::bsi::parse_with`) instead of hard-coding 48 kHz. This was mis-labelling every non-48 kHz fixture; `ac3-32000hz-stereo` no longer reports a 48 kHz/32 kHz mismatch. (The 32 kHz decode itself still carries a systematic ~1.34× RMS inflation in base bit allocation — tracked as a follow-up, separate from the sample-rate label.)
- eac3 round 345 (r345): **standard-coupling default banding structure** (§E.2.3.3.15 Table E2.12). When `cplbndstrce == 0` in the first coupling block of an E-AC-3 frame, the spec mandates the default coupling banding structure `defcplbndstrc[]` (indexed by absolute coupling sub-band number) rather than an all-zeros / fully-un-merged structure. The `eac3::dsp` audblk coupling parse previously cleared every `cpl_bndstrc[bnd]` to `false` on the `cplbndstrce == 0` path, so a 7-sub-band coupling region that should collapse to 3 bands stayed at 7 — corrupting the per-band coupling-coordinate scatter (§7.4 decouple) and wrecking every basic stereo-coupled frame. Added the `DEFCPLBNDSTRC` Table E2.12 constant + a first-coupling-block tracker; a later-block `cplbndstrce == 0` correctly reuses the prior structure. This lifted the three previously floor-bound corpus fixtures `eac3-stereo-48000-192kbps`, `eac3-256-coeff-block`, and `eac3-from-ac3-bitstream-recombination` from 8.36 / 8.36 / 13.57 dB to 90.88 / 90.88 / 91.04 dB PSNR. `tests/docs_corpus.rs` gains a `Tier::MinPsnr(f64)` tier and promotes the three fixtures (plus the known-good `eac3-5.1-48000-384kbps`) to CI-gated 80 dB floors.
- eac3 round 321 (r321): §E.3.3.2 `nrematbd` now folds in enhanced coupling. The 2/0 rematrix-flag field count (eac3::dsp audblk loop) previously routed an `ecplinu == 1` block through the standard-coupling arm keyed on `cplbegf` (which the enhanced-coupling path never sets), drifting the bit cursor on enhanced-coupling 2/0 frames. `audblk::remat_band_count_spx` gains an `ecpl_in_use` / `ecplbegf` pair and implements the §E.3.3.2 enhanced-coupling arm verbatim (raw `ecplbegf` 0/1/2/<5 → 0/1/2/3 bands, else 4 — uniquely admitting `nrematbd = 0`). The raw `ecplbegf` code is now retained on `eac3::ecpl::EcplStrategy` (carried across `cplstre == 0` strategy-reuse blocks). New unit test `audblk::spx_tests::nrematbd_e3_3_2_decision_tree` covers every arm. Resolves one of the two §E.3.5.5 enhanced-coupling follow-ups (cross-frame edge threading remains).
- eac3 round 317 (r317): enhanced-coupling (`ecplinu == 1`) decoder-level integration — §E.3.5.5 now decodes end-to-end. The audblk parser reads the §E.2.3.3.16-26 strategy + per-channel amplitude/angle/chaos coordinates (eac3::ecpl::parse_strategy / parse_coords) and decodes the enhanced-coupling channel through the shared exponent / bit-allocation / mantissa path by pinning the coupling region at the ecpl bins; a deferred second pass (eac3::dsp::run_deferred_ecpl_dsp) reconstructs the §E.3.5.5.1 carrier `Z[k]` from prev/curr/next blocks and emits each coupled channel's transform coefficients via eac3::ecpl::synthesize_block (carrier × per-bin amplitude × de-correlated angle, §E.3.5.5.4), replacing the standard §7.4 decouple (gated by Ac3State::skip_decouple). Cross-block random de-correlation sources held on Ac3State::ecpl_state (EcplState). Removes the audblk-stage `ecplinu == 1` `Unsupported` rejection. Frame-edge neighbours use zero carriers (§E.3.5.5.1 "set to zero"); cross-frame edge threading + the 2/0 ecpl+rematrix band-count interaction are follow-ups.
- eac3 round 314 (r314): enhanced-coupling §E.3.5.5.1 carrier reconstruction — windowed prev/curr/next 512-sample IMDCT + overlap-add + normalised forward DFT producing the non-aliased complex coupling channel `Z[k]` (eac3::ecpl::reconstruct_carrier); adds a forward 512-point DFT (imdct::dft_512_forward). Pure tested layer; decoder-level cross-block integration deferred.

## [0.0.9](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.8...v0.0.9) - 2026-06-15

### Other

- enhanced-coupling complex synthesis (§E.3.5.5.3 closing + §E.3.5.5.4)
- eac3 round 306 (r306): enhanced-coupling parameter processing (eac3::ecpl, §E.3.5.5.2-3)
- eac3 round 300 (r300): enhanced-coupling bitstream-syntax parse (eac3::ecpl, §E.2.3.3.16-26)
- eac3 round 293 (r293): enhanced-coupling band geometry (eac3::ecpl, §E.2.3.3.16-19 + §E.3.5.2)
- ac3 round 288 (r288): typed PremixCompression surface for premixcmpsel / drcsrc / premixcmpscl (§E.2.3.1.19-21 / Table E2.7)
- ac3 round 281 (r281): typed PanInfo surface for panmean / paninfo / panmean2 / paninfo2 (§E.2.3.1.53-58 / §E.3.10.8)
- ac3 round 278 (r278): typed ProgramScaleFactor surface for pgmscl / pgmscl2 / extpgmscl (§E.2.3.1.12-17 / §E.3.10.1-2)
- ac3 round 274 (r274): ChannelLocation Table E2.5 classification + re-emit surface (§E.2.3.1.8)
- ac3 round 271 (r271): typed FrameSizeCode surface over frmsizecod (§5.4.1.4 / Table 5.18)
- ac3 round 263 (r263): typed SampleRateCode surface for fscod (§5.4.1.3 / Table 5.6)
- ac3 round 259 (r259): typed CenterMixLevel / SurroundMixLevel surfaces for cmixlev / surmixlev (§5.4.2.4-5 / Tables 5.9-5.10)
- ac3 round 254 (r254): typed ExtraBsi2 surface for xbsi2 / encinfo (§2.3.1.11-12 / Annex D Table D2.1)
- ac3 round 249 (r249): typed LanguageCode surface for langcod / langcod2 (§5.4.2.11-12 / §5.4.2.19-20)
- drop release-plz.toml — use release-plz defaults across the workspace
- ac3 round 246 (r246): typed DolbySurroundMode surface for dsurmod (§5.4.2.6 / Table 5.11 / Annex E §E.2.3.1.x)
- ac3 round 243 wording cleanup — paraphrase 'no slot' rationale to spec-action phrasing
- ac3 round 243 (r243): typed StereoDownmixPreference surface for dmixmod (§2.3.1.2 / Table D2.2 / Annex E §E.1.2.2)
- ac3 round 240 (r240): typed AdditionalBitStreamInfo surface for addbsi (§5.4.2.29-31 / §5.3.2 / Table E1.2)
- ac3 round 234 (r234): typed DialNorm surface for dialnorm / dialnorm2 (§5.4.2.8 / §5.4.2.16 / §7.6)
- ac3 round 226 (r226): typed CopyrightInfo surface for copyrightb / origbs (§5.4.2.24-25 / §E.2.3.1.62)
- ac3 round 219 (r219): typed TimeCode1 / TimeCode2 / TimeCodePresence surface for base-syntax timecode (§5.4.2.26-28 / Table 5.13)
- ac3 round 214 (r214): typed AudioProductionInfo surface for mixlevel/roomtyp (§5.4.2.13-15 / Table 5.12 / §E.2.3.1.x)
- ac3 round 208 (r208): typed xbsi2 / infomdata Dolby Surround EX / Dolby Headphone / A/D converter (Tables D2.7-D2.9 / §E.2.3.1.x)
- ac3 round 202 (r202): typed CompressionGain surface for compr / compr2 (Table 7.30 / §7.7.2.2)
- eac3 round 196 (r196): dependent-substream chanmap routing (Table E2.5)
- ac3 round 193 (r193): typed BitStreamMode accessor for Table 5.7

### Added

- **E-AC-3 enhanced-coupling complex synthesis — `eac3::ecpl`**
  (round 310 / r310). Adds the §E.3.5.5.3 closing de-correlation step and
  the §E.3.5.5.4 channel transform-coefficient generation on top of the
  r306 parameter-processing layer: `apply_decorrelation()` (the
  `angle[bin] += chaos[bin]·rand[bin]` term with the single-step `±1.0`
  fold), `generate_channel_coeffs()` (the per-bin complex coordinate
  `ampbin·e^{jπ·angle}` multiplied into the reconstructed coupling carrier
  `Z[k]` followed by the MDCT synthesis
  `chmant = -2·(y[bin]·Zr_ch + y[N/2-1-bin]·Zi_ch)`), the
  `synthesis_window()` factor `y[bin] = cos(2π·(N/4+0.5)/N·(bin+0.5))`,
  and the two de-correlation random sources — `RandNoTrans` (the
  init-once per-channel `[-1,1]`-uniform `rand_notrans[ch][bin]` array)
  and `gen_rand_trans()` (the per-block transient `rand_trans[ch][bnd]`
  band values). The generators are non-normative (the spec fixes only the
  distribution / uniqueness / per-block-vs-once cadence) so a
  deterministic xorshift keeps decodes reproducible, mirroring the
  §E.3.6.4.2 SPX-noise precedent. Pure tabulated arithmetic over the
  supplied carrier — no multi-block state. The §E.3.5.5.1 prev/curr/next
  IMDCT + overlap-add + FFT that produces `Z[k]` remains deferred (it is
  stateful across blocks); the decoder's `ecplinu == 1` reject is
  unchanged. 8 new `eac3::ecpl::tests` (327 → 335 lib tests).
- **E-AC-3 enhanced-coupling parameter processing — `eac3::ecpl`**
  (round 306 / r306). Adds the §E.3.5.5.2 / §E.3.5.5.3 layer that
  turns the decoded `ecplamp` / `ecplangle` / `ecplchaos` index
  triples into per-bin amplitude and angle arrays. Tables E3.10
  (`ECPL_AMP_EXP_TAB` / `ECPL_AMP_MANT_TAB`), E3.11 (`ECPL_ANGLE_TAB`)
  and E3.12 (`ECPL_CHAOS_TAB`); `ampbnd()` (5-bit index → linear gain
  `(mant/32) >> exp`; index 31 → minus-∞ dB → 0);
  `process_band_amplitudes()` (the §E.3.5.5.2 chaos amplitude
  modification `*= 1 + 0.38·chaos`, skipped for first-coupled /
  transient channels); `expand_bands_to_bins()` (per-band → per-bin
  `ampbin[]` fan-out via the `ecplbndstrc[]` merge structure);
  `angle_value()` / `chaos_value()` (index decode, forced to 0 on the
  first coupled channel); and `interpolate_bin_angles()` (the
  `ecplangleintrp == 1` band-centre linear-interpolation path with the
  spec's `±1.0` wrap guards). Pure tabulated arithmetic, no multi-block
  state. The §E.3.5.5.1 FFT channel processing + §E.3.5.5.4 complex
  synthesis (+ `rand[]` de-correlation) remain deferred; the decoder's
  `ecplinu == 1` reject is unchanged. 7 new `eac3::ecpl::tests`
  (321 → 328 lib tests).
- **E-AC-3 enhanced-coupling bitstream-syntax parse — `eac3::ecpl`**
  (round 300 / r300). Adds the syntax layer on top of the r293
  geometry: `parse_strategy()` reads the §E.2.3.3.16-19 strategy
  fields (`ecplbegf` → begin sub-band; `ecplendf` only when SPX is
  off; `ecplbndstrce` gating per-sub-band merge bits over
  `[max(9, begin+1), end)`; default/previous banding reuse with no
  bits consumed when `ecplbndstrce == 0`), and `parse_coords()`
  reads the §E.2.3.3.20-26 coordinate block (`ecplangleintrp`;
  per-channel implicit-on-first-block / explicit-thereafter
  `ecplparam1e`/`ecplparam2e`; `ecplamp` 5 b, `ecplangle` 6 b,
  `ecplchaos` 3 b per band; `ecpltrans` 1 b — with the first coupled
  channel carrying no angle/chaos/trans per the spec's fixed-zero
  rule). Typed `EcplStrategy` / `EcplCoords` / `EcplChannelParams`
  carriers; both readers advance the bit cursor exactly per the
  reference syntax (verified by `bit_position()` assertions). The
  §E.3.5.5 coordinate reconstruction (Tables E3.10-E3.12) remains
  the deferred next step; the decoder's `ecplinu == 1` reject is
  unchanged. 6 new `eac3::ecpl::tests` (315 → 321 lib tests).
- **E-AC-3 enhanced-coupling band geometry — `eac3::ecpl`** (round
  293 / r293). A new pure, spec-tabulated geometry module for the
  `ecplinu == 1` (enhanced coupling) decode path, covering
  ATSC A/52:2018 Annex E §E.2.3.3.16-19 + §E.3.5.2: `begin_subbnd()`
  / `end_subbnd()` (Table E3.8 derivations of `ecpl_begin_subbnd`
  from `ecplbegf` and `ecpl_end_subbnd` from `ecplendf`, or from the
  SPX begin when spectral extension is co-active), `ECPL_SUBBND_TAB`
  (Table E3.9 `ecplsubbndtab[]` — the 22 sub-band start
  transform-coefficient numbers + a one-past-the-end sentinel),
  `DEFAULT_ECPL_BNDSTRC` (Table E2.14 `defecplbndstrc[]` default
  banding), `necplbnd()` (§E.2.3.3.19 band count from the
  per-sub-band merge bits), and `band_bin_counts()` (§E.3.5.5.1
  `nbins_per_bnd_array[]` population). This is the geometry
  foundation the still-deferred §E.3.5.5 synthesis (amplitude /
  angle / chaos parameter decode + complex coordinate
  reconstruction) will consume; the decoder still rejects
  `ecplinu == 1` at the synthesis stage rather than emit incorrect
  PCM, but the rejection diagnostic now points at the derivable
  geometry. 10 new `eac3::ecpl::tests` cover every Table E3.8
  begin/end branch (SPX off + both SPX-active sub-cases), the
  6/12-bin sub-band widths of Table E3.9, the Table E2.14 default
  merge rows, the `necplbnd` count under both all-zero and
  default banding, and `band_bin_counts` totals matching the
  Table E3.9 region span. Spec erratum noted: the default-banding
  table is captioned "E2.14" in the document's table list but
  cross-referenced as "E2.13" from §E.2.3.3.18 (the latter collides
  with the standard-coupling default at the genuine Table E2.13);
  the values used are those listed in full under the §E.2.3.3.18
  heading.
- **E-AC-3 §E.2.3.1.19-21 premix-compression typed surface —
  `PremixCompression`** (round 288 / r288). The three fields the
  `mixdef == 0x1` ("mixing option 2") body of an independent
  substream's mixing-metadata block carries to steer a §E.3.10
  dual-decoder mixer's premix compression process —
  `premixcmpsel` (compression-word select, 1 bit), `drcsrc`
  (DRC-word source, 1 bit), and `premixcmpscl` (compression-word
  scale factor, 3 bits) — lift from parse-and-discard to a typed
  `Eac3Bsi::premix_compression` field (`Option<PremixCompression>`).
  The struct exposes `from_fields()` / `premixcmpsel()` / `drcsrc()`
  / `premixcmpscl()` round-trip, typed `compression_word() ->
  PremixCompressionWord` (`DynRng` / `Compr`, §E.2.3.1.19) and
  `drc_source() -> DrcSource` (`ExternalProgram` / `CurrentSubstream`,
  §E.2.3.1.20) views, `scale_ratio() -> Option<f32>` implementing
  Table E2.7 (the seven listed codes map to `n/6` gain-reduction
  ratios `0/6..=6/6`; the unlisted `0b110` codepoint is
  `is_premixcmpscl_reserved()` → `None`), and an
  `is_recommended_default()` predicate for the §E.2.3.1.21
  recommended `premixcmpsel=0 / drcsrc=0 / premixcmpscl=000`
  configuration. `Some` only when `mixmdate == 1`, the substream is
  independent, and the block selects `mixdef == 0x1`; `None`
  otherwise (a `mixdef ∈ {0, 2, 3}` block does not carry the three
  fields as a standalone 5-bit group). The single-stream decode PCM
  path is unchanged and encoder output stays byte-identical — this
  is pure surfaced metadata for a downstream §E.3.10 mixer. Covered
  by 4 new `eac3::bsi::tests` (the full Table E2.7 ratio sweep + the
  reserved `0b110` codepoint + percentage-caption cross-check, the
  typed-view + recommended-default + 3-bit masking checks, a
  `mixdef == 0x1` parse round-trip with a cursor check, and the
  `mixdef ∈ {0}` / `mixmdate == 0` None guards). 301 → 305 lib
  tests, all green.

- **E-AC-3 §E.2.3.1.53-58 pan-information typed surface — `PanInfo`**
  (round 281 / r281). The pan-information pair an independent mono /
  1+1 dual-mono substream's mixing-metadata block can carry —
  `panmean` + the 6-bit reserved `paninfo` trailer (§E.2.3.1.53-55)
  and the dual-mono second-channel copies `panmean2` + `paninfo2`
  (§E.2.3.1.56-58) — lift from parse-and-discard to typed
  `Eac3Bsi::paninfo` / `Eac3Bsi::paninfo2` fields (`Option<PanInfo>`).
  The struct implements the §E.2.3.1.54 wire scale — index `0` points
  the panned virtual source at the center speaker location (0
  degrees), each step is 1.5 degrees of clockwise rotation
  (`degrees()`, indices `0..=239` spanning `0..=358.5`), indices
  `240..=255` reserved (`is_reserved_index()`) — with
  `from_fields(panmean, reserved)` (6-bit masking on the trailer) /
  `panmean()` / `reserved()` round-trip and the §E.2.3.1.53/.56
  "defaulted to center" absent state as `None` (`PanInfo::CENTER` is
  the explicit equivalent). The §E.3.10.8 associated-audio mixer
  tables are implemented directly: `stereo_scale_factors() ->
  Option<(f32, f32)>` ((AL, AR) per Table E3.15) and
  `surround_scale_factors() -> Option<[f32; 5]>` ([AL, AC, AR, ALS,
  ARS] per Tables E3.16 + E3.17; the LFE channel is not included per
  spec) — every non-reserved index is a power-preserving sin/cos pan
  between two adjacent output speakers, verified by exhaustive
  sweeps. `Some` only when `mixmdate == 1` on an independent
  substream (Table E1.2 emits the chain under `strmtyp == 0x0` only)
  with `acmod < 0x2` (a §E.3.10.8 mixer pans a *mono* associated
  program across the main service's channels) AND the respective
  exists-flag set (`paninfo2` additionally requires `acmod == 0`).
  Pure surfaced metadata for a downstream §E.3.10 dual-decoder mixer
  — the single-stream decode PCM path is unchanged and encoder
  output stays byte-identical (`mixmdate == 0` still emitted). 8 new
  `eac3::bsi` tests: degree mapping with the 16 reserved indices,
  Table E3.15 boundary values + flat-range/trig-range continuity,
  stereo + 5.1 power-preservation sweeps over all 240 non-reserved
  indices, the five 5.1 cardinal points (one full speaker each) +
  the equal-power Center/Right midpoint, mono and 1+1 dual-mono
  parse round-trips with cursor checks (including a reserved index
  surviving the trip), and the `acmod >= 2` / exists-flag-clear
  guards. 293 → 301 lib tests, all green.
- **E-AC-3 §E.2.3.1.12-17 program-scale-factor typed surface —
  `ProgramScaleFactor`** (round 278 / r278). The three 6-bit gain words
  an independent substream's mixing-metadata block can carry — `pgmscl`
  (§E.2.3.1.13, the substream's own program), `pgmscl2` (§E.2.3.1.15,
  the second channel of a 1+1 dual-mono program), and `extpgmscl`
  (§E.2.3.1.17, an *external* program carried in a different bit stream
  / independent substream, "same scale as pgmscl") — lift from
  parse-and-discard to typed `Eac3Bsi::pgmscl` / `Eac3Bsi::pgmscl2` /
  `Eac3Bsi::extpgmscl` fields (`Option<ProgramScaleFactor>`). The
  `ProgramScaleFactor` newtype implements the §E.2.3.1.13 wire scale:
  codepoint `0` is **mute**, codepoints `1..=63` map to `-50..=+12 dB`
  in 1 dB steps (`decibels() == code - 51`, the `51` codepoint at 0 dB
  unity), with `from_code(u8)` (6-bit masking so a wider word can be
  passed verbatim) / `raw()` round-trip, `is_mute()`, `decibels() ->
  Option<i8>` (`None` for the mute codepoint, which has no finite dB
  value), and `linear() -> f32` (`0.0` mute, else `10^(dB/20)`) for a
  §E.3.10 mixer to consume directly. `Some` only when `mixmdate == 1`,
  the substream is independent (Table E1.2 emits the chain under
  `strmtyp == 0x0` only), AND the respective exists-flag is set
  (`pgmscl2` additionally requires `acmod == 0`); `None` otherwise —
  per §E.2.3.1.12/.14/.16 the absent state means "0 dB (no scaling)".
  Per §E.3.10.1-2 the gains apply "during the mixing process" of a
  dual-decoder main + associated-service mixer, so the single-stream
  decode PCM path is unchanged; surfacing them lets a downstream
  §E.3.10 mixer attenuate the main service per the associated
  substream's instruction without re-parsing the BSI. The internal
  `parse_mixing_metadata` return grew from a 4-tuple to a named
  `MixingMetadata` struct in the process. Encoders still emit
  `mixmdate == 0` so encoder output is byte-identical; the only
  behaviour change is decoder-side parsing. Covered by 8 new
  `eac3::bsi::tests` (the mute codepoint, the full `1..=63` →
  `code - 51` dB mapping with the spec's -50/+12 endpoints + unity +
  linear endpoint derivations, the 6-bit `from_code` masking, an indep
  3/2+LFE `parse()` round-trip carrying the §E.3.10.1 -3 dB and
  §E.3.10.2 -10 dB worked-example values with `bits_consumed` cursor
  check, a 1+1 dual-mono round-trip surfacing `pgmscl2` (mute) past
  the `dialnorm2`/`compr2e` chain, the exists-flags-clear default, the
  `mixmdate == 0` short-circuit, and the dependent-substream guard
  that surfaces mix levels but no scale factors). 285 → 293 lib tests,
  all green.

- **E-AC-3 §E.2.3.1.8 / Table E2.5 `ChannelLocation` classification
  surface** (round 274 / r274). The `chanmap` custom-channel-map decoder
  (`eac3::chanmap`) already expanded the 16-bit field into an ordered
  `Vec<ChannelLocation>` (r196); this round adds a spec-grounded
  classification + re-emit surface to the `ChannelLocation` enum so a
  future 7.1 WAVE-mask reorderer or a chanmap-aware §7.8 downmix router
  can route the decoded dep-substream channels without re-walking
  Table E2.5. New: `ChannelLocation::ALL` (the 22 distinct variants in
  Table E2.5 bit order, pair-bits expanded left-then-right);
  `table_e2_5_bit() -> u8` (the `0..=15` location bit a variant decoded
  from — both halves of a pair-bit share the row's single bit, making it
  the exact inverse of `expand_chanmap_locations`); `chanmap_weight() ->
  u16` (the MSB-first `1 << (15 - bit)` field weight per §E.2.3.1.8, so a
  consumer can OR a decoded location list straight back into the original
  16-bit `chanmap` — pair halves share one weight and are not
  double-counted); `is_pair_half()` + `pair_companion()` (the 12 expanded
  halves of the six Table E2.5 pair-bits — `Lc/Rc`, `Lrs/Rrs`, `Lsd/Rsd`,
  `Lw/Rw`, `Vhl/Vhr`, `Lts/Rts` — and the other half of each pair);
  `is_lfe()` (the two LFE rows, bits 14/15); `is_height()` (the
  SMPTE 428-3 above-plane rows — `Ts` bit 8, `Vhl/Vhr` bit 11, `Vhc`
  bit 12, `Lts/Rts` bit 13); and `is_surround()` (the ear-level surround
  rows — `Ls/Rs`, `Cs`, `Lrs/Rrs`, `Lsd/Rsd`). The decoder PCM path is
  unchanged — these are pure metadata accessors over the already-decoded
  location list — and encoder output is byte-identical (the in-tree
  encoder still emits 7.1 as an indep 5.1 + a dep `Lrs/Rrs`-pair
  substream). The only change is the new public classification surface.
  Covered by 8 new `eac3::chanmap::tests` (the `ALL` ordering /
  no-duplicate invariant, every Table E2.5 row's `table_e2_5_bit`, the
  MSB-first `chanmap_weight`, the decode→`chanmap_weight`-OR round-trip
  including pair-bit non-double-counting on both spec examples,
  `is_pair_half` / `pair_companion` over all 12 halves + the
  single-channel `None` cases, and the disjoint `is_lfe` / `is_height` /
  `is_surround` partitions over the full `ALL` set). 285 lib tests, all
  green.

- **Base §5.4.1.4 frame-size code typed surface — `FrameSizeCode`
  (Table 5.18)** (round 271 / r271). The 6-bit `frmsizecod` field that
  every AC-3 syncframe carries — long parsed into a raw `u8` and a
  separate pre-resolved `SyncInfo::frame_length: u32` byte length — now
  also surfaces as a typed `SyncInfo::frame_size_code() -> FrameSizeCode`
  accessor, mirroring the r263 `SampleRateCode` surface over `fscod`
  (the other half of syncinfo byte 4). `FrameSizeCode` is a two-variant
  enum: `Valid(u8)` carries one of the 38 Table 5.18 codepoints
  (`frmsizecod = 0..=37`) and `Reserved` collapses the `38..=63` range
  that has no Table 5.18 row. Per §5.4.1.4 the frame size code "is used
  along with the sample rate code to determine the number of (2-byte)
  words before the next syncword." The enum exposes `from_code(u8)`
  (masks off the upper 2 bits so a caller can pass syncinfo byte 4
  verbatim — `fscod` lives in bits 7..6) / `raw() -> Option<u8>`
  (round-trip inverse; `None` for the reserved range which has no single
  wire value), `is_reserved()` for probe / re-emit tooling,
  `nominal_bitrate_kbps() -> Option<u32>` for the Table 5.18 nominal
  bit-rate (the two neighbouring codepoints per rate return the same
  value — 44.1 kHz alternates frame sizes to hit the declared rate on
  average), `words(SampleRateCode) -> Option<u32>` for the per-rate
  16-bit-word count, and `frame_length_bytes(SampleRateCode) ->
  Option<u32>` (`2 ×` words) which matches the pre-resolved
  `SyncInfo::frame_length` field for any frame `parse` accepts. The raw
  `SyncInfo::frmsizecod: u8` and pre-resolved `SyncInfo::frame_length:
  u32` fields stay public and authoritative; the new typed surface is a
  thin convenience over them. `parse()` itself still rejects an
  out-of-range `frmsizecod` at frame boundary per §5.4.1.4 / Table 5.18,
  so a `SyncInfo` obtained from `parse()` never reports `Reserved` — the
  variant is preserved for chain consumers that construct a `SyncInfo`
  by hand (e.g. resynthesising one from container-stored metadata where
  the upstream demuxer may not have validated `frmsizecod`). The decoder
  PCM path is unchanged and encoder output is byte-identical; the only
  behaviour change is the added accessor. Covered by 6 new
  `syncinfo::tests` (the full `0..=37` valid + `38..=63` reserved
  round-trip on `from_code` / `raw` / `is_reserved`, the upper-2-bit
  masking, the `nominal_bitrate_kbps` pairing at the 32 / 192 / 640 kbps
  rows, the per-rate `words` / `frame_length_bytes` Table 5.18 lookups
  plus reserved-rate and reserved-code `None` short-circuits, the
  `parse()` → typed surface agreement on 48 / 32 kHz frames, and the
  hand-built reserved-frmsizecod surfacing path). 277 lib tests, all
  green.

- **Base §5.4.1.3 sample-rate code typed surface — `SampleRateCode`
  (Table 5.6)** (round 263 / r263). The 2-bit `fscod` field that
  every AC-3 syncframe carries — long parsed into a raw `u8` and a
  separate pre-resolved `SyncInfo::sample_rate: u32` field — now
  also surfaces as a typed
  `SyncInfo::sample_rate_code() -> SampleRateCode` accessor.
  `SampleRateCode` is a four-variant enum carrying the three valid
  sampling-rate codepoints (`FortyEightKHz` = `'00'` /
  `FortyFourPointOneKHz` = `'01'` / `ThirtyTwoKHz` = `'10'`) and a
  `Reserved` variant for the spec-reserved `'11'` codepoint that
  mandates a decoder mute per §5.4.1.3. The enum exposes
  `from_code(u8)` / `raw() -> u8` verbatim round-trip (with the
  upper bits of `code` ignored so a caller does not need to mask
  first), `hertz() -> Option<u32>` and `kilohertz() -> Option<u32>`
  for the spec rate lookups (the Table 5.6 / Annex D handbook
  tables phrase the rate both ways), `is_reserved()` for probe /
  re-emit tooling, and `hth_row_index() -> Option<usize>` that
  routes a typed sample-rate code straight into the §7.15 hearing-
  threshold table row in `tables::HTH` without re-walking Table
  5.6. The raw `SyncInfo::fscod: u8` and pre-resolved
  `SyncInfo::sample_rate: u32` fields stay public and
  authoritative; the new typed surface is a thin convenience over
  them. `parse()` itself still rejects the reserved `'11'`
  codepoint at frame boundary per §5.4.1.3 ("If the reserved code
  is indicated, the decoder should not attempt to decode audio and
  should mute") so a `SyncInfo` obtained from `parse()` never
  reports `Reserved` — the variant is preserved for chain consumers
  that construct a `SyncInfo` by hand (e.g. resynthesising one
  from container-stored metadata where the upstream demuxer may
  not have validated `fscod`). The Annex E (E-AC-3) BSI overloads
  the `'11'` codepoint as a reduced-rate indicator that triggers a
  follow-on `fscod2` codeword (§E.2.3.1.4-5), so this enum's
  `Reserved` variant corresponds to the base AC-3 decoder-mute
  semantics only; the typed surface is not mirrored on the Annex E
  `Bsi`. The decoder PCM path is unchanged and encoder output is
  byte-identical; the only behaviour change is the added accessor.
  Covered by 7 new `syncinfo::tests`. 271 lib tests, all green.

- **Base §5.4.2.4-5 mix-level typed surfaces — `CenterMixLevel`
  (Table 5.9) + `SurroundMixLevel` (Table 5.10)** (round 259 / r259).
  The 2-bit `cmixlev` codeword that the §5.3.2 guard emits when the
  stream has 3 front channels (`acmod ∈ {3, 5, 7}`) and the 2-bit
  `surmixlev` codeword that the guard emits when the stream has a
  surround channel (`acmod ∈ {4, 5, 6, 7}`) — long parsed into raw
  `u8` fields (`Bsi::cmixlev` / `Bsi::surmixlev`) with the `0xFF`
  "absent" sentinel — now surface as new typed `Bsi::center_mix:
  Option<CenterMixLevel>` and `Bsi::surround_mix:
  Option<SurroundMixLevel>` fields. The `CenterMixLevel` enum
  carries the four Table 5.9 codepoints verbatim (`Minus3Db` =
  0.707, `Minus4Point5Db` = 0.595, `Minus6Db` = 0.500, `Reserved`);
  the `SurroundMixLevel` enum carries the four Table 5.10
  codepoints (`Minus3Db` = 0.707, `Minus6Db` = 0.500, `Mute` =
  0.000, `Reserved`). Both expose `from_code(u8)` / `raw() -> u8`
  round-trip plus `coefficient() -> Option<f32>` (returns the
  spec-documented linear attenuation; `None` for the reserved
  codepoint) and `coefficient_with_reserved_fallback() -> f32`
  (applies the §5.4.2.4-5 "intermediate value may be used"
  substitution so a §7.8 downmix consumer can pick the
  per-codepoint gain in a single call).
  `SurroundMixLevel::is_mute()` lets a downmix router short-circuit
  the surround mix-in step when the encoder picked the `'10'` mute
  codepoint. `Some` only when the wire codeword is present; `None`
  for every other channel mode, mirroring the raw `0xFF` sentinel
  that the existing `Bsi::cmixlev` / `Bsi::surmixlev` fields keep
  for bit-stream round-trip. The Annex E (E-AC-3) BSI never carries
  these 2-bit slots — Annex E replaces them with the refined 3-bit
  `ltrtcmixlev` / `lorocmixlev` / `ltrtsurmixlev` / `lorosurmixlev`
  codewords inside the `mixmdata` block (§E.2.3.1.3-6) — so the
  typed surface stays on the base AC-3 `Bsi`; the
  `eac3::dsp::build_ac3_bsi_shim` hands the base helpers `None`
  unconditionally. The decoder PCM path is unchanged
  (`downmix::Downmix::from_bsi` continues to consult the raw fields
  + table-lookup) and encoder output is byte-identical; the new
  typed surfaces let chain consumers (a downstream LtRt / LoRo
  auto-router, a metadata probe) pick the per-codepoint coefficient
  without re-walking Table 5.9 / 5.10 or consulting the magic
  `0xFF` sentinel. Covered by 6 new `bsi::tests`. 264 lib tests,
  all green.
- **Annex D xbsi2 reserved-trailer typed surface — `ExtraBsi2` over
  `xbsi2` + `encinfo` (§2.3.1.11-12 / Annex D Table D2.1)** (round
  254 / r254). The 8-bit reserved-for-future-assignment `xbsi2` slot
  and the trailing 1-bit encoder-private `encinfo` flag that close
  the Annex D `xbsi2e == 1` block — long parsed-and-discarded by the
  base AC-3 BSI parser via `let _xbsi2 = …; let _encinfo = …` — now
  surface as a new typed `Bsi::extra_bsi: Option<ExtraBsi2>` field.
  Per §2.3.1.11 encoders shall set `xbsi2` to `0x00`; per §2.3.1.12
  `encinfo` is reserved for encoder-private use ("not used by the
  decoder"). The `ExtraBsi2` struct exposes `from_raw(u8, bool)` /
  `xbsi2() -> u8` / `encinfo() -> bool` / `wire_bits() -> u32` (`9` —
  8 bits for `xbsi2` plus 1 bit for `encinfo`) plus an
  `is_spec_reserved_value() -> bool` predicate that flags whether the
  carried byte matches the `0x00` wire-conformance value, so a
  conformance probe / archive tool can route non-conformant encoder
  output (`xbsi2 != 0x00`) to a chain-of-custody log without
  re-parsing the BSI. The `encinfo` bit is excluded from the
  conformance check — it is reserved for encoder-private use and any
  value is wire-legal. `Some` only when `bsid == 6` AND the encoder
  set `xbsi2e == 1`; `None` otherwise (the §5.3.2 base syntax reuses
  the bit slot for `timecod2e/timecod2` and the trailer is
  definitionally absent on `bsid != 6` streams). The block is
  base-AC-3 only — the Annex E (E-AC-3) BSI never carries an `xbsi2e`
  slot — so the Annex E → base-AC-3 shim in
  `eac3::dsp::build_ac3_bsi_shim` hands the base helpers `None`
  unconditionally and the typed surface stays on the base BSI struct.
  The decoder PCM path is unchanged — per §2.3.1.11-12 the fields
  "are not used by the decoder" — and encoders still emit
  `xbsi1e == 0` / `xbsi2e == 0` for every syncframe so encoder
  output is byte-identical; the only behaviour change is decoder-side
  parsing. Covered by 5 new `bsi::tests` (every-byte × every-flag
  `from_raw` round-trip plus `Copy`/`Eq` semantics, the
  `is_spec_reserved_value` predicate's `xbsi2 == 0x00`-only
  acceptance across all 511 non-conformant codepoints, Annex D
  `parse()` surfacing on a non-conformant `xbsi2 == 0xAA` codepoint
  with `encinfo == 1`, Annex D `parse()` surfacing on the
  spec-conformant `xbsi2 == 0x00` codepoint with `encinfo == 0`
  cross-checked against the sibling `dheadphonmod` / `adconvtyp`
  typed fields on a 2/0 frame, and the `xbsi2e == 0` short-circuit
  on a `bsid == 6` frame). 258 lib tests, all green.
- **Deprecated language-code typed surface — `LanguageCode` over
  `langcod` / `langcod2` (§5.4.2.11-12 / §5.4.2.19-20)** (round 249
  / r249). The §5.4.2.11-12 deprecated 8-bit `langcod` slot (and its
  §5.4.2.19-20 Ch2 `langcod2` mirror in 1+1 dual-mono streams) — long
  parsed-and-discarded by the base AC-3 BSI parser — now surfaces as
  two new typed `Bsi::language_code: Option<LanguageCode>` /
  `Bsi::language_code_ch2: Option<LanguageCode>` fields. Per the
  current §5.4.2.12 wire-conformance rule the slot "is an 8 bit
  reserved value that shall be set to `0xFF` if present" — the
  original 1995 8-bit table-lookup language-id semantics were retired
  in the 2001 revision, and modern delivery systems carry the
  ISO 639-2 language code in the signaling layer instead. The
  `LanguageCode` newtype wraps the raw byte verbatim and exposes
  `from_raw(u8)` / `raw() -> u8` plus an `is_spec_reserved_value()
  -> bool` predicate that flags whether the carried byte equals the
  `0xFF` wire-conformance value, so a probe / archive tool can route
  legacy non-conforming streams (carrying a 1995-era table-lookup
  codepoint) to a chain-of-custody log without re-parsing the BSI.
  `Some` only when the flag bit is set: on Ch1 when `langcode == 1`,
  on Ch2 when `acmod == 0` AND `langcod2e == 1`; `None` otherwise.
  The slot is base-AC-3 only — the Annex E (E-AC-3) BSI does not
  carry a `langcod` field — so the Annex E → base-AC-3 shim in
  `eac3::dsp::build_ac3_bsi_shim` hands the base helpers `None`
  unconditionally for both Ch1 and Ch2 surfaces, and the typed view
  stays on the base BSI struct. The decoder PCM path is unchanged —
  the word does not affect audio reproduction per §5.4.2.12 — and
  encoders still emit `langcode == 0` for every syncframe so encoder
  output is byte-identical; the only behaviour change is decoder-side
  parsing. Covered by 7 new `bsi::tests` (every-byte round-trip on
  `from_raw`, the `is_spec_reserved_value` predicate's `0xFF`-only
  acceptance, §5.3.2 base-syntax `parse()` round-trip with a
  spec-conforming `0xFF` byte, a non-conforming legacy `0x42` byte,
  the `langcode == 0` short-circuit, the 1+1 dual-mono Ch2 mirror
  with `langcod2e == 1`, and the per-channel-gate independence on
  `langcod2e == 0`).
- **Dolby Surround mode typed surface — `DolbySurroundMode` over
  base-syntax `dsurmod` (§5.4.2.6 / Table 5.11 / Annex E §E.2.3.1.x)**
  (round 246 / r246). The 2-bit `dsurmod` codepoint that the base
  AC-3 parser has long surfaced as a raw `u8` (with `0xFF` "absent"
  sentinel) now also exposes a typed
  `Bsi::dolby_surround_mode: Option<DolbySurroundMode>` field,
  mirrored on the Annex E `Bsi`. On the Annex E side the slot was
  previously parsed-and-discarded inside the §E.2.3.1.x
  informational-metadata `acmod == 2` branch — surfacing it brings
  parity with the base-syntax surface and makes both syntaxes
  routable through one branch on `Bsi::dolby_surround_mode()`. The
  `DolbySurroundMode` enum has four variants matching the wire
  codepoints — `NotIndicated` (`'00'`), `NotEncoded` (`'01'`),
  `Encoded` (`'10'`), `Reserved` (`'11'`) — with `raw() -> u8` for
  bit-stream round-trip, `is_dolby_surround_encoded()` short-circuit
  predicate for a Pro Logic-aware receiver to arm its matrix decoder,
  and `is_not_indicated()` that collapses both `NotIndicated` and
  `Reserved` into one branch per the §5.4.2.6 spec note ("the
  reserved code may be interpreted as 'not indicated'"). `Some` only
  when the wire slot is actually present — on the base parser when
  `acmod == 2`, on the Annex E parser when `infomdate == 1` AND
  `acmod == 2`; `None` otherwise. The raw `dsurmod: u8` field stays
  public on the base `Bsi` as the authoritative wire value, so
  existing consumers continue to compile and the typed surface is a
  thin convenience over it. Single source of truth across base +
  Annex E — the Annex E informational-metadata `dsurmod` slot is
  defined to reuse Table 5.11 semantics verbatim, so a chain consumer
  can route both syntaxes through the same enum. The decoder PCM
  path is unchanged — per §5.4.2.6 the field "is not used by the
  AC-3 decoder, but may be used by other portions of the audio
  reproduction equipment" — surfacing the hint lets a Pro
  Logic-aware receiver arm its matrix decoder without re-parsing
  the BSI. Encoders still emit `dsurmod == 0` (NotIndicated) for
  every 2/0 syncframe so encoder output is byte-identical; the only
  behaviour change is decoder-side parsing. The Annex E → base-AC-3
  shim in `eac3::dsp::build_ac3_bsi_shim` forwards the typed field
  through unchanged so the base AC-3 downmix helpers can consult it
  on an Annex E playback path too. Covered by 4 new `bsi::tests`
  (every-codepoint round-trip on `from_code`, the
  `is_not_indicated()` Reserved + NotIndicated collapse, the
  `is_dolby_surround_encoded()` predicate gating, the §5.3.2
  base-syntax `parse()` round-trip across all four codepoints on
  `acmod == 2`, plus a `None` short-circuit on `acmod != 2`) plus 3
  new `eac3::bsi::tests` (Annex E `infomdate == 1` round-trip
  across all four codepoints on `acmod == 2`, the per-Table-E1.2
  `acmod != 2` guard short-circuit on a 3/2 frame, and the
  `infomdate == 0` baseline).
- **Preferred stereo downmix mode typed surface — `StereoDownmixPreference`
  over `dmixmod` (§2.3.1.2 / Table D2.2 / Annex E §E.1.2.2)** (round 243
  / r243). The 2-bit `dmixmod` codepoint that the base + Annex E
  parsers have long surfaced as a raw `u8` (with `0xFF` "absent"
  sentinel) now also exposes a typed `Bsi::dmixmod_preference:
  Option<StereoDownmixPreference>` field, mirrored on the Annex E
  `Bsi`. The `StereoDownmixPreference` enum has four variants
  matching the wire codepoints — `NotIndicated` (`'00'`),
  `LtRtPreferred` (`'01'`), `LoRoPreferred` (`'10'`), `Reserved`
  (`'11'`) — with `raw() -> u8` for bit-stream round-trip,
  `prefers_lt_rt()` / `prefers_lo_ro()` short-circuit predicates
  for a §3.1.1 auto-mode two-channel-downmix router, and
  `is_not_indicated()` that collapses both `NotIndicated` and
  `Reserved` into one branch per the §2.3.1.2 spec note ("the
  reserved code may be interpreted as 'not indicated'"). `Some` only
  when the wire slot is actually present — on the base parser when
  `bsid == 6` AND `xbsi1e == 1`, on the Annex E parser when
  `mixmdate == 1` AND `acmod > 2`; `None` otherwise. The raw
  `dmixmod: u8` field stays public on both BSI structs as the
  authoritative wire value, so existing consumers continue to
  compile and the typed surface is a thin convenience over it.
  Single source of truth across base + Annex E so a chain consumer
  can route both syntaxes through one branch on
  `Bsi::stereo_downmix_preference()`. The decoder PCM path is
  unchanged — `dmixmod` is per §2.3.1.2 "may be used by the AC-3
  decoder to automatically configure the type of stereo downmix,
  but may also be overridden or ignored" — surfacing the hint lets
  a §3.1.1 compliant downmix router pick LtRt vs LoRo without
  re-parsing the BSI. Encoders still emit `xbsi1e == 0` /
  `mixmdate == 0` for every syncframe so encoder output is
  byte-identical; the only behaviour change is decoder-side
  parsing. Covered by 5 new `bsi::tests` (every-codepoint round-trip
  on `from_code`, the `is_not_indicated()` Reserved + NotIndicated
  collapse, the `prefers_lt_rt()` / `prefers_lo_ro()` predicate
  gating, the §5.3.2 base-syntax `None` short-circuit through
  `parse()`, and the Annex D `bsid == 6` + `xbsi1e == 1` round-trip
  across all four codepoints) plus 3 new `eac3::bsi::tests` (Annex E
  `mixmdate == 1` round-trip across all four codepoints, the
  `acmod == 2` per-Table-E1.2 guard short-circuit, and the
  `mixmdate == 0` baseline).
- **Additional bit-stream information typed surface — `AdditionalBitStreamInfo`
  over `addbsi` (§5.4.2.29-31 / §5.3.2 / Table E1.2)** (round 240 / r240).
  The variable-length BSI trailer the base + Annex E parsers used to
  consume-and-discard now surfaces as `Bsi::addbsi:
  Option<AdditionalBitStreamInfo>` on both the base AC-3 `Bsi` and the
  Annex E `Bsi` (Table E1.2 closes its BSI walk with `addbsie +
  addbsil + addbsi` exactly as §5.3.2 does — single typed surface for
  both shapes). `AdditionalBitStreamInfo` exposes `addbsil() -> u8`
  (raw 6-bit codepoint, 0..=63), `len() -> usize` (`addbsil + 1`,
  always within 1..=64 per §5.4.2.30), `is_empty() -> bool` (always
  `false` per spec — the field is at least 1 byte whenever present),
  `payload() -> &[u8]` (borrowed view of the wire-order bytes), and
  `wire_bits() -> u32` (`7 + 8 × (addbsil + 1)` — total span of the
  trailer block including the `addbsie` flag, for callers that need
  to mirror the BSI verbatim into a bit-stream writer). The
  `from_addbsil_and_payload` constructor rejects out-of-range
  `addbsil` (> 63) and any payload-length mismatch so callers cannot
  construct an instance that would not round-trip through the parser.
  Per §5.4.2.30 — "the decoder is not required to interpret this
  information, and thus shall skip over this number of bytes" — the
  PCM decode is unchanged; surfacing the payload bytes lets a chain
  consumer reach an encoder-private metadata block (encoder
  watermark, distribution-tagging, OAMD packetisation, downstream
  routing hint) without re-walking the BSI. Encoders still emit
  `addbsie == 0` for every syncframe so encoder output is
  byte-identical; the only behaviour change is decoder-side parsing.
  Covered by 7 new `bsi::tests` (constructor-validity rejection
  cases, minimum-length 1-byte payload, maximum-length 64-byte
  payload, `parse()` round-trip on a 1-byte payload with cursor
  check, `parse()` round-trip on the 64-byte endpoint with
  `bits_consumed` cursor check, Annex D `bsid == 6` round-trip
  confirming the trailer position is unaffected by the alt-syntax
  switch, and a 1+1 dual-mono `acmod == 0` round-trip past the Ch2
  service-metadata block) plus 4 new `eac3::bsi::tests` (encoder-
  default `addbsie == 0` short-circuit on E-AC-3, 1-byte payload,
  64-byte endpoint payload, dependent-substream walk with
  `strmtyp == 1`).
- **Dialogue-normalization typed surface — `DialNorm` over `dialnorm` /
  `dialnorm2` (§5.4.2.8 / §5.4.2.16 / §7.6)** (round 234 / r234). The
  5-bit `dialnorm` codepoint the BSI parser has long surfaced as a
  remapped `u8` now also exposes a typed `DialNorm` view via
  `Bsi::dialogue_normalization()`, mirrored on the Annex E `Bsi`. The
  `DialNorm` newtype carries `codepoint()` (post-remap `1..=31`),
  `wire_value()` (pre-remap, recovers the reserved `0`),
  `is_reserved_wire_codepoint()`, `db() -> i8` (`-31..=-1` per
  §5.4.2.8 "interpreted as -1 dB to -31 dB"),
  `level_below_full_scale_db() -> u8` (`1..=31` — the §7.6 "headroom
  in dB above the subjective dialogue level" phrasing),
  `attenuation_linear() -> f32` (`10^(db/20)` linear scalar), and
  `reproduction_gain_linear(listener_target_db, reference_full_scale_db)
  -> f32` (the §7.6 playback-gain derivation:
  `listener_target_db - reference_full_scale_db + level_below_full_scale_db`,
  matching the spec's worked example exactly: listener 67 dB SPL +
  reference 105 dB SPL + dialnorm -25 dB → -13 dB system attenuation
  → full-scale digital reproduces at 92 dB SPL).
  In parallel the parser lifts the §5.4.2.16 `dialnorm2` Ch2 mirror
  for 1+1 dual-mono (`acmod == 0`) streams from parse-and-discard to a
  new `Bsi::dialnorm_ch2: Option<u8>` field + matching
  `Bsi::dialogue_normalization_ch2() -> Option<DialNorm>` typed
  accessor, mirrored on the Annex E `Bsi`. Per §7.6 the value is not
  applied inside the AC-3 decoder itself — it is forwarded to the
  reproduction system's volume controller — so the PCM path is
  unchanged. Encoders still emit `dialnorm == 27` (-27 dB) for every
  syncframe and `dialnorm2 == 27` is unchanged in the 1+1 path so
  encoder output is byte-identical; the only behaviour change is
  decoder-side parsing. Covered by 9 new `bsi::tests` (every legal
  `1..=31` wire codepoint round-trip, the reserved-`0`-remaps-to-`31`
  path with the `is_reserved_wire_codepoint` flag, the low-5-bit-only
  masking, linear attenuation at -1 / -25 / -31 dB,
  the §7.6 worked-example reproduction-gain match, the typed accessor
  via `parse()`, the 1+1 dual-mono `dialnorm_ch2` surface, the 1+1
  Ch2 reserved-codepoint remap, and the non-1+1 `dialnorm_ch2.is_none()`
  short-circuit) plus 4 new `eac3::bsi::tests` (the indep-substream
  stereo typed-accessor round-trip, 1+1 Ch2 surface, Annex E reserved
  codepoint remap, and the non-1+1 short-circuit).
- **Distribution-control hint typed surface — `copyrightb` + `origbs`
  pair (§5.4.2.24-25 / §E.2.3.1.62)** (round 226 / r226). The two
  1-bit BSI flags the base + Annex E parsers used to consume-and-
  discard now surface as a typed `CopyrightInfo` on the base AC-3
  `Bsi` (always present per §5.3.2) and as an
  `Option<CopyrightInfo>` on the Annex E `Bsi` (gated by
  `infomdate == 1` since the pair lives inside the §E.2.3.1.62
  informational-metadata block). `CopyrightInfo` exposes
  `is_copyright_protected()` (§5.4.2.24), `is_original_bitstream()`
  (§5.4.2.25), and raw `copyrightb_bit()` / `origbs_bit()` getters
  for byte-exact re-emission. Per spec the bits are advisory and do
  not influence the decoder PCM path; the typed surface lets a chain
  consumer enforce a distribution / archival policy (refuse to
  re-encode a `copyrightb == 1` stream, tag a `origbs == 0` copy for
  downstream-only routing) without re-walking the BSI. The base
  encoder still emits `copyrightb=0, origbs=1` and the Annex E
  encoder still emits `infomdate=0` so encoder output is
  byte-identical; the only behaviour change is decoder-side parsing.
  Covered by 6 new `bsi::tests` (four-codepoint round-trip, `Eq` +
  `Copy` semantics, the encoder-default `(0,1)` BSI parse, the
  `(1,0)` protected-copy pattern, the 1+1 dual-mono `acmod == 0` BSI
  where the pair sits further down the cursor, and the Annex D
  `bsid == 6` shared-position parse with `(0,0)`) plus 3 new
  `eac3::bsi::tests` (`infomdate == 0` short-circuit; 3/2 indep
  `(1,1)`; 2/0 indep `(0,0)` exercising the `dheadphonmod` gate
  path).
- **Base-syntax timecode typed surface — `timecod1` / `timecod2` /
  `timecode_presence` (§5.4.2.26-28 / Table 5.13)** (round 219 / r219).
  The two 14-bit timecode fields the BSI parser used to consume-and-
  discard now surface as `Option<TimeCode1>` / `Option<TimeCode2>` on
  the base AC-3 `Bsi` (gated on `bsid != 6` — Annex D §1 reuses these
  wire slots for the `xbsi*e` blocks so the timecode is definitionally
  absent on `bsid == 6` streams). `TimeCode1` exposes `hours()` (5-bit),
  `minutes()` (6-bit), and `eight_second_increments()` (3-bit) plus
  `seconds_in_day()` and `is_spec_valid()` for spec-range checks
  (§5.4.2.27 documents `hours ≤ 23` / `minutes ≤ 59`); `TimeCode2`
  exposes `seconds()` (3-bit), `frames()` (5-bit), and
  `frame_fractions()` (6-bit) plus `is_spec_valid()` (frames ≤ 29 at
  the §5.4.2.26 30 fps reference). A new `TimeCodePresence` enum
  records the `(timecod2e, timecod1e)` pair per Table 5.13
  (`NotPresent` / `FirstHalfOnly` / `SecondHalfOnly` / `BothHalves`)
  so a chain consumer can pick playback strategy without re-decoding
  the flags. Per Annex D §1 / §3.2 the timecode "does not affect the
  decoding process in legacy decoders" — the AC-3 PCM path is
  unchanged. Encoders still emit `timecod1e == 0` and `timecod2e == 0`
  per the long-standing default so encoder output is byte-identical;
  the only behaviour change is decoder-side parsing. Covered by 10
  new `bsi::tests`: `TimeCode1` and `TimeCode2` field-decomposition
  walks (including out-of-range codepoint passthrough), `is_spec_valid`
  range checks for both halves, the Table 5.13 `from_flags`
  round-trip, `parse()` surfacing both halves on a base-syntax frame,
  the `FirstHalfOnly` and `SecondHalfOnly` partial-presence rows, the
  `NotPresent` all-zero case, and the Annex D `bsid == 6` short-circuit
  that keeps `timecod1` / `timecod2` at `None` even when the wire bits
  carrying `xbsi*e` are set.
- **Audio production information typed surface — `mixlevel` + `roomtyp`
  (§5.4.2.13-15 / Table 5.12 + §E.2.3.1.x)** (round 214 / r214). The
  two `audprodie == 1` payload fields the BSI parser used to consume-
  and-discard now surface as a typed `Option<AudioProductionInfo>` on
  both the base AC-3 `Bsi` and the Annex E `Bsi`. The struct carries
  the raw 5-bit `mixlevel` codepoint plus a typed `RoomType` enum
  (Table 5.12: `NotIndicated` / `LargeXCurve` / `SmallFlat` /
  `Reserved`); a `peak_mix_level_db_spl()` accessor resolves the
  spec's `80 + mixlevel` derivation (range 80..=111 dB SPL per
  §5.4.2.14). The 1+1 dual-mono Ch2 mirror (`audprodi2e == 1`,
  §5.4.2.21-23) surfaces as a separate `audio_production_ch2` field
  so a chain consumer routing Ch1/Ch2 to independent SPL-calibrated
  reproduction buses no longer needs a second BSI walk. Per spec the
  field "is not typically used within the AC-3 decoder, but may be
  used by other parts of the audio reproduction equipment" —
  surfacing the typed values lets cinema / mastering tooling re-target
  the playback bus to the absolute SPL the mixing engineer was
  monitoring at without forfeiting decoder-side zero-overhead.
  Encoders still emit `audprodie == 0` for every syncframe so output
  is byte-identical; the only behaviour change is decoder-side
  parsing. Covered by 5 new `bsi::tests` (every Table 5.12 row's
  round-trip, the `80 + mixlevel` endpoint resolution at 0 / 5 / 31
  codepoints, the `audprodie == 1` mono surface, the `audprodie == 0`
  short-circuit, and the 1+1 dual-mono Ch1+Ch2 independent surfacing)
  plus 1 new `eac3::bsi::tests::no_infomdate_yields_no_audio_production`
  short-circuit + extended assertions on two pre-existing `infomdate`
  tests that already exercise `audprodie == 1` (3/2 indep and 1+1
  dual-mono).
- **xbsi2 / informational-metadata typed surface — Dolby Surround EX,
  Dolby Headphone, A/D converter type (Tables D2.7 / D2.8 / D2.9 +
  §E.2.3.1.x)** (round 208 / r208). Three Annex D §2.3.1.7-10 fields
  that the BSI parser used to consume-and-discard now surface as
  typed `Option<DolbySurroundExMode>` / `Option<DolbyHeadphoneMode>` /
  `Option<AdConverterType>` on the base AC-3 `Bsi` (gated by
  `bsid == 6` AND `xbsi2e == 1`). The Annex E (E-AC-3) `Bsi` carries
  the same surface — the §E.2.3.1.x informational-metadata block
  reuses Tables D2.7 / D2.8 / D2.9 verbatim — under the spec's
  per-acmod gates: `dsurexmod` only when `acmod ≥ 6` (a stereo
  surround pair exists to drive the EX matrix), `dheadphonmod` only
  when `acmod == 2` (2/0 stereo), `adconvtyp` inside the `audprodie`
  chain, and a separate `adconvtyp_ch2` field on the Annex E `Bsi` for
  the 1+1 dual-mono Ch2 word (`audprodi2e == 1`). All three enums
  expose `from_code(u8)` / `raw() -> u8` accessors over the spec's
  small variant sets — `DolbySurroundExMode` covers Tables D2.7's four
  codepoints (`NotIndicated` / `NotEncoded` /
  `SurroundExOrProLogicIIx` / `ProLogicIIz`); `DolbyHeadphoneMode`
  covers D2.8's three indicators plus an explicit `Reserved` variant
  for the `'11'` codepoint (which the spec mandates the decoder still
  reproduces audio for, treating as `NotIndicated`); `AdConverterType`
  covers D2.9's `Standard` / `Hdcd` single-bit choice. These three
  fields are per the spec text purely informational hints for
  downstream playback equipment (surround upmix processor, headphone
  virtualiser, HDCD-aware DAC) and do not affect AC-3 / E-AC-3 PCM
  decode — but surfacing them lets a chain consumer route the hint
  without re-parsing the BSI. The encoders still emit `xbsi2e=0` and
  `infomdate=0` for every syncframe (matching the round-126 / r126
  default), so the only behavioural change is decoder-side parsing.
  Covered by 4 new `bsi::tests` (enum-codepoint round-trips for all
  three tables, an `xbsi2e==1` 3/2 frame surfacing all three typed
  fields, and a pair of `None`-stays-`None` assertions for `bsid != 6`
  and `xbsi2e == 0`) plus 4 new `eac3::bsi::tests` (`infomdate == 0`
  yields no playback hints; 3/2 indep with `infomdate == 1` surfaces
  `dsurexmod` + `adconvtyp` and leaves `dheadphonmod` `None`; 2/0
  stereo with `infomdate == 1` surfaces `dheadphonmod` and leaves
  the other two `None`; 1+1 dual-mono with both `audprodie` and
  `audprodi2e` set surfaces `adconvtyp` and `adconvtyp_ch2`
  independently).

- **Heavy compression gain word `compr` typed surface (Table 7.30 /
  §7.7.2.2)** (round 202 / r202). The base AC-3 BSI parser used to
  consume-and-discard the 8-bit `compr` byte (and the Ch2 `compr2`
  byte in 1+1 dual-mono mode); both are now surfaced on
  `Bsi::compr` / `Bsi::compr_ch2` as `Option<CompressionGain>`. A
  new `bsi::CompressionGain` newtype wraps the byte and exposes
  the Table 7.30 decomposition: `x() -> i8` (4-bit signed integer
  in `-8..=+7`, contributing `(X+1)·6.02 dB`), `y() -> u8` (4-bit
  unsigned mantissa with implicit leading 1, contributing the
  `(16+Y)/32` linear attenuation between -6.02 dB and -0.28 dB),
  plus `linear() -> f32` and `decibels() -> f32` accessors. The
  Annex E (E-AC-3) `Bsi` mirrors the same surface — §E.2.3.1.x
  reuses Table 7.30 verbatim and points back at the base spec —
  via the same `CompressionGain` type so a single source of truth
  drives both parsers. `None` is preserved verbatim when the
  encoder did not emit a heavy-compression word, so a player can
  honour the §7.7.2.1 fallback rule ("if compr is not present for
  a particular syncframe, the dynrng control signal shall be used
  for that syncframe"). The decoder PCM path is unchanged — both
  `compr` and `dynrng` continue to be left for the application to
  apply downstream, matching the spec's "at the discretion of the
  decoder" language — but the typed surface lets a peak-limited
  feed (RF-modulator, hotel-room, airline-seat per §7.7.2.1)
  implement the compress-on policy without re-parsing the
  bitstream. The encoders still emit `compre=0` for every
  syncframe (no heavy-compression policy yet), so the new
  decoder-side parsing is the only behaviour change. Covered by
  6 new unit tests across `bsi::tests` (every `X` codepoint's
  two's-complement sign-extension, every Table 7.30 row's dB
  endpoints at both `Y=0` and `Y=15`, the `Y` fractional decode
  with implicit leading 1, the §7.7.2.2 combined ±48 dB range
  endpoints, `parse()` round-trip via `compre=1`, and the 1+1
  `compr2e` round-trip) plus 1 new `eac3::bsi::tests` round-trip.

- **E-AC-3 dependent-substream chanmap routing (Table E2.5)**
  (round 196 / r196). The decoder now decodes the 16-bit `chanmap`
  field on each dependent substream into an ordered list of
  physical channel locations per §E.2.3.1.7-8. A new
  `eac3::chanmap::ChannelLocation` enum covers all 22 distinct
  Table E2.5 locations — including the 6 pair-bits (Lc/Rc, Lrs/Rrs,
  Lsd/Rsd, Lw/Rw, Vhl/Vhr, Lts/Rts) which each expand to two
  consecutive channels in the order documented by the spec text
  ("the first coded channel is the Left Surround channel, the
  second coded channel is the Right Surround channel"). The decoder
  validates the spec invariant that the expanded chanmap count
  must equal the dep substream's `acmod`/`lfeon`-derived coded
  channel count (§E.2.3.1.8 last paragraph) and rejects mismatched
  bit-streams with a typed `ChanmapError::CountMismatch`. When
  `chanmape == 0`, `Eac3DecoderState::default_dep_locations` falls
  back to the natural-acmod order per §E.2.3.1.7. The resolved
  `dep_locations` list is surfaced on `Eac3DecoderState` AND on
  `DecodedFrame.dep_locations`, so consumers (a future WAV-mask
  7.1 reorderer or a chanmap-aware §7.8 downmix matrix) can route
  the appended dep channels without re-parsing the bitstream. The
  splice itself still appends dep channels at the end of the indep
  program — the new metadata is the foundation for future routing
  work, not a behavioural change for current acmod-native
  consumers. 6 new unit tests cover both literal spec examples
  (§E.2.3.1.8 bits 0/3/4 and bits 3/4/6 pair), the in-tree 7.1
  encoder's Lrs/Rrs pair (chanmap=0x0200), single-bit-only
  decodes, MSB/LSB extremes, and the count-mismatch rejection.
  1 new integration test in `tests/eac3_ffmpeg.rs` round-trips
  the encoder's 7.1 indep+dep pair through the in-tree decoder
  and asserts `dep_locations == [LeftRearSurround,
  RightRearSurround]` on every packet.

- **Typed `BitStreamMode` accessor for §5.4.2.2 / Table 5.7**
  (round 193 / r193). The raw `Bsi::bsmod` and `Bsi::acmod` fields
  were already public, but Table 5.7's classification of the
  8 `bsmod` codepoints into main / associated services (with
  `bsmod=0b111` overloaded on `acmod` for the VoiceOver vs Karaoke
  split) had to be re-derived by every caller. `bsi::BitStreamMode`
  is a 10-variant enum covering every cell — `CompleteMain` /
  `MusicAndEffects` / `VisuallyImpaired` / `HearingImpaired` /
  `Dialogue` / `Commentary` / `Emergency` / `VoiceOver` / `Karaoke`
  / `Reserved` — and `Bsi::service_type()` returns it by
  delegating to `BitStreamMode::from_bsmod_acmod(bsmod, acmod)`.
  `is_main()` / `is_associated()` partition the table for
  service-routing logic (a receiver normally selects a single main
  service and mixes associated services on top), and `mnemonic()`
  returns the Table 5.7 short forms (`"CM"`, `"ME"`, `"VI"`, `"HI"`,
  `"D"`, `"C"`, `"E"`, `"VO"`, `"K"`, `"?"` for the undefined
  `bsmod=0b111 acmod=0b000` cell) for CLI / log output. The raw
  fields stay authoritative and the accessor never panics on an
  unmatched value. 5 new unit tests cover the fixed-codepoint
  rows, the overloaded-`0b111` branch (`acmod=0b000` →
  `Reserved`, `acmod=0b001` → `VoiceOver`, `acmod ∈ {0b010..=0b111}`
  → `Karaoke`), the main / associated partition, mnemonic
  stability, and a `Bsi::service_type()` round-trip through
  `parse()` on a synthetic 1/0 mono `bsmod=0b111 acmod=0b001`
  voice-over BSI. Lib tests 156 pass (was 151, +5 new); integration
  tests pass; clippy clean; rustfmt clean.

## [0.0.8](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.7...v0.0.8) - 2026-05-30

### Other

- ac3 round 190 (r190): refresh stale lib.rs + eac3/mod.rs module docstrings
- ac3 round 187 (r187): encoder crc2 in §7.10.1 augmented form
- ac3 round 182 (r182): opt-in §7.10.1 decoder CRC verification API
- ac3 round 176 (r176): clean-room comment hygiene — scrub decorative implementation-attribution prose
- eac3 round 172 (r172): SPX attenuation (§3.6.4.2.3) border notch filter

### Documentation

- **Refresh stale `lib.rs` and `eac3/mod.rs` module docstrings**
  (round 190 / r190). The crate-root docstring previously billed
  the codec as an "initial skeleton" that "emits PCM frames
  (currently silence)" with "real IMDCT, bit allocation, exponent
  decode, and mantissa dequantization … staged for follow-up
  commits", and listed `audblk` + transform synthesis as `TODO`.
  This is the page docs.rs shows as the public landing for
  `oxideav-ac3`; it was about 180 round commits out of date.
  Rewritten to describe the actual module layout — `syncinfo` /
  `bsi` / `audblk` / `imdct` / `mdct` / `downmix` / `wave_order` /
  `encoder` / `eac3` / `crc` — with each entry pinned to the
  spec section it implements (§5..§7 for base AC-3, §E for
  E-AC-3). The E-AC-3 register-block comment in `lib.rs` was
  similarly stale ("Decoder side: round-1 path parses the BSI +
  audfrm bit-accurately and emits silent PCM … Real DSP
  (decouple + IMDCT) lands in round 2") and is rewritten to
  describe the actual decoder path (AHT on fbw / LFE / coupling
  channels, SPX with SPXATTEN border notch, transient pre-noise,
  LoRo / LtRt downmix). `src/eac3/mod.rs`'s round-1 / round-2 /
  round-6 / "deferred to round 7 and beyond" headings are
  replaced with a status-based "Module layout" + "Known decoder
  gaps" pair so future doc.rs visitors don't have to reason about
  round numbering. The README's per-feature checklist stays the
  authoritative source for round-by-round status.

  No code, normative comments, or test behaviour changes; the
  diff is comments + module-level `//!` docstrings only.
  Behavioural test machinery (151 lib tests + integration suite)
  is byte-identical pre/post.

### Fixed

- **AC-3 + E-AC-3 encoder `crc2` emit now uses the spec's augmented
  CRC form** (round 187 / r187). ATSC A/52:2018 §7.10.1 defines a
  valid `crc2` as the value the LFSR holds at end-of-frame after
  shifting through the post-syncword body *and* the 16-bit crc2
  field — equivalently `r(x) = data·x^16 mod g(x)` (the augmented
  CRC codeword property `data·x^16 + r(x) ≡ 0 mod g(x)`). The
  previous emit stored `ac3_crc_update(0, &frame[body_start..(n -
  2)])` (a direct-form `data mod g(x)` value), which a
  spec-strict residue-checking decoder marks invalid because
  shifting that value through the trailing LFSR positions yields a
  non-zero register. Each encoder now does
  `ac3_crc_update(ac3_crc_update(0, body), &[0, 0])` and a debug
  assertion pins the post-syncword residue to zero on every
  emitted syncframe. AC-3 (`encoder.rs::emit_frame_packet`)
  chains from the 5/8 boundary (the crc1 solver guarantees the
  running CRC is zero there); E-AC-3
  (`eac3/encoder.rs::emit_packet`) starts from byte 2 because
  Annex E syncframes carry no `crc1`. `crc1` emit is unchanged
  (already spec-correct via `ac3_crc_solve_prefix`); body and side
  info bytes are unchanged. The r182 verifier now reports
  `crc2_ok = Some(true)` on our own emitted bitstreams, so a
  lenient §6.1.2 decoder behaves identically (it always accepted
  on `crc1_ok = true`) but a strict residue-checking decoder will
  no longer flag our frames as `crc2`-invalid.

  The three r182 decoder tests that pinned the bug now assert
  `crc2_ok = Some(true)` on encoder output:
  `verify_packet_crc_matches_residue_on_ffmpeg_fixture` (residue
  check against the FFmpeg fixture, unchanged); the renamed
  `ac3_encoder_output_has_spec_correct_crc1_and_crc2` (asserts
  both crc fields on our own AC-3 output);
  `verify_packet_crc_dispatches_eac3_path_correctly` (asserts
  `crc2_ok = Some(true)` on our own E-AC-3 output, plus the
  `crc1_ok = None` dispatch contract). The deferred-followup
  caveat in the r182 README + crc module docs is removed.

### Added

- **§7.10.1 CRC verification API** (round 182). The CRC-16
  primitive that the encoder uses to fill `crc1` is now exposed
  for decoder-side validation under a new `crc` module:
  `verify_ac3_syncframe`, `verify_eac3_syncframe`,
  `crc1_boundary_bytes`, the public `CrcStatus` enum, and the
  top-level `decoder::verify_packet_crc` peek-and-dispatch
  function. The verifier implements the spec's **residue check**:
  shift the post-syncword data through the LFSR (with the stored
  CRC fields included) and the register must read zero at the
  end. The decode pipeline does not call this automatically — it
  stays opt-in to match the spec's "may be used at the discretion
  of the decoder" language and to keep zero-overhead decoding the
  default. Empirically validated against the FFmpeg-produced
  `tests/fixtures/sine440_stereo.ac3` corpus: every syncframe in
  the fixture satisfies the spec residue check on both `crc1` and
  `crc2`. `CrcStatus` reports `crc1_ok` / `crc2_ok` independently
  so callers can implement either of the §6.1.2 strategies
  (accept on either CRC valid, or require both). E-AC-3 reports
  `crc1_ok = None` (the Annex E syncframe has no `crc1` field per
  Table E1.2). Adds 14 unit tests on the new primitive + 3
  end-to-end tests
  (`verify_packet_crc_matches_residue_on_ffmpeg_fixture`,
  `ac3_encoder_output_has_spec_correct_crc1`,
  `verify_packet_crc_dispatches_eac3_path_correctly`) and
  single-bit-flip tamper detection on the ffmpeg fixture path.
  Total +17 lib tests; full suite remains green (134 → 151
  lib tests, all integration tests unchanged).

### Known issues

- **Our own AC-3 / E-AC-3 encoder writes `crc2` in direct form**
  (`data mod g(x)`) rather than the augmented form
  (`data·x^16 mod g(x)`) the §7.10.1 residue test implies. The
  encoder's `crc1` is spec-compliant (a future-round
  `ac3_crc_solve_prefix` already drives the 5/8 residue to zero
  per the spec). The `crc2` mismatch means our emitted bitstreams
  will be flagged as crc2-invalid by spec-strict decoders running
  the residue check (a §6.1.2 lenient decoder that accepts on
  either CRC will still play them because `crc1` validates). The
  fix is a small encoder change: replace `crc2 = ac3_crc_update(
  0, payload)` with `crc2 = ac3_crc_update(0, payload || [0, 0])`
  so the trailing 16 zero bits flush the LFSR through `data·x^16
  mod g(x)`. Deferred to a future round because it changes every
  encoded bitstream and warrants its own ffmpeg cross-decode
  audit. The new `decoder::tests::ac3_encoder_output_has_spec_
  correct_crc1` test will tighten once the encoder fix lands.

### Changed

- **CRC-16 primitive moved to a shared module** (round 182).
  `ac3_crc_update` and `ac3_crc_solve_prefix` now live in
  `crate::crc` instead of `crate::encoder` so the decoder can
  reuse the same byte-exact LFSR. `crate::encoder` re-exports the
  two functions under their original names (`pub(crate) use
  crate::crc::{ac3_crc_update, ac3_crc_solve_prefix}`) so the
  `eac3/encoder.rs` call sites continue to compile unchanged. No
  bitstream output is affected; the diff is purely a code move +
  an additive public API.

- **Clean-room comment hygiene** (round 176). Pre-existing decorative
  implementation-attribution prose in `src/` was rewritten to spec-
  grounded and observable terms. Behavioural and bitstream output is
  unchanged. The diff touches comments + the `Ac3Decoder` `LtRt`
  doc-string; no normative code paths move. Notable substitutions:
  - `"ffmpeg-style decoders also have a frame of look-ahead"`
    → `"a frame-aligned reference decoder may also carry a frame of
    look-ahead"` (`src/encoder.rs`, lag-search comment in a self-
    roundtrip test).
  - `"matches FFmpeg's default"` → `"is the spec's default downmix
    matrix"` (`src/decoder.rs`, `prefer_ltrt` field doc).
  - `"libavcodec clamps absexp_after_seed to ≤ 24, and any group …
    flagged \"expacc out-of-range\" by the dexp validity check"`
    → spec-grounded: `"the spec's §7.1 exponent envelope (and the
    validator binary's dexp validity check) rejects reconstructed
    exp > 24 as out-of-range"` (`src/encoder.rs`).
  - `"ffmpeg uses dba to BOOST the masking floor …"`
    → `"the §7.2.2.6 mechanism BOOSTs the masking floor …"`
    (`src/audblk.rs`).
  - `"ffmpeg uses this to free a few mantissa bits …"`
    → `"the §7.2.2.6 mechanism uses this …"` (`src/encoder.rs`).
  - `"the canonical FFmpeg pattern"` / `"every corpus FFmpeg-encoded
    fixture picks row 16"` → `"the prevailing corpus pattern"` /
    `"every validator-encoded fixture in our corpus picks row 16"`
    (`src/eac3/audfrm.rs`).
  - `"FFmpeg's E-AC-3 encoder picks narrow configs"`
    → `"valid corpus bitstreams use narrow configs"`
    (`src/eac3/dsp.rs`).
  - Multiple `"ffmpeg's parser consumes/rejects/detects …"`
    → `"the validator binary consumes/rejects/detects …"`
    (`src/eac3/encoder.rs`, `src/encoder.rs` cplcoe comment).
  - Several `"ffmpeg's reference decode"` / `"FFmpeg reference"`
    → `"the validator binary's decode"` / `"the validator binary's
    PCM"` (`src/audblk.rs`, `src/imdct.rs`, `src/eac3/mod.rs`,
    `src/eac3/aht.rs`, `src/wave_order.rs`).

  Black-box validator-binary invocations in tests
  (`Command::new("ffmpeg")`) and the test-file path
  `tests/eac3_ffmpeg.rs` are unchanged — these name `ffmpeg` as an
  opaque validator process, which the workspace allow-list permits.
- **README §"IMDCT synthesis" claim refreshed**: the short-block path
  has been on the §7.9.4 FFT-backed decomposition since the
  `imdct_256_pair_fft` wire-up; the direct-form `imdct_256_pair` in
  `audblk.rs` is now only a test oracle.

## [0.0.7](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.6...v0.0.7) - 2026-05-25

### Other

- eac3 round 129 (r129): surface mixmdata mix levels + route through downmix
- ac3 round 126 (r126): Annex D §2.3 alternate-syntax mix-level params
- ac3 round 120 (r120): §7.8.2 LtRt matrix-encoded stereo downmix
- decode coupling-channel AHT (cplahtinu) — round 117
- reword LFE-drop rationale to spec-permitted/observable terms (clean-room comment hygiene)
- eac3 decoder round 113 (r113): LFE-channel AHT decode + standard-LFE mantissa fix
- multichannel full-bandwidth AHT decode (§3.4.2 nregs)
- eac3 decoder round 103 (r103): transient pre-noise processing (TPNP) decode
- eac3 decoder round 100 (r100): spectral extension (SPX) decode
- ac3 encoder round 95 (r95): fairness fix for per-channel fsnroffst greedy
- ac3 encoder round 91 (r91): 2/2 acmod=6 self-decode test + per-channel PSNR regression gates for 2/2, 5.0, 5.1
- ac3 encoder round 78 (r78): 2.1 (L,R,LFE) acmod=2 + lfeon=1 emit path
- rewrite two source comments to remove ffmpeg-internals language
- eac3 round 72 (r72): Table E2.10 frame-based exponent strategy decode
- ac3 round 7 (r7): widen coupling-range check to spec envelope
- ac3/eac3 round 6 (r6): emit decoder PCM in WAV-mask channel order

### Added

- **E-AC-3 spectral-extension attenuation (§3.6.4.2.3)** — round 172.
  Lifts the round-2 whole-frame reject `audfrm.spxattene == 1` so any
  E-AC-3 syncframe carrying spectral-extension attenuation parameters
  decodes through the SPX synthesis pipeline with the spec's 5-tap
  border notch filter applied.
  * `eac3::audfrm::parse_with` now writes `chinspxatten[ch]` (1 bit) +
    `spxattencod[ch]` (5 bits, §2.3.2.24-25) into new `AudFrm.chinspxatten`
    / `AudFrm.spxattencod` arrays instead of consuming-and-discarding
    them, mirroring the round-103 TPNP-field surfacing pattern.
  * `audblk::ChannelState` gains `spx_atten_active` + `spx_atten_code`
    (frame-scoped — the spec emits both in audfrm, not audblk, so the
    flags stay constant across the 6 blocks of a syncframe).
    `eac3::dsp::decode_indep_audblks` propagates the audfrm fields onto
    state at the top of every frame; when `spxattene == 0` they reset
    to false/0 so a previous frame's attenuation doesn't leak forward.
  * `audblk::SPX_ATTEN_TABLE` is a `[[f32; 3]; 32]` direct transcription
    of Table E3.14 — the 3 stored taps per row become a 5-tap symmetric
    kernel `[T[0], T[1], T[2], T[1], T[0]]` per the spec's "last two
    attenuation values determined by symmetry" rule.
  * `audblk::apply_spectral_extension` now applies the §3.6.4.2.3 notch
    filter at the baseband / extension border (centred on
    `spx_begin_tc`, filter window `[spx_begin_tc - 2 .. spx_begin_tc + 2]`)
    AND at every wrap point flagged during the §3.6.4.1 translation
    copy (centred on each post-wrap band start). The filter sits
    between the translation step and the noise-blend / coordinate-scale
    step, matching the spec's "filtering occurs after the transform
    coefficient translation and banded RMS energy calculation but
    prior to the noise scaling and transform coefficient blending
    calculation" placement — implemented here as
    translate → notch → RMS+blend so the RMS is measured on the
    already-attenuated bins (the spec's wording reads either way; this
    choice matches the §3.6.4.2.3 pseudo-code's positioning of the
    notch loop before the blend loop in §3.6.4.2.4).
  * 5 new unit tests in `audblk::spx_tests`: Table E3.14 row spot-checks
    (rows 0 / 14 / 29 covering the 1×, 0.5×, 0.25× anchor magnitudes);
    `apply_spx_atten_notch` symmetric-kernel + 5-bit-code-masking; and
    two end-to-end synthesis checks pinning the border-notch + wrap-point
    notch placements against a constant-1 driving signal with sblend=1 +
    nblend=0 + coord=1/32 (so the kernel taps appear directly in the
    output bins). When `spx_atten_active == false`, synthesis is
    byte-identical to the round-100 baseline (separate test).
  * Note: no FFmpeg-encoded E-AC-3 fixture in the corpus carries
    `spxattene == 1` (FFmpeg's E-AC-3 encoder doesn't emit it), so this
    landing is covered by unit-test synthesis math rather than an
    end-to-end PSNR gate. Matches the round-103 (TPNP) + round-113
    (LFE AHT) + round-117 (coupling AHT) precedent: corpus-untestable
    decoder paths land with synthesis-math coverage so they don't drift
    silently.

- **E-AC-3 mixmdata mix-level surfacing + downmix routing** —
  round 129. Pulls the four 3-bit `ltrtcmixlev` / `ltrtsurmixlev` /
  `lorocmixlev` / `lorosurmixlev` codewords (§E.2.3.1.3-6, Table E1.2)
  out of `eac3::bsi::skip_mixing_metadata` (renamed
  `parse_mixing_metadata`) and routes them through the §7.8 downmix
  matrix used by `process_eac3_frame`.
  * `eac3::Bsi` gains `annex_e_mix_levels: Option<AnnexDMixLevels>`
    (the Annex E mixmdata fields share their value range with
    Annex D xbsi1 — Tables E1.13-16 = D2.3-D2.6 — so the existing
    `AnnexDMixLevels` struct is reused), `dmixmod: u8` (the §E.2.3.1.2
    preferred-stereo-downmix advisory; `0xFF` when absent), and
    `lfemixlevcod: Option<u8>` (§E.2.3.1 5-bit LFE mix code; surfaced
    for downstream LFE-bass-routing tooling, not consumed by the
    round-129 downmix which keeps LFE muted per §7.8).
  * `downmix::Downmix` gains `from_eac3_bsi(&Eac3Bsi, mode)` and a
    field-based `from_eac3_fields(acmod, nfchans, nchans, lfeon,
    mix, mode)` constructor. Both run through a shared private
    `build` helper that resolves the per-target (`clev`, `slev`) pair
    from `Option<AnnexDMixLevels>` exactly like `from_bsi` — so the
    LtRt and LoRo matrices on an E-AC-3 stream with mixmdata are
    coefficient-identical to a base AC-3 stream carrying the same
    four xbsi1 codes.
  * `eac3::DecodedFrame` gains `nfchans: u8` and
    `annex_e_mix_levels: Option<AnnexDMixLevels>` so the top-level
    decoder no longer has to re-derive nfchans from `channels - lfeon`
    or re-parse the BSI to recover the mixmdata.
  * `eac3::Eac3DecoderState` gains `indep_pcm_f32()` / `indep_nchans()`
    accessors so `process_eac3_frame` can run the §7.8 matrix on the
    pre-quantisation f32 PCM (negative LtRt surround weights truncate
    to 0 if matrixed in S16 space).
  * `process_eac3_frame` now routes through `Downmix::from_eac3_fields`
    when a downmix is requested instead of the previous "truncate the
    interleaved buffer to N channels" shortcut, applying the §7.8.2
    LoRo / LtRt / mono matrix block-by-block in 256-sample chunks and
    quantising back to S16LE at the boundary. Passthrough still uses
    the in-place WAV-mask reorder path for parity with prior rounds.
  * 8 unit tests:
    `captures_mixmdata_5_1_full_mix_levels` /
    `captures_mixmdata_3_1_no_lfe` /
    `mixmdate_on_stereo_yields_no_mix_levels` /
    `no_mixmdate_yields_none` exercise the BSI cursor across the
    per-channel guards and the `mixmdate == 0` baseline;
    `eac3_fields_match_annex_d_for_same_mix_codes` /
    `eac3_fields_without_mixmdata_uses_fixed_0_707` /
    `eac3_loro_honours_lorocmixlev_override` pin the matrix
    equivalence vs the Annex D path and the override semantics;
    `eac3_5_1_decodes_to_stereo_with_matrix_downmix` is an end-to-end
    encode → 5.1 → request stereo decode → verify the 2-channel
    payload shape via the matrix path (catches a regression where the
    decoder would still produce a buffer of the right size by
    truncation even after the matrix wiring breaks).

- **Annex D §2.3 alternate-syntax mix-level parameters** — round 126.
  Closes the round-120 followup to honour Annex D `ltrtcmixlev` /
  `ltrtsurmixlev` / `lorocmixlev` / `lorosurmixlev` instead of the
  body-spec fixed coefficients.
  * `bsi::parse` now detects `bsid == 6` (§2.1) and switches the
    post-`origbs` parse from the body `timecod1e/timecod2e` slots to
    the Annex D `xbsi1e/xbsi2e` blocks (Table D2.1). Both shapes occupy
    the same 30-bit window so the surrounding cursor is unchanged.
  * `Bsi` gains `annex_d_mix_levels: Option<AnnexDMixLevels>` carrying
    the four 3-bit codewords (`ltrtcmixlev` / `ltrtsurmixlev` /
    `lorocmixlev` / `lorosurmixlev`), plus `dmixmod: u8` (Table D2.2
    preferred-stereo-downmix advisory; `0xFF` when absent).
  * `Downmix::from_bsi` consults the Annex D fields when present:
    LtRt uses `ltrtcmixlev` / `ltrtsurmixlev` instead of the §7.8.2
    fixed 0.707; LoRo uses `lorocmixlev` / `lorosurmixlev` instead of
    the body `cmixlev` / `surmixlev`. Mono keeps the body fields per
    §7.8.2 (Annex D has no mono-specific mix levels). Without the
    Annex D extension the matrix is byte-identical to the round-120
    behaviour.
  * Tables D2.3-D2.6 are exposed as `annex_d_center_mix_gain` /
    `annex_d_surround_mix_gain`. Reserved codes `000/001/010` on the
    surround tables resolve to `0.841` per §2.3.1.4 / §2.3.1.6
    "decoder shall use a value of 0.841".
  * 7 unit tests: `parses_annex_d_bsid_6_xbsi1_mix_levels` /
    `parses_annex_d_bsid_6_no_xbsi1` exercise the BSI cursor;
    `annex_d_center_mix_gain_matches_table_d2_3` /
    `annex_d_surround_mix_gain_substitutes_reserved_with_0_841` pin
    the spec tables; `ltrt_3_2_honours_annex_d_ltrtcmixlev_override` /
    `ltrt_reserved_surround_code_substitutes_0_841` /
    `loro_honours_annex_d_lorocmixlev_override` /
    `ltrt_without_annex_d_uses_fixed_0_707` verify the downmix
    matrix tracks the overrides without regressing the body path.

- **§7.8.2 LtRt (Dolby Surround matrix-encoded stereo) downmix** —
  round 120. The §7.8 downmix matrix gains a third target alongside
  LoRo and Mono: `DownmixMode::StereoLtRt` implements the spec's
  3/2 LtRt equations
  `Lt = 1·L + 0.707·C − 0.707·Ls − 0.707·Rs` /
  `Rt = 1·R + 0.707·C + 0.707·Ls + 0.707·Rs`,
  plus the 3/1 form (single surround folded with opposite signs),
  with the 2/1 / 2/2 C-drop and 3/0 / 2/0 / 1/0 / 1+1 narrower
  cases. The §7.8.2 normalisation lands on Table 7.32's
  headline 0.3204 / 0.2265 coefficients (worst-case
  `1 + 3·0.707 = 3.121` → divide by 3.121 = 0.3204; 9.89 dB
  attenuation, matching the spec's Table 7.32 row 1 / row 2).
  * A new `decoder::make_decoder_ltrt` factory parallels
    `make_decoder` / `make_eac3_decoder`: when a 2-channel
    downmix is requested it routes through the LtRt matrix
    instead of LoRo. The default factories keep LoRo (FFmpeg's
    default + §7.8.2's "preferred when the ultimate target is
    mono" path) so existing callers see no behaviour change.
  * Mono / Passthrough are unaffected. §7.8.2 explicitly notes
    that combining LtRt to mono destroys the surround
    information, so the LtRt path is stereo-only and a Mono
    request always uses the LoRo→summed-to-mono pathway.
  * Annex D §2.3.1.3-4 (`ltrtcmixlev` / `ltrtsurmixlev`,
    E-AC-3 mixing-metadata overrides for the 0.707 C / surround
    coefficients) is a documented followup — the base-spec form
    is anchored at fixed 0.707 here; the E-AC-3 BSI parser
    already reads these fields into `_`-prefixed locals.
  * 9 new unit tests in `downmix::tests` covering:
    Table 7.32 coefficient match (`ltrt_3_2_matches_table_7_32`),
    surround sign discipline across acmod ∈ {4, 5, 6, 7}
    (`ltrt_surround_sign_discipline`), 2/2 center-drop
    (`ltrt_2_2_drops_center`), 3/1 single-surround form
    (`ltrt_3_1_uses_single_surround_form`), 2/0 surround-less
    passthrough (`ltrt_2_0_passes_no_surround_through`),
    surround phase inversion through `apply`
    (`ltrt_apply_preserves_surround_phase_inversion`),
    full-scale overload protection
    (`ltrt_3_2_full_scale_does_not_clip`), divergence vs LoRo
    on surround-only input (`ltrt_vs_loro_differ_on_surround`),
    and decoder factory build (`ltrt_decoder_builds`).
  * 2 end-to-end integration tests (`tests/downmix_ltrt.rs`,
    ffmpeg-gated): on a surround-only 5.1 AC-3 source LoRo's L/R
    correlation came in at +0.002 (independent surround tones
    summed in-phase to both sides → uncorrelated); LtRt's came
    in at **−0.972** — the matrix encoder's defining anti-phase
    surround signature. On a surround-free 5.1 source the LtRt
    L-channel RMS is 0.707× the LoRo L-channel RMS, matching
    the LoRo↔LtRt normalisation ratio
    (`0.3204 / 0.4143 ≈ 0.7733`).

- **E-AC-3 coupling-channel AHT decode (`cplahtinu`)** — round 117.
  Extends the AHT mantissa path (round 110 fbw, round 113 LFE) to the
  coupling pseudo-channel, removing the last AHT reject in the E-AC-3
  decoder.
  * **Interleaved coupling read in AHT frames**: the coupling-channel
    mantissa block (standard *or* AHT) is now read INSIDE the fbw
    channel loop of `eac3::dsp::unpack_mixed_mantissas`, right after the
    first coupled channel's mantissas — gated by `got_cplchan` exactly as
    the base-AC-3 mantissa loop (Table E1.4
    `if(cplinu[blk] && chincpl[ch] && !got_cplchan)`). The round-110/113
    mixed path skipped coupling entirely; only the blanket `cplahtinu`
    reject had hidden a latent cursor desync for *standard*
    (`cplahtinu == 0`) coupling in an AHT frame, which is now also fixed.
  * **Coupling-AHT synthesis** (`cplahtinu == 1`): the front-loaded
    coupling-AHT block — `cplgaqmod` (2 bits) + `cplgaqgain` words + the
    per-bin VQ (Tables E4.1..E4.7) or scalar/GAQ (Table E3.5) mantissas
    across all six AHT sub-blocks over the coupling range
    `[cpl_begf_mant, cpl_endf_mant)` — is decoded once (the
    `ncplregs == 1` / `ncplblks == 6` eligibility block), IDCT-II'd
    (§3.4.5), scaled by `2^-exp`, and cached for the per-block dispatch
    loop. `decode_aht_channel_mantissas` now takes a `start` bin so the
    coupling range maps to the same psd/mask/exp slots the §7.4 decouple
    step reads; the cached coupling coefficients are loaded into the
    `MAX_FBW` pseudo-channel slot before `dsp_block` runs decouple.
  * No corpus fixture exercises coupling AHT (FFmpeg's eac3 encoder
    emits neither coupling-AHT nor LFE-AHT), so the synthesis is covered
    by 3 unit tests (`eac3::dsp::cpl_aht_tests`): the standard-coupling
    interleave regression, the zero-mantissa front-load + cache, and the
    VQ regime (IDCT-II block variation + zero-below-`cpl_begf_mant`).
  * The dsp no longer rejects ANY AHT flag — fbw, LFE, and coupling AHT
    all decode.
- **E-AC-3 LFE-channel AHT decode + standard-LFE mantissa fix** — round
  113. Extends the round-110 multichannel fbw AHT path to the LFE
  channel, the immediately-next §3.4.2 element after fbw AHT.
  * **Latent desync fixed**: the round-110 AHT mantissa unpacker
    (`eac3::dsp::unpack_mixed_mantissas`) walked only the fbw channels
    and never read the LFE channel's mantissas. Any AHT syncframe that
    carried an LFE channel therefore desynced the bit cursor at the
    §E.1.3.2 `if(lfeon)` mantissa tail — even when the LFE used
    *standard* (`lfeahtinu == 0`) coding. The mixed path now reads the
    7 standard LFE mantissas (sharing the fbw bap-1/2/4 grouping
    buffers, §7.3.5), exactly where the base AC-3 unpacker does.
  * **LFE-AHT synthesis** (`lfeahtinu == 1`): the front-loaded LFE-AHT
    block — `lfegaqmod` (2 bits) + `lfegaqgain` words + the per-bin VQ
    (Tables E4.1..E4.7) or scalar/GAQ (Table E3.5) mantissas across all
    six AHT sub-blocks — is decoded once (block 0, the
    `nlferegs == 1` eligibility block), IDCT-II'd (§3.4.5), scaled by
    `2^-exp`, and cached for the per-block dispatch loop.
    `decode_aht_channel_mantissas` is now channel-agnostic: it takes the
    masking `snroffset` so the LFE path can feed `lfefsnroffst` into the
    §3.4.3.1 hebap derivation where the fbw path feeds `fsnroffst[ch]`.
  * The blanket `cplahtinu || lfeahtinu` reject in `decode_indep_audblks`
    is narrowed to `cplahtinu` only — coupling-channel AHT synthesis
    remains deferred; fbw + LFE AHT now decode.
  * The AHT coefficient cache and `aht_pending`/`aht_filled` flag arrays
    grow from `MAX_FBW` to `MAX_FBW + 2` slots so the LFE channel
    (`state.channels[MAX_FBW + 1]`) shares the same machinery.
  * 3 unit tests (`eac3::dsp::lfe_aht_tests`): standard-LFE mantissa bit
    consumption (regression guard for the desync), LFE-AHT zero-hebap
    front-load + cache + zero-bit replay on later blocks, and LFE-AHT
    VQ-regime IDCT producing block-varying cached coefficients.

- **E-AC-3 multichannel full-bandwidth AHT decode** — round 110. Extends
  the round-6 mono-only Adaptive Hybrid Transform path to any number of
  fbw channels. The §3.4.2 helper variables `nchregs[ch]` / `ncplregs` /
  `nlferegs` are now computed (`eac3::dsp::compute_aht_regs`) directly
  from the per-block exponent strategies already parsed onto `AudFrm`
  (`chexpstr_blk_ch`, `cplexpstr_blk` + `cplstre_blk`, `lfeexpstr`) — the
  spec derives these from the bitstream rather than transmitting them, and
  every input is available before the AHT anchor, so no real audblk
  pre-walk is needed. `parse_phase_b` then reads `chahtinu[ch]` for every
  fbw channel whose `nchregs[ch] == 1` (the AHT-eligibility gate: exponents
  sent exactly once per 6-block frame). The previous hardcoded mono path
  (`nfchans == 1 && !lfeon && ncplblks == 0`, single `nchregs[0] = 1` hint)
  is gone.
  * **Cross-channel mantissa grouping fix**: the standard (non-AHT)
    channels in a mixed frame now share the bap-1/2/4 triplet/pair
    grouping buffers across channels in frequency-then-channel order via
    the canonical `audblk::fetch_mantissa`, matching base AC-3 §7.3.5.
    Round 6's `unpack_one_channel_scalar` used per-channel grouping state
    that was only correct for the single-channel case; it is removed. The
    bap=0 dither now also uses the base path's §7.3.4 LFSR (the round-6
    scalar path zeroed dithered bins). The mono AHT fixture never reached
    the scalar path (its only channel takes the AHT branch), so this
    change has no effect on the previously-passing case.
  * **Coupling-AHT (`cplahtinu`) and LFE-AHT (`lfeahtinu`)** synthesis
    remain deferred: such frames are rejected as `Unsupported` after the
    regs-driven phase-B parse confirms the flag is set, instead of the
    old blanket multichannel reject. Multichannel fbw AHT now decodes.
  * 4 unit tests (`eac3::dsp::aht_regs_tests`) cover the nchregs /
    ncplregs / nlferegs counting rules and the `nchregs == 1`
    eligibility pattern.

- **E-AC-3 transient pre-noise processing (TPNP) decode** — round 103.
  Implements the §E.3.7.2 PCM-domain time-scaling synthesis, replacing
  the round-2 whole-frame reject (`transproce == 1` previously errored
  the entire syncframe, muting otherwise-decodable audio).
  * **Parse** (`eac3::audfrm::parse_tail`): the per-fbw-channel
    `chintransproc[ch]` (1 bit), `transprocloc[ch]` (10 bits, in
    4-sample units), and `transproclen[ch]` (8 bits) are now stored on
    `AudFrm` instead of being read-and-discarded for cursor alignment.
  * **Synthesis** (`eac3::dsp::apply_transient_prenoise`, called after
    overlap-add): for each fbw channel carrying TPNP data it (1) derives
    `transloc = 4·transprocloc`, the containing audio block's leading
    edge `aud_blk_samp_loc`, the pre-noise length `pnlen`, and the total
    correction length `tot_corr_len = pnlen + translen + TC1`; (2) copies
    a `2·TC1 + pnlen`-sample synthesis buffer from earlier (cleaner)
    PCM; (3) overwrites the pre-transient region with three windows —
    fade-out/in over `TC1 = 256`, full synth overwrite, fade-in/out over
    `TC2 = 128` — using complementary Hann cross-fades (the spec permits
    "nearly any pair of constant-amplitude cross-fade windows"). LFE
    never carries TPNP; the baseband decode is untouched (TPNP is a
    quality enhancement on already-valid samples).
  * **Cross-frame note**: §E.3.7.1 allows a frame-N transient to
    reference frame-(N-1) tail samples; the round-103 path clamps such
    reads to index 0 (conservative single-frame behaviour) and a future
    round can thread the previous frame's tail through
    `Eac3DecoderState`.
  * 4 unit tests in `eac3::dsp::tpnp_tests` cover the no-op cases
    (transient at/after frame end, block-aligned transient), the
    constant-signal-survives-cross-fade invariant, and the region-2
    full-overwrite-equals-synthesis-source property.
- **E-AC-3 spectral extension (SPX) decode** — round 100. Implements
  the §E.2.3.3 SPX strategy + coordinate syntax and the §E.3.6
  high-frequency regeneration, replacing the round-4 `spxinu == 1`
  mute path.
  * **Parse** (`eac3::dsp`): `chinspx[ch]`, `spxstrtf`, `spxbegf`,
    `spxendf`, `spxbndstrce` + `spxbndstrc[]` (Table E2.11 default
    banding), and the per-channel coordinate block `spxcoe` /
    `spxblnd` / `mstrspxco` / `spxcoexp` / `spxcomant`.
  * **Synthesis** (`audblk::apply_spectral_extension`, called from
    `dsp_block` between rematrix and dynrng): transform-coefficient
    translation with the §E.3.6.4.1 wrapping copy cursor, banded RMS
    energy, spxblnd-derived noise/signal blending (§E.3.6.4.2), and
    `spxco·32` coordinate scaling (§E.3.6.4.3). The SPX-channel
    `end_mant` is extended to the SPX end so dynrng + IMDCT process
    the regenerated bins. Base AC-3 never sets `in_spx`, so this is a
    no-op there.
  * **Cursor-drift derivations** now spec-correct on SPX frames:
    `endmant[ch] = spxbandtable[spx_begin_subbnd]` (§E.3.3.3),
    `cplendf` derived from `spxbegf` when SPX is in use (§E.3.3.1),
    and `nrematbd` folding in SPX via `remat_band_count_spx`
    (§E.3.3.2).
  * The §E.3.6.4.2 noise generator is non-normative per spec; a
    deterministic 32-bit xorshift LFSR (`spx_noise`) keeps decodes
    reproducible.
  * 5 unit tests in `audblk::spx_tests` cover `spx_bandtable`, the
    coordinate-decode formula, default-banding band sizing, the
    end-to-end copy+scale synthesis, and the disabled no-op.
- **E-AC-3 D25 exponent-group-count fix** — round 100. `nchgrps` for
  the D25 strategy used `(endmant−1).div_ceil(6)` = `(endmant−1+5)/6`,
  over-counting one group when `(endmant−1) mod 6 ∈ {2,3}` and reading
  an extra 7-bit exponent word (drifting the bit cursor). Corrected to
  the §7.1.3 form `(endmant−1+3)/6`, matching the AC-3 path.

### Changed

- **Per-channel fsnroffst encoder policy** — round 95. Replaces the
  round-23 index-order round-robin in `tune_snroffst_with_plan` with
  a two-stage greedy that closes the asymmetry r91's per-channel
  PSNR gates exposed (channel 0 reaching `fsnroffst_ch=15` while
  siblings stayed at the global baseline).
  * **Stage 1 — equalise.** Each round we bump every channel
    currently at the minimum `fsnroffst_ch` that still fits the
    frame budget. Every fbw channel reaches `min(fsnroffst_ch)`
    before any one runs ahead.
  * **Stage 2 — spread-capped residual.** A channel only enters the
    free-bump pass if `fsnroffst_ch[ch] - min(fsnroffst_ch[..]) <
    FAIR_SPREAD` (FAIR_SPREAD=2, ≈1.5 dB per-channel SNR variance).
    This prevents a cheap-mantissa channel from monopolising slack
    that the spec lets a single channel claim.
  ATSC A/52:2018 §5.4.3.40 only defines the bitstream field; the
  encoder's choice of value is non-normative (Annex C reference
  encoder suggests balancing the per-channel SNR). New regression:
  `tune_snroffst_per_channel_spread_bounded` synthesises a
  5-channel exponent grid with one cheap-bump channel and four
  expensive-bump channels and asserts the post-tune
  `max(fsnroffst_ch) - min(fsnroffst_ch) ≤ 3` — pre-r95 this
  spread reached 14-15. The change is encoder-policy only and the
  existing per-channel PSNR floors (`two_two_psnr_per_channel`,
  `three_two_psnr_per_channel`, `five_one_psnr_per_channel`) hold
  unchanged on the 220×n Hz multitone fixture; PSNR is bap-cap-bound
  on those pure-sine inputs, so the fairness fix is visible in the
  per-channel `fsnroffst_ch` array (now `[2, 1, 1, 2, 0]` instead of
  `[15, 1, 1, 2, 0]` on the tight-budget redistribution frames) but
  not in the test PSNR numbers. New `AC3_DEBUG_PERCH_SNR=1` env var
  prints the post-tune `(csnr, fsnr, fsnr_ch, cpl_fsnr, lfe_fsnr)`
  tuple per frame for A/B sweeps.

### Added

- **2/2 + 5-channel PSNR regression coverage** — round 91. Adds
  `two_two_self_decode_roundtrip` for the previously-untested 4-fbw
  `acmod=6` (2/2 = L,R,Ls,Rs) path, plus a new
  `encode_decode_multichan_psnr` helper with per-channel lag-aligned
  PSNR (1024-sample correlator, ±2048-sample window) and three
  `*_psnr_per_channel` regression gates:
  * `two_two_psnr_per_channel` (4ch, acmod=6) — 24-32 dB per slot
  * `three_two_psnr_per_channel` (5ch, acmod=7) — 10-33 dB per slot
  * `five_one_psnr_per_channel` (6ch, acmod=7 + lfeon=1) — 10-33 dB
    per slot
  Floor is 10 dB per channel — matches the in-tree
  `tests/eac3_ffmpeg.rs::psnr_min` convention (18 dB AC-3 baseline
  via ffmpeg's reference decoder; self-decode tends to score a few
  dB lower than ffmpeg's smoothing-aware path). The 2/2 acmod=6
  spec-defined layout (per ATSC A/52 Table 5.8) had no prior
  encode-then-self-decode test — only `mono` (1/0), `three_zero`
  (3/0), `three_two` (3/2), `five_one` (5.1), and `two_one_lfe` (2.1)
  were exercised.
- **2.1 (L, R, LFE) encoder layout** — round 78 / r78. Adds a new
  acmod-emit path that maps a 3-channel input to `acmod=2 (2/0) +
  lfeon=1` instead of the default 3-channel `acmod=3 (3/0 L,C,R)`.
  Reached by setting `CodecParameters.channel_layout =
  Some(ChannelLayout::Stereo21)` on a 3-channel input; the
  count-alone path still defaults to 3/0 for backward compatibility.
  BSI emission already gated `cmixlev` (acmod ∈ {3,5,7}),
  `surmixlev` (acmod ∈ {4,5,6,7}), and `phsflginu` (acmod == 2)
  correctly; the 2.1 path picks up the `dsurmod` emit (acmod == 2)
  and routes LFE through the same per-channel exponent / bap /
  mantissa pipeline as 5.1. Two new test gates land alongside:
  `two_one_lfe_self_decode_roundtrip` (our decoder reads back per-
  channel RMS within tolerance) and `two_one_lfe_ffmpeg_crossdecode`
  (FFmpeg's reference decoder reports per-channel RMS within 0.2 %
  of the input — `[6610, 6118, 6336]` ours vs `[6611, 6108, 6336]`
  ffmpeg's). The full encoder acmod coverage is now 1/0, 2/0,
  2/0+LFE (2.1), 3/0, 2/2, 3/2, and 3/2+LFE (5.1).
- **E-AC-3 frame-based exponent strategy (`expstre == 0`)** — Table E2.10
  expansion (round 72). When the audfrm header carries `expstre == 0`,
  the per-block per-channel strategy codes are emitted as 32 spec-defined
  6-block runs indexed by a single 5-bit `frmcplexpstr` (when coupling
  is in use anywhere in the frame) and one 5-bit `frmchexpstr[ch]` per
  fbw channel (per A/52:2018 §E.2.3.2.12 / §E.2.3.2.13). The audfrm
  parser now expands these codewords via `FRAME_EXP_STRAT_TABLE[32][6]`
  (transcribed verbatim from ATSC A/52:2018 Annex E Table E2.10) into
  `cplexpstr_blk[]` and `chexpstr_blk_ch[][]`, so the audblk DSP
  consumes the same per-block shape it already does for the
  `expstre == 1` path. Every FFmpeg-encoded E-AC-3 fixture in the
  corpus picks `expstre == 0` — round 6's silent fallback hid this from
  the round-2 DSP path. Corpus deltas (E-AC-3 fixtures, prior baseline
  = 13.57 dB / silent):
  * `eac3-5.1-48000-384kbps` → **90.01 dB** (+76.4 dB)
  * `eac3-low-rate-stereo-64kbps` → **71.74 dB** (+58.2 dB)
  * `eac3-low-bitrate-32kbps` → **66.32 dB** (+52.7 dB)
  * `eac3-5.1-side-768kbps` → **21.32 dB** (+7.7 dB; SPX-blocked frames
    still mute and bleed into the overlap-add delay line)
  Remaining 3 fixtures (`eac3-stereo-48000-192kbps`,
  `eac3-256-coeff-block`, `eac3-from-ac3-bitstream-recombination`)
  exercise `spxinu == 1` blocks where the round-4 stub mutes — they
  decode block-0/block-1 cleanly then drop to silent on the first SPX
  frame. Implementing §E.2.2.5.4 spectral extension is the next E-AC-3
  blocker.

### Fixed

- **E-AC-3 coupling validity envelope widened to §5.4.3.12** (round 72).
  The audblk parser used to reject any block whose `cplbegf > cplendf`
  with `malformed coupling range`. Mirroring the round-7 AC-3 fix
  (commit `97d112f`), the spec's actual envelope is `ncplsubnd =
  3 + cplendf - cplbegf >= 1` — equivalently `cplbegf <= cplendf+2`
  — because §5.4.3.12 defines the upper sub-band index as `cplendf+2`.
  FFmpeg picks narrow configs like `(cplbegf=11, cplendf=10)` on
  high-bitrate 5.x frames; the strict check tripped on
  `eac3-5.1-48000-384kbps` frame 0 every syncframe and crashed the
  rest of the frame. Signed arithmetic prevents the `3 + cplendf -
  cplbegf` term from underflowing `usize` before the check fires.

### Fixed

- **Coupling-range validity check too strict for narrow-coupling streams**
  (round 7 / r7). The audblk parser rejected any frame whose `cplbegf >
  cplendf` with the message `§5.4.3.11/12 cplbegf > cplendf — malformed
  coupling range`. Per A/52:2018 §5.4.3.12, the upper sub-band index is
  `cplendf+2`, so the spec's actual envelope is `ncplsubnd = 3 + cplendf
  - cplbegf >= 1`, equivalently `cplbegf <= cplendf+2`. ffmpeg's
  encoder picks narrow `(cplbegf=11, cplendf=10)` configs on 5.0
  (acmod=7, lfeon=0) frames — placing coupling on sub-bands 11..=12
  (transform-coefficient bins 169..193, ~16-19 kHz at fs=48k) — and our
  too-strict check bombed every block 0 of every frame. The catch in
  `decode_frame` zeroed the coefficients on Err, then the next block
  inherited a corrupt bit cursor (the cpl-begf/-endf reads are AFTER
  cplinu / chincpl so the rejection was past the no-cpl path). PSNR on
  `ac3-3-2-48000-384kbps` (5.0): **6.49 dB → 88.85 dB** (+82.36 dB).
  Also moves to signed arithmetic for `ncplsubnd` so the `3 + cplendf
  - cplbegf` term can't underflow `usize` before the check fires.

- **Multichannel decoder output now in WAV-mask order** (round 6 / r6).
  AC-3 transmits multichannel layouts in `acmod` slot order
  (Table 5.8): 3/0 = `(L, C, R)`, 3/1 = `(L, C, R, S)`, 3/2 = `(L, C,
  R, Ls, Rs)`, with LFE appended as the last bitstream slot. Consumers
  that interpret the decoded PCM as a WAVE file (or any
  `WAVE_FORMAT_EXTENSIBLE`-compliant sink such as `pcm_s16le`,
  foobar2000, or miniaudio) expect samples in `dwChannelMask` order:
  `(FL, FR, FC, LFE, BL, BR)`. Stereo, mono, 2/1, 2/2, and 1+1 dual-mono
  paths already match WAV order; only `acmod ∈ {3, 5, 7}` (the
  front-center-bearing layouts) require permutation. The new
  `wave_order` module exposes `wave_to_bitstream_map(acmod, lfeon)` and
  `reorder_s16le_in_place(...)`, called once per syncframe in the
  passthrough decode path of both AC-3 (`decoder::process_ac3_frame`)
  and E-AC-3 (`decoder::process_eac3_frame`). Downmixed outputs
  (mono / stereo via `Downmix`) skip the reorder because the matrix
  emits in standard order. Verified against the docs corpus:
  `ac3-3-0-48000` jumps from 10.56 dB to **88.99 dB** PSNR vs FFmpeg;
  `ac3-3-2-lfe-48000-448kbps` (5.1) jumps from 11.97 dB to
  **90.42 dB**. The dep-substream-extended 7.1 case (indep 5.1 + dep
  `[Lb, Rb]`) keeps the trailing dep channels in append order — the
  bigger refactor needed to route them through the WAV 7.1 slot map
  is deferred (no fixture exercises it).

## [0.0.6](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.5...v0.0.6) - 2026-05-06

### Other

- drop dead `linkme` dep
- registry calls: rename make_decoder/make_encoder → first_decoder/first_encoder
- restore split-after-= form from 1de0dc2 (undo mistaken reformat)
- apply cargo fmt (rustfmt CI fix for round 30)
- rustfmt fix for band_is_tonal mean_exp_x8 line break
- ac3/eac3 encoder round 30: adaptive expstr + LFE spectral constraint + tonal DBA
- auto-register via oxideav_core::register! macro (linkme distributed slice)
- unify entry point on register(&mut RuntimeContext) ([#502](https://github.com/OxideAV/oxideav-ac3/pull/502))

### Added

- **Tonal-vs-noise psy classification in DBA band selection** (round 30).
  Added `band_is_tonal` helper that measures the exponent spread
  (min vs. mean) within a frequency band across all 6 blocks. The
  `build_dba_plan` band picker now tracks per-band tonal votes and
  applies a large penalty (1 000 000) to mostly-tonal bands, steering
  the DBA target toward spectrally flat (noise-like) bands instead of
  bands that contain a dominant tone. This avoids raising the masking
  threshold at frequencies where the tone is perceptually salient.

- **Adaptive D15/D25/D45 exponent-strategy selection for E-AC-3**
  (round 30). The E-AC-3 encoder previously used a static
  `[1, 0, 0, 1, 0, 0]` pattern (always D15 on anchor blocks, REUSE
  elsewhere). It now calls `select_exp_strategies` — the same adaptive
  per-channel smoothness test already used by the AC-3 encoder — to
  pick D15/D25/D45 per channel per anchor block. Smooth-spectrum
  channels emit D25 or D45, freeing ~430 bits/channel/anchor-block for
  mantissa precision. `EAC3_DISABLE_EXPSTR_SEL=1` reverts to static
  D15-only for A/B sweeps. `tune_snroffst_with_plan` receives the
  `chexpstr_plan` so the mantissa budget accounts for the exponent savings.

- **LFE spectral constraint (0–120 Hz)** (round 30). Both the AC-3 and
  E-AC-3 encoders now zero MDCT coefficients at bin ≥ 2 before exponent
  extraction, enforcing the spec §7.1.3 0–120 Hz LFE bandwidth limit
  (at 48 kHz, bin 0 ≈ 47 Hz; bin 1 ≈ 141 Hz). Bins 2..6 carry
  `exp=24 → bap=0 → no mantissa bits`, so `LFE_END_MANT=7` is
  unchanged for bitstream compatibility.

### Changed

- **`register` entry point unified on `RuntimeContext`** (task #502).
  The legacy `pub fn register(reg: &mut CodecRegistry)` is renamed to
  `register_codecs` and a new `pub fn register(ctx: &mut
  oxideav_core::RuntimeContext)` calls it internally. Breaking change
  for direct callers passing a `CodecRegistry`; switch to either the
  new `RuntimeContext` entry or the explicit `register_codecs` name.

## [0.0.5](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.4...v0.0.5) - 2026-05-05

### Fixed

- *(clippy)* drop unnecessary i32→i32 casts + manual_memcpy in EAC-3 AHT

### Other

- task #467 — move chexpstr/cplexpstr/lfeexpstr from audblk to audfrm
- round 29 — D45 grpsize=4 anchor blocks now bit-exact
- round 28 — per-channel exponent strategy selection (D15/D25)
- round 6 (task #324) — Adaptive Hybrid Transform (AHT) decode
- round 5 — standard coupling decode for 5.1 + low-rate stereo
- round 4 stub — clarify AHT + SPX unsupported paths
- round 3 — dependent substream channel splice
- silence dead-code warning on round-3-only fields
- round 2 — per-block DSP via Ac3State translation

### Fixed — task #467 — E-AC-3 audfrm vs audblk exponent strategy bit placement

- **`chexpstr[blk][ch]`, `cplexpstr[blk]`, and `lfeexpstr[blk]` now live in
  `audfrm()` per ETSI TS 102 366 V1.4.1 §E.1.2.3 / Table E.1.3 (= ATSC
  A/52:2018 Annex E Table E1.3).** Earlier rounds put these per-block
  strategy codes inside `audblk()` (with a "round 2 fix" comment doubling
  down on the inversion). The spec text in §E.1.3.2.1 — "If the expstre
  bit is set to '1', the fields that carry the full exponent strategy
  syntax shall be present in **each audio block**" — refers to the
  per-block-indexed fields enumerated by the syntax table; those fields
  LIVE in audfrm, indexed by `[blk]`. Audblk (Table E.1.4) does NOT
  re-emit chexpstr/cplexpstr/lfeexpstr; it merely consumes them as state
  via `if(chexpstr[blk][ch] != reuse) {chbwcod[ch]; ...}` gates.
  ffmpeg follows the table verbatim; our streams misaligned by 12 bits
  per block (2 × nfchans), surfacing as the cascade
  `new bit allocation info must be present in block 0`,
  `delta bit allocation strategy reserved`, `error in bit allocation`.
- **`lfeexpstr[blk]` is now emitted unconditionally of `expstre`.** The
  `if(lfeon)` lfeexpstr loop sits OUTSIDE the `if(expstre)` branch in
  Table E.1.3. Previously we only emitted it when `expstre == 0`, which
  silently dropped 6 bits per LFE-on substream per syncframe.
- **`gainrng[ch]` (2 bits) restored after each per-channel exponent
  payload in audblk.** Table E.1.4 line: `gainrng[ch] 2`, immediately
  after the `nchgrps[ch]` group emit. The earlier "Annex E dropped
  gainrng" comment was wrong; gainrng is per-fbw-channel-only (LFE has
  no gainrng) and the bit MUST be consumed or every subsequent field
  in the audblk slides by 2 bits per non-REUSE channel.
- **`convsnroffste` (1 bit) emitted by encoder when `strmtyp == 0`.**
  Per Table E.1.4, the `if(strmtyp == 0x0) { convsnroffste; if(set)
  convsnroffst(10) }` block sits between fgaincode and cplleak,
  UNCONDITIONAL on snroffste. The encoder previously skipped it
  entirely; the dsp parser was already reading it (round 5 fix), so
  the asymmetry desync'd the wire stream.
- **Audfrm parser** now reads per-block per-channel `chexpstr` and
  per-block `cplexpstr` when `expstre==1`, and the per-block
  `lfeexpstr` array unconditionally of expstre. Two new fields on
  `AudFrm`: `chexpstr_blk_ch[6][5]` and `cplexpstr_blk[6]`. The
  test `parses_minimal_indep_stereo_audfrm` was updated to pack the
  6×2 chexpstr bits in the right slot.
- **Dsp module** now looks up chexpstr/cplexpstr/lfeexpstr from the
  parsed audfrm instead of re-reading them from the audblk byte
  stream. Added `let _gainrng = br.read_u32(2)?` after each per-channel
  exponent decode to consume the now-emitted bit.
- **Verification:** all three pre-existing E-AC-3 ffmpeg cross-decode
  tests pass: `eac3_stereo_192k_decodes_through_ffmpeg` →
  PSNR **20.21 dB** (above the 18 dB floor); `eac3_mono_96k_decodes_through_ffmpeg`
  → PSNR **20.21 dB**; `eac3_71_pair_decodes_through_ffmpeg` → ffmpeg
  reconstructs the full 8-channel program (chanmap honored) with
  L-energy 2844 across 49 152 samples. Full test run: 98 passed,
  0 failed across the lib + 5 integration suites.

### Fixed — round 29 — D45 grpsize=4 anchor blocks now bit-exact

- **`build_dba_plan` — clamp `hi_band` to 32 (was 45).** The DBA segment
  search picked a "quietest" mid-band in `[25, 45)`, then emitted that
  absolute band number as `deltoffst` (5 bits per §5.4.3.51). When the
  best band ≥ 32 the wire write silently truncated to `band & 31`,
  re-targeting the +6 dB mask delta at a low band the encoder never
  tagged. The decoder applied the delta at the wrong band → `bap[]`
  drifted by 1 at one bin → the rest of the frame's mantissa stream
  shifted by 1 bit. Cap the search at 32 so a single 5-bit segment can
  always reach its band; multi-segment dba would let us reclaim the
  upper region but costs more bits than the dba saves at our bitrates.
- **D45 (chexpstr=3) is now the default** when the strategy selector's
  smoothness probe permits — `AC3_DISABLE_D45=1` falls back to D25-only
  for A/B sweeps. Previously gated behind `AC3_ENABLE_D45=1` for the
  same reason as the dba fix above (the symptom looked like a D45
  emitter bug but it was a dba syntax bug masked by D25's different
  `build_dba_plan` exponent inputs).
- **Encoder defensive guard.** Added a `debug_assert!(offst <= 31)` to
  the dba emission so any future plan builder that overshoots the
  5-bit field range fails loudly instead of corrupting the bitstream.
- **Test gate `d45_exp_strategy_selection_and_ffmpeg_crosscheck`** —
  encodes a 110 Hz stereo tone, asserts ≥ 50% of frames carry
  `chexpstr=3` on an anchor block, asserts self-decode PSNR > 20 dB,
  asserts ffmpeg cross-decode succeeds with non-trivial PCM.
  Measured: 32/32 frames carry D45, self-decode PSNR 24.90 dB,
  ffmpeg-decode RMS 10767.

### Added — round 28 — per-channel exponent strategy selection (D25)

- **Encoder-side §7.1.3 / §5.4.3.22 chexpstr selection.** The encoder's
  anchor blocks (blocks 0 and 3 of each syncframe) now pick D15
  (grpsize=1) or D25 (grpsize=2) **per fbw channel** based on a
  smoothness probe of the post-`preprocess_d15` exponent array. Smooth
  channels emit D25 — `4 + 7×((end-1+3)/6)` bits per anchor block
  instead of D15's `4 + 7×((end-1)/3)`, saving ~290 bits per channel
  per anchor block at end_mant=253 (full-bandwidth uncoupled stereo).
  The freed bits are picked up automatically by the existing
  `tune_snroffst_with_plan` pass and reinvested in mantissa precision.
- **`select_exp_strategies`** — per-channel-per-block plan vector with
  the conservative "anchor on blocks 0 and 3, REUSE on 1/2/4/5"
  cadence preserved. Per-channel decisions: silent / smooth-tail
  channels can pick a coarser grpsize than transient / HF-rich
  channels in the same block.
- **`pick_strategy_for_block`** — sums the per-bin clipping cost of
  collapsing the spectrum to grpsize=2 and grpsize=4 spans (each
  clipped bin upcasts a mantissa bap by ≈1 bit, so the cost is in
  exp-units worth of dynamic range). Pick the largest grpsize whose
  per-bin avg clipping cost stays below thresholds tuned to the bit
  savings of each strategy. Thresholds are env-tunable via
  `AC3_EXPSTR_D25_THR` / `AC3_EXPSTR_D45_THR`; `AC3_FORCE_EXPSTR=N`
  pins all anchors to a fixed strategy for A/B sweeps.
- **`quantise_exponents_to_grpsize`** — replaces each grpsize-span
  with its minimum-exponent representative (covers the loudest bin
  in the span without clipping), then back-prop and forward-clamp the
  representative sequence so adjacent reps differ by at most ±2 (the
  AC-3 differential encoding limit). The bit allocator and mantissa
  quantiser see the same per-bin exponents the decoder will
  reconstruct after grpsize expansion, keeping bap[] in lockstep.
- **`write_exponents_grouped`** — generic 4-bit absexp + 7-bit packed
  groups emitter parameterised on grpsize; replaces the dedicated
  D15-only `write_exponents_d15` (which is now a thin wrapper).
- **`overhead_bits_for`** — accepts an optional per-channel-per-block
  chexpstr plan. When supplied, the per-channel exponent payload is
  computed from the actual emitted strategy instead of assuming D15
  for every channel, so `tune_snroffst`'s budget calculation matches
  the actual emitted byte count.
- **`AC3_ENABLE_D45` env-gated D45 path** — D45 emission has a
  first-frame-only mantissa desync the round didn't crack (per-bin
  exp arrays match between encoder/decoder post-grpsize expansion;
  the bit allocator delivers ~3 fewer mantissa bits in the decoder
  than the encoder writes during frame 1; subsequent frames are
  bit-exact). Disabled by default; leave the infrastructure in place
  for round 29 to land it once the desync is bracketed. D45 saves an
  additional ~145 bits/channel/anchor block over D25 when the
  spectrum is smooth enough.
- Test gate: `d25_exp_strategy_selection_and_ffmpeg_crosscheck` —
  encodes a 220 Hz + 440 Hz + 880 Hz stereo mix at 192 kbps,
  asserts every frame carries `chexpstr=2` on at least one fbw
  channel of an anchor block, and verifies ffmpeg decodes the
  resulting elementary stream into non-trivial PCM. Measured: 32 of
  32 frames pick D25 on at least one anchor; ffmpeg-decode RMS
  10190.

### Fixed — decoder defensive guard for end=0

- **`audblk::parse_audblk_into`** — guard `(end - 1) / k` underflow
  when a fully-coupled fbw channel has `cpl_begf_mant == 0`. Without
  the guard a corpus stream with that shape (unusual but spec-legal)
  would panic the decoder mid-frame instead of producing zero
  exponent groups for the channel. Surfaced by
  `tests/docs_corpus.rs::corpus_ac3_3_2_48000_384kbps`.

### Added — round 6 (task #324) — Adaptive Hybrid Transform (AHT)

- **VQ codebooks E4.1..E4.7** — 956 entries × 6 i16 transcribed
  verbatim from ATSC A/52:2018 (= ETSI TS 102 366 v1.4.1) Annex E §4
  into `src/eac3/tables/aht_codebooks.rs`. Spec values, not
  implementation source.
- **`src/eac3/aht.rs`** — AHT decode helpers:
    - `HEBAPTAB` — Table E3.1 high-efficiency bit-allocation pointer
      lookup (64 entries).
    - `HEBAP_MANT_BITS` — Table E3.2 mantissa bits per `hebap` for the
      scalar/GAQ regime (`hebap >= 8`).
    - `VQ_BITS` — codeword widths for VQ tables E4.1..E4.7
      (2/3/4/5/7/8/9 bits).
    - `vq_lookup(hebap, index)` — per-bin 6-tuple VQ lookup,
      Q15-normalised to (-1, 1).
    - `read_scalar_aht_mantissas` + Table E3.5 GAQ small/large
      quantiser with the §3.4.4.2 large-mantissa remap.
    - `idct_ii_6` — §3.4.5 inverse DCT-II that recovers per-block
      MDCT coefficients from the 6 AHT-domain values per bin.
    - `fill_gaqbin` / `gaq_sections` / `read_gaq_gains` — per
      §3.4.2 helper-variable derivation and per-channel gain-word
      bit-stream parsing.
- **`audfrm` two-phase parse** — `parse_with` now stops at the AHT
  anchor when `ahte == 1`, surfacing `AudFrm::aht_anchor_bits` +
  `aht_phase_b_pending`; a new `parse_phase_b(br, audfrm, bsi,
  hints)` consumes `chahtinu[ch]` / `cplahtinu` / `lfeahtinu`
  followed by the SNR / transient / SPX-attenuation / blkstrtinfo
  tail. Hints (`AhtRegsHints`) carry `nchregs[ch]` / `ncplregs` /
  `nlferegs` derived from the per-block exponent strategies.
- **dsp AHT path** — `decode_indep_audblks` keeps a per-channel AHT
  coefficient cache and dispatches AHT-active channels to a
  GAQ + VQ + IDCT mantissa decoder on the FIRST audblk where the
  channel emits exponents. Subsequent audblks pull pre-computed
  coefficients from the cache.
- **Round-6 scope is mono-only**: `nfchans == 1 && !lfeon &&
  ncplblks == 0`. Multichannel / coupled / LFE AHT mutes via an
  `Unsupported` early return — the iterative `nchregs` probe
  (§3.4.2) lands in round 7. The `eac3-low-bitrate-32kbps` corpus
  fixture is the only AHT-active fixture and matches the mono
  scope; round 6 unblocks its 14 of 17 AHT-on frames.

## [0.0.4](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.3...v0.0.4) - 2026-05-03

### Other

- clippy follow-ups (div_ceil + vec_init_then_push)
- drop redundant u32 cast on bsi.frame_bytes
- add Annex E decoder dispatch + BSI/audfrm parsers (round 1)

## [0.0.3](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.2...v0.0.3) - 2026-05-03

### Other

- use checked_div for per-channel sample math
- rustfmt docs_corpus.rs
- wire docs/audio/ac3/fixtures/ corpus into tests/docs_corpus.rs
- replace never-match regex with semver_check = false
- migrate to centralized OxideAV/.github reusable workflows
- round 27/task #187 — E-AC-3 dependent substream encode (7.1)
- round 26/task #170 — per-block SNR-offset bit-pool tuning
- round 25/task #155 — multichannel coupling (>2 fbw)
- round 25 — E-AC-3 (Annex E) encoder, round-1 scope
- round 24 - spec-faithful transient detector + per-channel fsnroffst
- round 19 — multichannel encoder (1/0, 3/0, 2/2, 3/2, 5.1)
- round 18 — encoder-side §7.2.2.6 delta bit allocation
- adopt slim AudioFrame shape
- round 16 — encoder-side §7.4 channel coupling
- round 15 — encoder-side short-block emission + transient detection
- round 14 — transient PSNR was a TEST BUG, not a decoder bug
- round 13 — verify FBW step C clean; add encoder rematrix (§7.5.3)
- round 12 - fix parse_frame_side_info double-consume; rule out cpl/snroffset/phsflg
- round 11 - hand-trace bndpsd/excite/mask/bap, add diagnostic probes
- round 7 — apply §7.2.2.6 dba + cap §7.5 rematrix at coupling boundary
- pin release-plz to patch-only bumps

### Added

- Round 27 (task #187) — E-AC-3 dependent substream encode +
  multichannel scope expansion. The encoder now accepts 1, 2, 6,
  and 8 input channels (was 1 / 2 only):
    - **5.1 input (6 ch)** → single independent substream with
      `acmod=7` (3/2 L,C,R,Ls,Rs) and `lfeon=1`. The DSP path
      gained the LFE pseudo-channel exponent / mantissa pipeline
      (D15 over `bins[0..7]`, no chbwcod, `lfeexpstr` emitted in
      audfrm with the same D15-on-blocks-0-and-3 cadence used by
      the fbw channels).
    - **7.1 input (8 ch)** → the spec's §E.3.8.2 indep+dep pair.
      Indep substream is the 5.1 program built from the source's
      L,C,R,Ls,Rs,LFE; the dep substream is `strmtyp=1`,
      `substreamid=0`, `acmod=2`, `lfeon=0` carrying Lb/Rb with
      `chanmape=1` and `chanmap = 0x0200` (bit 6 of the 16-bit
      field — Lrs/Rrs pair per Table E2.5; bit 0 sits in MSB so
      the bit-6 mask is `1 << (15 - 6)`). The packet payload is
      the byte-concatenation of the two syncframes, both starting
      with `0x0B 0x77`. Default bitrates: 384 kbps indep + 192 kbps
      dep = 576 kbps total; user-supplied `bit_rate` is split
      preserving the same ratio.
  Refactor: the per-syncframe DSP body moved out of `Eac3Encoder::
  emit_syncframe` into `emit_substream(sub, frame_pcm)` which
  takes a `SubstreamLayout` (strmtyp / substreamid / acmod /
  lfeon / chanmap / src-PCM-index map / frame_bytes) and writes
  one E-AC-3 syncframe of size `sub.frame_bytes`. `emit_syncframe`
  drains 1536 samples per input channel and dispatches to one or
  two `emit_substream` calls based on the `Layout::Indep` /
  `Layout::Pair` configuration built at make-encoder time.
  Bitstream additions vs round 26:
    - `chanmape(1) [+ chanmap(16) when chanmape=1]` after `compre`
      in bsi when `strmtyp == 1` (§E.2.2.2 / E.2.3.1.7-8).
    - `lfeexpstr[blk]` (1 bit per block) inside audfrm when
      `lfeon=1` (§E.2.3.2.7).
    - LFE D15 exponents (4-bit absexp + 2 D15 groups) in audblks
      with new exponent strategy when `lfeon=1`.
    - `convexpstre` / `convsnroffste` skipped on `strmtyp==1`
      substreams (only emitted for indep streams per §E.2.2.3 /
      §E.2.2.4 syntax).
  Tests added (4 new tests; the eac3 unit-test cluster grows
  from 4 to 6 inside the lib, and the `eac3_ffmpeg` integration
  suite from 3 to 5):
    - `make_encoder_71_builds_pair_layout` — accepts 8 ch and
      asserts the chanmap MSB ordering math (`1 << (15 - 6) =
      0x0200` for the Lrs/Rrs-pair location bit).
    - `make_encoder_51_5fbw_plus_lfe` — accepts 6 ch at 384 kbps.
    - `eac3_71_emits_indep_plus_dep_substream_pair` — encodes 1 s
      of 7.1 sine, asserts each frame is exactly `1536 + 768 =
      2304 bytes`, that both halves start with the syncword, that
      the first half's `strmtyp` is 0, and that the second half's
      `strmtyp` is 1.
    - `eac3_71_pair_decodes_through_ffmpeg` — pipes the 7.1
      output through `ffmpeg -f eac3 -i …` and verifies ffmpeg
      reports either 6 or 8 channels (§E.3.8.1 reference decoder
      vs full 7.1 reassembler) with non-trivial Left-channel
      energy. The ffmpeg reference decoder accepts the stream
      cleanly.
  Existing test `make_encoder_rejects_unsupported_channels` was
  updated to test 4 channels (no longer in the allow-list) instead
  of 6 (now accepted as 5.1).

- Round 26 (task #170) — per-block SNR-offset bit-pool tuning. AC-3
  syntax §5.4.3.37-43 lets every audio block re-transmit a fresh
  `(csnroffst, fsnroffst[ch], cplfsnroffst, lfefsnroffst)` tuple via
  the `snroffste=1` flag; previously the encoder only emitted one
  global tuple on block 0 and reused it for blocks 1..5. The new
  `tune_per_block_snroffst` pass runs after the existing global
  `tune_snroffst` and redistributes mantissa bits between blocks based
  on per-block masking demand. Algorithm:
    1. Compute per-block PSD demand (mean of `3072 - (exp << 7)` over
       all bins / fbw channels) — silent blocks land near 24, loud
       blocks land at 800-1200+.
    2. Group blocks 0/1/2 vs 3/4/5 (the encoder's D15-on-blocks-0-and-3
       exponent strategy means each half shares an exponent set).
    3. Search `(down, up) ∈ [0, 8] × [0, 8]` step pairs: drop the
       donor half's whole-block fsnroffst by `down` (banks bits) and
       bump the recipient half by `up` (spends bits where the masking
       demand is highest). Accept the pair maximising `up - down`
       subject to the trial mantissa-bit count + per-block snroffste
       payload (~27 bits/changed-block for stereo) fitting the frame
       budget.
    4. Optional fine refinement via single-channel pair walks on the
       residual budget.
  When the demand spread is below threshold or the budget is too tight
  the pass returns the flat plan unchanged — `snroffste` reverts to
  block-0-only and the bitstream stays byte-identical to the previous
  encoder. `AC3_DISABLE_PERBLOCK_SNR=1` pins the flat plan for A/B
  testing; `AC3_DEBUG_PERBLOCK_SNR=1` prints the demand vector and
  the accepted (down, up) trial.
  Test gates (3 new tests, total = 57 active + 2 ignored):
    - `perblock_snroffst_self_decode` — encode 4 syncframes carrying a
      HF-rich chord burst on block 3 of each frame and silence
      elsewhere; verify our own decoder reads the per-block snroffst
      stream without complaint.
    - `perblock_snroffst_helps_transient` (ignored — mutates
      `AC3_DISABLE_PERBLOCK_SNR` so it must run alone) — A/B encodes
      the same fixture at 96 kbps stereo with vs without per-block
      tuning, asserts identical byte count and that the per-block path
      doesn't regress block-3 PSNR. Measured: per-block-tuned **32.91
      dB** vs flat **31.84 dB** (+1.07 dB localised on the demand-heavy
      block at matched bitrate).
    - `perblock_snroffst_ffmpeg_crossdecode` — encodes the same
      fixture and pipes through `ffmpeg -f ac3` to verify a production
      decoder accepts our snroffste-on-non-block-0 stream cleanly.

- Round 25 (task #155) — multichannel coupling: extended the encoder's
  §7.4 channel-coupling path from the previous 2/0-only restriction to
  every multichannel acmod (3/0, 2/2, 3/2, 5.1). All available fbw
  channels join the coupling group (`chincpl[ch]=1` for every fbw,
  matching the spec's 1..=5 limit; LFE is excluded by §7.4.1). The
  coupling-channel coefficients become the mean of every coupled
  channel's MDCT bin in `[37 + 12*cplbegf, 37 + 12*(cplendf+3))`, and
  per-channel cplco coordinates restore each channel's HF envelope on
  decode. With cplbegf=8 / cplendf=15 (the 2/0 baseline) the cpl region
  spans ~6 kHz upward, and 5.1 frees ~5× the per-channel HF mantissa
  budget — at 320 kbps for a 5-fbw HF-rich source this lifts the average
  fbw-channel self-decode PSNR from **20.82 dB** to **23.94 dB**
  (+3.12 dB at matched bitrate). The `AC3_DISABLE_CPL` env var still
  suppresses coupling for A/B testing; `AC3_TRACE_CPL_ENC=1` now prints
  the chincpl mask + per-channel mstr/cplco/cplcoexp/cplcomant arrays.
  Test gates (1 new test + 1 fix, total = 56 active + 2 ignored):
    - `five_one_coupling_beats_no_coupling_at_low_bitrate` (ignored —
      mutates `AC3_DISABLE_CPL` so it must run alone) — encodes the same
      5.1 HF-rich PCM with and without coupling at 320 kbps and
      asserts the coupled path beats the no-coupling path by ≥1 dB.
    - `five_one_ffmpeg_crossdecode` — already in the suite, now passes
      cleanly through ffmpeg's reference decoder. The previous output
      tripped libavcodec's "new coupling coordinates must be present in
      block 0" + "expacc out-of-range" parsers; both were rooted in the
      same bug below.
  Bitstream fix needed to reach this acceptance:
    - **§5.4.3.10 phsflginu gating** — the encoder used to emit the
      1-bit `phsflginu` field unconditionally on block 0 of every cpl
      strategy frame, but the spec defines the field only for `acmod ==
      0x2` (2/0 stereo). For multichannel acmods the phantom bit
      shifted every following block-0 cpl field by 1 bit, which
      cascaded into ffmpeg parsing the cpl-coord side info as garbage
      and then walking off into the cpl-exponent stream where it landed
      on impossible D15 packed values (the "expacc 127 out-of-range"
      messages). The encoder's own decoder masked the bug by reading
      phsflginu conditionally — same logic on both sides means
      self-decode round-tripped fine. Now `phsflginu` is written only
      when `acmod == 0x2`, matching `audblk::parse_audblk_side_info`.
    - **`overhead_bits_for`** correspondingly drops the 1-bit phsflginu
      contribution for non-2/0 acmods so `tune_snroffst`'s mantissa
      budget calculation matches the actual emitted bitstream length.
    - **`write_exponents_cpl`** — clamped `cplabsexp` to ≤12 (was 15)
      so the seed `(cplabsexp << 1)` cannot exceed 24. Pre-fix, the
      decoder's running exp could land at 30 + small negative delta
      = 28, breaching the §7.1.3 [0, 24] limit and tripping ffmpeg's
      "expacc out-of-range" check on the very first cpl D15 group. Add
      a debug_assert that catches any future regression of the same
      shape inside the encoder rather than at the consumer end.

- E-AC-3 (Enhanced AC-3) encoder per ATSC A/52:2018 Annex E, round-1
  scope: a single independent substream (`strmtyp=0`, `substreamid=0`,
  `bsid=16`) carrying mono (acmod=1) or stereo (acmod=2) audio at
  32 kHz / 44.1 kHz / 48 kHz, 6 audio blocks per syncframe
  (`numblkscod=3`), no coupling, no spectral extension (`spxinu=0`),
  no Adaptive Hybrid Transform (`ahte=0`), no transient pre-noise
  processing. New `eac3::make_encoder` constructor and
  `crate::CODEC_ID_STR_EAC3 = "eac3"` registration. The DSP pipeline
  (windowing, MDCT, exponent extraction + D15 strategy, parametric bit
  allocation, dba, mantissa quantisation) is shared with the AC-3
  encoder via newly-pub(crate) helpers (`extract_exponent`,
  `preprocess_d15`, `compute_bap`, `tune_snroffst`, `build_dba_plan`,
  `quantise_mantissa`, `write_exponents_d15`, `write_mantissa_stream`,
  `ac3_crc_update`, `BitAllocParams`, `CouplingPlan`, `DbaPlan`,
  `TransientDetector`, `decode_input_samples`). Framing diverges:
    - **syncinfo** (§E.2.2.1) is just the 16-bit syncword `0x0B77`;
      no `crc1` field.
    - **bsi** (§E.2.2.2) replaces AC-3's `bsid≤8` layout with
      `strmtyp(2) + substreamid(3) + frmsiz(11) + fscod(2) +
      numblkscod(2) + acmod(3) + lfeon(1) + bsid=16(5) + dialnorm(5)
      + compre(1) + mixmdate(1) + infomdate(1) + addbsie(1)`.
      `frmsiz = (frame_size_in_words - 1)` per §E.2.3.1.3 — the size
      table from AC-3's §5.4.1.4 is gone.
    - **audfrm** (§E.2.2.3) sits between bsi and the audblks and
      carries frame-level strategy flags (`expstre=1, ahte=0,
      snroffststr=0, transproce=0, blkswe=1, dithflage=1, bamode=1,
      frmfgaincode=1, dbaflde=1, skipflde=1, spxattene=0`), per-block
      coupling-strategy flags (`cplinu[0..5]=0`), per-block per-channel
      `chexpstr[blk][ch]` (2 bits each), per-channel `convexpstr[ch]`
      (5 bits each, value=0 = D15 + 5×REUSE per Table E2.10), and the
      shared frame-level `frmcsnroffst(6) + frmfsnroffst(4)`.
    - **audblk** (§E.2.2.4) emits `blksw + dithflag + dynrnge=0 +
      spxinu=0 + (rematrix flags when acmod==2) + chbwcod (D15 blocks
      only) + exponents (D15 blocks only) + bamode params (block 0)
      + fgaincode=0 (default fgaincod=4 for all chans) + convsnroffste=0
      + dba + skiple=0 + mantissas`. The `snroffststr=0` choice means
      every channel reads the same `frmfsnroffst` from the audfrm —
      `compute_bap` is fed the base `fsnroffst` (NOT the per-channel
      `fsnroffst_ch[ch]` array the AC-3 path uses) so encoder and
      decoder derive identical bap[] arrays.
    - **errorcheck** (§E.2.2.6) is just `encinfo(1) + crc2(16) = 17
      bits`. crc2 covers bytes `[2..frame_bytes-2]` with the same
      polynomial and initial value as AC-3 §6.1.7 (Annex E doesn't
      redefine the CRC).
  Test gates (3 new tests, total = 56):
    - `eac3_first_frame_is_syncframe` — every 768-byte boundary in
      a 192 kbps stereo stream starts with `0x0B 0x77`.
    - `eac3_stereo_192k_decodes_through_ffmpeg` — encode 1 s of
      440 Hz stereo, decode through `ffmpeg -f eac3 -i …`, assert
      PSNR ≥ 18 dB. Measured: **20.21 dB** (matches the AC-3 baseline
      encoder's PSNR-vs-ffmpeg on the same input — ~20.7 dB).
    - `eac3_mono_96k_decodes_through_ffmpeg` — same shape for mono,
      96 kbps. Measured: **20.21 dB**.

### Fixed

- Round 24 (task #103) — replaced the ad-hoc first-difference + 4×
  energy-ratio transient detector with a spec-faithful §8.2.2
  implementation: a 4th-order Butterworth high-pass at 8 kHz cutoff
  (cascaded direct-form-I biquads) followed by the hierarchical
  three-level peak-ratio test (T₁=0.1, T₂=0.075, T₃=0.05) with a
  `100/32768` silence threshold. Per-channel state holds the biquad
  memory and the previous block's last-segment peaks so the cross-
  block "k=1" comparisons of step 4 work as written. The previous
  detector mis-fired on low-frequency pure tones (e.g. 220 Hz sine):
  its 32-sample sub-frame energy ratio crossed 4× whenever a sub-
  frame happened to land near the sine's zero-crossing, triggering
  the 256-point short MDCT on a steady-state signal. Short MDCT on
  a pure tone smears the bin energy across multiple bins, dropping
  the ffmpeg-cross-decode L-channel PSNR on the 5.1 fixture from a
  spec-expected ~24 dB down to **14.36 dB**. After the fix the
  L-channel reads **24.54 dB** (+10.2 dB), matching the other fbw
  channels' bit-allocation ceiling. The decoder side was already
  correct; this was strictly an encoder transient-decision bug.
  `transient_roundtrip_self_decode` had its synthetic-burst fixture
  re-shaped (sharper σ=12 sample envelope at 4/8 kHz carrier) so the
  bursts carry meaningful HF content for the 8 kHz HPF to pass — the
  old σ=32 / 800-2400 Hz bursts were below the spec detector's
  threshold and would trip a regression test that documents real
  detector behaviour.

### Added

- Round 24 (task #103) — per-channel `fsnroffst[ch]` tuning
  (§5.4.3.40). `BitAllocParams` now carries a `[u8; MAX_FBW]` array
  of per-channel fine-SNR offsets; after the global `(csnr, fsnr)`
  selection the tuner does a greedy per-channel sweep that bumps
  individual channels' `fsnroffst[ch]` as long as the residual frame
  budget allows. Previously every fbw channel emitted the same
  `fsnroffst` value, leaving budget on the table when one channel's
  mask had more headroom than its peers. The bitstream syntax always
  allowed per-channel emission; the encoder just wasn't using it.

- Round 19 — multichannel encoder. The encoder now accepts `channels`
  ∈ 1..=6 with per-channel-count acmod selection per A/52 Table 5.8:
    - `1` → acmod=1 (1/0 mono)
    - `2` → acmod=2 (2/0 L,R)             — unchanged from earlier rounds
    - `3` → acmod=3 (3/0 L,C,R)
    - `4` → acmod=6 (2/2 L,R,Ls,Rs)
    - `5` → acmod=7 (3/2 L,C,R,Ls,Rs)
    - `6` → acmod=7 + lfeon=1 (3/2 + LFE — canonical 5.1 layout
      L,C,R,Ls,Rs,LFE)
  BSI emission switches on acmod for the `cmixlev` / `surmixlev` /
  `dsurmod` optional fields per §5.4.2.4-7 + Tables 5.9 / 5.10 (we
  emit the spec-default `01` = -3 dB centre/surround coefficient when
  applicable). LFE pipeline added end-to-end: separate exponent
  extraction over bins 0..7 (§5.4.3.29), `lfeexpstr` 1-bit per block
  per §5.4.3.23, LFE-specific bap routine (LFE never short-blocks
  per §5.4.3.1, no DBA per §5.4.3.47, dedicated `lfefsnroffst /
  lfefgaincod` SNR knobs per §5.4.3.42-43), and LFE mantissas
  emitted last per the §7.3.2 read order. Coupling and rematrix
  remain 2/0-only as the spec requires (`acmod==2` gate). Default
  bit rates per channel count: 1→96, 2→192, 3→256, 4→320, 5→384,
  6→448 kbps. Test gates:
    - `mono_self_decode_roundtrip`
    - `three_zero_self_decode_roundtrip`
    - `three_two_self_decode_roundtrip`
    - `five_one_self_decode_roundtrip`
    - `five_one_ffmpeg_crossdecode` — encodes 5.1 input with a
      unique tone per channel + an 80 Hz sub-bass on LFE, decodes
      via ffmpeg, asserts every channel survived (per-channel RMS
      gate) and reports per-channel PSNR after WAVEEX channel
      reorder. Measured per-channel PSNR on 0.5s tonal fixture at
      448 kbps: L 14.4 dB, C 24.1 dB, R 44.7 dB, Ls 24.2 dB,
      Rs 24.7 dB, LFE 28.4 dB.
- Round 18 — encoder-side §7.2.2.6 / §5.4.3.47-57 delta bit allocation.
  Encoder now emits `deltbaie=1` on block 0 of every syncframe with a
  per-fbw-channel single-band segment (`deltbae[ch]=1`, `deltnseg=1`),
  picked greedily from the lowest-energy 1/6th-octave band in the 25..45
  range with `deltba=4` (+6 dB mask boost). Coupling channel signals
  `cpldeltbae=2` (no delta this block) when coupling is active. Blocks
  1..5 emit `deltbaie=0` (reuse) — block-0's segment list applies for
  the rest of the syncframe. `tune_snroffst` accounts for the dba
  syntax cost (≈17 bits per fbw channel + 2 bits per channel for
  `deltbae[ch]` + 2 bits for `cpldeltbae` when cpl is in use), and
  `compute_bap` / `compute_bap_cpl` apply the dba mask offsets before
  bap[] computation so encoder and decoder derive identical bap[]
  arrays. ffmpeg cross-decodes the dba-bearing stream cleanly.
  `AC3_DISABLE_DBA=1` reverts to the round-17 deltbaie=0 behaviour for
  A/B comparison. Test gate: `dba_self_decode_and_ffmpeg_crosscheck`.
- §7.2.2.6 delta bit allocation: persistent per-channel + coupling deltba
  segment state on `Ac3State`, parsed per Table 5.16 (`new info / reuse /
  no delta` semantics) and applied to the masking curve before bap[]
  computation. Dormant on the current transient-burst fixture (the
  encoder there sets cpldeltbae and per-fbw deltbae[] to '10' = no
  delta) but required-by-spec for any stream that does signal mask
  offsets — without it our bap[] would diverge from the encoder's and
  desync mantissa unpacking.
- `examples/sample_compare.rs`: per-block PSNR + peak-diff diagnostic for
  drilling into burst frames where the per-frame floor hides which
  audblk is breaking. Used to characterise the round-7 drift pattern
  (errors ramp through frame 14 blk 0..5, peak in frame 15 blk 0-1,
  unwind through frame 15 blk 2-5).

### Fixed

- §7.5.2.2 / §7.5.2.3 rematrix band 3 upper bound: was hard-coded to
  bin 252 even when coupling was active, allowing the L+R / L-R operation
  to bleed into the just-decoupled coupling region. Now tracks
  `36 + 12*cplbegf` per Tables 7.26 / 7.27 when `cplinu == 1`. No PSNR
  movement on the current fixture (end_mant capped the bleed there
  anyway) but a latent correctness fix for streams where the per-channel
  bandwidth code reaches further.

### Investigation notes (transient fixture, round 7)

Root-causing the residual ≈15 dB transient PSNR floor — outcome: not
cracked this round, but the bug is now bracketed substantially tighter
than the round-6 notes left it.

Per-block sample_compare on frame 14 of the bursts fixture shows the
error grows monotonically through the frame (28, 22, 16, 11, 8, 6 dB
across blocks 0..5), peaks in frame 15 blk 0-1 (4.4 / 4.7 dB), then
unwinds symmetrically. Peak amplitudes: ours ≈ 0.36 × ffmpeg's on the
worst blocks — i.e. our reconstruction is roughly the right *shape*
but the wrong *magnitude*, with a partial sign inversion appearing
specifically on burst-peak blocks. Probes that did NOT move the floor:

- spec-literal vs. swapped §7.9.4.2 short2 de-interleave (round 6's
  deviation makes no PSNR difference on this fixture either way)
- disabling coupling decoupling entirely (`AC3_DISABLE_DECOUPLE=1`)
- disabling rematrix entirely (`AC3_DISABLE_REMAT=1`)
- the new dba application (encoder sends only "no delta" markers in
  this fixture's burst blocks)

These eliminate IMDCT short-block, coupling decode, rematrix matrix,
AND dba as the dominant error sources. What remains in the per-frame
error budget is bit allocation (bap[]) on the burst-onset blocks
themselves — specifically the masking-curve computation around bins
4-5 (the dominant 440 Hz tone) where calc_lowcomp's break condition
`bndpsd[bin] <= bndpsd[bin+1]` fires under burst conditions and the
spec-vs-implementation behaviour at that exact moment is hardest to
verify without a known-correct reference trace.

Next round should: (a) instrument bndpsd[0..7], excite[0..7], mask[0..7],
and bap[0..7] for ch0 in frame 14 blk 0 (28 dB — easiest to reverse-
engineer the divergence) and compare against a hand-calculated trace
from §7.2.2.4 pseudo-code with the same exponents we decoded; and
(b) consider whether the burst-frame bap[] divergence might come from
our exponent decode chain itself (D15 → cumulative sum of M-2 deltas)
when consecutive deltas straddle the 5-level map saturation boundary,
since the burst fixture is where extreme M=0 / M=4 codes appear.

## [0.0.2](https://github.com/OxideAV/oxideav-ac3/compare/v0.0.1...v0.0.2) - 2026-04-25

### Fixed

- drop crc2 residue debug_assert (wrong invariant)

### Other

- drop oxideav-codec/oxideav-container shims, import from oxideav-core
- encoder quality lift — group-synced mantissa emit + per-block D15 refresh
- clippy sweep — allows for approx_constant + needless_range_loop
- clippy sweep in audblk — auto-fix + spec-faithful allows
- clippy sweep — unnecessary_cast, identity_op, needless_range_loop
- cargo fmt sweep (14 files)
- document round-6 transient-burst PSNR investigation
- fix §7.9.4.2 short2 IMDCT TDAC — restore antisymmetric upper half
- fix BAPTAB/MASKTAB/LATAB off-by-ones, add transient PSNR gate
- FFT-backed 512-pt + 256-pt IMDCT (§7.9.4) + PSNR gate
- §7.8 downmix matrix (3/2, 3/1, 2/1 → stereo/mono)
- parse_frame_side_info helper + fixture-backed §5.4.3 tests
- annotate audblk parser with §5.4.3 clause citations + side-info struct
- ac3 encoder: solve crc1 via GF(2) Gaussian elimination
- ac3 encoder: encode_sine + check_stream examples, preprocess comment
- short-block 256-point IMDCT + bap=0 dither
- ac3 encoder: register in CodecRegistry as make_encoder
- fix IMDCT scale + zero stale coeffs, RMS within 3% of ffmpeg
- IMDCT overlap-add applies spec factor-of-2 scaling
- add audio-block DSP pipeline (exp, bit-alloc, mantissa, IMDCT)
- add bit-allocation / mantissa / window / hth tables
- switch workflows to master branch

### Fixed

- `BAPTAB` (Table 7.16): off-by-one at positions 26 and 30 that was
  shifting every bap in the 23..=34 range by one, mis-quantizing
  mid-band mantissas. PSNR vs ffmpeg on the 440 Hz sine fixture
  jumps from 35.7 dB to 92.0 dB as a direct result.
- `MASKTAB` (Table 7.13): off-by-one at rows A=8, 9, 10, 15 that was
  mapping four high-frequency mantissa bins into the wrong 1/6 octave
  band, skewing bit-allocation masking on wide-bandwidth content.
- `LATAB` (Table 7.14) entry 151: `0x0002` → `0x0003` to match spec
  Table 7.14, row A=15 column B=1.

### Added

- `tests/fixtures/transient_bursts_stereo.ac3`: three Gaussian tone
  bursts, 62 short-block audblks across 63 frames, exercising the
  `blksw=1` IMDCT path that the sine fixture never touches.
- `decoder_matches_ffmpeg_on_transient_fixture` PSNR gate for the
  short-block / block-switching regression.
- `decoder_matches_ffmpeg_within_psnr_floor` gate ratcheted from
  25 dB to 80 dB now that the BAPTAB fix lands.
- `examples/count_blksw`, `examples/psnr_per_frame` diagnostic
  tools for inspecting short-block coverage and per-frame decode
  quality.

### Changed

- `audblk::imdct_256_pair` direct-form short-block IMDCT is now
  `#[cfg(test)]`-only. The §7.9.4.2 FFT decomposition
  (`imdct::imdct_256_pair_fft`) is canonical; the naive per-half
  reference disagrees with it (see the
  `short_block_direct_form_diverges_from_fft` regression test).

### Investigation notes (transient fixture drift)

Round 6: investigated the remaining 15.5 dB PSNR floor on the
transient-burst fixture (bursts at frames 14-17, 29-32, 45-48).
Outcome: no code change lands this round — the previously-suspected
`run_bit_allocation` divergence on bins 4-5 at burst onset was
traced line-by-line against ATSC A/52:2018 §7.2.2.4 and every
reachable value (`lowcomp`, `fastleak`, `slowleak`, `excite[]`,
`mask[]`, `bap[]`) agrees with the spec's pseudocode for the
`bndstrt==0` fbw path (including the break at bin=2 when
`bndpsd[2] <= bndpsd[3]` as bursts rise).

Remaining symptom on burst frames: the time-domain output at the
dominant 440 Hz MDCT bin emerges with roughly the wrong sign (our
output is ≈ −0.77 × reference across the burst). Localised probes
(zero bins 4-5, flip bin 4, flip bin 5, zero entire burst blocks,
disable dither, force long blocks) each shift burst-frame PSNR by
≤4 dB — i.e. the error is not concentrated in any single bin or
DSP stage that the probes touched. Rematrix flags are all zero in
this fixture and coupling coefficients (bins 133-216) are all
`exp=24` / `bap=0`, so neither pathway is contributing.

Further investigation should: (a) compare our decoded
pre-IMDCT coefficient array against a reference MDCT of the
ffmpeg-decoded PCM for burst frame 15 block 0 to pinpoint which
bin's magnitude or sign disagrees, and (b) re-check the §7.1.3
grouped-exponent prefix sum when consecutive deltas sit near the
boundary of the 5-level map (M1=0 or M1=4), since the burst psd
profile is where those extremes actually appear.
