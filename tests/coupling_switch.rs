//! Coupling switched on and off between audio blocks (§5.4.3.7-9) and
//! the dynamic-range word over a coupled channel's whole spectrum
//! (§7.7.1.2).
//!
//! An encoder that keeps one coupling decision per stream never
//! exercises these transitions, so the frames are written here field by
//! field from Table 5.3. Every bit-allocation pointer is zero (all SNR
//! offsets zero, §7.2.2.1.1), which leaves the frame without mantissa
//! bits: with `dithflag` set each transform coefficient is the dither
//! value scaled by its exponent (§7.3.4), so the exponents alone shape a
//! noise signal whose level per block and channel is known.
//!
//! When the `ffmpeg` binary is on the PATH the same stream is decoded by
//! it as an opaque process and the per-block levels are compared.

use std::process::Command;

use oxideav_ac3::{audblk, bsi, crc, syncinfo};

/// 48 kHz frame sizes: 192 kb/s (frmsizecod 20) for the frames without
/// mantissas, 640 kb/s (frmsizecod 36) for the coded ones, which send
/// up to six sets of exponents.
const FRAME_BYTES: usize = 768;
const CODED_FRAME_BYTES: usize = 2560;
const BLOCK: usize = 256;
const BLOCKS: usize = 6;

/// MSB-first bit writer.
#[derive(Default)]
struct Bits {
    bytes: Vec<u8>,
    nbits: usize,
}

impl Bits {
    fn put(&mut self, value: u32, width: usize) {
        for i in (0..width).rev() {
            if self.nbits.is_multiple_of(8) {
                self.bytes.push(0);
            }
            if (value >> i) & 1 != 0 {
                let last = self.bytes.len() - 1;
                self.bytes[last] |= 0x80 >> (self.nbits % 8);
            }
            self.nbits += 1;
        }
    }
}

/// §6.1.7 / §7.10.1 generator `x^16 + x^15 + x^2 + 1`, MSB first.
fn crc16(data: &[u8]) -> u16 {
    let mut reg = 0u16;
    for &byte in data {
        reg ^= u16::from(byte) << 8;
        for _ in 0..8 {
            reg = if reg & 0x8000 != 0 {
                (reg << 1) ^ 0x8005
            } else {
                reg << 1
            };
        }
    }
    reg
}

/// What one audio block transmits.
#[derive(Clone, Copy)]
struct Blk {
    /// `Some(on)` sends a coupling strategy (`cplstre = 1`, `cplinu =
    /// on`) together with new exponents; `None` reuses everything.
    strategy: Option<bool>,
    /// `Some(word)` sends `dynrng`.
    dynrng: Option<u8>,
    /// `Some(word)` sends `dynrng2` (1+1 mode only).
    dynrng2: Option<u8>,
    /// A coupling strategy of a coded 2/0 frame normally has phase
    /// flags in use; this one sends `phsflginu = 0`.
    no_phase: bool,
    /// Send the reserved `chbwcod` 63 (the block cannot be parsed).
    bad_chbwcod: bool,
}

const REUSE: Blk = Blk {
    strategy: None,
    dynrng: None,
    dynrng2: None,
    no_phase: false,
    bad_chbwcod: false,
};

fn strat(on: bool) -> Blk {
    Blk {
        strategy: Some(on),
        ..REUSE
    }
}

/// Frame-level choices.
#[derive(Clone, Copy)]
struct Cfg {
    /// 2 (2/0) or 0 (1+1).
    acmod: u32,
    /// `false`: every SNR offset is zero, so no mantissa is coded and
    /// the signal is dither shaped by flat exponents. `true`: dither
    /// off, a real bit allocation (the largest `csnroffst` whose frame
    /// fits) with a valid pseudo-random code for every mantissa, uneven
    /// exponents, merged coupling bands, phase flags and rematrixing.
    coded: bool,
}

const DITHER_STEREO: Cfg = Cfg {
    acmod: 2,
    coded: false,
};

/// Coupling region of the test frames: `cplbegf = 0`, `cplendf = 15`,
/// eighteen 12-bin sub-bands, bins 37..253.
const CPLBEGF: u32 = 0;
const CPLENDF: u32 = 15;
const CPL_SUBBANDS: usize = 18;
/// Rematrix bands with that coupling region (Table 5.15).
const REMAT_BANDS_COUPLED: usize = 2;
/// `chbwcod` of an uncoupled channel: bins 0..217.
const CHBWCOD: u32 = 48;
/// First exponent of the two channels when uncoupled.
const ABSEXP: [u32; 2] = [6, 8];
/// First exponent of a coupled channel below the coupling region.
const ABSEXP_LOW: u32 = 12;
/// `cplabsexp`; the coupling exponents start from `2 * CPLABSEXP`.
const CPLABSEXP: u32 = 3;

/// D15 exponent groups (§7.1.3), `25 * (d1 + 2) + 5 * (d2 + 2) + (d3 +
/// 2)`: differentials (0, 0, 0), (+1, −1, 0) and (0, +1, −1). Each
/// returns to the exponent it started from.
const GROUPS: [u32; 3] = [62, 82, 66];

/// `cplbndstrc[sbnd]` of the coded frames: every third sub-band joins
/// the one before it.
fn merged(sbnd: usize) -> bool {
    sbnd % 3 == 2
}

/// One block's mantissa field: (code, width) in transmission order.
type Mantissas = Vec<(u32, usize)>;

/// Write the syncframe up to and including the side information of
/// `blocks.last()`; block `k < mant.len()` is followed by its mantissa
/// field `mant[k]`. Returns the bytes and bit count.
fn write(blocks: &[Blk], mant: &[Mantissas], cfg: Cfg, csnroffst: u32) -> (Vec<u8>, usize) {
    let stereo = cfg.acmod == 2;
    let mut w = Bits::default();
    // syncinfo (§5.3.1): syncword, crc1 (patched later), fscod, frmsizecod.
    w.put(0x0B77, 16);
    w.put(0, 16);
    w.put(0, 2);
    w.put(if cfg.coded { 36 } else { 20 }, 6);
    // bsi (§5.3.2).
    w.put(8, 5); // bsid
    w.put(0, 3); // bsmod
    w.put(cfg.acmod, 3);
    if stereo {
        w.put(2, 2); // dsurmod: Dolby Surround encoded
    }
    w.put(0, 1); // lfeon
    w.put(27, 5); // dialnorm
    w.put(1, 1); // compre
    w.put(0xE0, 8); // compr
    w.put(0, 1); // langcode
    w.put(0, 1); // audprodie
    if !stereo {
        w.put(27, 5); // dialnorm2
        w.put(0, 1); // compr2e
        w.put(0, 1); // langcod2e
        w.put(0, 1); // audprodi2e
    }
    w.put(0, 1); // copyrightb
    w.put(1, 1); // origbs
    w.put(0, 1); // timecod1e
    w.put(0, 1); // timecod2e
    w.put(0, 1); // addbsie

    let mut cplinu = false;
    for (blk, spec) in blocks.iter().enumerate() {
        assert!(blk != 0 || spec.strategy.is_some(), "block 0 sends all");
        w.put(0, 2); // blksw[ch]
        w.put(if cfg.coded { 0 } else { 0b11 }, 2); // dithflag[ch]
        for word in [Some(spec.dynrng), (!stereo).then_some(spec.dynrng2)]
            .into_iter()
            .flatten()
        {
            match word {
                Some(word) => {
                    w.put(1, 1);
                    w.put(u32::from(word), 8);
                }
                None => w.put(0, 1),
            }
        }
        // Coupling strategy.
        let phase = cfg.coded && stereo && !spec.no_phase;
        let mut nbnd = CPL_SUBBANDS;
        match spec.strategy {
            Some(on) => {
                w.put(1, 1); // cplstre
                w.put(u32::from(on), 1); // cplinu
                if on {
                    w.put(0b11, 2); // chincpl[ch]
                    if stereo {
                        w.put(u32::from(phase), 1); // phsflginu
                    }
                    w.put(CPLBEGF, 4);
                    w.put(CPLENDF, 4);
                    for sbnd in 1..CPL_SUBBANDS {
                        w.put(u32::from(cfg.coded && merged(sbnd)), 1);
                    }
                }
                cplinu = on;
            }
            None => w.put(0, 1),
        }
        if cfg.coded {
            nbnd -= (1..CPL_SUBBANDS).filter(|s| merged(*s)).count();
        }
        // Coupling coordinates: new with every strategy, else reused.
        if cplinu {
            for ch in 0..2 {
                if spec.strategy.is_some() {
                    w.put(1, 1); // cplcoe
                    w.put(0, 2); // mstrcplco
                    for bnd in 0..nbnd {
                        let vary = if cfg.coded { bnd + ch } else { 0 };
                        w.put(3 + (vary % 2) as u32, 4); // cplcoexp
                        w.put((vary * 5 % 16) as u32, 4); // cplcomant
                    }
                } else {
                    w.put(0, 1);
                }
            }
            if phase && spec.strategy.is_some() {
                for bnd in 0..nbnd {
                    w.put((bnd % 2) as u32, 1); // phsflg
                }
            }
        }
        // Rematrixing: re-sent with every strategy.
        if stereo {
            if spec.strategy.is_some() {
                w.put(1, 1);
                for rbnd in 0..if cplinu { REMAT_BANDS_COUPLED } else { 4 } {
                    w.put(u32::from(cfg.coded && rbnd % 2 == 0), 1);
                }
            } else {
                w.put(0, 1);
            }
        }
        // Exponent strategies: D15 with a strategy, reuse without.
        let new_exps = spec.strategy.is_some();
        if cplinu {
            w.put(u32::from(new_exps), 2); // cplexpstr
        }
        w.put(u32::from(new_exps), 2);
        w.put(u32::from(new_exps), 2);
        if new_exps && !cplinu {
            w.put(if spec.bad_chbwcod { 63 } else { CHBWCOD }, 6);
            w.put(CHBWCOD, 6);
        }
        let group = |i: usize| if cfg.coded { GROUPS[i % 3] } else { GROUPS[0] };
        if new_exps {
            if cplinu {
                w.put(CPLABSEXP, 4);
                for i in 0..(CPL_SUBBANDS * 12) / 3 {
                    w.put(group(i), 7);
                }
            }
            for absexp in ABSEXP {
                let (first, end) = if cplinu {
                    (ABSEXP_LOW, 37 + 12 * CPLBEGF as usize)
                } else {
                    (absexp, 37 + 3 * (CHBWCOD as usize + 12))
                };
                w.put(first, 4);
                for i in 0..(end - 1) / 3 {
                    w.put(group(i + absexp as usize), 7);
                }
                w.put(0, 2); // gainrng
            }
        }
        // Bit allocation parameters in block 0; SNR offsets with every
        // strategy (the coupling channel's exist only while it is on).
        if blk == 0 {
            w.put(1, 1); // baie
            w.put(2, 2); // sdcycod
            w.put(1, 2); // fdcycod
            w.put(1, 2); // sgaincod
            w.put(2, 2); // dbpbcod
            w.put(4, 3); // floorcod
        } else {
            w.put(0, 1); // baie
        }
        if spec.strategy.is_some() {
            w.put(1, 1); // snroffste
            w.put(csnroffst, 6);
            let fsnroffst = if csnroffst == 0 { 0 } else { 5 };
            if cplinu {
                w.put(fsnroffst, 4); // cplfsnroffst
                w.put(4, 3); // cplfgaincod
            }
            for _ch in 0..2 {
                w.put(fsnroffst, 4);
                w.put(4, 3); // fgaincod
            }
        } else {
            w.put(0, 1); // snroffste
        }
        if cplinu {
            if spec.strategy.is_some() {
                w.put(1, 1); // cplleake
                w.put(2, 3); // cplfleak
                w.put(3, 3); // cplsleak
            } else {
                w.put(0, 1);
            }
        }
        w.put(0, 1); // deltbaie
        w.put(0, 1); // skiple
        for (code, width) in mant.get(blk).into_iter().flatten() {
            w.put(*code, *width);
        }
    }
    (w.bytes, w.nbits)
}

/// The mantissa field of the last block written into `prefix` (which
/// stops after that block's side information). The decoder is run over
/// the truncated frame: it runs out of data in that block's mantissas
/// and leaves the block's bit allocation pointers behind. Each mantissa
/// then gets a valid code of its bap's size (Table 7.18), in the order
/// of §7.3.5: channel by channel, the coupling channel after the first
/// coupled channel, bap 1, 2 and 4 mantissas grouped three, three and
/// two to a code, the code sent in place of the group's first mantissa.
fn mantissas(prefix: &[u8], seed: &mut u32) -> Mantissas {
    let si = syncinfo::parse(prefix).expect("syncinfo");
    let b = bsi::parse(&prefix[5..]).expect("bsi");
    let mut state = audblk::Ac3State::new();
    let mut out = vec![0f32; BLOCK * BLOCKS * 2];
    let _ = audblk::decode_frame(&mut state, &si, &b, prefix, &mut out);
    let mut baps = Vec::new();
    let mut coupling_sent = false;
    for ch in 0..2 {
        let chan = &state.channels[ch];
        baps.extend_from_slice(&chan.bap[..chan.end_mant]);
        if chan.in_coupling && !coupling_sent {
            let cpl = &state.channels[audblk::MAX_FBW];
            baps.extend_from_slice(&cpl.bap[state.cpl_begf_mant..state.cpl_endf_mant]);
            coupling_sent = true;
        }
    }
    let mut random = |range: u32| {
        *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (*seed >> 8) % range
    };
    // Mantissas left in the open group of bap 1, 2 and 4.
    let mut open = [0usize; 5];
    let mut field = Mantissas::new();
    for bap in baps {
        // (levels per code, code width, mantissas per code)
        let (codes, width, per_code) = match bap {
            0 => continue,
            1 => (27, 5, 3),
            2 => (125, 7, 3),
            3 => (7, 3, 1),
            4 => (121, 7, 2),
            5 => (15, 4, 1),
            _ => {
                let width = [5, 6, 7, 8, 9, 10, 11, 12, 14, 16][bap as usize - 6];
                (1 << width, width, 1)
            }
        };
        if per_code > 1 {
            let left = &mut open[bap as usize];
            if *left == 0 {
                field.push((random(codes), width));
                *left = per_code;
            }
            *left -= 1;
        } else {
            field.push((random(codes), width));
        }
    }
    field
}

/// Pad to the frame size and set both CRC words (§6.1.7).
fn finish(mut out: Vec<u8>, size: usize) -> Vec<u8> {
    out.resize(size, 0);
    // crc1 makes the first 5/8 of the frame divide evenly, crc2 the
    // whole frame. The register is linear in the message, so the
    // residue left by a zero crc1 field is cancelled by the XOR of the
    // residues of the crc1 bits that are set.
    let boundary = crc::crc1_boundary_bytes(size).unwrap();
    let residue = crc16(&out[2..boundary]);
    let mut probe = vec![0u8; boundary - 2];
    let basis: Vec<u16> = (0..16)
        .map(|bit| {
            probe[..2].copy_from_slice(&(1u16 << bit).to_be_bytes());
            crc16(&probe)
        })
        .collect();
    let crc1 = (0..=u16::MAX)
        .find(|v| {
            let effect = (0..16)
                .filter(|bit| v >> bit & 1 != 0)
                .fold(0u16, |acc, bit| acc ^ basis[bit]);
            effect == residue
        })
        .expect("crc1 solution");
    out[2..4].copy_from_slice(&crc1.to_be_bytes());
    let crc2 = crc16(&out[2..size - 2]);
    out[size - 2..].copy_from_slice(&crc2.to_be_bytes());
    let status = crc::verify_ac3_syncframe(&out, size);
    assert!(status.all_ok(), "hand-built frame fails its CRCs");
    out
}

/// Bits a frame may use before auxdatae, crcrsv and crc2.
fn payload_bits(size: usize) -> usize {
    size * 8 - 18
}

/// Build one syncframe.
fn frame(blocks: [Blk; BLOCKS], cfg: Cfg) -> Vec<u8> {
    if !cfg.coded {
        let (bytes, nbits) = write(&blocks, &[], cfg, 0);
        assert!(nbits <= payload_bits(FRAME_BYTES), "frame overflows");
        return finish(bytes, FRAME_BYTES);
    }
    for csnroffst in (1..=40).rev() {
        let mut seed = csnroffst;
        let mut mant = Vec::new();
        for k in 0..BLOCKS {
            let (prefix, _) = write(&blocks[..=k], &mant, cfg, csnroffst);
            mant.push(mantissas(&prefix, &mut seed));
        }
        let (bytes, nbits) = write(&blocks, &mant, cfg, csnroffst);
        if nbits <= payload_bits(CODED_FRAME_BYTES) {
            assert!(
                mant.iter().all(|field| field.len() >= 64),
                "a block codes almost nothing"
            );
            return finish(bytes, CODED_FRAME_BYTES);
        }
    }
    panic!("no SNR offset fits the frame");
}

/// Coupling on, off in block 2, on again in block 4.
fn frame_mid_switch(dynrng: Option<u8>) -> Vec<u8> {
    let mut blocks = [strat(true), REUSE, strat(false), REUSE, strat(true), REUSE];
    blocks[0].dynrng = dynrng;
    frame(blocks, DITHER_STEREO)
}

/// Coupling off from block 0, for the whole frame.
fn frame_uncoupled(dynrng: Option<u8>) -> Vec<u8> {
    let mut blocks = [strat(false), REUSE, REUSE, REUSE, REUSE, REUSE];
    blocks[0].dynrng = dynrng;
    frame(blocks, DITHER_STEREO)
}

/// Coupling on for the whole frame.
fn frame_coupled(dynrng: Option<u8>) -> Vec<u8> {
    let mut blocks = [strat(true), REUSE, REUSE, REUSE, REUSE, REUSE];
    blocks[0].dynrng = dynrng;
    frame(blocks, DITHER_STEREO)
}

/// Decode a sequence of syncframes with one decoder state; interleaved
/// two-channel f32.
fn decode(frames: &[Vec<u8>]) -> Vec<f32> {
    let mut state = audblk::Ac3State::new();
    let mut pcm = Vec::new();
    for (i, f) in frames.iter().enumerate() {
        let si = syncinfo::parse(f).expect("syncinfo");
        assert_eq!(si.frame_length as usize, f.len());
        let b = bsi::parse(&f[5..]).expect("bsi");
        assert_eq!(b.nchans, 2);
        let mut out = vec![0f32; BLOCK * BLOCKS * 2];
        audblk::decode_frame(&mut state, &si, &b, f, &mut out)
            .unwrap_or_else(|e| panic!("frame {i} rejected: {e}"));
        pcm.extend_from_slice(&out);
    }
    pcm
}

/// RMS of each 256-sample block of each channel, in dB re full scale.
fn block_levels(pcm: &[f32]) -> Vec<[f64; 2]> {
    pcm.as_chunks::<{ BLOCK * 2 }>()
        .0
        .iter()
        .map(|blk| {
            let mut acc = [0f64; 2];
            for s in blk.as_chunks::<2>().0 {
                acc[0] += f64::from(s[0]) * f64::from(s[0]);
                acc[1] += f64::from(s[1]) * f64::from(s[1]);
            }
            acc.map(|a| 10.0 * (a / BLOCK as f64 + 1e-20).log10())
        })
        .collect()
}

fn side_info(f: &[u8]) -> [audblk::AudBlkSideInfo; BLOCKS] {
    let si = syncinfo::parse(f).unwrap();
    let b = bsi::parse(&f[5..]).unwrap();
    audblk::parse_frame_side_info(&si, &b, f).unwrap()
}

/// Level of an uncoupled block and of a coupled block, per channel, as
/// decoded from frames that never change strategy. They are the
/// yardstick for the frames that do.
fn steady_levels() -> ([f64; 2], [f64; 2]) {
    let unc = block_levels(&decode(&vec![frame_uncoupled(None); 3]));
    let cpl = block_levels(&decode(&vec![frame_coupled(None); 3]));
    let mean = |levels: &[[f64; 2]]| {
        let tail = &levels[BLOCKS..];
        let mut m = [0f64; 2];
        for l in tail {
            m[0] += l[0] / tail.len() as f64;
            m[1] += l[1] / tail.len() as f64;
        }
        m
    };
    (mean(&unc), mean(&cpl))
}

/// §5.4.3.8-9: a strategy with `cplinu = 0` leaves no channel in
/// coupling, so each channel with new exponents carries its `chbwcod`
/// (§5.4.3.24) and the rest of the frame stays aligned.
#[test]
fn coupling_switched_off_inside_a_frame_keeps_the_frame_aligned() {
    let f = frame_mid_switch(None);
    let side = side_info(&f);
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
    assert_eq!(side[2].chexpstr[..2], [1, 1]);
    assert_eq!(side[2].chbwcod[..2], [CHBWCOD as u8, CHBWCOD as u8]);
    assert_eq!(side[4].cplbegf, CPLBEGF as u8);
    assert_eq!(side[4].cplendf, CPLENDF as u8);
    assert!(side[4].cplleake && side[4].rematstr);
    assert_eq!(side[4].rematflg_count as usize, REMAT_BANDS_COUPLED);

    let (unc, cpl) = steady_levels();
    let levels = block_levels(&decode(&vec![f; 4]));
    // The first frame's first block rises from an empty overlap tail and
    // a block after a switch overlaps the other kind: judge the second
    // block of each run (1, 3 and 5), from the second frame on.
    for frame_levels in levels.as_chunks::<BLOCKS>().0.iter().skip(1) {
        for (blk, want) in [(1, cpl), (3, unc), (5, cpl)] {
            for ch in 0..2 {
                let got = frame_levels[blk][ch];
                assert!(
                    (got - want[ch]).abs() < 1.5,
                    "block {blk} ch {ch}: {got:.2} dB, expected {:.2} dB",
                    want[ch]
                );
            }
        }
    }
    // The two channels carry different exponents when uncoupled.
    assert!((unc[0] - unc[1] - 12.04).abs() < 1.0, "{unc:?}");
}

/// The same across a frame boundary: block 0 switches coupling off
/// after a frame that ended with it on.
#[test]
fn coupling_switched_off_in_block_zero_after_a_coupled_frame() {
    let (unc, _) = steady_levels();
    let frames = [
        frame_coupled(None),
        frame_uncoupled(None),
        frame_coupled(None),
        frame_uncoupled(None),
    ];
    let levels = block_levels(&decode(&frames));
    for f in [1, 3] {
        for blk in 1..BLOCKS {
            for ch in 0..2 {
                let got = levels[f * BLOCKS + blk][ch];
                assert!(
                    (got - unc[ch]).abs() < 1.5,
                    "frame {f} block {blk} ch {ch}: {got:.2} dB, expected {:.2} dB",
                    unc[ch]
                );
            }
        }
    }
}

/// §7.7.1.2: the `dynrng` gain applies to the block's audio — to every
/// transform coefficient of a channel, including those it takes from
/// the coupling channel. A stream whose only difference is a −12.04 dB
/// word decodes to exactly a quarter of the amplitude (the dither
/// sequence of two fresh decoders is the same).
#[test]
fn dynrng_scales_the_coupled_part_of_the_spectrum() {
    for build in [frame_coupled, frame_mid_switch, frame_uncoupled] {
        let plain = decode(&vec![build(None); 3]);
        let cut = decode(&vec![build(Some(0xC0)); 3]);
        let mut worst = 0f32;
        let mut peak = 0f32;
        for (p, c) in plain.iter().zip(&cut) {
            worst = worst.max((p * 0.25 - c).abs());
            peak = peak.max(p.abs());
        }
        assert!(peak > 0.01, "silent decode");
        assert!(
            worst < peak * 1e-5,
            "a -12 dB dynrng word is off by up to {worst} (peak {peak})"
        );
    }
}

fn ffmpeg_present() -> bool {
    Command::new("ffmpeg")
        .args(["-version"])
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

fn ffmpeg_decode(tag: &str, es: &[u8]) -> Option<Vec<f32>> {
    let inp = std::env::temp_dir().join(format!(
        "oxideav_ac3_cplswitch_{tag}_{}.ac3",
        std::process::id()
    ));
    std::fs::write(&inp, es).ok()?;
    let out = Command::new("ffmpeg")
        .args(["-hide_banner", "-loglevel", "error", "-f", "ac3", "-i"])
        .arg(&inp)
        .args(["-f", "f32le", "-acodec", "pcm_f32le", "-"])
        .output()
        .ok()?;
    let _ = std::fs::remove_file(&inp);
    if !out.status.success() {
        eprintln!(
            "ffmpeg decode failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        return None;
    }
    Some(
        out.stdout
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes(*b))
            .collect(),
    )
}

/// The black-box decoder accepts the hand-built frames and reproduces
/// the same level in every block: coupling switched within and between
/// frames, with and without a gain word.
#[test]
fn switching_stream_levels_match_ffmpeg() {
    if !ffmpeg_present() {
        eprintln!("ffmpeg not found: comparison skipped");
        return;
    }
    let frames = [
        frame_mid_switch(None),
        frame_mid_switch(Some(0xC0)),
        frame_uncoupled(None),
        frame_coupled(Some(0xC0)),
        frame_uncoupled(Some(0xC0)),
        frame_coupled(None),
        frame_mid_switch(Some(0x20)),
        frame_uncoupled(None),
    ];
    let ours = decode(&frames);
    let Some(theirs) = ffmpeg_decode("levels", &frames.concat()) else {
        panic!("ffmpeg rejected the hand-built stream");
    };
    assert_eq!(theirs.len(), ours.len(), "decoded length differs");
    let a = block_levels(&ours);
    let b = block_levels(&theirs);
    let mut worst = 0f64;
    for (i, (x, y)) in a.iter().zip(&b).enumerate() {
        // Blocks that overlap two different spectra (a switch, a new
        // gain word, the stream start) are noise bursts of mixed level;
        // the remaining blocks are stationary.
        let blk = i % BLOCKS;
        if blk.is_multiple_of(2) {
            continue;
        }
        for ch in 0..2 {
            let d = (x[ch] - y[ch]).abs();
            worst = worst.max(d);
            assert!(
                d < 2.5,
                "frame {} block {blk} ch {ch}: {:.2} dB here, {:.2} dB from ffmpeg",
                i / BLOCKS,
                x[ch],
                y[ch]
            );
        }
    }
    eprintln!("worst per-block level difference vs ffmpeg: {worst:.2} dB");
}

/// Signal-to-difference ratio in dB of two decodes, whole stream.
fn snr_db(reference: &[f32], test: &[f32]) -> f64 {
    let (mut sig, mut err) = (0f64, 0f64);
    for (r, t) in reference.iter().zip(test) {
        sig += f64::from(*r) * f64::from(*r);
        err += (f64::from(*r) - f64::from(*t)).powi(2);
    }
    10.0 * (sig / err.max(1e-30)).log10()
}

/// Strategy patterns of the coded stream: on and off inside a frame in
/// both directions, and across each frame boundary.
fn coded_stream() -> Vec<Vec<u8>> {
    let cfg = Cfg {
        acmod: 2,
        coded: true,
    };
    let on = strat(true);
    let off = strat(false);
    let flat = Blk {
        no_phase: true,
        ..on
    };
    let with = |mut b: Blk, word: u8| {
        b.dynrng = Some(word);
        b
    };
    [
        [on, REUSE, off, REUSE, on, REUSE],
        [off, REUSE, REUSE, on, off, on],
        [with(on, 0xE0), REUSE, REUSE, REUSE, REUSE, REUSE],
        [off, REUSE, with(REUSE, 0xC0), REUSE, REUSE, REUSE],
        [on, off, on, with(off, 0x10), on, off],
        [off, off, off, on, on, on],
        // Phase flags in use, then a strategy without them (§5.4.3.10):
        // the flags of the earlier strategy no longer apply.
        [on, REUSE, flat, REUSE, on, flat],
    ]
    .map(|blocks| frame(blocks, cfg))
    .to_vec()
}

/// Frames with coded mantissas: after every switch the bit allocation
/// (and so the length of the block's mantissa field) follows from the
/// state the switch leaves, so each block's side information is found
/// where it was written, and every block carries signal.
#[test]
fn coded_frames_stay_aligned_through_every_switch() {
    let frames = coded_stream();
    let expected: [[Option<bool>; BLOCKS]; 7] = {
        let (y, n, r) = (Some(true), Some(false), None);
        [
            [y, r, n, r, y, r],
            [n, r, r, y, n, y],
            [y, r, r, r, r, r],
            [n, r, r, r, r, r],
            [y, n, y, n, y, n],
            [n, n, n, y, y, y],
            [y, r, y, r, y, y],
        ]
    };
    assert_eq!(frames.len(), expected.len());
    for (i, (f, want)) in frames.iter().zip(expected).enumerate() {
        let side = side_info(f);
        for (blk, s) in side.iter().enumerate() {
            assert_eq!(s.cplstre, want[blk].is_some(), "block {blk} cplstre");
            if let Some(on) = want[blk] {
                assert_eq!(s.cplinu, on, "block {blk} cplinu");
                assert_eq!(s.chexpstr[..2], [1, 1]);
                assert_eq!(s.cplexpstr, u8::from(on));
                assert!(s.rematstr);
                let chbwcod = if on { 0 } else { CHBWCOD as u8 };
                assert_eq!(s.chbwcod[..2], [chbwcod; 2], "block {blk} chbwcod");
                assert_eq!(s.cplleake, on);
            } else {
                assert_eq!(s.chexpstr[..2], [0, 0]);
                assert!(!s.rematstr && !s.cplleake);
            }
            let flat = i == 6 && matches!(blk, 2 | 5);
            assert_eq!(s.phsflginu, want[blk] == Some(true) && !flat);
            assert_eq!(s.baie, blk == 0);
            assert_eq!(s.snroffste, want[blk].is_some());
            assert!(!s.skiple && !s.deltbaie && !s.blksw[0] && !s.dithflag[0]);
        }
    }
    let levels = block_levels(&decode(&frames));
    for (i, l) in levels.iter().enumerate() {
        for (ch, level) in l.iter().enumerate() {
            assert!(
                (-70.0..-6.0).contains(level),
                "block {i} ch {ch} at {level:.1} dB"
            );
        }
    }
}

/// The coded stream has no dither, so the black-box decoder's PCM is
/// the same signal sample for sample.
#[test]
fn coded_switching_stream_matches_ffmpeg() {
    if !ffmpeg_present() {
        eprintln!("ffmpeg not found: comparison skipped");
        return;
    }
    let frames = coded_stream();
    let ours = decode(&frames);
    let Some(theirs) = ffmpeg_decode("coded", &frames.concat()) else {
        panic!("ffmpeg rejected the hand-built stream");
    };
    assert_eq!(theirs.len(), ours.len(), "decoded length differs");
    let peak = theirs.iter().fold(0f32, |m, v| m.max(v.abs()));
    let snr = snr_db(&theirs, &ours);
    eprintln!("coded switching stream vs ffmpeg: {snr:.1} dB (peak {peak:.3})");
    assert!(peak > 0.05, "reference decode is silent");
    assert!(snr > 90.0, "decode differs from ffmpeg: {snr:.1} dB");
}

/// 1+1 mode (§7.7.1.2): `dynrng` is Ch1's gain word and `dynrng2` is
/// Ch2's. A block that sends only `dynrng` leaves Ch2 at the gain of
/// its last `dynrng2`.
#[test]
fn dual_mono_dynrng_leaves_the_second_channel_gain_alone() {
    let cfg = Cfg {
        acmod: 0,
        coded: false,
    };
    let plain = [strat(false), REUSE, REUSE, REUSE, REUSE, REUSE];
    let mut words = plain;
    words[0].dynrng2 = Some(0xC0); // Ch2: -12.04 dB from block 0
    words[2].dynrng = Some(0xE0); // Ch1: -6.02 dB from block 2
    let reference = decode(&vec![frame(plain, cfg); 2]);
    let gained = decode(&vec![frame(words, cfg); 2]);
    // Block 3 onwards of the first frame overlaps only blocks that
    // carry the final gains; the second frame's block 0 resets Ch1.
    let span = 3 * BLOCK * 2..BLOCKS * BLOCK * 2;
    let peak = reference[span.clone()]
        .iter()
        .fold(0f32, |m, v| m.max(v.abs()));
    assert!(peak > 0.01, "silent decode");
    for (i, (r, g)) in reference[span.clone()]
        .as_chunks::<2>()
        .0
        .iter()
        .zip(gained[span].as_chunks::<2>().0)
        .enumerate()
    {
        assert!(
            (r[0] * 0.5 - g[0]).abs() < peak * 1e-5,
            "Ch1 sample {i}: {} for {}",
            g[0],
            r[0]
        );
        assert!(
            (r[1] * 0.25 - g[1]).abs() < peak * 1e-5,
            "Ch2 sample {i}: {} for {}",
            g[1],
            r[1]
        );
    }
}

/// The black-box decoder agrees on the level of both 1+1 channels
/// under separate gain words.
#[test]
fn dual_mono_gain_words_match_ffmpeg() {
    if !ffmpeg_present() {
        eprintln!("ffmpeg not found: comparison skipped");
        return;
    }
    let cfg = Cfg {
        acmod: 0,
        coded: false,
    };
    let mut words = [strat(false), REUSE, REUSE, REUSE, REUSE, REUSE];
    words[0].dynrng2 = Some(0xC0);
    words[2].dynrng = Some(0xE0);
    let frames = vec![frame(words, cfg); 4];
    let ours = block_levels(&decode(&frames));
    let Some(theirs) = ffmpeg_decode("dualmono", &frames.concat()) else {
        panic!("ffmpeg rejected the hand-built stream");
    };
    let theirs = block_levels(&theirs);
    assert_eq!(ours.len(), theirs.len());
    for (i, (x, y)) in ours.iter().zip(&theirs).enumerate() {
        if matches!(i % BLOCKS, 0 | 2) {
            continue; // overlaps two gains
        }
        for ch in 0..2 {
            assert!(
                (x[ch] - y[ch]).abs() < 2.5,
                "block {i} ch {ch}: {:.2} dB here, {:.2} dB from ffmpeg",
                x[ch],
                y[ch]
            );
        }
    }
}

/// §5.4.3.10: a strategy with `phsflginu = 0` has no phase flags; those
/// an earlier strategy sent are not applied to it. Two frames that end
/// on the same flagless strategy, one after a strategy with flags and
/// one without, carry the same coded data from there on and decode to
/// the same signal.
#[test]
fn phase_flags_stop_with_a_strategy_that_does_not_use_them() {
    let cfg = Cfg {
        acmod: 2,
        coded: true,
    };
    let flagged = strat(true);
    let flat = Blk {
        no_phase: true,
        ..flagged
    };
    let after_flags = decode(&[frame([flagged, REUSE, flat, REUSE, REUSE, REUSE], cfg)]);
    let never_flags = decode(&[frame([flat, REUSE, flat, REUSE, REUSE, REUSE], cfg)]);
    // Blocks 0-1 differ (the flags); block 2 overlaps them.
    let head = 2 * BLOCK * 2;
    let span = 3 * BLOCK * 2..BLOCKS * BLOCK * 2;
    assert!(
        snr_db(&never_flags[..head], &after_flags[..head]) < 20.0,
        "the phase flags changed nothing"
    );
    let snr = snr_db(&never_flags[span.clone()], &after_flags[span]);
    assert!(snr > 100.0, "stale phase flags applied: {snr:.1} dB");
}

/// The blocks of a syncframe are not delimited, so a block that fails
/// to parse takes the rest of the frame with it: nothing after it is
/// decoded from a position that is no longer known. Block 2 carries a
/// `chbwcod` above 60 (§5.4.3.24); it plays out the overlap tail of
/// block 1 and the frame is silent from block 3 on.
#[test]
fn nothing_is_decoded_after_a_block_that_fails_to_parse() {
    let cfg = Cfg {
        acmod: 2,
        coded: true,
    };
    let (on, off) = (strat(true), strat(false));
    let broken = Blk {
        bad_chbwcod: true,
        ..off
    };
    let bad = frame([on, REUSE, broken, on, off, on], cfg);
    let side = side_info(&bad);
    assert!(side[0].cplstre && side[0].cplinu);
    assert_eq!(side[2], audblk::AudBlkSideInfo::default(), "block 2 parsed");
    let pcm = decode(&[bad]);
    let block = |k: usize| &pcm[k * BLOCK * 2..(k + 1) * BLOCK * 2];
    assert!(peak_of(block(1)) > 0.01, "block 1 is silent");
    assert!(peak_of(block(2)) > 0.001, "block 2 lacks the overlap tail");
    for k in 3..BLOCKS {
        assert_eq!(peak_of(block(k)), 0.0, "block {k} after the lost block");
    }
}

fn peak_of(x: &[f32]) -> f32 {
    x.iter().fold(0f32, |m, v| m.max(v.abs()))
}
