//! Decodes the captured clips and checks (a) every frame against ffmpeg's
//! software decoder and (b) every batch against the one iHD submitted.

use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use std::fs;

const CAPTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");

fn words(bytes: &[u8]) -> Vec<u32> {
    bytes.as_chunks::<4>().0.iter().map(|c| u32::from_le_bytes(*c)).collect()
}

/// Splits a batch into commands and keeps the MFX ones, with buffer addresses
/// replaced by (order of first use, offset) so two drivers can be compared.
fn canonical(batch: &[u32], buffers: &[(u64, u64)]) -> Vec<Vec<u32>> {
    let mut seen: Vec<u64> = Vec::new();
    let mut out = Vec::new();
    let mut i = 0;
    while i < batch.len() {
        let d = batch[i];
        let len = match d >> 29 {
            0 if (d >> 23) & 0x3f < 0x10 => 1,
            0 => (d & 0x3f) as usize + 2,
            _ if d >> 24 == 0x68 => 1,
            _ => (d & 0xfff) as usize + 2,
        };
        if d == 0x0500_0000 || i + len > batch.len() {
            break;
        }
        let mut cmd = batch[i..i + len].to_vec();
        i += len;
        if d >> 29 != 3 || len == 1 {
            continue;
        }
        // Row stores are addresses only when they do not use the internal cache.
        let row_store = |at: usize| (cmd[at + 2] & 0x1000 == 0).then_some(at);
        let address_words: Vec<usize> = match d >> 16 {
            0x7002 => [1, 4].into_iter().chain(row_store(13)).chain(row_store(16)).chain((19..51).step_by(2)).collect(),
            0x7003 => vec![1, 4],
            0x7102 => (1..33).step_by(2).chain([34]).collect(),
            _ => vec![],
        };
        for at in address_words {
            let addr = cmd[at] as u64 | (cmd[at + 1] as u64) << 32;
            if addr == 0 {
                continue;
            }
            // The upper bound of the bitstream is one past its end, which may
            // be where the next buffer starts: match ends first for that word.
            let inside = |&&(base, size): &&(u64, u64)| addr >= base && addr < base + size;
            let at_end = |&&(base, size): &&(u64, u64)| addr == base + size;
            let is_bound = at == 4 && matches!(d >> 16, 0x7003 | 0x7183);
            let found = if is_bound {
                buffers.iter().find(at_end).or_else(|| buffers.iter().find(inside))
            } else {
                buffers.iter().find(inside).or_else(|| buffers.iter().find(at_end))
            };
            let &(base, _) = found
                .unwrap_or_else(|| panic!("address {addr:#x} is in no buffer"));
            let ordinal = seen.iter().position(|&b| b == base).unwrap_or_else(|| {
                seen.push(base);
                seen.len() - 1
            });
            cmd[at] = 0xb0b0_0000 | ordinal as u32;
            cmd[at + 1] = (addr - base) as u32;
        }
        if d >> 16 == 0x7103 && cmd[1] & 0xf == 2 {
            // cabac_init_idc is not coded for I slices; ffmpeg passes a stale value.
            cmd[3] &= !(3 << 24);
        }
        if d >> 16 == 0x7125 {
            // Picture IDs are surface numbers private to each driver; keep only which are in use.
            for w in &mut cmd[2..] {
                *w = (if *w & 0xffff == 0xffff { 0xffff } else { 0 }) | (if *w >> 16 == 0xffff { 0xffff_0000 } else { 0 });
            }
        }
        out.push(cmd);
    }
    out
}

fn captured_buffers(meta: &str) -> Vec<(u64, u64)> {
    let field = |line: &str, key: &str| -> u64 {
        let v = line.split_whitespace().find_map(|t| t.strip_prefix(key)).unwrap();
        v.strip_prefix("0x").map_or_else(|| v.parse().unwrap(), |h| u64::from_str_radix(h, 16).unwrap())
    };
    meta.lines().skip(1).map(|l| (field(l, "addr="), field(l, "size="))).collect()
}

fn check_clip(name: &str, frames: usize) {
    let dir = format!("{CAPTURES}/{name}");
    let stream = fs::read(format!("{dir}/{name}.h264")).unwrap();
    let mut decoder = Decoder::new(Device::open(i915_vdec::test_device()).unwrap()).unwrap();
    decoder.enable_trace();
    let decoded = decoder.decode(&stream).unwrap();
    if frames != 0 {
        assert_eq!(decoded.len(), frames, "{name}: frame count");
    }

    // Capture 0000 is a submission the kernel refused (EAGAIN); iHD retried it as 0001.
    for (k, trace) in decoder.take_trace().iter().enumerate() {
        let n = k + 1;
        let ihd = words(&fs::read(format!("{dir}/{n:04}.batch")).unwrap());
        let meta = fs::read_to_string(format!("{dir}/{n:04}.txt")).unwrap();
        let theirs = canonical(&ihd, &captured_buffers(&meta));
        let ours = canonical(&trace.words, &trace.buffers);
        for (c, (a, b)) in ours.iter().zip(&theirs).enumerate() {
            let diffs: Vec<String> = a
                .iter()
                .zip(b)
                .enumerate()
                .filter(|(_, (x, y))| x != y)
                .map(|(w, (x, y))| format!("word {w}: ours {x:#010x}, iHD {y:#010x}"))
                .collect();
            assert!(diffs.is_empty(), "{name} picture {n}, command {c} ({:#06x}): {}", a[0] >> 16, diffs.join("; "));
            assert_eq!(a.len(), b.len(), "{name} picture {n}, command {c}: length");
        }
        assert_eq!(ours.len(), theirs.len(), "{name} picture {n}: command count");
    }

    let reference = fs::read(format!("{dir}/{name}.sw.yuv")).unwrap();
    let ours: Vec<u8> = decoded.iter().flat_map(|f| f.nv12.iter().copied()).collect();
    let frame_len = decoded[0].nv12.len();
    for (k, (a, b)) in ours.chunks(frame_len).zip(reference.chunks(frame_len)).enumerate() {
        if a != b {
            let at = a.iter().zip(b).position(|(x, y)| x != y).unwrap();
            let n = a.iter().zip(b).filter(|(x, y)| x != y).count();
            panic!("{name}: output frame {k} differs from software decode ({n} bytes, first at {at})");
        }
    }
    assert_eq!(ours.len(), reference.len());
}

#[test]
fn p_frames() {
    check_clip("p5", 5);
}

#[test]
fn b_frames() {
    check_clip("b8", 8);
}

#[test]
fn multiple_slices() {
    check_clip("ms", 3);
}

#[test]
fn custom_scaling_matrices() {
    check_clip("cqm", 2);
}

#[test]
fn cavlc() {
    check_clip("cavlc", 3);
}

/// Checks a capture made with tools/capture.sh: `CLIP=name cargo test -- --ignored env_clip`.
#[test]
#[ignore]
fn env_clip() {
    let name = std::env::var("CLIP").expect("set CLIP");
    let frames = std::env::var("FRAMES").ok().map_or(0, |f| f.parse().unwrap());
    check_clip(&name, frames);
}

/// The picture size may change only at an IDR picture. A stream that swaps
/// in a larger sequence parameter set and carries on with predicted pictures
/// would have the hardware treat the small surfaces of the pictures before
/// as large ones, and read and write far past them. Those pictures must be
/// dropped, and everything before them must still come out right.
#[test]
fn larger_picture_without_idr_is_dropped() {
    let small = std::fs::read(format!("{CAPTURES}/b8/b8.h264")).unwrap();
    let reference = std::fs::read(format!("{CAPTURES}/b8/b8.sw.yuv")).unwrap();
    // 640x480 parameter sets and five P pictures, their IDR picture removed.
    let large = std::fs::read(format!("{CAPTURES}/geom/noidr.h264")).unwrap();
    let mut decoder = Decoder::new(Device::open(i915_vdec::test_device()).unwrap()).unwrap();
    let frames = decoder.decode(&[small, large].concat()).unwrap();
    let out: Vec<u8> = frames.iter().flat_map(|f| f.nv12.iter().copied()).collect();
    assert!(out == reference, "the pictures before the size change differ from software decode");
    assert!(decoder.dropped() >= 5, "only {} pictures were dropped", decoder.dropped());
}
