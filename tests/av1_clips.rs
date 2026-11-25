//! Decodes captured AV1 clips and checks (a) every frame against dav1d and
//! (b) every batch against the one iHD submitted.
//! Captures come from tools/capture.sh: `CLIP=name cargo test --test av1_clips -- --ignored`.

use i915_vdec::av1dec::Av1Decoder;
use i915_vdec::drm::Device;
use std::fs;

const CAPTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");

fn words(bytes: &[u8]) -> Vec<u32> {
    bytes.as_chunks::<4>().0.iter().map(|c| u32::from_le_bytes(*c)).collect()
}

/// Splits a batch into commands (stopping at MI_BATCH_BUFFER_END).
fn commands(batch: &[u32]) -> Vec<Vec<u32>> {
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
        out.push(batch[i..i + len].to_vec());
        i += len;
    }
    out
}

fn is_batch_start(cmd: &[u32]) -> bool {
    cmd[0] >> 29 == 0 && (cmd[0] >> 23) & 0x3f == 0x31
}

/// Keeps the AVP/VD commands and replaces buffer addresses by (order of first
/// use, offset) so two drivers can be compared.
fn canonical(cmds: Vec<Vec<u32>>, buffers: &[(u64, u64)]) -> Vec<Vec<u32>> {
    let mut seen: Vec<u64> = Vec::new();
    let mut out = Vec::new();
    for mut cmd in cmds {
        let d = cmd[0];
        if d >> 29 != 3 || cmd.len() == 1 {
            continue;
        }
        // Row stores are addresses only when they do not use the internal cache.
        let triples = |from: usize, to: usize| (from..=to).step_by(3);
        let address_words: Vec<usize> = match d >> 16 {
            0x7182 => (1..17)
                .step_by(2)
                .chain([18, 24, 27, 30, 33, 36])
                .chain((39..55).step_by(2))
                .chain([56])
                .chain(triples(62, 119).chain([128]).chain(triples(137, 164)).chain([176, 179]).filter(|&at| cmd[at + 2] & 0x1000 == 0))
                .collect(),
            0x7183 => vec![1, 4],
            _ => vec![],
        };
        if d >> 16 == 0x7195 {
            // "End of tile group": ffmpeg hands every tile over with the range
            // 0..=0, so iHD sets this on tile 0 only. We set it on the real last tile.
            cmd[4] &= !(1 << 28);
        }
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

/// iHD's commands for one frame. Its first-level batch jumps to a
/// second-level batch holding the picture state ahead of every tile; this
/// expands those jumps, and drops what precedes the first one (set-up, and
/// the dummy frame iHD decodes as a hardware workaround).
fn ihd_commands(dir: &str, n: usize) -> Vec<Vec<u32>> {
    let first = commands(&words(&fs::read(format!("{dir}/{n:04}.batch")).unwrap()));
    let second = commands(&words(&fs::read(format!("{dir}/{n:04}.batch2")).unwrap()));
    let jump = first.iter().position(|c| is_batch_start(c)).expect("no second-level batch");
    first.into_iter().skip(jump).flat_map(|c| if is_batch_start(&c) { second.clone() } else { vec![c] }).collect()
}

/// For the first AVP_PIPE_BUF_ADDR_STATE of each frame: for every buffer the
/// frame reads (references, CDF initialisation, segment map, collocated motion
/// vectors), the index of the earlier frame that last wrote that buffer, or
/// -1. Buffer addresses are stable for a buffer's lifetime, so this exposes
/// which frame's state each frame inherits, independently of address values.
fn provenance(frames: &[Vec<Vec<u32>>]) -> Vec<Vec<i64>> {
    use std::collections::HashMap;
    let mut last_writer: HashMap<u64, i64> = HashMap::new();
    let mut out = Vec::new();
    for (n, cmds) in frames.iter().enumerate() {
        let cmd = cmds.iter().find(|c| c[0] >> 16 == 0x7182).expect("no AVP_PIPE_BUF_ADDR_STATE");
        let addr = |at: usize| cmd[at] as u64 | (cmd[at + 1] as u64) << 32;
        // Slot 0 of the references and of the motion vector buffers is the
        // current frame itself, which says nothing about inheritance.
        let reads = (3..17).step_by(2).chain([27, 33]).chain((41..55).step_by(2));
        out.push(reads.map(|at| if addr(at) == 0 { -2 } else { *last_writer.get(&addr(at)).unwrap_or(&-1) }).collect());
        for at in [18, 30, 36, 56] {
            if addr(at) != 0 {
                last_writer.insert(addr(at), n as i64);
            }
        }
    }
    out
}

/// Drops the dummy frame at the head of our batch: everything up to and
/// including its VD_PIPELINE_FLUSH.
fn skip_dummy(cmds: Vec<Vec<u32>>) -> Vec<Vec<u32>> {
    let end = cmds.iter().position(|c| c[0] >> 16 == 0x7780).expect("no dummy frame");
    cmds.into_iter().skip(end + 1).collect()
}

fn check_clip(name: &str) {
    let dir = format!("{CAPTURES}/{name}");
    let clip = ["ivf", "obu"].iter().map(|e| format!("{dir}/{name}.{e}")).find(|p| fs::metadata(p).is_ok()).unwrap();
    let stream = fs::read(clip).unwrap();
    let mut decoder = Av1Decoder::new(Device::open(i915_vdec::test_device()).unwrap()).unwrap();
    decoder.enable_trace();
    let decoded = decoder.decode(&stream).unwrap();

    // Capture 0000 is a submission the kernel refused (EAGAIN); iHD retried it as 0001.
    let decoder_traces = decoder.take_trace();
    for (k, trace) in decoder_traces.iter().enumerate() {
        let n = k + 1;
        let meta = fs::read_to_string(format!("{dir}/{n:04}.txt")).unwrap();
        let theirs = canonical(ihd_commands(&dir, n), &captured_buffers(&meta));
        let ours = canonical(skip_dummy(commands(&trace.words)), &trace.buffers);
        for (c, (a, b)) in ours.iter().zip(&theirs).enumerate() {
            let diffs: Vec<String> = a
                .iter()
                .zip(b)
                .enumerate()
                .filter(|(_, (x, y))| x != y)
                .map(|(w, (x, y))| format!("word {w}: ours {x:#010x}, iHD {y:#010x}"))
                .collect();
            assert!(diffs.is_empty(), "{name} frame {n}, command {c} ({:#06x}): {}", a[0] >> 16, diffs.join("; "));
            assert_eq!(a.len(), b.len(), "{name} frame {n}, command {c}: length");
        }
        let kinds = |v: &[Vec<u32>]| v.iter().map(|c| format!("{:04x}", c[0] >> 16)).collect::<Vec<_>>().join(" ");
        assert_eq!(ours.len(), theirs.len(), "{name} frame {n}: command count\nours {}\niHD  {}", kinds(&ours), kinds(&theirs));
    }

    // Which earlier frame's buffers does each frame inherit from?
    let traces = decoder_traces;
    let ours = provenance(&traces.iter().map(|t| skip_dummy(commands(&t.words))).collect::<Vec<_>>());
    let theirs = provenance(&(1..=traces.len()).map(|n| ihd_commands(&dir, n)).collect::<Vec<_>>());
    for (n, (a, b)) in ours.iter().zip(&theirs).enumerate() {
        assert!(a == b, "{name} frame {}: buffers inherited from other frames differ\nours {a:?}\niHD  {b:?}", n + 1);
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
    assert_eq!(ours.len(), reference.len(), "{name}: output size");
}

#[test]
#[ignore]
fn env_clip() {
    check_clip(&std::env::var("CLIP").expect("set CLIP"));
}

#[test]
fn svt_av1_inter_frames() {
    check_clip("av1p8");
}

#[test]
fn libaom_inter_frames() {
    check_clip("aom12");
}
