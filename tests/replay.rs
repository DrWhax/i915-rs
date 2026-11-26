//! Replays a batch captured from iHD (tools/ihd-dump) through our DRM layer
//! and checks the decoded picture. Run with `--features replay`.
#![cfg(feature = "replay")]

use i915_vdec::drm::{Access, Bo, Device, Engine};
use std::fs;

const EXEC_OBJECT_WRITE: u64 = 1 << 2;

fn field(line: &str, key: &str) -> u64 {
    let v = line.split_whitespace().find_map(|t| t.strip_prefix(key)).expect(key);
    match v.strip_prefix("0x") {
        Some(hex) => u64::from_str_radix(hex, 16).unwrap(),
        None => v.parse().unwrap(),
    }
}

/// Reads the visible part of a Y-tiled NV12 surface.
/// A Y tile is 4 KiB: 128 bytes wide, 32 rows, stored as 16-byte-wide columns.
fn detile_nv12(surface: &[u8], pitch: usize, aligned_height: usize, w: usize, h: usize) -> Vec<u8> {
    let px = |x: usize, y: usize| {
        let tile = (y / 32) * (pitch / 128) + x / 128;
        let (tx, ty) = (x % 128, y % 32);
        surface[tile * 4096 + (tx / 16) * 512 + ty * 16 + tx % 16]
    };
    let luma = (0..h).flat_map(|y| (0..w).map(move |x| (x, y)));
    let chroma = (0..h / 2).flat_map(|y| (0..w).map(move |x| (x, aligned_height + y)));
    luma.chain(chroma).map(|(x, y)| px(x, y)).collect()
}

/// Recreates every buffer of capture `dir`, submits its batch and returns
/// the contents of buffer `target` afterwards.
fn replay(dir: &str, target: usize) -> Vec<u8> {
    replay_on(Engine::Video, dir, target)
}

fn replay_on(engine: Engine, dir: &str, target: usize) -> Vec<u8> {
    let meta = fs::read_to_string(format!("{dir}/0001.txt")).unwrap();
    let mut lines = meta.lines();
    let batch_len = field(lines.next().unwrap(), "batch_len=") as u32;

    let dev = Device::open(i915_vdec::test_device()).unwrap();
    let ctx = dev.create_context().unwrap();

    let mut bos: Vec<(Bo, bool)> = Vec::new();
    for (i, line) in lines.enumerate() {
        let bo = dev.create_bo_at(field(line, "size="), field(line, "addr=")).unwrap();
        // Buffers that were all zeros when captured are not stored.
        match fs::read(format!("{dir}/0001.pre.{i}")) {
            Ok(pre) => bo.map().unwrap().write(0, &pre).unwrap(),
            Err(_) => bo.map().unwrap().write(0, &vec![0u8; bo.size() as usize]).unwrap(),
        }
        bos.push((bo, field(line, "flags=") & EXEC_OBJECT_WRITE != 0));
    }
    let (batch, _) = bos.pop().unwrap(); // iHD puts the batch last
    let others: Vec<Access> =
        bos.iter().map(|(bo, w)| if *w { Access::Write(bo) } else { Access::Read(bo) }).collect();
    ctx.exec(engine, &batch, batch_len, &others).unwrap();

    let bo = &bos[target].0;
    assert!(bo.wait(5_000_000_000).unwrap(), "decode timed out");
    let mut surface = vec![0u8; bo.size() as usize];
    bo.map().unwrap().read(0, &mut surface).unwrap();
    surface
}

#[test]
fn replay_ihd_h264_intra_frame() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/captures/i1");
    let surface = replay(dir, 3); // post-deblocking destination in MFX_PIPE_BUF_ADDR_STATE
    assert!(surface.iter().any(|&b| b != 0), "surface untouched: batch did not decode");
    assert!(surface == fs::read(format!("{dir}/0001.post.3")).unwrap(), "surface differs from iHD's");
    let sw = fs::read(format!("{dir}/i1.sw.yuv")).unwrap();
    assert!(detile_nv12(&surface, 384, 256, 320, 240) == sw, "picture differs from software decode");
}

#[test]
fn replay_ihd_av1_intra_frame() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/captures/av1i1");
    let surface = replay(dir, 34); // decoded picture in AVP_PIPE_BUF_ADDR_STATE
    assert!(surface.iter().any(|&b| b != 0), "surface untouched: batch did not decode");
    assert!(surface == fs::read(format!("{dir}/0001.post.34")).unwrap(), "surface differs from iHD's");
    let sw = fs::read(format!("{dir}/av1i1.sw.yuv")).unwrap();
    assert!(detile_nv12(&surface, 384, 256, 320, 240) == sw, "picture differs from software decode");
}

/// A job for the video enhancement engine as iHD submits it: a decoded
/// 320x240 picture goes through VEBOX into the scaler and format converter
/// and comes out as BGRA of the same size.
#[test]
fn replay_ihd_format_conversion() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/captures/sfc1");
    if !Device::open(i915_vdec::test_device()).unwrap().is_i915() {
        return; // fixed addresses need the i915 backend
    }
    let surface = replay_on(Engine::Enhance, dir, 2); // the output surface in SFC_STATE
    assert!(surface.iter().any(|&b| b != 0), "surface untouched: the job did not run");
    assert!(surface == fs::read(format!("{dir}/0001.post.2")).unwrap(), "output differs from iHD's");
    let expected = fs::read(format!("{dir}/sfc1.bgra")).unwrap();
    // The converter writes a plain (linear) surface: rows of 320 pixels, no tiling.
    assert!(surface[..expected.len()] == expected[..], "picture differs from what ffmpeg got from iHD");
}
