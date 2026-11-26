//! The scaler and format converter, against what iHD produced for the same
//! picture (captures/sfc1; see tools/ihd-dump).

use i915_vdec::batch::Batch;
use i915_vdec::drm::{Bo, Device};
use i915_vdec::sfc::{self, Output, Scratch, Target};
use i915_vdec::surface::Nv12Layout;
use std::fs;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures/sfc1");

/// The decoded 320x240 picture of the capture, Y-tiled as the decoder left it.
fn source(dev: &Device) -> (Bo, Nv12Layout) {
    let layout = Nv12Layout::new(320, 240);
    let tiled = fs::read(format!("{DIR}/0001.pre.6")).unwrap();
    let bo = dev.create_bo(layout.size()).unwrap();
    bo.map().unwrap().write(0, &tiled[..layout.size() as usize]).unwrap();
    (bo, layout)
}

/// Converts the capture's picture and returns the output picture: BGRA rows,
/// or NV12 (which the converter writes Y-tiled, like the decoder).
fn convert(width: u32, height: u32, bgra: bool) -> Option<Vec<u8>> {
    let dev = Device::open(i915_vdec::test_device()).unwrap();
    if dev.is_native() {
        return None; // the userspace driver runs the video engine only
    }
    let ctx = dev.create_context().unwrap();
    let (picture, layout) = source(&dev);
    let scratch = Scratch::new(&dev, &layout, height).unwrap();
    if bgra {
        let pitch = (width * 4).next_multiple_of(64);
        let buffer = dev.create_bo(pitch as u64 * height as u64).unwrap();
        buffer.map().unwrap().write(0, &vec![0xaa; (pitch * height) as usize]).unwrap();
        let target = Target { buffer: &buffer, width, height, pitch, output: Output::Bgra, tiled: false };
        sfc::convert(&dev, &ctx, &picture, &layout, (320, 240), &target, &scratch).unwrap();
        let mut surface = vec![0u8; (pitch * height) as usize];
        buffer.map().unwrap().read(0, &mut surface).unwrap();
        // Drop the padding at the end of each row.
        Some(surface.chunks(pitch as usize).flat_map(|row| row[..(width * 4) as usize].to_vec()).collect())
    } else {
        let out = Nv12Layout::new(width, height);
        let buffer = dev.create_bo(out.size()).unwrap();
        buffer.map().unwrap().write(0, &vec![0xaa; out.size() as usize]).unwrap();
        let output = Output::Nv12 { chroma_row: out.aligned_height };
        let target = Target { buffer: &buffer, width, height, pitch: out.pitch, output, tiled: true };
        sfc::convert(&dev, &ctx, &picture, &layout, (320, 240), &target, &scratch).unwrap();
        let mut surface = vec![0u8; out.size() as usize];
        buffer.map().unwrap().read(0, &mut surface).unwrap();
        out.read_nv12(&surface, [0; 4], 1)
    }
}

#[test]
fn bgra_same_size_matches_ihd() {
    let Some(ours) = convert(320, 240, true) else { return };
    assert!(ours == fs::read(format!("{DIR}/sfc1.bgra")).unwrap(), "differs from iHD's picture");
}

#[test]
fn bgra_upscaled_matches_ihd() {
    let Some(ours) = convert(500, 300, true) else { return };
    assert!(ours == fs::read(format!("{DIR}/500x300.bgra")).unwrap(), "differs from iHD's picture");
}

#[test]
fn nv12_upscaled_matches_ihd() {
    let Some(ours) = convert(640, 480, false) else { return };
    assert!(ours == fs::read(format!("{DIR}/640x480.nv12")).unwrap(), "differs from iHD's picture");
}

/// At the same size and format, luma comes through untouched. Chroma does
/// not: the converter always resamples it (up to full resolution and back),
/// so it is close to the original but not equal.
#[test]
fn nv12_same_size_keeps_luma_exactly() {
    let Some(ours) = convert(320, 240, false) else { return };
    let (_, layout) = source(&Device::open(i915_vdec::test_device()).unwrap());
    let tiled = fs::read(format!("{DIR}/0001.pre.6")).unwrap();
    let expected = layout.read_nv12(&tiled, [0; 4], 1).unwrap();
    let luma = 320 * 240;
    assert!(ours[..luma] == expected[..luma], "luma changed on its way through the converter");
    let error: u64 = ours[luma..].iter().zip(&expected[luma..]).map(|(a, b)| a.abs_diff(*b) as u64).sum();
    let mean = error as f64 / (luma / 2) as f64;
    assert!(mean < 2.0, "mean chroma error {mean:.2}");
}

#[test]
fn downscaling_gives_a_plausible_picture() {
    let Some(ours) = convert(160, 120, false) else { return };
    // Half size: each output sample should be near the mean of the 2x2 inputs.
    let (_, layout) = source(&Device::open(i915_vdec::test_device()).unwrap());
    let full = layout.read_nv12(&fs::read(format!("{DIR}/0001.pre.6")).unwrap(), [0; 4], 1).unwrap();
    let mut error = 0u64;
    for y in 0..120usize {
        for x in 0..160usize {
            let mean: u32 = [(0, 0), (1, 0), (0, 1), (1, 1)].iter().map(|&(dx, dy)| full[(2 * y + dy) * 320 + 2 * x + dx] as u32).sum::<u32>() / 4;
            error += (ours[y * 160 + x] as i64 - mean as i64).unsigned_abs();
        }
    }
    let mean_error = error as f64 / (160.0 * 120.0);
    assert!(mean_error < 6.0, "mean luma error {mean_error:.2} against a box filter");
}

/// The generated commands are iHD's, word for word, apart from addresses.
#[test]
fn commands_match_ihd() {
    let dev = Device::open(i915_vdec::test_device()).unwrap();
    if dev.is_native() {
        return;
    }
    let (picture, layout) = source(&dev);
    let buffer = dev.create_bo(1280 * 240).unwrap();
    let target = Target { buffer: &buffer, width: 320, height: 240, pitch: 1280, output: Output::Bgra, tiled: false };
    let scratch = Scratch::new(&dev, &layout, 240).unwrap();
    let mut batch = Batch::new();
    sfc::build(&mut batch, &picture, &layout, (320, 240), &target, &scratch).unwrap();

    let captured: Vec<u32> = fs::read(format!("{DIR}/0001.pre.10"))
        .unwrap()
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_le_bytes(*c))
        .collect();
    // iHD's batch from its first flush up to the status writes that end it.
    let theirs = &captured[6..339];
    // Its flush is padded by one empty word; ours is not.
    let theirs: Vec<u32> = theirs[..4].iter().chain(&theirs[5..]).copied().collect();
    let ours = &batch.words()[..theirs.len()];
    // Words that hold addresses (low and high halves), by position.
    let state = 4;
    let sfc_state = state + 19 + 9 + 2;
    let run = sfc_state + 50 + 4 + 129 + 65 + 24 + 2;
    let mut addresses: Vec<usize> = (state + 2..state + 12).chain(state + 14..state + 16).collect();
    addresses.extend([17, 18, 20, 21, 23, 24].map(|i| sfc_state + i));
    addresses.extend([2, 3, 16, 17, 20, 21].map(|i| run + i));
    for (i, (a, b)) in ours.iter().zip(&theirs).enumerate() {
        if let Some(position) = addresses.iter().position(|&at| at == i) {
            // Low halves carry attribute bits below the page offset, which
            // still have to agree; high halves are all address.
            if position % 2 == 0 {
                assert_eq!(a & 0xfff, b & 0xfff, "attribute bits of address word {i}");
            }
        } else {
            assert_eq!(a, b, "word {i}: ours {a:#010x}, iHD {b:#010x}");
        }
    }
}

