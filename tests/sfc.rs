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

/// Builds a synthetic 10-bit P010 test pattern (gradient in Y, U, V) in a Y-tiled BO.
fn p010_source(dev: &Device, w: u32, h: u32) -> (Bo, Nv12Layout, Vec<u8>) {
    let mut plain = vec![0u8; (w * 2 * h * 3 / 2) as usize];
    // Luma: 10-bit values in high 10 bits of u16 LE (64..940 << 6).
    for y in 0..h {
        for x in 0..w {
            let v10 = 64 + ((x * 700 / w) + (y * 170 / h)).min(876);
            let sample = (v10 as u16) << 6;
            let off = ((y * w + x) * 2) as usize;
            plain[off..off + 2].copy_from_slice(&sample.to_le_bytes());
        }
    }
    let chroma_base = (w * h * 2) as usize;
    for y in 0..h / 2 {
        for x in 0..w / 2 {
            let u10 = 128 + (x * 768 / (w / 2)).min(768);
            let v10 = 128 + (y * 768 / (h / 2)).min(768);
            let off = chroma_base + ((y * w + x * 2) * 2) as usize;
            plain[off..off + 2].copy_from_slice(&((u10 as u16) << 6).to_le_bytes());
            plain[off + 2..off + 4].copy_from_slice(&((v10 as u16) << 6).to_le_bytes());
        }
    }
    let layout = Nv12Layout::new(w * 2, h);
    let bo = dev.create_bo(layout.size()).unwrap();
    let mut map = bo.map().unwrap();
    let ok = layout
        .tile_p010(w, h, &plain, |op| match op {
            i915_vdec::surface::TileWrite::Gather(band, src) => map.gather(band, src),
            i915_vdec::surface::TileWrite::Raw(off, bytes) => map.write(off, bytes),
        })
        .unwrap();
    assert!(ok);
    drop(map);
    (bo, layout, plain)
}

#[test]
fn p010_to_p010_same_size_and_scaled() {
    let dev = Device::open(i915_vdec::test_device()).unwrap();
    if dev.is_native() {
        return;
    }
    let ctx = dev.create_context().unwrap();
    let (src, layout, plain) = p010_source(&dev, 320, 240);

    // 1:1 P010 -> P010 preserves 10-bit luma and chroma accurately.
    {
        let out_layout = Nv12Layout::new(320 * 2, 240);
        let dst = dev.create_bo(out_layout.size()).unwrap();
        dst.map().unwrap().write(0, &vec![0xaa; out_layout.size() as usize]).unwrap();
        let scratch = Scratch::new(&dev, &layout, 240).unwrap();
        let target = Target {
            buffer: &dst,
            width: 320,
            height: 240,
            pitch: out_layout.pitch,
            output: Output::P010 { chroma_row: out_layout.aligned_height },
            tiled: true,
        };
        sfc::convert_with_format(&dev, &ctx, &src, &layout, sfc::InputFormat::P010, (320, 240), &target, &scratch).unwrap();
        let mut raw = vec![0u8; out_layout.size() as usize];
        dst.map().unwrap().read(0, &mut raw).unwrap();
        let got = out_layout.read_nv12(&raw, [0; 4], 2).unwrap();
        assert_eq!(got.len(), plain.len());
        let mut luma_err = 0u64;
        for (a, b) in got[..320 * 240 * 2].chunks_exact(2).zip(plain[..320 * 240 * 2].chunks_exact(2)) {
            let va = u16::from_le_bytes([a[0], a[1]]) >> 6;
            let vb = u16::from_le_bytes([b[0], b[1]]) >> 6;
            luma_err += va.abs_diff(vb) as u64;
        }
        let mean = luma_err as f64 / (320.0 * 240.0);
        assert!(mean < 2.0, "P010->P010 1:1 mean 10-bit luma error {mean:.2}");
    }

    // 2x upscale P010 -> P010 (320x240 -> 640x480).
    {
        let out_layout = Nv12Layout::new(640 * 2, 480);
        let dst = dev.create_bo(out_layout.size()).unwrap();
        dst.map().unwrap().write(0, &vec![0xaa; out_layout.size() as usize]).unwrap();
        let scratch = Scratch::new(&dev, &layout, 480).unwrap();
        let target = Target {
            buffer: &dst,
            width: 640,
            height: 480,
            pitch: out_layout.pitch,
            output: Output::P010 { chroma_row: out_layout.aligned_height },
            tiled: true,
        };
        sfc::convert_with_format(&dev, &ctx, &src, &layout, sfc::InputFormat::P010, (320, 240), &target, &scratch).unwrap();
        let mut raw = vec![0u8; out_layout.size() as usize];
        dst.map().unwrap().read(0, &mut raw).unwrap();
        let got = out_layout.read_nv12(&raw, [0; 4], 2).unwrap();
        let mut err = 0u64;
        for y in 0..240usize {
            for x in 0..320usize {
                let off_s = (y * 320 + x) * 2;
                let off_d = ((y * 2) * 640 + x * 2) * 2;
                let vs = u16::from_le_bytes([plain[off_s], plain[off_s + 1]]) >> 6;
                let vd = u16::from_le_bytes([got[off_d], got[off_d + 1]]) >> 6;
                err += vs.abs_diff(vd) as u64;
            }
        }
        let mean = err as f64 / (320.0 * 240.0);
        assert!(mean < 12.0, "P010->P010 2x upscale mean 10-bit luma error {mean:.2}");
    }
}

#[test]
fn p010_to_nv12_and_bgra_and_nv12_to_p010() {
    let dev = Device::open(i915_vdec::test_device()).unwrap();
    if dev.is_native() {
        return;
    }
    let ctx = dev.create_context().unwrap();
    let (src10, layout10, plain10) = p010_source(&dev, 320, 240);

    // P010 -> NV12 (320x240 -> 320x240).
    let out8 = Nv12Layout::new(320, 240);
    let dst8 = dev.create_bo(out8.size()).unwrap();
    let scratch10 = Scratch::new(&dev, &layout10, 240).unwrap();
    let target8 = Target {
        buffer: &dst8,
        width: 320,
        height: 240,
        pitch: out8.pitch,
        output: Output::Nv12 { chroma_row: out8.aligned_height },
        tiled: true,
    };
    sfc::convert_with_format(&dev, &ctx, &src10, &layout10, sfc::InputFormat::P010, (320, 240), &target8, &scratch10).unwrap();
    let mut raw8 = vec![0u8; out8.size() as usize];
    dst8.map().unwrap().read(0, &mut raw8).unwrap();
    let got8 = out8.read_nv12(&raw8, [0; 4], 1).unwrap();
    let mut err8 = 0u64;
    for (i, &g) in got8[..320 * 240].iter().enumerate() {
        let exp = (u16::from_le_bytes([plain10[i * 2], plain10[i * 2 + 1]]) >> 8) as u8;
        err8 += g.abs_diff(exp) as u64;
    }
    let mean8 = err8 as f64 / (320.0 * 240.0);
    assert!(mean8 < 2.0, "P010->NV12 mean 8-bit luma error {mean8:.2}");

    // P010 -> BGRA (320x240 -> 320x240).
    let pitch = (320 * 4u32).next_multiple_of(64);
    let dst_rgb = dev.create_bo(pitch as u64 * 240).unwrap();
    let target_rgb = Target { buffer: &dst_rgb, width: 320, height: 240, pitch, output: Output::Bgra, tiled: false };
    sfc::convert_with_format(&dev, &ctx, &src10, &layout10, sfc::InputFormat::P010, (320, 240), &target_rgb, &scratch10).unwrap();
    let mut rgb = vec![0u8; (pitch * 240) as usize];
    dst_rgb.map().unwrap().read(0, &mut rgb).unwrap();
    // Top-left has Y=64, U=128, V=128 (low R/B, greenish due to negative U/V);
    // bottom-right has Y=934, U=896, V=896 (high R/B, magenta due to positive U/V).
    let tl_b = rgb[0];
    let tl_r = rgb[2];
    let br_b = rgb[(239 * pitch + 319 * 4) as usize];
    let br_r = rgb[(239 * pitch + 319 * 4 + 2) as usize];
    assert!(tl_r < 20 && tl_b < 20 && br_r > 230 && br_b > 230, "P010->BGRA expected color gradient, got tl=({tl_r},{tl_b}) br=({br_r},{br_b})");

    // NV12 -> P010 (using the 8-bit surface we just generated -> back to 10-bit P010).
    let out10 = Nv12Layout::new(320 * 2, 240);
    let dst10 = dev.create_bo(out10.size()).unwrap();
    let scratch8 = Scratch::new(&dev, &out8, 240).unwrap();
    let target10 = Target {
        buffer: &dst10,
        width: 320,
        height: 240,
        pitch: out10.pitch,
        output: Output::P010 { chroma_row: out10.aligned_height },
        tiled: true,
    };
    sfc::convert_with_format(&dev, &ctx, &dst8, &out8, sfc::InputFormat::Nv12, (320, 240), &target10, &scratch8).unwrap();
    let mut raw10 = vec![0u8; out10.size() as usize];
    dst10.map().unwrap().read(0, &mut raw10).unwrap();
    let back10 = out10.read_nv12(&raw10, [0; 4], 2).unwrap();
    let mut err_back = 0u64;
    for (i, &g8) in got8[..320 * 240].iter().enumerate() {
        let v10 = u16::from_le_bytes([back10[i * 2], back10[i * 2 + 1]]) >> 6;
        err_back += v10.abs_diff((g8 as u16) << 2) as u64;
    }
    let mean_back = err_back as f64 / (320.0 * 240.0);
    assert!(mean_back < 6.0, "NV12->P010 mean 10-bit luma error {mean_back:.2}");
}

