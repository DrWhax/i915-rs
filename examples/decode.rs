//! Decodes an H.264 Annex B file or an AV1 file (IVF or bare OBUs) to raw NV12.
//! Usage: decode INPUT OUTPUT.yuv [RENDER_NODE]

use i915_vdec::av1dec::Av1Decoder;
use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use std::io::Write;

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args: Vec<String> = std::env::args().collect();
    // --i420 writes planar Y, U, V instead of NV12 (the layout dav1d's CLI writes).
    let planar = args.iter().any(|a| a == "--i420");
    args.retain(|a| a != "--i420");
    if args.len() < 3 {
        eprintln!("usage: decode [--i420] INPUT OUTPUT.yuv [RENDER_NODE]");
        std::process::exit(2);
    }
    let default = i915_vdec::test_device();
    let node = args.get(3).map_or(default.as_str(), String::as_str);
    let stream = std::fs::read(&args[1])?;
    let dev = Device::open(node)?;
    let frames = match i915_vdec::sniff(&stream) {
        i915_vdec::Format::H264 => Decoder::new(dev)?.decode(&stream)?,
        i915_vdec::Format::Hevc => i915_vdec::hevcstream::HevcStreamDecoder::new(dev)?.decode(&stream)?,
        i915_vdec::Format::Vp9Ivf => i915_vdec::vp9dec::Vp9Decoder::new(dev)?.decode(&stream)?,
        _ => Av1Decoder::new(dev)?.decode(&stream)?,
    };
    let mut out = std::io::BufWriter::new(std::fs::File::create(&args[2])?);
    if std::env::var_os("VDEC_SIZES").is_some() {
        // One line per run of equally sized frames.
        let mut runs: Vec<(u32, u32, usize, usize)> = Vec::new();
        for f in &frames {
            match runs.last_mut() {
                Some(r) if (r.0, r.1, r.2) == (f.width, f.height, f.nv12.len()) => r.3 += 1,
                _ => runs.push((f.width, f.height, f.nv12.len(), 1)),
            }
        }
        for (w, h, bytes, n) in runs {
            eprintln!("{n} frames of {w}x{h}, {bytes} bytes each");
        }
    }
    for f in &frames {
        if planar {
            out.write_all(&f.to_planar())?;
        } else {
            out.write_all(&f.nv12)?;
        }
    }
    out.flush()?;
    if let Some(f) = frames.first() {
        eprintln!("{} frames, {}x{}", frames.len(), f.width, f.height);
    }
    Ok(())
}
