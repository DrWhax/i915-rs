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
    let node = args.get(3).map_or("/dev/dri/renderD128", String::as_str);
    let stream = std::fs::read(&args[1])?;
    // H.264 Annex B streams begin with a start code; anything else is taken as AV1.
    let h264 = stream.starts_with(&[0, 0, 1]) || stream.starts_with(&[0, 0, 0, 1]);
    let dev = Device::open(node)?;
    let frames = if h264 { Decoder::new(dev)?.decode(&stream)? } else { Av1Decoder::new(dev)?.decode(&stream)? };
    let mut out = std::io::BufWriter::new(std::fs::File::create(&args[2])?);
    for f in &frames {
        if planar {
            // Planar files keep each sample's value in the low bits; P010 keeps it in the high bits.
            let wide = f.bit_depth > 8;
            let samples: Vec<u16> = if wide {
                f.nv12.as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes(*c) >> (16 - f.bit_depth)).collect()
            } else {
                f.nv12.iter().map(|&b| b as u16).collect()
            };
            let (luma, chroma) = samples.split_at((f.width * f.height) as usize);
            let planes = [luma.to_vec(), chroma.iter().step_by(2).copied().collect(), chroma.iter().skip(1).step_by(2).copied().collect()];
            for plane in planes {
                let bytes: Vec<u8> =
                    if wide { plane.iter().flat_map(|s| s.to_le_bytes()).collect() } else { plane.iter().map(|&s| s as u8).collect() };
                out.write_all(&bytes)?;
            }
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
