//! Encodes raw NV12 frames to an H.264 stream on the hardware encoder.
//! Usage: encode WIDTH HEIGHT QP INPUT.nv12 OUTPUT.h264 [KEYINT] [RENDER_NODE]

use i915_vdec::drm::Device;
use i915_vdec::h264enc::H264Encoder;
use std::io::Write;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 6 {
        eprintln!("usage: encode WIDTH HEIGHT QP INPUT.nv12 OUTPUT.h264 [KEYINT] [RENDER_NODE]");
        std::process::exit(2);
    }
    let (width, height, qp): (u32, u32, u32) = (args[1].parse()?, args[2].parse()?, args[3].parse()?);
    let keyint: u32 = args.get(6).map_or(Ok(30), |s| s.parse())?;
    let default = i915_vdec::test_device();
    let node = args.get(7).map_or(default.as_str(), String::as_str);
    let input = std::fs::read(&args[4])?;
    let mut encoder = H264Encoder::new(Device::open(node)?, width, height, qp, keyint, (30, 1))?;
    let mut out = std::io::BufWriter::new(std::fs::File::create(&args[5])?);
    let frame_bytes = (width * height * 3 / 2) as usize;
    let started = std::time::Instant::now();
    let mut frames = 0;
    let mut pending = None;
    for frame in input.chunks_exact(frame_bytes) {
        let next = encoder.submit(frame)?;
        if let Some(prev) = pending.replace(next) {
            out.write_all(&encoder.finish(prev)?)?;
        }
        frames += 1;
    }
    if let Some(last) = pending {
        out.write_all(&encoder.finish(last)?)?;
    }
    out.flush()?;
    eprintln!("{frames} frames, {:.1} fps", frames as f64 / started.elapsed().as_secs_f64());
    Ok(())
}
