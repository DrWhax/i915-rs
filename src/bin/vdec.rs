//! Sandboxed decoder: an H.264 Annex B stream or an AV1 stream (IVF or bare
//! OBUs) on stdin, raw NV12 on stdout.
//!
//! Usage: vdec [--device /dev/dri/renderD128] [--no-sandbox] < in > out.yuv

use i915_vdec::av1dec::Av1Decoder;
use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use i915_vdec::sandbox;
use std::io::{Read, Write};

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut device = String::from("/dev/dri/renderD128");
    let mut sandboxed = true;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--device" => device = args.next().ok_or("--device needs a path")?,
            "--no-sandbox" => sandboxed = false,
            _ => return Err(format!("unknown argument {arg}").into()),
        }
    }

    // Everything that needs the filesystem happens before the first input byte is read.
    let dev = Device::open(&device)?;
    let mut h264 = Decoder::new(dev.clone())?;
    let mut av1 = Av1Decoder::new(dev.clone())?;
    if sandboxed {
        sandbox::enter(&dev)?;
    }

    let mut stream = Vec::new();
    std::io::stdin().lock().read_to_end(&mut stream)?;
    // H.264 Annex B streams begin with a start code; anything else is taken as AV1.
    let is_h264 = stream.starts_with(&[0, 0, 1]) || stream.starts_with(&[0, 0, 0, 1]);
    let frames = if is_h264 { h264.decode(&stream)? } else { av1.decode(&stream)? };
    let mut out = std::io::stdout().lock();
    for f in &frames {
        out.write_all(&f.nv12)?;
    }
    out.flush()?;
    if let Some(f) = frames.first() {
        eprintln!("{} frames, {}x{}", frames.len(), f.width, f.height);
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
