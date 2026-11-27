//! Sandboxed decoder: an H.264 Annex B stream or an AV1 stream (IVF or bare
//! OBUs) on stdin, raw NV12 (P010 for 10-bit AV1) on stdout. Input is decoded
//! as it arrives and frames are written as soon as they are due, so memory
//! use does not grow with the length of the stream.
//!
//! With --y4m the output is a YUV4MPEG2 stream instead, which players and
//! ffmpeg read directly: it carries the frame size, and the frame rate given
//! with --fps (default 30).
//!
//! Usage: vdec [--device /dev/dri/renderD128] [--no-sandbox] [--y4m] [--fps N[/D]] < in > out

use i915_vdec::av1;
use i915_vdec::av1dec::Av1Decoder;
use i915_vdec::decoder::{Decoder, Frame};
use i915_vdec::drm::Device;
use i915_vdec::hevcstream::HevcStreamDecoder;
use i915_vdec::sandbox;
use i915_vdec::vp9dec::Vp9Decoder;
use i915_vdec::Format;
use std::io::{Read, Write};

type Res<T> = Result<T, Box<dyn std::error::Error>>;

/// Reads until `buf` holds at least `want` bytes; false at end of input.
fn fill(input: &mut impl Read, buf: &mut Vec<u8>, want: usize) -> Res<bool> {
    let mut chunk = [0u8; 65536];
    while buf.len() < want {
        let n = input.read(&mut chunk)?;
        if n == 0 {
            return Ok(false);
        }
        buf.extend_from_slice(&chunk[..n]);
    }
    Ok(true)
}

fn run() -> Res<()> {
    let mut device = i915_vdec::test_device();
    let mut sandboxed = true;
    let mut y4m = false;
    let mut fps = String::from("30:1");
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--device" => device = args.next().ok_or("--device needs a path")?,
            "--no-sandbox" => sandboxed = false,
            "--y4m" => y4m = true,
            "--fps" => {
                let value = args.next().ok_or("--fps needs a rate such as 25 or 30000/1001")?;
                let (n, d) = value.split_once('/').unwrap_or((&value, "1"));
                let valid = |s: &str| s.parse::<u32>().is_ok_and(|v| v > 0);
                if !valid(n) || !valid(d) {
                    return Err("--fps needs a rate such as 25 or 30000/1001".into());
                }
                fps = format!("{n}:{d}");
            }
            _ => return Err(format!("unknown argument {arg}").into()),
        }
    }

    if sandboxed {
        sandbox::close_inherited_descriptors()?;
    }
    // Everything that needs the filesystem happens before the first input byte is read.
    let dev = Device::open(&device)?;
    let mut h264 = Decoder::new(dev.clone())?;
    let mut av1dec = Av1Decoder::new(dev.clone())?;
    // Frames are only written out: the GPU can be at the next picture
    // while the last one is read back.
    h264.set_pipelined(true);
    av1dec.set_pipelined(true);
    let mut vp9dec = Vp9Decoder::new(dev.clone())?;
    vp9dec.set_pipelined(true);
    let mut hevc = HevcStreamDecoder::new(dev.clone())?;
    hevc.set_pipelined(true);
    if sandboxed {
        if sandbox::running_as_root() {
            dev.prepare_to_drop_privileges()?;
        }
        if sandbox::drop_privileges()? && std::env::var_os("VDEC_DEBUG").is_some() {
            eprintln!("dropped root, now running as an unprivileged user");
        }
        sandbox::enter(&dev)?;
    }

    let mut input = std::io::stdin().lock();
    let mut out = std::io::stdout().lock();
    let (mut count, mut size) = (0usize, (0, 0));
    // Writes frames out and hands them back, for the decoder to reuse.
    let mut write = |frames: Vec<Frame>| -> Res<Vec<Frame>> {
        for f in &frames {
            if y4m {
                if count == 0 {
                    let colour = if f.bit_depth > 8 { format!("420p{}", f.bit_depth) } else { "420jpeg".into() };
                    writeln!(out, "YUV4MPEG2 W{} H{} F{fps} Ip A1:1 C{colour}", f.width, f.height)?;
                } else if size != (f.width, f.height) {
                    return Err("frame size changed, which a Y4M stream cannot express".into());
                }
                out.write_all(b"FRAME\n")?;
                out.write_all(&f.to_planar())?;
            } else {
                out.write_all(&f.nv12)?;
            }
            count += 1;
            size = (f.width, f.height);
        }
        Ok(frames)
    };

    // (In a closure so that, if the stream cannot be decoded to its end, the
    // pictures decoded up to there are still written.)
    let decoded = (|| -> Res<()> {
        let mut buf = Vec::new();
        // (Enough to see what an IVF container holds.)
        fill(&mut input, &mut buf, 12)?;
        let format = i915_vdec::sniff(&buf);
        if format == Format::Hevc {
            loop {
                for f in write(hevc.push(&buf)?)? {
                    hevc.recycle(f);
                }
                while hevc.has_backlog() {
                    for f in write(hevc.push(&[])?)? {
                        hevc.recycle(f);
                    }
                }
                buf.clear();
                if !fill(&mut input, &mut buf, 1)? {
                    break;
                }
            }
            for f in write(hevc.flush()?)? {
                hevc.recycle(f);
            }
        } else if format == Format::H264 {
            loop {
                for f in write(h264.push(&buf)?)? {
                    h264.recycle(f);
                }
                while h264.has_backlog() {
                    for f in write(h264.push(&[])?)? {
                        h264.recycle(f);
                    }
                }
                buf.clear();
                if !fill(&mut input, &mut buf, 1)? {
                    break;
                }
            }
            for f in write(h264.flush()?)? {
                h264.recycle(f);
            }
        } else if format == Format::Av1Ivf || format == Format::Vp9Ivf {
            // IVF: a file header, then frames with 12-byte headers.
            if !fill(&mut input, &mut buf, 8)? {
                return Err("truncated IVF header".into());
            }
            let header = u16::from_le_bytes([buf[6], buf[7]]) as usize;
            if !fill(&mut input, &mut buf, header)? {
                return Err("truncated IVF header".into());
            }
            buf.drain(..header);
            while fill(&mut input, &mut buf, 12)? {
                let len = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) as usize;
                if len > 256 << 20 {
                    return Err("IVF frame too large".into());
                }
                if !fill(&mut input, &mut buf, 12 + len)? {
                    return Err("truncated IVF frame".into());
                }
                if format == Format::Vp9Ivf {
                    for f in write(vp9dec.push(&buf[12..12 + len])?)? {
                        vp9dec.recycle(f);
                    }
                    buf.drain(..12 + len);
                    continue;
                }
                for f in write(av1dec.push(&buf[12..12 + len])?)? {
                    av1dec.recycle(f);
                }
                while av1dec.has_backlog() {
                    for f in write(av1dec.push(&[])?)? {
                        av1dec.recycle(f);
                    }
                }
                buf.drain(..12 + len);
            }
        } else {
            // AV1 as bare OBUs.
            loop {
                let whole = av1::complete_prefix(&buf);
                for f in write(av1dec.push(&buf[..whole])?)? {
                    av1dec.recycle(f);
                }
                while av1dec.has_backlog() {
                    for f in write(av1dec.push(&[])?)? {
                        av1dec.recycle(f);
                    }
                }
                buf.drain(..whole);
                if buf.len() > 256 << 20 {
                    return Err("OBU too large".into());
                }
                let before = buf.len();
                if !fill(&mut input, &mut buf, before + 1)? {
                    break;
                }
            }
            if !buf.is_empty() {
                return Err("truncated OBU".into());
            }
        }
        Ok(())
    })();
    if let Err(e) = decoded {
        write(h264.salvage())?;
        write(av1dec.salvage())?;
        write(vp9dec.salvage())?;
        write(hevc.salvage())?;
        return Err(e);
    }
    for f in write(av1dec.flush()?)? {
        av1dec.recycle(f);
    }
    write(vp9dec.flush()?)?;
    out.flush()?;
    let dropped = h264.dropped() + av1dec.dropped() + vp9dec.dropped() + hevc.dropped();
    if dropped > 0 {
        eprintln!("{dropped} damaged or undecodable pictures skipped");
    }
    eprintln!("{count} frames, {}x{}", size.0, size.1);
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
