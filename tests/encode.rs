//! The H.264 encoder: what it writes decodes (with our own decoder) to
//! pictures close to what went in, and intra frames come at the interval asked for.

use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use i915_vdec::h264enc::H264Encoder;
use std::fs;

const CAPTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");

fn device() -> Device {
    Device::open(i915_vdec::test_device()).unwrap()
}

/// Peak signal-to-noise ratio of two pictures, in decibels.
fn psnr(a: &[u8], b: &[u8]) -> f64 {
    let error: u64 = a.iter().zip(b).map(|(&x, &y)| (x as i64 - y as i64).pow(2) as u64).sum();
    10.0 * (255.0f64 * 255.0 * a.len() as f64 / error.max(1) as f64).log10()
}

#[test]
fn encoded_frames_decode_to_what_went_in() {
    // A decoded clip serves as input: 352x288, NV12.
    let input = fs::read(format!("{CAPTURES}/vp9a/vp9a.sw.yuv")).unwrap();
    let (width, height) = (352, 288);
    let frame = width * height * 3 / 2;
    for (qp, least) in [(20, 40.0), (30, 34.0), (44, 26.0)] {
        let mut encoder = H264Encoder::new(device(), width as u32, height as u32, qp, 5, (30, 1)).unwrap();
        let mut stream = Vec::new();
        let mut sizes = Vec::new();
        for picture in input.chunks_exact(frame) {
            let unit = encoder.encode(picture).unwrap();
            sizes.push(unit.len());
            stream.extend(unit);
        }
        let decoded = Decoder::new(device()).unwrap().decode(&stream).unwrap();
        assert_eq!(decoded.len(), input.len() / frame);
        for (i, (out, picture)) in decoded.iter().zip(input.chunks_exact(frame)).enumerate() {
            assert_eq!((out.width, out.height), (width as u32, height as u32));
            let quality = psnr(&out.nv12, picture);
            assert!(quality > least, "frame {i} at quantiser {qp}: {quality:.1} dB");
        }
        // Intra frames (with parameter sets in front) every five frames.
        let starts: Vec<usize> = (0..sizes.len()).filter(|&i| i % 5 == 0).collect();
        let mut at = 0;
        for (i, size) in sizes.iter().enumerate() {
            let has_sps = stream[at..at + size].windows(5).any(|w| w == [0, 0, 0, 1, 0x67]);
            assert_eq!(has_sps, starts.contains(&i), "frame {i}");
            at += size;
        }
    }
}

#[test]
fn odd_sizes_and_bad_settings() {
    assert!(H264Encoder::new(device(), 16, 16, 26, 30, (30, 1)).is_err());
    assert!(H264Encoder::new(device(), 352, 288, 0, 30, (30, 1)).is_err());
    assert!(H264Encoder::new(device(), 352, 288, 52, 30, (30, 1)).is_err());
    assert!(H264Encoder::new(device(), 353, 288, 26, 30, (30, 1)).is_err());
    // A size that is not whole macroblocks: the stream says what to crop.
    let (width, height) = (200usize, 120usize);
    let picture: Vec<u8> = (0..width * height * 3 / 2).map(|i| (i % 251) as u8).collect();
    let mut encoder = H264Encoder::new(device(), width as u32, height as u32, 24, 30, (25, 1)).unwrap();
    assert!(encoder.encode(&picture[1..]).is_err());
    let stream = encoder.encode(&picture).unwrap();
    let decoded = Decoder::new(device()).unwrap().decode(&stream).unwrap();
    assert_eq!(decoded.len(), 1);
    assert_eq!((decoded[0].width, decoded[0].height), (200, 120));
}

#[test]
fn h264_huc_cbr_and_vbr_hit_target_bitrate() {
    use i915_vdec::brc::RateControl;
    let dev = device();
    if !dev.huc_status() {
        return;
    }
    let input = fs::read(format!("{CAPTURES}/vp9a/vp9a.sw.yuv")).unwrap();
    let (width, height) = (352usize, 288usize);
    let frame_size = width * height * 3 / 2;
    let frames: Vec<&[u8]> = input.chunks_exact(frame_size).collect();
    // Loop the clip to 60 frames (2 seconds at 30 fps) so BRC settles cleanly.
    let total_frames = 60usize;
    let fps = (30u32, 1u32);

    let mut cbr_low_bytes = 0usize;
    let mut cbr_high_bytes = 0usize;
    for (label, rc) in [
        ("cbr_300k", RateControl::cbr(300_000)),
        ("cbr_1200k", RateControl::cbr(1_200_000)),
        ("vbr_600k", RateControl::vbr(600_000, 1_200_000)),
    ] {
        let mut enc = H264Encoder::new(device(), width as u32, height as u32, 26, 30, fps).unwrap();
        enc.set_rate_control(rc, fps, 30).unwrap();
        let mut stream = Vec::new();
        for i in 0..total_frames {
            stream.extend(enc.encode(frames[i % frames.len()]).unwrap());
        }
        let actual_bps = (stream.len() as f64 * 8.0) / (total_frames as f64 / 30.0);
        let decoded = Decoder::new(device()).unwrap().decode(&stream).unwrap();
        assert_eq!(decoded.len(), total_frames, "{label}: frame count mismatch");
        let avg_psnr: f64 = decoded
            .iter()
            .enumerate()
            .map(|(i, out)| psnr(&out.nv12, frames[i % frames.len()]))
            .sum::<f64>()
            / total_frames as f64;
        eprintln!("{label}: actual={:.1} kbps, avg_psnr={avg_psnr:.2} dB", actual_bps / 1000.0);
        assert!(avg_psnr > 28.0, "{label}: PSNR too low ({avg_psnr:.2} dB)");
        match label {
            "cbr_300k" => {
                cbr_low_bytes = stream.len();
                assert!((180_000.0..=450_000.0).contains(&actual_bps), "{label}: actual {actual_bps:.0} bps");
            }
            "cbr_1200k" => {
                cbr_high_bytes = stream.len();
                assert!((800_000.0..=1_600_000.0).contains(&actual_bps), "{label}: actual {actual_bps:.0} bps");
            }
            "vbr_600k" => {
                assert!((350_000.0..=1_200_000.0).contains(&actual_bps), "{label}: actual {actual_bps:.0} bps");
            }
            _ => unreachable!(),
        }
    }
    assert!(cbr_high_bytes > cbr_low_bytes * 2, "CBR bitrate did not scale: {cbr_low_bytes} vs {cbr_high_bytes}");
}

#[test]
fn standalone_hevc_encode_cqp_and_brc() {
    use i915_vdec::brc::RateControl;
    use i915_vdec::hevcenc::HevcEncoder;
    use i915_vdec::hevcstream::HevcStreamDecoder;

    let input = fs::read(format!("{CAPTURES}/vp9a/vp9a.sw.yuv")).unwrap();
    let (width, height) = (352usize, 288usize);
    let frame_size = width * height * 3 / 2;
    let frames: Vec<&[u8]> = input.chunks_exact(frame_size).collect();

    // 1. Standalone CQP round-trip through HevcStreamDecoder.
    let mut enc = HevcEncoder::new(device(), width as u32, height as u32).unwrap();
    enc.set_qp(24).unwrap();
    enc.set_keyint(5).unwrap();
    let mut stream = Vec::new();
    for f in &frames {
        stream.extend(enc.encode(f).unwrap());
    }
    let decoded = HevcStreamDecoder::new(device()).unwrap().decode(&stream).unwrap();
    assert_eq!(decoded.len(), frames.len());
    for (i, (out, orig)) in decoded.iter().zip(&frames).enumerate() {
        assert_eq!((out.width, out.height), (width as u32, height as u32));
        let q = psnr(&out.nv12, orig);
        assert!(q > 35.0, "HEVC standalone CQP frame {i}: {q:.2} dB");
    }

    // 2. Standalone HuC CBR round-trip when HuC is authenticated.
    if device().huc_status() {
        let total = 60usize;
        let mut enc = HevcEncoder::new(device(), width as u32, height as u32).unwrap();
        enc.set_rate_control(RateControl::cbr(400_000), (30, 1), 30).unwrap();
        let mut stream = Vec::new();
        for i in 0..total {
            stream.extend(enc.encode(frames[i % frames.len()]).unwrap());
        }
        let actual_bps = (stream.len() as f64 * 8.0) / (total as f64 / 30.0);
        let decoded = HevcStreamDecoder::new(device()).unwrap().decode(&stream).unwrap();
        assert_eq!(decoded.len(), total);
        let avg_psnr: f64 = decoded
            .iter()
            .enumerate()
            .map(|(i, out)| psnr(&out.nv12, frames[i % frames.len()]))
            .sum::<f64>()
            / total as f64;
        eprintln!("standalone HEVC CBR 400k: actual={:.1} kbps, avg_psnr={avg_psnr:.2} dB", actual_bps / 1000.0);
        assert!(avg_psnr > 32.0, "HEVC standalone CBR PSNR too low: {avg_psnr:.2} dB");
        assert!((250_000.0..=600_000.0).contains(&actual_bps), "HEVC standalone CBR actual {actual_bps:.0} bps");
    }
}

/// PSNR between two P010 (10-bit in top bits of u16 LE) frames, in dB.
fn psnr_p010(a: &[u8], b: &[u8]) -> f64 {
    assert_eq!(a.len(), b.len());
    let mut sum = 0.0f64;
    let mut count = 0usize;
    for (ca, cb) in a.chunks_exact(2).zip(b.chunks_exact(2)) {
        let va = (u16::from_le_bytes([ca[0], ca[1]]) >> 6) as f64;
        let vb = (u16::from_le_bytes([cb[0], cb[1]]) >> 6) as f64;
        let d = va - vb;
        sum += d * d;
        count += 1;
    }
    let mse = sum / count as f64;
    if mse == 0.0 { 100.0 } else { 10.0 * (1023.0 * 1023.0 / mse).log10() }
}

#[test]
fn hevc_main10_encode_cqp_and_brc() {
    use i915_vdec::brc::RateControl;
    use i915_vdec::hevcenc::HevcEncoder;
    use i915_vdec::hevcstream::HevcStreamDecoder;

    let input = fs::read(format!("{CAPTURES}/vp9a/vp9a.sw.yuv")).unwrap();
    let (width, height) = (352usize, 288usize);
    let frame_size = width * height * 3 / 2;
    // Promote 8-bit NV12 samples to 10-bit P010 (top 10 bits of LE u16).
    let frames_p010: Vec<Vec<u8>> = input
        .chunks_exact(frame_size)
        .map(|f| f.iter().flat_map(|&v| ((v as u16) << 8).to_le_bytes()).collect())
        .collect();

    // 1. Standalone 10-bit Main 10 CQP round-trip through HevcStreamDecoder.
    let mut enc = HevcEncoder::new_10bit(device(), width as u32, height as u32).unwrap();
    enc.set_qp(24).unwrap();
    enc.set_keyint(5).unwrap();
    let mut stream = Vec::new();
    for f in &frames_p010 {
        stream.extend(enc.encode(f).unwrap());
    }
    let decoded = HevcStreamDecoder::new(device()).unwrap().decode(&stream).unwrap();
    assert_eq!(decoded.len(), frames_p010.len());
    for (i, (out, orig)) in decoded.iter().zip(&frames_p010).enumerate() {
        assert_eq!((out.width, out.height, out.bit_depth), (width as u32, height as u32, 10));
        let q = psnr_p010(&out.nv12, orig);
        assert!(q > 35.0, "HEVC Main 10 CQP frame {i}: {q:.2} dB");
    }

    // 2. Standalone 10-bit Main 10 HuC CBR round-trip when HuC is authenticated.
    if device().huc_status() {
        let total = 60usize;
        let mut enc = HevcEncoder::new_10bit(device(), width as u32, height as u32).unwrap();
        enc.set_rate_control(RateControl::cbr(500_000), (30, 1), 30).unwrap();
        let mut stream = Vec::new();
        for i in 0..total {
            stream.extend(enc.encode(&frames_p010[i % frames_p010.len()]).unwrap());
        }
        let actual_bps = (stream.len() as f64 * 8.0) / (total as f64 / 30.0);
        let decoded = HevcStreamDecoder::new(device()).unwrap().decode(&stream).unwrap();
        assert_eq!(decoded.len(), total);
        let avg_psnr: f64 = decoded
            .iter()
            .enumerate()
            .map(|(i, out)| {
                assert_eq!(out.bit_depth, 10);
                psnr_p010(&out.nv12, &frames_p010[i % frames_p010.len()])
            })
            .sum::<f64>()
            / total as f64;
        eprintln!("HEVC Main 10 CBR 500k: actual={:.1} kbps, avg_psnr={avg_psnr:.2} dB", actual_bps / 1000.0);
        assert!(avg_psnr > 32.0, "HEVC Main 10 CBR PSNR too low: {avg_psnr:.2} dB");
        assert!((300_000.0..=750_000.0).contains(&actual_bps), "HEVC Main 10 CBR actual {actual_bps:.0} bps");
    }
}

#[test]
fn vp9_encode_cqp_and_brc() {
    use i915_vdec::brc::RateControl;
    use i915_vdec::vp9dec::Vp9Decoder;
    use i915_vdec::vp9enc::Vp9Encoder;

    if !device().huc_status() {
        return; // Gen12 VP9 VDEnc requires authenticated HuC firmware
    }
    let input = fs::read(format!("{CAPTURES}/vp9a/vp9a.sw.yuv")).unwrap();
    let (width, height) = (352usize, 288usize);
    let frame_size = width * height * 3 / 2;
    let frames: Vec<&[u8]> = input.chunks_exact(frame_size).collect();

    // 1. Standalone VP9 CQP round-trip through our hardware Vp9Decoder.
    let mut enc = Vp9Encoder::new(device(), width as u32, height as u32).unwrap();
    enc.set_rate_control(RateControl::Cqp(80), (30, 1), 5).unwrap();
    let mut dec = Vp9Decoder::new(device()).unwrap();
    for (i, orig) in frames.iter().enumerate() {
        let vp9_frame = enc.encode(orig).unwrap();
        let outs = dec.push(&vp9_frame).unwrap();
        assert_eq!(outs.len(), 1, "VP9 CQP frame {i} failed to decode");
        let out = &outs[0];
        assert_eq!((out.width, out.height), (width as u32, height as u32));
        let q = psnr(&out.nv12, orig);
        eprintln!("VP9 CQP frame {i}: {} bytes, PSNR={q:.2} dB", vp9_frame.len());
        assert!(q > 32.0, "VP9 CQP frame {i}: {q:.2} dB");
    }

    // 2. Standalone VP9 HuC CBR round-trip through Vp9Decoder.
    let total = 45usize;
    let mut enc = Vp9Encoder::new(device(), width as u32, height as u32).unwrap();
    enc.set_rate_control(RateControl::cbr(400_000), (30, 1), 30).unwrap();
    let mut dec = Vp9Decoder::new(device()).unwrap();
    let mut total_bytes = 0usize;
    let mut psnr_sum = 0.0f64;
    for i in 0..total {
        let orig = frames[i % frames.len()];
        let vp9_frame = enc.encode(orig).unwrap();
        total_bytes += vp9_frame.len();
        let outs = dec.push(&vp9_frame).unwrap();
        assert_eq!(outs.len(), 1, "VP9 CBR frame {i} failed to decode");
        let out = &outs[0];
        assert_eq!((out.width, out.height), (width as u32, height as u32));
        psnr_sum += psnr(&out.nv12, orig);
    }
    let actual_bps = (total_bytes as f64 * 8.0) / (total as f64 / 30.0);
    let avg_psnr = psnr_sum / total as f64;
    eprintln!("VP9 CBR 400k: actual={:.1} kbps, avg_psnr={avg_psnr:.2} dB", actual_bps / 1000.0);
    assert!(avg_psnr > 28.0, "VP9 CBR PSNR too low: {avg_psnr:.2} dB");
    assert!((200_000.0..=700_000.0).contains(&actual_bps), "VP9 CBR actual {actual_bps:.0} bps");
}
