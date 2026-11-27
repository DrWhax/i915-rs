//! The streaming interfaces must give the same frames as whole-stream decoding,
//! however the input is cut up.

use i915_vdec::av1;
use i915_vdec::av1dec::Av1Decoder;
use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use std::fs;

const CAPTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");

fn device() -> Device {
    Device::open(i915_vdec::test_device()).unwrap()
}

#[test]
fn h264_in_small_pieces() {
    for clip in ["b8", "ms", "p5"] {
        let stream = fs::read(format!("{CAPTURES}/{clip}/{clip}.h264")).unwrap();
        let reference = fs::read(format!("{CAPTURES}/{clip}/{clip}.sw.yuv")).unwrap();
        for piece in [1, 7, 4096] {
            let mut decoder = Decoder::new(device()).unwrap();
            let mut out = Vec::new();
            let mut early = 0;
            for chunk in stream.chunks(piece) {
                for f in decoder.push(chunk).unwrap() {
                    out.extend_from_slice(&f.nv12);
                    early += 1;
                }
            }
            for f in decoder.flush().unwrap() {
                out.extend_from_slice(&f.nv12);
            }
            assert!(out == reference, "{clip} in {piece}-byte pieces differs from software decode");
            if piece == 1 && clip == "p5" {
                assert!(early > 0, "no frame came out before the end of the stream");
            }
        }
    }
}

#[test]
fn av1_by_temporal_unit() {
    for clip in ["av1p8", "aom12"] {
        let file = fs::read(format!("{CAPTURES}/{clip}/{clip}.ivf")).unwrap();
        let reference = fs::read(format!("{CAPTURES}/{clip}/{clip}.sw.yuv")).unwrap();
        let mut decoder = Av1Decoder::new(device()).unwrap();
        let mut out = Vec::new();
        for unit in av1::chunks(&file).unwrap() {
            // Whole OBUs only: feed each prefix of complete OBUs as it would arrive.
            assert_eq!(av1::complete_prefix(unit), unit.len());
            assert!(av1::complete_prefix(&unit[..unit.len() - 1]) < unit.len());
            for f in decoder.push(unit).unwrap() {
                out.extend_from_slice(&f.nv12);
            }
            while decoder.has_backlog() {
                for f in decoder.push(&[]).unwrap() {
                    out.extend_from_slice(&f.nv12);
                }
            }
        }
        assert!(out == reference, "{clip} differs from software decode");
    }
}

/// However much input arrives at once, `push` hands out a few pictures at a
/// time and keeps the rest of the input for later calls: output cannot pile
/// up in memory behind a small, hostile input.
#[test]
fn push_hands_out_a_few_pictures_at_a_time() {
    let stream = fs::read(format!("{CAPTURES}/p5/p5.h264")).unwrap();
    let reference = fs::read(format!("{CAPTURES}/p5/p5.sw.yuv")).unwrap();
    // The same pictures many times over, as one piece of input.
    let repeated = stream.repeat(8);
    let mut decoder = Decoder::new(device()).unwrap();
    let mut out = Vec::new();
    let mut calls = 0;
    let mut most = 0;
    let mut pending = decoder.push(&repeated).unwrap();
    loop {
        most = most.max(pending.len());
        calls += 1;
        for f in pending {
            out.extend_from_slice(&f.nv12);
        }
        if !decoder.has_backlog() {
            break;
        }
        pending = decoder.push(&[]).unwrap();
    }
    for f in decoder.flush().unwrap() {
        out.extend_from_slice(&f.nv12);
    }
    assert!(most <= 24, "{most} pictures came out of a single call");
    assert!(calls > 2, "all the input was decoded in one go");
    assert!(out == reference.repeat(8), "output differs from software decode");

    // Same back-pressure guarantee for HevcStreamDecoder.
    use i915_vdec::hevcenc::HevcEncoder;
    use i915_vdec::hevcstream::HevcStreamDecoder;
    let yuv = fs::read(format!("{CAPTURES}/vp9a/vp9a.sw.yuv")).unwrap();
    let frame_sz = 352 * 288 * 3 / 2;
    let mut enc = HevcEncoder::new(device(), 352, 288).unwrap();
    enc.set_keyint(10).unwrap();
    let mut hevc_stream = Vec::new();
    for chunk in yuv.chunks_exact(frame_sz) {
        hevc_stream.extend(enc.encode(chunk).unwrap());
    }
    let hevc_repeated = hevc_stream.repeat(4);
    let mut hdec = HevcStreamDecoder::new(device()).unwrap();
    let mut h_calls = 0;
    let mut h_most = 0;
    let mut h_count = 0;
    let mut h_pending = hdec.push(&hevc_repeated).unwrap();
    loop {
        h_most = h_most.max(h_pending.len());
        h_calls += 1;
        h_count += h_pending.len();
        if !hdec.has_backlog() {
            break;
        }
        h_pending = hdec.push(&[]).unwrap();
    }
    h_count += hdec.flush().unwrap().len();
    assert!(h_most <= 8, "HEVC: {h_most} pictures came out of a single call");
    assert!(h_calls > 2, "HEVC: all input decoded in one go");
    assert_eq!(h_count, (yuv.len() / frame_sz) * 4);
}

/// With the GPU decoding one picture while the CPU reads back the one
/// before, the frames are the same as when each picture is waited for.
#[test]
fn pipelined_decoding_gives_the_same_frames() {
    for clip in ["b8", "ms", "p5"] {
        let stream = fs::read(format!("{CAPTURES}/{clip}/{clip}.h264")).unwrap();
        let reference = fs::read(format!("{CAPTURES}/{clip}/{clip}.sw.yuv")).unwrap();
        let mut decoder = Decoder::new(device()).unwrap();
        decoder.set_pipelined(true);
        let mut out = Vec::new();
        for chunk in stream.chunks(4096) {
            for f in decoder.push(chunk).unwrap() {
                out.extend_from_slice(&f.nv12);
                decoder.recycle(f);
            }
        }
        for f in decoder.flush().unwrap() {
            out.extend_from_slice(&f.nv12);
        }
        assert!(out == reference, "{clip} decoded pipelined differs from software decode");
    }
    for clip in ["av1p8", "aom12"] {
        let file = fs::read(format!("{CAPTURES}/{clip}/{clip}.ivf")).unwrap();
        let reference = fs::read(format!("{CAPTURES}/{clip}/{clip}.sw.yuv")).unwrap();
        let mut decoder = Av1Decoder::new(device()).unwrap();
        decoder.set_pipelined(true);
        let mut out = Vec::new();
        for unit in av1::chunks(&file).unwrap() {
            for f in decoder.push(unit).unwrap() {
                out.extend_from_slice(&f.nv12);
                decoder.recycle(f);
            }
            while decoder.has_backlog() {
                for f in decoder.push(&[]).unwrap() {
                    out.extend_from_slice(&f.nv12);
                }
            }
        }
        for f in decoder.flush().unwrap() {
            out.extend_from_slice(&f.nv12);
        }
        assert!(out == reference, "{clip} decoded pipelined differs from software decode");
    }
}

/// VP9: plain and pipelined decoding both give what software decoding gives.
#[test]
fn vp9_matches_software() {
    for clip in ["vp9a", "vp9odd"] {
        let file = fs::read(format!("{CAPTURES}/{clip}/{clip}.ivf")).unwrap();
        let reference = fs::read(format!("{CAPTURES}/{clip}/{clip}.sw.yuv")).unwrap();
        for pipelined in [false, true] {
            let mut decoder = i915_vdec::vp9dec::Vp9Decoder::new(device()).unwrap();
            decoder.set_pipelined(pipelined);
            let mut out = Vec::new();
            for chunk in av1::chunks(&file).unwrap() {
                for f in decoder.push(chunk).unwrap() {
                    out.extend_from_slice(&f.nv12);
                    decoder.recycle(f);
                }
            }
            for f in decoder.flush().unwrap() {
                out.extend_from_slice(&f.nv12);
            }
            assert!(out == reference, "{clip} (pipelined: {pipelined}) differs from software decode");
            assert_eq!(decoder.dropped(), 0);
        }
    }
}

/// HEVC: whole, in small pieces and pipelined, the frames are what software
/// decoding gives.
#[test]
fn hevc_matches_software() {
    for clip in ["hevca", "hevcsl"] {
        let stream = fs::read(format!("{CAPTURES}/{clip}/{clip}.h265")).unwrap();
        let reference = fs::read(format!("{CAPTURES}/{clip}/{clip}.sw.yuv")).unwrap();
        for (piece, pipelined) in [(usize::MAX, false), (7, false), (4096, true)] {
            let mut decoder = i915_vdec::hevcstream::HevcStreamDecoder::new(device()).unwrap();
            decoder.set_pipelined(pipelined);
            let mut out = Vec::new();
            for chunk in stream.chunks(piece.min(stream.len())) {
                for f in decoder.push(chunk).unwrap() {
                    out.extend_from_slice(&f.nv12);
                    decoder.recycle(f);
                }
            }
            for f in decoder.flush().unwrap() {
                out.extend_from_slice(&f.nv12);
            }
            assert!(out == reference, "{clip} in pieces of {piece} (pipelined: {pipelined}) differs from software decode");
            assert_eq!(decoder.dropped(), 0);
        }
    }
}
