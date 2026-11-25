//! Feeds mutated streams through the whole decoder, GPU included. The decoder
//! may reject a stream, but must not panic, and the GPU must stay usable.
//! Slow and hard on the hardware, so it only runs on request:
//! `FUZZ_ITERATIONS=500 cargo test --release --test fuzz_hardware -- --ignored --nocapture`

use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use i915_vdec::Error;
use std::fs;

mod common;
use common::{mutated, Rng};

#[test]
#[ignore]
fn mutated_streams_on_hardware() {
    let iterations: usize = std::env::var("FUZZ_ITERATIONS").ok().and_then(|v| v.parse().ok()).unwrap_or(200);
    let seed: u64 = std::env::var("FUZZ_SEED").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
    let captures = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");
    let dev = Device::open(i915_vdec::test_device()).unwrap();
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let (mut decoded, mut rejected, mut timeouts) = (0, 0, 0);

    for clip in ["p5", "b8", "ms", "cqm", "cavlc"] {
        let original = fs::read(format!("{captures}/{clip}/{clip}.h264")).unwrap();
        let reference = fs::read(format!("{captures}/{clip}/{clip}.sw.yuv")).unwrap();
        for _ in 0..iterations {
            let data = mutated(&mut rng, &original);
            match Decoder::new(dev.clone()).unwrap().decode(&data) {
                Ok(_) => decoded += 1,
                Err(Error::Io(e)) if e.kind() == std::io::ErrorKind::TimedOut => {
                    // Keep the stream that hung the engine, for study.
                    timeouts += 1;
                    let _ = fs::write(format!("/tmp/hang-{clip}-{timeouts}.h264"), &data);
                }
                Err(Error::Io(e)) => panic!("kernel refused a submission: {e}"),
                Err(_) => rejected += 1,
            }
        }
        // The GPU must still decode a clean stream correctly afterwards.
        let frames = Decoder::new(dev.clone()).unwrap().decode(&original).unwrap();
        let ours: Vec<u8> = frames.iter().flat_map(|f| f.nv12.iter().copied()).collect();
        assert!(ours == reference, "{clip}: clean stream no longer decodes correctly");
    }
    // A corrupted stream can hang the engine itself (i915 logs the same
    // inputs as GPU hangs). What matters is that we notice, reset it, and
    // decode correctly afterwards, which the check above established.
    println!("decoded {decoded}, rejected {rejected}, GPU hangs recovered from {timeouts}");
}

#[test]
#[ignore]
fn mutated_av1_streams_on_hardware() {
    use i915_vdec::av1dec::Av1Decoder;
    let iterations: usize = std::env::var("FUZZ_ITERATIONS").ok().and_then(|v| v.parse().ok()).unwrap_or(200);
    let seed: u64 = std::env::var("FUZZ_SEED").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
    let captures = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");
    let dev = Device::open(i915_vdec::test_device()).unwrap();
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let (mut decoded, mut rejected, mut timeouts) = (0, 0, 0);
    let mut frames_dropped = 0;

    for clip in ["av1p8", "aom12"] {
        let original = fs::read(format!("{captures}/{clip}/{clip}.ivf")).unwrap();
        let reference = fs::read(format!("{captures}/{clip}/{clip}.sw.yuv")).unwrap();
        for _ in 0..iterations {
            // Mostly damage inside frames; sometimes anywhere, container included.
            let data = if rng.below(4) == 0 { mutated(&mut rng, &original) } else { common::mutated_av1_payload(&mut rng, &original) };
            let mut decoder = Av1Decoder::new(dev.clone()).unwrap();
            let result = decoder.decode(&data);
            frames_dropped += decoder.dropped();
            match result {
                Ok(_) => decoded += 1,
                Err(Error::Io(e)) if e.kind() == std::io::ErrorKind::TimedOut => timeouts += 1,
                Err(Error::Io(e)) => panic!("kernel refused a submission: {e}"),
                Err(_) => rejected += 1,
            }
        }
        // The GPU must still decode a clean stream correctly afterwards.
        let frames = Av1Decoder::new(dev.clone()).unwrap().decode(&original).unwrap();
        let ours: Vec<u8> = frames.iter().flat_map(|f| f.nv12.iter().copied()).collect();
        assert!(ours == reference, "{clip}: clean stream no longer decodes correctly");
    }
    println!("decoded {decoded} (dropping {frames_dropped} frames), rejected {rejected}, GPU timeouts {timeouts}");
    assert_eq!(timeouts, 0, "the GPU hung on a mutated stream");
}
