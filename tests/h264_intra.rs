//! Step 7.3: the batch generated from the bitstream must equal the one iHD
//! submitted for the same clip, and must decode to the same picture.

use i915_vdec::decoder::Decoder;
use i915_vdec::drm::Device;
use std::fs;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures/i1");

fn device() -> Device {
    Device::open(i915_vdec::test_device()).unwrap()
}

#[test]
fn decodes_idr_frame_bit_exact() {
    let stream = fs::read(format!("{DIR}/i1.h264")).unwrap();
    let frames = Decoder::new(device()).unwrap().decode(&stream).unwrap();
    assert_eq!(frames.len(), 1);
    assert_eq!((frames[0].width, frames[0].height), (320, 240));
    assert!(frames[0].nv12 == fs::read(format!("{DIR}/i1.sw.yuv")).unwrap(), "differs from software decode");
}

/// Builds the picture commands with buffers at the addresses iHD used, so the
/// words can be compared directly with the captured batch.
#[cfg(feature = "replay")]
#[test]
fn generated_commands_match_ihd() {
    use i915_vdec::avc::{build_picture, PictureBuffers, Slice};
    use i915_vdec::dpb::POC_TYPE0_BIAS;
    use i915_vdec::batch::Batch;
    use i915_vdec::h264::{self, Pps, SliceHeader, Sps};
    use i915_vdec::surface::Nv12Layout;

    let stream = fs::read(format!("{DIR}/i1.h264")).unwrap();
    let nals: Vec<&[u8]> = h264::nal_units(&stream).collect();
    let find = |t: u8| *nals.iter().find(|n| n[0] & 0x1f == t).unwrap();
    let sps = Sps::parse(&find(h264::NAL_SPS)[1..]).unwrap();
    let pps = Pps::parse(&find(h264::NAL_PPS)[1..]).unwrap();
    let slice = find(h264::NAL_IDR);
    let header = SliceHeader::parse(slice, |_| Some((&sps, &pps))).unwrap();

    // Sizes and addresses from captures/i1/0001.txt.
    let dev = device();
    let dest = dev.create_bo_at(163840, 0xffff6a0000).unwrap();
    let bitstream = dev.create_bo_at(131072, 0xffff5c0000).unwrap();
    let dmv_current = dev.create_bo_at(20480, 0xffff5a0000).unwrap();
    let dmv_unused = dev.create_bo_at(20480, 0xffff570000).unwrap();
    let bufs = PictureBuffers {
        dest: &dest,
        bitstream: &bitstream,
        dmv_current: &dmv_current,
        dmv_unused: &dmv_unused,
        deblock_rows: None,
    };

    let mut batch = Batch::new();
    let slices = [Slice { header: &header, offset: 0, len: slice.len() as u32, ref_lists: [vec![], vec![]] }];
    let poc = [POC_TYPE0_BIAS as i32; 2];
    build_picture(&mut batch, &sps, &pps, poc, &[], &slices, &bufs, &Nv12Layout::new(320, 240)).unwrap();

    // iHD's picture commands sit between its preamble and its closing flush.
    let captured: Vec<u32> = fs::read(format!("{DIR}/0001.pre.7")).unwrap()[24 * 4..343 * 4]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_le_bytes(*c))
        .collect();
    let ours = batch.words();
    for (i, (a, b)) in ours.iter().zip(&captured).enumerate() {
        assert!(a == b, "word {} differs: ours {a:#010x}, iHD {b:#010x}", i + 24);
    }
    assert_eq!(ours.len(), captured.len());
}
