//! Mutation fuzzing of everything that touches untrusted bytes before the
//! GPU is involved: NAL splitting, parameter sets, slice headers and the
//! reference picture logic. Nothing here may panic, whatever the input.
//! `FUZZ_ITERATIONS` raises the number of mutated streams per clip.

use i915_vdec::dpb::Dpb;
use i915_vdec::h264::{self, Pps, SliceHeader, Sps};
use std::fs;

mod common;
use common::{mutated, Rng};

/// The decoder's front end without the hardware. Errors are expected and ignored.
fn front_end(stream: &[u8]) {
    let mut sps: Vec<Option<Sps>> = vec![None; 32];
    let mut pps: Vec<Option<Pps>> = vec![None; 256];
    let mut dpb: Dpb<()> = Dpb::default();
    let mut pending: Vec<SliceHeader> = Vec::new();

    fn finish(dpb: &mut Dpb<()>, sps: &[Option<Sps>], pps: &[Option<Pps>], pending: &mut Vec<SliceHeader>) {
        let slices = std::mem::take(pending);
        let Some(first) = slices.first() else { return };
        let Some(p) = pps[first.pps_id as usize].as_ref() else { return };
        let Some(s) = sps[p.sps_id as usize].as_ref() else { return };
        let _ = p.scaling(s);
        let Ok(current) = dpb.begin_picture(s, first) else { return };
        let order = dpb.store_order(first, s);
        assert!(order.len() <= 16, "more than 16 frame stores");
        for h in &slices {
            if let Ok(lists) = dpb.ref_lists(s, h, &current) {
                for (l, list) in lists.iter().enumerate() {
                    assert_eq!(list.len(), h.num_ref_idx_active[l] as usize);
                    assert!(list.iter().all(|p| p.index < dpb.refs().len()));
                }
            }
        }
        let _ = dpb.end_picture(s, first, &current, ());
        assert!(dpb.refs().len() <= 16, "DPB grew past 16 reference frames");
    }

    for nal in h264::nal_units(stream) {
        match nal[0] & 0x1f {
            h264::NAL_SPS => {
                finish(&mut dpb, &sps, &pps, &mut pending);
                if let Ok(s) = Sps::parse(&nal[1..]) {
                    let id = s.id as usize;
                    sps[id] = Some(s);
                }
            }
            h264::NAL_PPS => {
                finish(&mut dpb, &sps, &pps, &mut pending);
                if let Ok(p) = Pps::parse(&nal[1..]) {
                    let id = p.id as usize;
                    pps[id] = Some(p);
                }
            }
            h264::NAL_SLICE | h264::NAL_IDR => {
                let parsed = SliceHeader::parse(nal, |id| {
                    let p = pps[id as usize].as_ref()?;
                    Some((sps[p.sps_id as usize].as_ref()?, p))
                });
                if let Ok(h) = parsed {
                    assert!(h.data_offset.0 < nal.len());
                    if pending.last().is_some_and(|prev| h.starts_new_picture(prev)) {
                        finish(&mut dpb, &sps, &pps, &mut pending);
                    }
                    pending.push(h);
                }
            }
            _ => {}
        }
    }
    finish(&mut dpb, &sps, &pps, &mut pending);
}

#[test]
fn mutated_streams_never_panic() {
    let iterations: usize = std::env::var("FUZZ_ITERATIONS").ok().and_then(|v| v.parse().ok()).unwrap_or(3000);
    let captures = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    for clip in ["i1", "p5", "b8", "ms", "cqm", "cavlc"] {
        let original = fs::read(format!("{captures}/{clip}/{clip}.h264")).unwrap();
        front_end(&original);
        for _ in 0..iterations {
            let data = mutated(&mut rng, &original);
            front_end(&data);
        }
    }
}

#[test]
fn garbage_never_panics() {
    let mut rng = Rng(42);
    for _ in 0..2000 {
        let mut data: Vec<u8> = (0..rng.below(400)).map(|_| rng.next() as u8).collect();
        // Sprinkle start codes with plausible NAL types so parsers are reached.
        for _ in 0..rng.below(8) {
            let at = rng.below(data.len());
            let header = [0x67, 0x68, 0x65, 0x41, 0x01, 0x61][rng.below(6)];
            data.splice(at..at, [0, 0, 1, header]);
        }
        front_end(&data);
    }
}

/// The AV1 decoder's front end without the hardware.
fn av1_front_end(file: &[u8]) {
    use i915_vdec::av1::frame::{parse_frame_header, parse_tile_group, RefInfo};
    use i915_vdec::av1::seq::SequenceHeader;
    use i915_vdec::av1::{self, *};
    let Ok(chunks) = av1::chunks(file) else { return };
    let mut seq = None;
    let mut refs: [Option<RefInfo>; 8] = Default::default();
    let mut pending = None;
    for chunk in chunks {
        for obu in av1::obus(chunk) {
            let Ok(obu) = obu else { break };
            match obu.kind {
                OBU_SEQUENCE_HEADER => {
                    if let Ok(s) = SequenceHeader::parse(obu.payload) {
                        seq = Some(s);
                    }
                }
                OBU_FRAME_HEADER | OBU_FRAME => {
                    let Some(s) = seq.as_ref() else { continue };
                    let Ok(h) = parse_frame_header(obu.payload, s, &refs, obu.temporal_id, obu.spatial_id) else { continue };
                    if obu.kind == OBU_FRAME && !h.show_existing_frame {
                        if let Ok(tiles) = parse_tile_group(obu.payload, h.header_bits.div_ceil(8) * 8, &h.tiles) {
                            assert!(tiles.iter().all(|t| t.offset + t.len <= obu.payload.len() && t.len > 0));
                        }
                    }
                    if let Some(g) = &h.film_grain {
                        // Grain synthesis on a small frame, for any parameters the parser lets through.
                        let (mut y, mut u, mut v) = (vec![200u16; 70 * 37], vec![90u16; 35 * 19], vec![255u16; 35 * 19]);
                        i915_vdec::av1::film_grain::apply(g, s.bit_depth.clamp(8, 10), 70, 37, &mut y, &mut u, &mut v);
                    }
                    if h.show_existing_frame {
                        let shown = refs[h.frame_to_show_map_idx as usize].clone();
                        if h.refresh_frame_flags != 0 {
                            refs = std::array::from_fn(|_| shown.clone());
                        }
                    } else {
                        for (i, slot) in refs.iter_mut().enumerate() {
                            if h.refresh_frame_flags >> i & 1 == 1 {
                                *slot = Some(h.ref_info());
                            }
                        }
                    }
                    pending = Some(h);
                }
                OBU_TILE_GROUP => {
                    if let Some(h) = pending.as_ref().filter(|h| !h.show_existing_frame) {
                        let _ = parse_tile_group(obu.payload, 0, &h.tiles);
                    }
                }
                _ => {}
            }
        }
    }
}

#[test]
fn mutated_av1_streams_never_panic() {
    let iterations: usize = std::env::var("FUZZ_ITERATIONS").ok().and_then(|v| v.parse().ok()).unwrap_or(3000);
    let captures = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    for clip in ["av1i1", "av1p8", "aom12"] {
        let original = fs::read(format!("{captures}/{clip}/{clip}.ivf")).unwrap();
        av1_front_end(&original);
        for _ in 0..iterations {
            av1_front_end(&mutated(&mut rng, &original));
            av1_front_end(&common::mutated_av1_payload(&mut rng, &original));
        }
    }
}
