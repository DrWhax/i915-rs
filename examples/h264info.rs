//! Prints one line per NAL unit of an H.264 Annex B file: parameter sets and
//! slice header fields. For looking into streams the decoder handles oddly.

use i915_vdec::h264::{self, Pps, SliceHeader, Sps};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let file = std::fs::read(std::env::args().nth(1).ok_or("usage: h264info FILE")?)?;
    let mut sps: Vec<Option<Sps>> = vec![None; 32];
    let mut pps: Vec<Option<Pps>> = vec![None; 256];
    for nal in h264::nal_units(&file) {
        match nal[0] & 0x1f {
            h264::NAL_SPS => match Sps::parse(&nal[1..]) {
                Ok(s) => {
                    println!(
                        "SPS {} {}x{} mbs refs {} gaps {} poc_type {} frame_mbs_only {} log2_max_frame_num {} reorder {:?}",
                        s.id, s.width_mbs, s.height_mbs(), s.max_num_ref_frames, s.gaps_in_frame_num_allowed, s.poc_type,
                        s.frame_mbs_only, s.log2_max_frame_num, s.max_num_reorder_frames
                    );
                    let id = s.id as usize;
                    sps[id] = Some(s);
                }
                Err(e) => println!("SPS error: {e}"),
            },
            h264::NAL_PPS => match Pps::parse(&nal[1..]) {
                Ok(p) => {
                    println!("PPS {} -> SPS {}", p.id, p.sps_id);
                    let id = p.id as usize;
                    pps[id] = Some(p);
                }
                Err(e) => println!("PPS error: {e}"),
            },
            h264::NAL_SLICE | h264::NAL_IDR => {
                let parsed = SliceHeader::parse(nal, |id| {
                    let p = pps[id as usize].as_ref()?;
                    Some((sps[p.sps_id as usize].as_ref()?, p))
                });
                match parsed {
                    Ok(h) => println!(
                        "slice {:?} {:?} idr {} ref_idc {} frame_num {} poc_lsb {} first_mb {} marking {:?}",
                        h.slice_type, h.structure, h.idr, h.nal_ref_idc, h.frame_num, h.pic_order_cnt_lsb, h.first_mb, h.marking
                    ),
                    Err(e) => println!("slice error: {e}"),
                }
            }
            t => println!("nal type {t} ({} bytes)", nal.len()),
        }
    }
    Ok(())
}
