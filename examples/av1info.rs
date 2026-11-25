//! Prints the parsed headers of an AV1 file (IVF or bare OBUs). For checking
//! the parser against `ffmpeg -bsf:v trace_headers`.

use i915_vdec::av1::frame::{parse_frame_header, parse_tile_group, RefInfo};
use i915_vdec::av1::seq::SequenceHeader;
use i915_vdec::av1::{self, *};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let file = std::fs::read(std::env::args().nth(1).ok_or("usage: av1info FILE")?)?;
    let mut seq = None;
    let mut refs: [Option<RefInfo>; 8] = Default::default();
    for chunk in av1::chunks(&file)? {
        let mut pending = None;
        for obu in av1::obus(chunk) {
            let obu = obu?;
            match obu.kind {
                OBU_SEQUENCE_HEADER => {
                    let s = SequenceHeader::parse(obu.payload)?;
                    println!("{s:?}");
                    seq = Some(s);
                }
                OBU_FRAME_HEADER | OBU_FRAME => {
                    let s = seq.as_ref().ok_or("frame before sequence header")?;
                    let h = parse_frame_header(obu.payload, s, &refs, obu.temporal_id, obu.spatial_id)?;
                    println!("{h:?}");
                    if obu.kind == OBU_FRAME {
                        let start = h.header_bits.div_ceil(8) * 8;
                        println!("tiles {:?}", parse_tile_group(obu.payload, start, &h.tiles)?);
                    }
                    if !h.show_existing_frame || h.refresh_frame_flags != 0 {
                        for (i, slot) in refs.iter_mut().enumerate() {
                            if h.refresh_frame_flags >> i & 1 == 1 {
                                *slot = Some(h.ref_info());
                            }
                        }
                    }
                    pending = Some(h);
                }
                OBU_TILE_GROUP => {
                    let h = pending.as_ref().ok_or("tile group before frame header")?;
                    println!("tiles {:?}", parse_tile_group(obu.payload, 0, &h.tiles)?);
                }
                _ => {}
            }
        }
    }
    Ok(())
}
