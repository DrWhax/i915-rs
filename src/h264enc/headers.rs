//! Writing the headers of an H.264 stream: sequence and picture parameter
//! sets, and slice headers, for the one configuration the encoder produces
//! (High profile, CABAC, 8x8 transforms, frames only, one reference).

/// Writes bits, most significant first.
#[derive(Default)]
pub struct BitWriter {
    bytes: Vec<u8>,
    /// Bits used in the last byte (0 when the last byte is full or absent).
    used: u32,
}

impl BitWriter {
    pub fn bits(&mut self, value: u32, count: u32) {
        for i in (0..count).rev() {
            if self.used == 0 {
                self.bytes.push(0);
            }
            let bit = (value >> i & 1) as u8;
            *self.bytes.last_mut().expect("pushed above") |= bit << (7 - self.used);
            self.used = (self.used + 1) % 8;
        }
    }

    pub fn flag(&mut self, on: bool) {
        self.bits(on as u32, 1);
    }

    /// Unsigned Exp-Golomb code.
    pub fn ue(&mut self, value: u32) {
        let code = value as u64 + 1;
        let length = 64 - code.leading_zeros();
        self.bits(0, length - 1);
        self.bits((code >> 16) as u32, length.saturating_sub(16));
        self.bits(code as u32 & 0xffff, length.min(16));
    }

    /// Signed Exp-Golomb code.
    pub fn se(&mut self, value: i32) {
        self.ue(if value > 0 { 2 * value as u32 - 1 } else { 2 * value.unsigned_abs() });
    }

    /// How many bits have been written.
    pub fn len(&self) -> usize {
        self.bytes.len() * 8 - if self.used == 0 { 0 } else { 8 - self.used as usize }
    }

    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }

    /// The stop bit and padding that end a parameter set.
    fn trailing(&mut self) {
        self.flag(true);
        while self.used != 0 {
            self.flag(false);
        }
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.bytes
    }
}

/// A NAL unit with a four-byte start code in front, from its header byte
/// and its payload, with emulation prevention bytes put in where the
/// payload would otherwise look like a start code.
fn nal(header: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0, 0, 0, 1, header];
    let mut zeros = 0;
    for &byte in payload {
        if zeros >= 2 && byte <= 3 {
            out.push(3);
            zeros = 0;
        }
        zeros = if byte == 0 { zeros + 1 } else { 0 };
        out.push(byte);
    }
    out
}

/// What the headers depend on.
#[derive(Clone, Copy)]
pub struct Stream {
    pub width: u32,
    pub height: u32,
    pub level_idc: u8,
    /// Frames per second, as a fraction.
    pub frame_rate: (u32, u32),
}

/// Bits of `frame_num` in slice headers.
pub const FRAME_NUM_BITS: u32 = 8;
/// The quantiser slice headers count from.
pub const INIT_QP: i32 = 26;

pub fn sps(s: &Stream) -> Vec<u8> {
    let (mbs_wide, mbs_high) = (s.width.div_ceil(16), s.height.div_ceil(16));
    let mut w = BitWriter::default();
    w.bits(100, 8); // High profile
    w.bits(0b0000_1100, 8); // frames only, no B slices
    w.bits(s.level_idc as u32, 8);
    w.ue(0); // seq_parameter_set_id
    w.ue(1); // 4:2:0
    w.ue(0);
    w.ue(0); // 8 bits
    w.flag(false);
    w.flag(false);
    w.ue(FRAME_NUM_BITS - 4);
    w.ue(2); // output order is decoding order
    w.ue(1); // one reference frame
    w.flag(false);
    w.ue(mbs_wide - 1);
    w.ue(mbs_high - 1);
    w.flag(true); // frames only
    w.flag(true);
    let (crop_right, crop_bottom) = ((mbs_wide * 16 - s.width) / 2, (mbs_high * 16 - s.height) / 2);
    w.flag(crop_right != 0 || crop_bottom != 0);
    if crop_right != 0 || crop_bottom != 0 {
        w.ue(0);
        w.ue(crop_right);
        w.ue(0);
        w.ue(crop_bottom);
    }
    // Video usability information: the frame rate, and that pictures come
    // out in the order they go in, without delay.
    w.flag(true);
    w.bits(0, 4); // no aspect ratio, overscan, signal type or chroma location
    w.flag(true);
    w.bits(s.frame_rate.1, 32);
    w.bits(s.frame_rate.0 * 2, 32);
    w.flag(true); // fixed frame rate
    w.bits(0, 3); // no HRD parameters, no picture structure
    w.flag(true); // bitstream restriction
    w.flag(true);
    w.ue(0);
    w.ue(0);
    w.ue(15);
    w.ue(15);
    w.ue(0); // no reordering
    w.ue(1); // one frame buffered
    w.trailing();
    nal(0x67, &w.into_bytes())
}

pub fn pps() -> Vec<u8> {
    let mut w = BitWriter::default();
    w.ue(0);
    w.ue(0);
    w.flag(true); // CABAC
    w.flag(false);
    w.ue(0); // one slice group
    w.ue(0);
    w.ue(0);
    w.flag(false);
    w.bits(0, 2); // no weighted prediction
    w.se(0); // pictures start from quantiser 26
    w.se(0);
    w.se(0);
    w.flag(false); // no deblocking control in slice headers
    w.flag(false);
    w.flag(false);
    w.flag(true); // 8x8 transforms
    w.flag(false);
    w.se(0);
    w.trailing();
    nal(0x68, &w.into_bytes())
}

/// A slice header up to where the slice data begins: a three-byte start
/// code (the hardware wants the zero byte before it given apart), the NAL
/// header, the header's fields and the ones that fill its last byte (CABAC
/// data starts on a byte), with emulation prevention bytes where needed.
pub fn slice_header(idr: Option<u32>, frame_num: u32, qp: i32) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.ue(0); // first macroblock
    w.ue(if idr.is_some() { 7 } else { 5 }); // every slice of the picture is I, or P
    w.ue(0);
    w.bits(frame_num & ((1 << FRAME_NUM_BITS) - 1), FRAME_NUM_BITS);
    match idr {
        Some(id) => {
            w.ue(id);
            w.flag(false); // earlier pictures are still shown
            w.flag(false); // not a long-term reference
        }
        None => {
            w.flag(false); // as many references as the picture parameters say
            w.flag(false); // in their usual order
            w.flag(false); // references leave by age
            w.ue(0); // cabac_init_idc
        }
    }
    w.se(qp - INIT_QP);
    while w.used != 0 {
        w.flag(true);
    }
    // (Without the first zero byte of the start code that `nal` writes.)
    nal(if idr.is_some() { 0x65 } else { 0x21 }, &w.into_bytes()).split_off(1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exp_golomb_codes() {
        let mut w = BitWriter::default();
        w.ue(0);
        w.ue(1);
        w.ue(7);
        w.se(-1);
        w.se(2);
        // 1, 010, 0001000, 011, 00100
        assert_eq!(w.len(), 19);
        assert_eq!(w.into_bytes(), vec![0b1010_0001, 0b0000_1100, 0b1000_0000]);
    }

    #[test]
    fn start_codes_are_escaped() {
        assert_eq!(nal(0x67, &[0, 0, 1, 0, 0, 0, 5]), vec![0, 0, 0, 1, 0x67, 0, 0, 3, 1, 0, 0, 3, 0, 5]);
    }

    #[test]
    fn idr_slice_header_matches_what_ffmpeg_writes() {
        assert_eq!(slice_header(Some(0), 0, 26), vec![0, 0, 1, 0x65, 0x88, 0x80, 0x4f]);
        assert_eq!(slice_header(None, 1, 26)[..5], [0, 0, 1, 0x21, 0x9a]);
    }
}
