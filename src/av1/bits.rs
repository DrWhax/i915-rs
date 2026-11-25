//! Bit reader for AV1 syntax (most significant bit first, no escaping).

use crate::error::{Error, Result};

pub struct Reader<'a> {
    data: &'a [u8],
    /// Position in bits from the start of `data`.
    pos: usize,
}

impl<'a> Reader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    /// A reader positioned `pos` bits into `data`.
    pub fn at(data: &'a [u8], pos: usize) -> Self {
        Self { data, pos }
    }

    /// Bits consumed so far.
    pub fn position(&self) -> usize {
        self.pos
    }

    pub fn flag(&mut self) -> Result<bool> {
        let byte = *self.data.get(self.pos / 8).ok_or(Error::Truncated)?;
        let bit = (byte >> (7 - self.pos % 8)) & 1 == 1;
        self.pos += 1;
        Ok(bit)
    }

    /// f(n): `n` bits, `n <= 32`.
    pub fn f(&mut self, n: u32) -> Result<u32> {
        assert!(n <= 32);
        let mut v = 0u32;
        for _ in 0..n {
            v = (v << 1) | self.flag()? as u32;
        }
        Ok(v)
    }

    /// su(n): signed integer in `n` bits, `1 <= n <= 32`.
    pub fn su(&mut self, n: u32) -> Result<i32> {
        let v = self.f(n)? as i64;
        let sign = 1i64 << (n - 1);
        Ok(if v & sign != 0 { v - 2 * sign } else { v } as i32)
    }

    /// ns(n): non-symmetric unsigned value in `0..n`.
    pub fn ns(&mut self, n: u32) -> Result<u32> {
        if n <= 1 {
            return Ok(0);
        }
        let w = 32 - n.leading_zeros();
        let m = (1u32 << w) - n;
        let v = self.f(w - 1)?;
        if v < m {
            return Ok(v);
        }
        let extra = self.flag()? as u32;
        Ok((v << 1) - m + extra)
    }

    /// le(n): little-endian value of `n` bytes, `n <= 4`. Must be byte aligned.
    pub fn le(&mut self, n: u32) -> Result<u32> {
        let mut v = 0u32;
        for i in 0..n {
            v |= self.f(8)? << (8 * i);
        }
        Ok(v)
    }

    /// leb128(): at most 8 bytes, value must fit in 32 bits.
    pub fn leb128(&mut self) -> Result<u32> {
        let mut v = 0u64;
        for i in 0..8 {
            let byte = self.f(8)? as u64;
            v |= (byte & 0x7f) << (7 * i);
            if byte & 0x80 == 0 {
                return u32::try_from(v).map_err(|_| Error::Invalid("leb128 value too large"));
            }
        }
        Err(Error::Invalid("leb128 too long"))
    }

    /// uvlc(): variable length unsigned code.
    pub fn uvlc(&mut self) -> Result<u32> {
        let mut zeros = 0;
        while !self.flag()? {
            zeros += 1;
            if zeros > 32 {
                return Err(Error::Invalid("uvlc too long"));
            }
        }
        if zeros >= 32 {
            return Ok(u32::MAX);
        }
        Ok(self.f(zeros)? + (1u32 << zeros) - 1)
    }

    /// Skips to the next byte boundary.
    pub fn byte_align(&mut self) {
        self.pos = self.pos.div_ceil(8) * 8;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn primitives() {
        let mut r = Reader::new(&[0b1011_0000, 0xe5, 0x8e, 0x26]);
        assert_eq!(r.f(3).unwrap(), 0b101);
        assert_eq!(r.su(2).unwrap(), -2);
        r.byte_align();
        assert_eq!(r.leb128().unwrap(), 624485);
        assert!(r.flag().is_err());
    }

    #[test]
    fn non_symmetric() {
        // n = 5: w = 3, m = 3; values 0..2 take 2 bits, 3..4 take 3 bits.
        let mut r = Reader::new(&[0b0001_1011, 0b0111_0000]);
        assert_eq!(r.ns(5).unwrap(), 0);
        assert_eq!(r.ns(5).unwrap(), 1);
        assert_eq!(r.ns(5).unwrap(), 2);
        assert_eq!(r.ns(5).unwrap(), 3);
        assert_eq!(r.ns(5).unwrap(), 4);
    }

    #[test]
    fn signed() {
        assert_eq!(Reader::new(&[0b1000_0000]).su(7).unwrap(), -64);
        assert_eq!(Reader::new(&[0b0111_1110]).su(7).unwrap(), 63);
    }
}
