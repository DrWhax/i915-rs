//! Bit reader over a NAL unit payload. Skips emulation prevention bytes on the
//! fly, so positions it reports are offsets into the raw (escaped) bytes.

use crate::error::{Error, Result};

pub struct BitReader<'a> {
    data: &'a [u8],
    byte: usize,
    bit: u8,
    zeros: u8,
    /// Emulation prevention bytes skipped so far.
    escapes: usize,
    /// Position of the RBSP stop bit (the last set bit).
    stop: (usize, u8),
}

impl<'a> BitReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        let stop = match data.iter().rposition(|&b| b != 0) {
            Some(i) => (i, 7 - data[i].trailing_zeros() as u8),
            None => (0, 0),
        };
        Self { data, byte: 0, bit: 0, zeros: 0, escapes: 0, stop }
    }

    /// (raw byte offset, bits already consumed in that byte).
    pub fn position(&self) -> (usize, u8) {
        (self.byte, self.bit)
    }

    /// Like [`BitReader::position`], but counting bytes as if emulation
    /// prevention bytes had been removed.
    pub fn unescaped_position(&self) -> (usize, u8) {
        (self.byte - self.escapes, self.bit)
    }

    pub fn more_rbsp_data(&self) -> bool {
        (self.byte, self.bit) < self.stop
    }

    pub fn flag(&mut self) -> Result<bool> {
        let b = *self.data.get(self.byte).ok_or(Error::Truncated)?;
        let v = (b >> (7 - self.bit)) & 1 == 1;
        self.bit += 1;
        if self.bit == 8 {
            self.bit = 0;
            self.zeros = if b == 0 { self.zeros.saturating_add(1) } else { 0 };
            self.byte += 1;
            if self.zeros >= 2 && self.data.get(self.byte) == Some(&3) {
                self.byte += 1;
                self.zeros = 0;
                self.escapes += 1;
            }
        }
        Ok(v)
    }

    /// Reads `n` bits, `n <= 32`.
    pub fn bits(&mut self, n: u32) -> Result<u32> {
        assert!(n <= 32);
        let mut v = 0u32;
        for _ in 0..n {
            v = (v << 1) | self.flag()? as u32;
        }
        Ok(v)
    }

    /// Unsigned Exp-Golomb code.
    pub fn ue(&mut self) -> Result<u32> {
        let mut n = 0;
        while !self.flag()? {
            n += 1;
            if n > 31 {
                return Err(Error::Invalid("Exp-Golomb code too long"));
            }
        }
        Ok(((1u64 << n) - 1 + self.bits(n)? as u64) as u32)
    }

    /// Unsigned Exp-Golomb code that must not exceed `max`.
    pub fn ue_max(&mut self, max: u32, what: &'static str) -> Result<u32> {
        let v = self.ue()?;
        if v > max {
            return Err(Error::Invalid(what));
        }
        Ok(v)
    }

    /// Signed Exp-Golomb code.
    pub fn se(&mut self) -> Result<i32> {
        let k = self.ue()? as u64;
        Ok(if k & 1 == 1 { k.div_ceil(2) as i32 } else { -((k / 2) as i32) })
    }

    /// Signed Exp-Golomb code that must lie in `min..=max`.
    pub fn se_range(&mut self, min: i32, max: i32, what: &'static str) -> Result<i32> {
        let v = self.se()?;
        if v < min || v > max {
            return Err(Error::Invalid(what));
        }
        Ok(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exp_golomb() {
        // 1 | 010 | 011 | 00100 | 00101 -> ue 0,1,2,3,4
        let mut r = BitReader::new(&[0b1010_0110, 0b0100_0010, 0b1000_0000]);
        for want in 0..5 {
            assert_eq!(r.ue().unwrap(), want);
        }
        let mut r = BitReader::new(&[0b1010_0110, 0b0100_0010, 0b1000_0000]);
        for want in [0, 1, -1, 2, -2] {
            assert_eq!(r.se().unwrap(), want);
        }
    }

    #[test]
    fn skips_emulation_prevention() {
        let mut r = BitReader::new(&[0x00, 0x00, 0x03, 0x01, 0x80]);
        assert_eq!(r.bits(16).unwrap(), 0);
        assert_eq!(r.position(), (3, 0));
        assert_eq!(r.unescaped_position(), (2, 0));
        assert_eq!(r.bits(8).unwrap(), 1);
    }

    #[test]
    fn truncated_and_overlong() {
        assert!(matches!(BitReader::new(&[0x80]).bits(9), Err(Error::Truncated)));
        assert!(matches!(BitReader::new(&[0; 8]).ue(), Err(Error::Invalid(_))));
    }

    #[test]
    fn more_rbsp_data() {
        let mut r = BitReader::new(&[0b1010_0000, 0]);
        assert!(r.more_rbsp_data());
        r.bits(2).unwrap();
        assert!(!r.more_rbsp_data());
    }
}
