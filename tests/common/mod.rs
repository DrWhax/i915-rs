//! Shared by the fuzzing tests: a small deterministic RNG and stream mutations.
#![allow(dead_code)]

pub struct Rng(pub u64);
impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    pub fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
}

pub fn mutate(rng: &mut Rng, data: &mut Vec<u8>) {
    for _ in 0..1 + rng.below(4) {
        if data.is_empty() {
            return;
        }
        let at = rng.below(data.len());
        match rng.below(7) {
            0 => data[at] ^= 1 << rng.below(8),
            1 => data[at] = rng.next() as u8,
            2 => data[at] = [0x00, 0xff, 0x7f, 0x80, 0x01, 0x03][rng.below(6)],
            3 => data.truncate(at),
            4 => {
                data.remove(at);
            }
            5 => data.insert(at, rng.next() as u8),
            _ => {
                // Copy a chunk elsewhere: reorders and duplicates NAL units.
                let len = 1 + rng.below(64).min(data.len() - at - 1);
                let chunk = data[at..at + len].to_vec();
                let to = rng.below(data.len());
                data.splice(to..to, chunk);
            }
        }
    }
}

/// A mutated copy of `original`; half the time only the first bytes, where the headers are.
pub fn mutated(rng: &mut Rng, original: &[u8]) -> Vec<u8> {
    let mut data = original.to_vec();
    if rng.below(2) == 0 {
        let head = data.len().min(64 + rng.below(1024));
        let mut prefix = data[..head].to_vec();
        mutate(rng, &mut prefix);
        data.splice(..head, prefix);
    } else {
        mutate(rng, &mut data);
    }
    data
}

/// A copy of an AV1 IVF file with a few bytes changed inside frame headers
/// and tile data, leaving the container and OBU framing intact so that the
/// damage reaches the decoder proper.
pub fn mutated_av1_payload(rng: &mut Rng, original: &[u8]) -> Vec<u8> {
    use i915_vdec::av1;
    let mut data = original.to_vec();
    // Byte ranges of frame-carrying OBU payloads, as offsets into the file.
    let base = original.as_ptr() as usize;
    let mut ranges = Vec::new();
    for chunk in av1::chunks(original).unwrap() {
        for obu in av1::obus(chunk).flatten() {
            if matches!(obu.kind, av1::OBU_FRAME | av1::OBU_FRAME_HEADER | av1::OBU_TILE_GROUP) && !obu.payload.is_empty() {
                let start = obu.payload.as_ptr() as usize - base;
                ranges.push(start..start + obu.payload.len());
            }
        }
    }
    for _ in 0..1 + rng.below(3) {
        let range = ranges[rng.below(ranges.len())].clone();
        // Favour the header, at the start of the payload.
        let span = if rng.below(2) == 0 { range.len().min(24) } else { range.len() };
        let at = range.start + rng.below(span);
        match rng.below(3) {
            0 => data[at] ^= 1 << rng.below(8),
            1 => data[at] = rng.next() as u8,
            _ => data[at] = [0x00, 0xff, 0x80, 0x7f][rng.below(4)],
        }
    }
    data
}
