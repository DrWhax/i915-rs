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
