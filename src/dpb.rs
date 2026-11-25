//! H.264 reference picture bookkeeping: picture order count (8.2.1),
//! reference list construction (8.2.4) and marking (8.2.5), for frames,
//! fields and complementary field pairs. Pure logic, no hardware access.

use crate::error::{Error, Result};
use crate::h264::slice::{Mmco, RefMod, RefPicMarking};
use crate::h264::{SliceHeader, SliceType, Sps, Structure};

/// ffmpeg starts PicOrderCntMsb at this value for POC type 0. We do the same
/// so batches can be compared with iHD captures; only POC differences matter.
pub const POC_TYPE0_BIAS: i64 = 1 << 16;

const TOP: u8 = 1;
const BOTTOM: u8 = 2;
const BOTH: u8 = 3;

/// A frame (or the fields decoded so far of one) held for reference.
pub struct RefFrame<T> {
    pub frame_num: u32,
    /// Top and bottom field order counts; valid for the fields in `present`.
    pub poc: [i32; 2],
    /// Fields decoded so far (bit 0 top, bit 1 bottom).
    pub present: u8,
    /// Fields marked "used for short-term reference".
    pub short: u8,
    /// Fields marked "used for long-term reference".
    pub long: u8,
    /// LongTermFrameIdx, meaningful while `long` is non-zero.
    pub long_term_frame_idx: u8,
    /// `None` for a "non-existing" frame inferred from a gap in frame_num:
    /// it occupies a place in the DPB and in reference lists but has no picture.
    pub data: Option<T>,
    uid: u64,
}

impl<T> RefFrame<T> {
    /// Picture order count of the frame: the lowest among its decoded fields.
    fn order(&self) -> i32 {
        match self.present {
            TOP => self.poc[0],
            BOTTOM => self.poc[1],
            _ => self.poc[0].min(self.poc[1]),
        }
    }
    fn unused(&self) -> bool {
        self.short == 0 && self.long == 0
    }
}

/// One entry of a reference picture list: a frame, or one field of a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RefPic {
    /// Index into [`Dpb::refs`].
    pub index: usize,
    pub structure: Structure,
}

/// What `begin_picture` worked out for the current picture.
#[derive(Clone, Copy, Debug)]
pub struct Current {
    /// Top and bottom field order counts; a field picture sets only its own.
    pub poc: [i32; 2],
    pub structure: Structure,
    /// True if this field completes the frame started by the previous field.
    pub second_field: bool,
    poc_msb: i64,
    frame_num_offset: i64,
}

impl Current {
    /// The picture order count used to order this picture against others.
    pub fn order(&self) -> i32 {
        match self.structure {
            Structure::Top => self.poc[0],
            Structure::Bottom => self.poc[1],
            Structure::Frame => self.poc[0].min(self.poc[1]),
        }
    }
}

/// A first field waiting for its partner.
struct PendingField {
    /// DPB entry holding the field, if it was stored as a reference.
    uid: Option<u64>,
    frame_num: u32,
    structure: Structure,
    idr: bool,
}

pub struct Dpb<T> {
    refs: Vec<RefFrame<T>>,
    started: bool,
    next_uid: u64,
    pending_field: Option<PendingField>,
    prev_poc_msb: i64,
    prev_poc_lsb: i64,
    prev_frame_num: u32,
    prev_frame_num_offset: i64,
    prev_ref_frame_num: u32,
}

impl<T> Default for Dpb<T> {
    fn default() -> Self {
        Self {
            refs: Vec::new(),
            started: false,
            next_uid: 0,
            pending_field: None,
            prev_poc_msb: 0,
            prev_poc_lsb: 0,
            prev_frame_num: 0,
            prev_frame_num_offset: 0,
            prev_ref_frame_num: 0,
        }
    }
}

/// FrameNumWrap, which is also PicNum for frames.
fn frame_num_wrap(frame_num: u32, current: u32, max_frame_num: u32) -> i64 {
    if frame_num > current {
        frame_num as i64 - max_frame_num as i64
    } else {
        frame_num as i64
    }
}

/// The fields `mask` selects, as list entries for frame `index`.
fn fields_of(index: usize, mask: u8) -> impl Iterator<Item = RefPic> {
    [(TOP, Structure::Top), (BOTTOM, Structure::Bottom)]
        .into_iter()
        .filter(move |&(bit, _)| mask & bit != 0)
        .map(move |(_, structure)| RefPic { index, structure })
}

impl<T: Clone> Dpb<T> {
    pub fn refs(&self) -> &[RefFrame<T>] {
        &self.refs
    }

    fn uid(&mut self) -> u64 {
        self.next_uid += 1;
        self.next_uid
    }

    fn purge(&mut self) {
        self.refs.retain(|r| !r.unused());
    }

    /// True once decoding has begun, at an IDR picture or at an intra picture
    /// passed to [`Dpb::start_at_intra`].
    pub fn started(&self) -> bool {
        self.started
    }

    /// Begins decoding at a non-IDR intra picture, for streams joined midway.
    /// Later pictures that need earlier references cannot be decoded correctly.
    pub fn start_at_intra(&mut self, h: &SliceHeader) {
        self.refs.clear();
        self.pending_field = None;
        self.started = true;
        self.prev_frame_num = h.frame_num;
        self.prev_ref_frame_num = h.frame_num;
        self.prev_frame_num_offset = 0;
        self.prev_poc_msb = POC_TYPE0_BIAS;
        self.prev_poc_lsb = h.pic_order_cnt_lsb as i64;
    }

    /// Adds a stand-in reference frame, for starting at a recovery point
    /// whose pictures predict from frames we never saw.
    pub fn insert_stand_in(&mut self, frame_num: u32, data: T) {
        let uid = self.uid();
        let far_past = i32::MIN / 2;
        self.refs.push(RefFrame {
            frame_num,
            poc: [far_past; 2],
            present: BOTH,
            short: BOTH,
            long: 0,
            long_term_frame_idx: 0,
            data: Some(data),
            uid,
        });
    }

    /// Starts a picture: pairs second fields, drops references at an IDR,
    /// handles frame_num gaps and computes the picture order counts.
    pub fn begin_picture(&mut self, sps: &Sps, h: &SliceHeader) -> Result<Current> {
        let max_frame_num = 1u32 << sps.log2_max_frame_num;
        let second_field = self.pending_field.as_ref().is_some_and(|p| {
            h.structure.is_field()
                && p.structure == h.structure.opposite()
                && p.frame_num == h.frame_num
                && (!h.idr || p.idr)
        });

        if !second_field {
            self.pending_field = None;
            if h.idr {
                self.refs.clear();
                self.started = true;
            } else {
                if !self.started {
                    return Err(Error::Invalid("picture before the first random access point"));
                }
                // frame_num normally repeats or advances by one from the previous
                // picture. (Counting from the previous picture of any kind, as
                // ffmpeg does, also accepts encoders that number non-reference
                // frames individually.) Any other jump is a gap: one the
                // sequence allows, or lost frames.
                let prev = self.prev_frame_num;
                if h.frame_num != (prev + 1) % max_frame_num && h.frame_num != prev {
                    self.fill_frame_num_gap(sps, h.frame_num);
                }
            }
        }
        let first_of_idr = h.idr && !second_field;

        let frame_num_offset = if first_of_idr {
            0
        } else if self.prev_frame_num > h.frame_num {
            self.prev_frame_num_offset + max_frame_num as i64
        } else {
            self.prev_frame_num_offset
        };
        let abs_frame_num = frame_num_offset + h.frame_num as i64;

        let mut poc_msb = 0;
        // Order counts of the top and bottom field as if this were a frame.
        let (top, bottom) = match sps.poc_type {
            0 => {
                let max_lsb = 1i64 << sps.log2_max_poc_lsb;
                let (prev_msb, prev_lsb) =
                    if first_of_idr { (POC_TYPE0_BIAS, 0) } else { (self.prev_poc_msb, self.prev_poc_lsb) };
                let lsb = h.pic_order_cnt_lsb as i64;
                poc_msb = if lsb < prev_lsb && prev_lsb - lsb >= max_lsb / 2 {
                    prev_msb + max_lsb
                } else if lsb > prev_lsb && lsb - prev_lsb > max_lsb / 2 {
                    prev_msb - max_lsb
                } else {
                    prev_msb
                };
                let top = poc_msb + lsb;
                // A bottom field picture carries its own count in the LSBs.
                (top, top + h.delta_pic_order_cnt_bottom as i64)
            }
            1 => {
                let cycle = &sps.offsets_for_ref_frame;
                let mut n = if cycle.is_empty() { 0 } else { abs_frame_num };
                if h.nal_ref_idc == 0 && n > 0 {
                    n -= 1;
                }
                let mut expected = 0i64;
                if n > 0 {
                    let per_cycle: i64 = cycle.iter().map(|&o| o as i64).sum();
                    let in_cycle = ((n - 1) % cycle.len() as i64) as usize;
                    expected = ((n - 1) / cycle.len() as i64)
                        .wrapping_mul(per_cycle)
                        .wrapping_add(cycle[..=in_cycle].iter().map(|&o| o as i64).sum::<i64>());
                }
                if h.nal_ref_idc == 0 {
                    expected += sps.offset_for_non_ref_pic as i64;
                }
                let top = expected + h.delta_pic_order_cnt[0] as i64;
                let to_bottom = sps.offset_for_top_to_bottom_field as i64;
                if h.structure.is_field() {
                    (top, top + to_bottom)
                } else {
                    (top, top + to_bottom + h.delta_pic_order_cnt[1] as i64)
                }
            }
            _ => {
                let t = if first_of_idr { 0 } else { 2 * abs_frame_num - (h.nal_ref_idc == 0) as i64 };
                (t, t)
            }
        };
        // Hostile streams can push these past 32 bits; wrapping is harmless.
        let poc = match h.structure {
            Structure::Frame => [top as i32, bottom as i32],
            Structure::Top => [top as i32, 0],
            Structure::Bottom => [0, bottom as i32],
        };
        Ok(Current { poc, structure: h.structure, second_field, poc_msb, frame_num_offset })
    }

    /// Inserts the "non-existing" frames a gap in frame_num implies (8.2.5.2),
    /// applying sliding window marking for each.
    fn fill_frame_num_gap(&mut self, sps: &Sps, until: u32) {
        let max = 1u32 << sps.log2_max_frame_num;
        let capacity = sps.max_num_ref_frames.max(1) as usize;
        let poc = self.refs.last().map_or([0; 2], |r| r.poc);
        // Where the sequence does not allow gaps, frames were lost or numbered
        // oddly. Like ffmpeg, stand the latest reference in for each missing one.
        let stand_in = if sps.gaps_in_frame_num_allowed { None } else { self.refs.last().and_then(|r| r.data.clone()) };
        let mut frame_num = (self.prev_ref_frame_num + 1) % max;
        // Each missing frame pushes the oldest out, so only the last
        // `capacity` of a long gap can still be there afterwards; a stream
        // must not be able to buy tens of thousands of rounds per picture.
        let gap = (until + max - frame_num) % max;
        if gap > capacity as u32 {
            let skipped = gap - capacity as u32;
            if frame_num + skipped >= max {
                self.prev_frame_num_offset += max as i64;
            }
            frame_num = (frame_num + skipped) % max;
            self.prev_frame_num = (frame_num + max - 1) % max;
        }
        while frame_num != until {
            while self.refs.len() >= capacity && self.remove_oldest_short(frame_num, max) {}
            let uid = self.uid();
            self.refs.push(RefFrame {
                frame_num,
                poc,
                present: BOTH,
                short: BOTH,
                long: 0,
                long_term_frame_idx: 0,
                data: stand_in.clone(),
                uid,
            });
            if self.prev_frame_num > frame_num {
                self.prev_frame_num_offset += max as i64;
            }
            self.prev_frame_num = frame_num;
            self.prev_ref_frame_num = frame_num;
            frame_num = (frame_num + 1) % max;
        }
    }

    /// Indices into `refs()` in frame-store order: short-term frames from
    /// most to least recent, then long-term frames by index (iHD's order).
    /// Non-existing frames get no frame store.
    pub fn store_order(&self, h: &SliceHeader, sps: &Sps) -> Vec<usize> {
        let max = 1u32 << sps.log2_max_frame_num;
        let stored = |i: &usize| self.refs[*i].data.is_some();
        let mut short: Vec<usize> = (0..self.refs.len()).filter(stored).filter(|&i| self.refs[i].long == 0).collect();
        short.sort_by_key(|&i| std::cmp::Reverse(frame_num_wrap(self.refs[i].frame_num, h.frame_num, max)));
        let mut long: Vec<usize> = (0..self.refs.len()).filter(stored).filter(|&i| self.refs[i].long != 0).collect();
        long.sort_by_key(|&i| self.refs[i].long_term_frame_idx);
        short.extend(long);
        short
    }

    /// Picks fields alternately from `frames`, starting with the parity of
    /// the current field (8.2.4.2.5). `marked` gives the usable fields of a frame.
    fn alternate(&self, frames: &[usize], marked: impl Fn(&RefFrame<T>) -> u8, current: Structure) -> Vec<RefPic> {
        let parity = [current, current.opposite()];
        let mut next = [0usize; 2];
        let mut out = Vec::new();
        let mut turn = 0;
        loop {
            let find = |side: usize, from: usize| {
                (from..frames.len()).find(|&k| marked(&self.refs[frames[k]]) & parity[side].mask() != 0)
            };
            match (find(turn, next[turn]), find(1 - turn, next[1 - turn])) {
                (Some(k), _) => {
                    out.push(RefPic { index: frames[k], structure: parity[turn] });
                    next[turn] = k + 1;
                    turn = 1 - turn;
                }
                (None, Some(_)) => turn = 1 - turn,
                (None, None) => return out,
            }
        }
    }

    /// Reference picture lists for one slice. Each list has exactly
    /// `num_ref_idx_active` entries.
    pub fn ref_lists(&self, sps: &Sps, h: &SliceHeader, current: &Current) -> Result<[Vec<RefPic>; 2]> {
        let max = 1u32 << sps.log2_max_frame_num;
        let wrap = |i: usize| frame_num_wrap(self.refs[i].frame_num, h.frame_num, max);
        let field = h.structure.is_field();
        let all = 0..self.refs.len();

        // Frames taking part, per kind. A frame picture needs both fields marked.
        let usable = |mask: u8| if field { mask != 0 } else { mask == BOTH };
        let short: Vec<usize> = all.clone().filter(|&i| usable(self.refs[i].short)).collect();
        let mut long: Vec<usize> = all.filter(|&i| usable(self.refs[i].long)).collect();
        long.sort_by_key(|&i| self.refs[i].long_term_frame_idx);

        let expand = |frames: &[usize], long_term: bool| -> Vec<RefPic> {
            if field {
                self.alternate(frames, |r| if long_term { r.long } else { r.short }, h.structure)
            } else {
                frames.iter().map(|&index| RefPic { index, structure: Structure::Frame }).collect()
            }
        };

        let mut init: [Vec<RefPic>; 2] = [Vec::new(), Vec::new()];
        match h.slice_type {
            SliceType::I => return Ok(init),
            SliceType::P => {
                let mut frames = short.clone();
                frames.sort_by_key(|&i| std::cmp::Reverse(wrap(i)));
                init[0] = expand(&frames, false);
                init[0].extend(expand(&long, true));
            }
            SliceType::B => {
                let cur = current.order();
                // For fields, a frame at the same count as the current field goes first.
                let is_before = |i: &usize| {
                    let o = self.refs[*i].order();
                    if field { o <= cur } else { o < cur }
                };
                let mut before: Vec<usize> = short.iter().copied().filter(is_before).collect();
                let mut after: Vec<usize> = short.iter().copied().filter(|i| !is_before(i)).collect();
                if !field {
                    after.retain(|&i| self.refs[i].order() > cur);
                }
                before.sort_by_key(|&i| std::cmp::Reverse(self.refs[i].order()));
                after.sort_by_key(|&i| self.refs[i].order());
                let l0: Vec<usize> = before.iter().chain(&after).copied().collect();
                let l1: Vec<usize> = after.iter().chain(&before).copied().collect();
                init[0] = expand(&l0, false);
                init[1] = expand(&l1, false);
                let long_term = expand(&long, true);
                init[0].extend(&long_term);
                init[1].extend(&long_term);
                if init[1].len() > 1 && init[0] == init[1] {
                    init[1].swap(0, 1);
                }
            }
        }

        // Picture numbers for list modification (8.2.4.1).
        let same_parity = |s: Structure| (s == h.structure) as i64;
        let short_num = |p: &RefPic| if field { 2 * wrap(p.index) + same_parity(p.structure) } else { wrap(p.index) };
        let long_num = |p: &RefPic| {
            let idx = self.refs[p.index].long_term_frame_idx as i64;
            if field { 2 * idx + same_parity(p.structure) } else { idx }
        };
        let candidates = |frames: &[usize], long_term: bool| -> Vec<RefPic> {
            frames
                .iter()
                .flat_map(|&index| {
                    let r = &self.refs[index];
                    let mask = if !field { 0 } else if long_term { r.long } else { r.short };
                    let frame = (!field).then_some(RefPic { index, structure: Structure::Frame });
                    fields_of(index, mask).chain(frame)
                })
                .collect()
        };
        let short_pics = candidates(&short, false);
        let long_pics = candidates(&long, true);
        let max_pic_num = max as i64 * if field { 2 } else { 1 };
        let curr_pic_num = if field { 2 * h.frame_num as i64 + 1 } else { h.frame_num as i64 };

        let mut lists: [Vec<RefPic>; 2] = [Vec::new(), Vec::new()];
        for l in 0..2 {
            let active = h.num_ref_idx_active[l] as usize;
            if active == 0 {
                continue;
            }
            let mut list: Vec<Option<RefPic>> = init[l].iter().copied().map(Some).collect();
            list.resize(active, None);

            let mut pred = curr_pic_num;
            for (idx, m) in h.ref_mods[l].iter().enumerate() {
                let found = match *m {
                    RefMod::SubtractPicNum(d) | RefMod::AddPicNum(d) => {
                        if matches!(m, RefMod::SubtractPicNum(_)) {
                            pred -= d as i64;
                            if pred < 0 {
                                pred += max_pic_num;
                            }
                        } else {
                            pred += d as i64;
                            if pred >= max_pic_num {
                                pred -= max_pic_num;
                            }
                        }
                        let want = if pred > curr_pic_num { pred - max_pic_num } else { pred };
                        short_pics.iter().copied().find(|p| short_num(p) == want)
                    }
                    RefMod::LongTermPicNum(n) => long_pics.iter().copied().find(|p| long_num(p) == n as i64),
                };
                let pic = found.ok_or(Error::Invalid("reference list modification names a missing picture"))?;
                if idx >= active {
                    return Err(Error::Invalid("too many reference list modifications"));
                }
                list.insert(idx, Some(pic));
                if let Some(dup) = list.iter().skip(idx + 1).position(|&e| e == Some(pic)) {
                    list.remove(idx + 1 + dup);
                }
                list.truncate(active);
            }

            // A conforming stream never uses an empty entry; point any at the
            // first picture so the hardware always has a valid reference.
            let fallback = list.iter().flatten().next().copied().ok_or(Error::Invalid("slice has no reference pictures"))?;
            lists[l] = list.into_iter().map(|e| e.unwrap_or(fallback)).collect();
        }
        Ok(lists)
    }

    /// Unmarks the short-term frame with the lowest FrameNumWrap.
    fn remove_oldest_short(&mut self, current_frame_num: u32, max_frame_num: u32) -> bool {
        let oldest = (0..self.refs.len())
            .filter(|&i| self.refs[i].short != 0)
            .min_by_key(|&i| frame_num_wrap(self.refs[i].frame_num, current_frame_num, max_frame_num));
        match oldest {
            Some(i) => {
                self.refs[i].short = 0;
                self.purge();
                true
            }
            None => false,
        }
    }

    /// Finishes a picture: applies reference marking and, for reference
    /// pictures, stores `data` (unless the frame is already stored through
    /// its first field). Returns true if the picture ended the coded sequence
    /// with memory management operation 5.
    pub fn end_picture(&mut self, sps: &Sps, h: &SliceHeader, current: &Current, data: T) -> Result<bool> {
        let max = 1u32 << sps.log2_max_frame_num;
        let capacity = sps.max_num_ref_frames.max(1) as usize;
        let field = h.structure.is_field();
        let mask = h.structure.mask();
        let pending = self.pending_field.take();
        // The DPB entry of this frame, if its first field put one there.
        let mut own_uid = if current.second_field { pending.and_then(|p| p.uid) } else { None };
        let mut reset = false;

        if let Some(marking) = &h.marking {
            let mut long_idx = None;
            match marking {
                RefPicMarking::Idr { long_term_reference, .. } => long_idx = long_term_reference.then_some(0),
                RefPicMarking::SlidingWindow => {
                    // The second field of a reference frame joins it without evicting anything.
                    let joins = own_uid.is_some_and(|u| self.refs.iter().any(|r| r.uid == u && r.short != 0));
                    if !joins && self.refs.len() >= capacity && !self.remove_oldest_short(h.frame_num, max) {
                        return Err(Error::Invalid("no short-term picture for the sliding window to drop"));
                    }
                }
                RefPicMarking::Adaptive(ops) => {
                    let curr_pic_num = if field { 2 * h.frame_num as i64 + 1 } else { h.frame_num as i64 };
                    // Splits a picture number into a frame-level number and the fields it names.
                    let split = |num: i64| -> (i64, u8) {
                        if field {
                            (num.div_euclid(2), if num.rem_euclid(2) == 1 { mask } else { BOTH & !mask })
                        } else {
                            (num, BOTH)
                        }
                    };
                    for op in ops {
                        let short_at = |refs: &[RefFrame<T>], diff_minus1: u32| -> Option<(usize, u8)> {
                            let (want, fields) = split(curr_pic_num - (diff_minus1 as i64 + 1));
                            let i = refs.iter().position(|r| {
                                r.short & fields != 0 && frame_num_wrap(r.frame_num, h.frame_num, max) == want
                            })?;
                            Some((i, fields))
                        };
                        match *op {
                            Mmco::ForgetShort { difference_of_pic_nums_minus1 } => {
                                if let Some((i, fields)) = short_at(&self.refs, difference_of_pic_nums_minus1) {
                                    self.refs[i].short &= !fields;
                                }
                            }
                            Mmco::ForgetLong { long_term_pic_num } => {
                                let (idx, fields) = split(long_term_pic_num as i64);
                                for r in &mut self.refs {
                                    if r.long & fields != 0 && r.long_term_frame_idx as i64 == idx {
                                        r.long &= !fields;
                                    }
                                }
                            }
                            Mmco::ShortToLong { difference_of_pic_nums_minus1, long_term_frame_idx } => {
                                if let Some((i, fields)) = short_at(&self.refs, difference_of_pic_nums_minus1) {
                                    let idx = long_term_frame_idx as u8;
                                    // The index is taken away from any other frame holding it.
                                    for (k, r) in self.refs.iter_mut().enumerate() {
                                        if k != i && r.long_term_frame_idx == idx {
                                            r.long = 0;
                                        }
                                    }
                                    let r = &mut self.refs[i];
                                    let moved = r.short & fields;
                                    if r.long != 0 && r.long_term_frame_idx != idx {
                                        r.long = 0;
                                    }
                                    r.short &= !moved;
                                    r.long |= moved;
                                    r.long_term_frame_idx = idx;
                                }
                            }
                            Mmco::MaxLongTermFrameIdx { plus1 } => {
                                for r in &mut self.refs {
                                    if r.long_term_frame_idx as u32 >= plus1 {
                                        r.long = 0;
                                    }
                                }
                            }
                            Mmco::ForgetAll => {
                                self.refs.clear();
                                own_uid = None;
                                long_idx = None;
                                reset = true;
                            }
                            Mmco::CurrentToLong { long_term_frame_idx } => {
                                let idx = long_term_frame_idx as u8;
                                for r in &mut self.refs {
                                    if Some(r.uid) != own_uid && r.long_term_frame_idx == idx {
                                        r.long = 0;
                                    }
                                }
                                long_idx = Some(idx);
                            }
                        }
                        self.purge();
                    }
                }
            }

            let mut poc = current.poc;
            if reset {
                let base = current.order();
                poc = match h.structure {
                    Structure::Frame => [poc[0].wrapping_sub(base), poc[1].wrapping_sub(base)],
                    _ => [0, 0],
                };
            }

            let entry = match own_uid.and_then(|u| self.refs.iter().position(|r| r.uid == u)) {
                Some(i) => i,
                None => {
                    while self.refs.len() >= capacity {
                        if !self.remove_oldest_short(h.frame_num, max) {
                            return Err(Error::Invalid("more long-term reference frames than the sequence allows"));
                        }
                    }
                    let uid = self.uid();
                    own_uid = Some(uid);
                    self.refs.push(RefFrame {
                        frame_num: if reset { 0 } else { h.frame_num },
                        poc: [0; 2],
                        present: 0,
                        short: 0,
                        long: 0,
                        long_term_frame_idx: 0,
                        data: Some(data),
                        uid,
                    });
                    self.refs.len() - 1
                }
            };
            let r = &mut self.refs[entry];
            r.present |= mask;
            if mask & TOP != 0 {
                r.poc[0] = poc[0];
            }
            if mask & BOTTOM != 0 {
                r.poc[1] = poc[1];
            }
            match long_idx {
                Some(idx) => {
                    r.long |= mask;
                    r.long_term_frame_idx = idx;
                }
                None => r.short |= mask,
            }

            self.prev_ref_frame_num = if reset { 0 } else { h.frame_num };
            (self.prev_poc_msb, self.prev_poc_lsb) = if reset {
                (0, if h.structure == Structure::Bottom { 0 } else { poc[0] as i64 })
            } else {
                (current.poc_msb, h.pic_order_cnt_lsb as i64)
            };
        }
        self.prev_frame_num = if reset { 0 } else { h.frame_num };
        self.prev_frame_num_offset = if reset { 0 } else { current.frame_num_offset };

        if field && !current.second_field {
            let uid = if h.marking.is_some() { own_uid } else { None };
            self.pending_field = Some(PendingField { uid, frame_num: h.frame_num, structure: h.structure, idr: h.idr });
        }
        Ok(reset)
    }
}
