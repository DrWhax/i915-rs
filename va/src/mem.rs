//! The two places where this driver handles raw memory: buffers that an
//! application writes through a pointer, and C structs read out of bytes.

use crate::ffi;
use crate::driver::Outcome;

/// Bytes an application fills in through a pointer we hand out
/// (`vaMapBuffer`). Owned as a raw allocation, because no Rust reference may
/// exist to memory that foreign code writes at times of its choosing; it is
/// only ever read by copying it out.
pub struct Shared {
    ptr: *mut u8,
    len: usize,
}

impl Shared {
    pub fn new(len: usize) -> Self {
        let ptr = Box::into_raw(vec![0u8; len].into_boxed_slice()).cast::<u8>();
        Self { ptr, len }
    }

    pub fn as_ptr(&self) -> *mut u8 {
        self.ptr
    }

    pub fn len(&self) -> usize {
        self.len
    }

    /// The current contents.
    pub fn snapshot(&self) -> Vec<u8> {
        let mut out = vec![0u8; self.len];
        // SAFETY: `ptr` is our own live allocation of `len` bytes and `out`
        // is a fresh one of the same length; any byte value is valid.
        unsafe { std::ptr::copy_nonoverlapping(self.ptr, out.as_mut_ptr(), self.len) };
        out
    }

    /// Copies bytes starting at `offset` into `dst` (cut to fit).
    pub fn read_at(&self, offset: usize, dst: &mut [u8]) {
        let n = dst.len().min(self.len.saturating_sub(offset));
        // SAFETY: `offset + n` does not exceed `len`, the size of our live
        // allocation; `dst` is a distinct allocation of at least `n` bytes.
        unsafe { std::ptr::copy_nonoverlapping(self.ptr.add(offset.min(self.len)), dst.as_mut_ptr(), n) };
    }

    /// Zeroes the entire allocation.
    pub fn zero(&self) {
        // SAFETY: `ptr` is our live allocation of `len` bytes.
        unsafe { std::ptr::write_bytes(self.ptr, 0, self.len) };
    }

    /// Overwrites the contents from `offset` on with `data` (cut to fit).
    pub fn write_at(&self, offset: usize, data: &[u8]) {
        let n = data.len().min(self.len.saturating_sub(offset));
        // SAFETY: `offset + n` does not exceed `len`, the size of our live
        // allocation; `data` is a distinct allocation of at least `n` bytes.
        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), self.ptr.add(offset.min(self.len)), n) };
    }

    /// Overwrites the start of the contents with `data` (cut to fit).
    pub fn fill(&self, data: &[u8]) {
        let n = data.len().min(self.len);
        // SAFETY: both ranges are live, at least `n` bytes long and distinct allocations.
        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), self.ptr, n) };
    }
}

impl Drop for Shared {
    fn drop(&mut self) {
        // SAFETY: `ptr` and `len` are exactly what `Box::into_raw` gave in `new`.
        drop(unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(self.ptr, self.len)) });
    }
}

/// C structs for which every bit pattern is a valid value: integers, arrays
/// of them, bit fields and raw pointers, without padding that matters.
///
/// # Safety
/// Implement only for such types.
pub unsafe trait Plain: Copy {}

// SAFETY: the VA parameter structs below are generated from C declarations
// made of integers, arrays, bit fields and (in the processing parameters)
// raw pointers, which are not dereferenced by being read.
unsafe impl Plain for ffi::VAPictureParameterBufferH264 {}
// SAFETY: as above.
unsafe impl Plain for ffi::VAIQMatrixBufferH264 {}
// SAFETY: as above.
unsafe impl Plain for ffi::VASliceParameterBufferH264 {}
// SAFETY: as above.
unsafe impl Plain for ffi::VADecPictureParameterBufferAV1 {}
// SAFETY: as above.
unsafe impl Plain for ffi::VASliceParameterBufferAV1 {}
// SAFETY: as above.
unsafe impl Plain for ffi::VAProcPipelineParameterBuffer {}

/// Reads a C struct out of bytes an application supplied.
pub fn read<T: Plain>(bytes: &[u8]) -> Outcome<T> {
    if bytes.len() < std::mem::size_of::<T>() {
        return Err(ffi::VA_STATUS_ERROR_INVALID_BUFFER);
    }
    // SAFETY: enough bytes are there (checked), unaligned reads are allowed
    // for, and any bytes are a valid `T` (see `Plain`).
    Ok(unsafe { std::ptr::read_unaligned(bytes.as_ptr().cast::<T>()) })
}
