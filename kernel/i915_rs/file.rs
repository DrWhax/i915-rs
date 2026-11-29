// SPDX-License-Identifier: MIT

//! Per-client state and the ioctls: the part of the i915 interface that
//! Mesa's Intel driver and this project's own decoder use. A client has one
//! GPU address space, shared by its contexts, in which buffers are placed at
//! the addresses the client names when it submits a batch.

use kernel::{
    drm::{
        self,
        fence,
        gem::{
            shmem,
            BaseObject, //
        },
        syncobj,
        Registered, //
    },
    new_mutex,
    page,
    prelude::*,
    rbtree::RBTree,
    sync::{
        atomic::{
            ordering::Relaxed,
            Atomic, //
        },
        Arc,
        Mutex, //
    },
    time::{
        delay::{
            fsleep, //
        },
        msecs_to_jiffies,
        Delta, //
    },
    uaccess::{
        UserPtr,
        UserSlice, //
    },
    uapi, //
};

use crate::{
    driver::{
        RegData,
        I915RsDevice,
        I915RsDrmDriver, //
    },
    engine::{
        ContextImage,
        Job,
        Which, //
    },
    gem::Bo,
    vm::{
        wedged,
        Vm,
        VA_SIZE, //
    },
};

/// Most jobs a client (FD) or process (TGID across all its FDs) can have
/// pending, and the global queue bound; excess submitters wait.
const MAX_PENDING: u64 = 64;
const MAX_TGID_PENDING: usize = 64;
const MAX_GLOBAL_PENDING: usize = 256;
const MAX_OBJECTS: usize = 1 << 14;
const MAX_FENCES: usize = 1 << 10;
const MAX_CONTEXTS: usize = 1 << 10;
const MAX_ENGINES: usize = 16;
const MAX_EXTENSIONS: usize = 16;

/// A getparam number of our own: has the driver check its engines.
const PARAM_SELF_CHECK: i32 = 0x7664_0001;
/// Another: the frequency the GPU is running at, in MHz.
const PARAM_FREQUENCY: i32 = 0x7664_0002;
/// And: milliseconds the GPU has spent powered down since its last reset.
const PARAM_C6_RESIDENCY: i32 = 0x7664_0003;

/// A context: which engines its batches may name, and the state it has
/// accumulated on each engine it has used.
struct Context {
    /// Engine classes by index, if the client set a map.
    engines: Option<KVec<Which>>,
    images: [Option<Arc<Mutex<ContextImage>>>; 3],
    /// Jobs of a context with a higher priority go ahead of others' that
    /// are waiting for an engine (-1023 to 1023; 0 unless set).
    priority: i32,
}

impl Context {
    fn new() -> Self {
        Self { engines: None, images: [None, None, None], priority: 0 }
    }
}

struct State {
    vm: Option<Arc<Mutex<Vm>>>,
    contexts: RBTree<u32, Context>,
    count: usize,
    next_context: u32,
}

/// One open file: a client.
#[pin_data(PinnedDrop)]
pub(crate) struct File {
    /// Process (TGID) that opened this file, for cross-FD fairness and quotas.
    tgid: i32,
    /// Cumulative GPU busy time in nanoseconds per engine (`Which`: 0=VCS0, 1=VECS0, 2=RCS0)
    /// for DRM `fdinfo` (`nvtop` / `btop`).
    busy_ns: Arc<[Atomic<i64>; 3]>,
    #[pin]
    state: Mutex<State>,
}

pub(crate) type DrmFile = drm::File<File>;

impl File {
    /// Cumulative GPU busy nanoseconds per engine (0=render, 1=video, 2=video-enhance).
    pub(crate) fn busy_ns(&self) -> [u64; 3] {
        [
            self.busy_ns[0].load(Relaxed).max(0) as u64,
            self.busy_ns[1].load(Relaxed).max(0) as u64,
            self.busy_ns[2].load(Relaxed).max(0) as u64,
        ]
    }
}

impl drm::file::DriverFile for File {
    type Driver = I915RsDrmDriver;

    fn open(_dev: &I915RsDevice) -> Result<Pin<KBox<Self>>> {
        let tgid = kernel::current!().tgid();
        let mut contexts = RBTree::new();
        // Context 0 exists from the start.
        contexts.try_create_and_insert(0, Context::new(), GFP_KERNEL)?;
        let busy_ns = Arc::new([Atomic::new(0), Atomic::new(0), Atomic::new(0)], GFP_KERNEL)?;
        KBox::try_pin_init(
            try_pin_init!(Self {
                tgid,
                busy_ns,
                state <- new_mutex!(State { vm: None, contexts, count: 1, next_context: 1 }),
            }),
            GFP_KERNEL,
        )
    }
}

#[pinned_drop]
impl PinnedDrop for File {
    fn drop(self: Pin<&mut Self>) {
        let mut state = self.state.lock();
        // Jobs of this client may still be queued or running; they keep the
        // address space, their buffers and their context alive. Those that
        // have not started need not run any more.
        if let Some(vm) = &state.vm {
            vm.lock().abandon();
        }
        // The rest goes with the file, unless a GPU is out of control, in
        // which case nothing it might reach is ever freed.
        if wedged() {
            if let Some(vm) = state.vm.take() {
                core::mem::forget(vm);
            }
            core::mem::forget(core::mem::replace(&mut state.contexts, RBTree::new()));
        }
    }
}

/// Requests this driver had to turn down for not knowing them, counted so
/// that only the first few are logged: clients can make them at will.
static UNKNOWN: Atomic<i32> = Atomic::new(0);

fn unknown(reg: &RegData<'_>, what: &str, value: u64) -> Error {
    if UNKNOWN.fetch_add(1, Relaxed) < 64 {
        dev_info!(reg.pdev, "not supported: {} {:#x}\n", what, value);
    }
    EINVAL
}

fn user(address: u64, length: usize) -> UserSlice {
    UserSlice::new(UserPtr::from_addr(address as usize), length)
}

/// The class an i915 engine class number stands for.
fn class(number: u16) -> Result<Which> {
    match number as i32 {
        uapi::drm_i915_gem_engine_class_I915_ENGINE_CLASS_RENDER => Ok(Which::Render),
        uapi::drm_i915_gem_engine_class_I915_ENGINE_CLASS_VIDEO => Ok(Which::Video),
        uapi::drm_i915_gem_engine_class_I915_ENGINE_CLASS_VIDEO_ENHANCE => Ok(Which::Enhance),
        _ => Err(EINVAL),
    }
}

impl File {
    /// Takes `bo` away from the GPU in this client's address space, returning
    /// the VM if one exists so the caller can trigger an idle TLB flush / reap.
    pub(crate) fn unbind(&self, bo: &Bo) -> Option<Arc<Mutex<Vm>>> {
        let vm = self.state.lock().vm.clone();
        if let Some(ref vm) = vm {
            vm.lock().close(bo);
        }
        vm
    }

    pub(crate) fn getparam(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_getparam,
        _file: &DrmFile,
    ) -> Result<u32> {
        let value: i32 = match req.param as u32 {
            uapi::I915_PARAM_CHIPSET_ID => reg.pdev.device_id().into(),
            uapi::I915_PARAM_REVISION => reg.pdev.revision_id().into(),
            uapi::I915_PARAM_HAS_EXECBUF2
            | uapi::I915_PARAM_HAS_BSD
            | uapi::I915_PARAM_HAS_VEBOX
            | uapi::I915_PARAM_HAS_RELAXED_FENCING
            | uapi::I915_PARAM_HAS_LLC
            | uapi::I915_PARAM_HAS_WAIT_TIMEOUT
            | uapi::I915_PARAM_HAS_SEMAPHORES
            | uapi::I915_PARAM_HAS_EXEC_NO_RELOC
            | uapi::I915_PARAM_HAS_EXEC_HANDLE_LUT
            | uapi::I915_PARAM_HAS_EXEC_SOFTPIN
            | uapi::I915_PARAM_HAS_EXEC_ASYNC
            | uapi::I915_PARAM_HAS_EXEC_CAPTURE
            | uapi::I915_PARAM_HAS_EXEC_BATCH_FIRST
            | uapi::I915_PARAM_HAS_EXEC_FENCE
            | uapi::I915_PARAM_HAS_EXEC_FENCE_ARRAY
            | uapi::I915_PARAM_HAS_EXEC_TIMELINE_FENCES
            | uapi::I915_PARAM_HAS_CONTEXT_ISOLATION
            | uapi::I915_PARAM_MMAP_GTT_COHERENT
            | uapi::I915_PARAM_HAS_COHERENT_RINGS
            | uapi::I915_PARAM_HAS_GEN7_SOL_RESET
            | uapi::I915_PARAM_HAS_EXEC_CONSTANTS => 1,
            // Full 48-bit per-client address spaces.
            uapi::I915_PARAM_HAS_ALIASING_PPGTT => 2,
            // A scheduler that honours context priorities and mid-batch ELSP preemption.
            uapi::I915_PARAM_HAS_SCHEDULER => {
                (uapi::I915_SCHEDULER_CAP_ENABLED
                    | uapi::I915_SCHEDULER_CAP_PRIORITY
                    | uapi::I915_SCHEDULER_CAP_PREEMPTION) as i32
            }
            uapi::I915_PARAM_SLICE_MASK => 1,
            uapi::I915_PARAM_SUBSLICE_MASK => reg.topology.0.into(),
            uapi::I915_PARAM_SUBSLICE_TOTAL => reg.topology.0.count_ones() as i32,
            uapi::I915_PARAM_EU_TOTAL => (reg.topology.0.count_ones() * reg.topology.1.count_ones()) as i32,
            uapi::I915_PARAM_MMAP_GTT_VERSION => 4,
            uapi::I915_PARAM_MMAP_VERSION => 1,
            // Ticks per second of the engines' timestamp counters.
            uapi::I915_PARAM_CS_TIMESTAMP_FREQUENCY => 19_200_000,
            uapi::I915_PARAM_HUC_STATUS => reg.engine.lock().huc_status(),
            uapi::I915_PARAM_HAS_BLT
            | uapi::I915_PARAM_HAS_BSD2
            | uapi::I915_PARAM_HAS_SECURE_BATCHES
            | uapi::I915_PARAM_HAS_PINNED_BATCHES
            | uapi::I915_PARAM_HAS_RESOURCE_STREAMER
            | uapi::I915_PARAM_HAS_POOLED_EU
            | uapi::I915_PARAM_HAS_EXEC_SUBMIT_FENCE
            | uapi::I915_PARAM_HAS_USERPTR_PROBE
            | uapi::I915_PARAM_NUM_FENCES_AVAIL
            | uapi::I915_PARAM_HAS_OVERLAY
            | uapi::I915_PARAM_HAS_PAGEFLIPPING
            | uapi::I915_PARAM_HAS_WT => 0,
            _ if req.param == PARAM_SELF_CHECK => {
                reg.engine.lock().self_check()?;
                0
            }
            // Performance counters and frequency hints: not offered.
            // (58 is the state of protected content, which has no name in every header.)
            uapi::I915_PARAM_PERF_REVISION | uapi::I915_PARAM_HAS_CONTEXT_FREQ_HINT | 58 => return Err(ENODEV),
            _ if req.param == PARAM_FREQUENCY => reg.engine.lock().frequency()? as i32,
            _ if req.param == PARAM_C6_RESIDENCY => reg.engine.lock().c6_residency()? as i32,
            _ => return Err(unknown(reg, "parameter", req.param as u64)),
        };
        user(req.value as u64, 4).writer().write(&value)?;
        Ok(0)
    }

    fn new_object(dev: &I915RsDevice<Registered>, size: u64, file: &DrmFile) -> Result<u32> {
        let size = usize::try_from(size).map_err(|_| EINVAL)?;
        let size = page::page_align(size).filter(|&s| s > 0 && s as u64 <= VA_SIZE / 2).ok_or(EINVAL)?;
        let bo = Bo::new(dev, size, shmem::ObjectConfig::default(), ())?;
        bo.create_handle(file)
    }

    pub(crate) fn gem_create(
        dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_create,
        file: &DrmFile,
    ) -> Result<u32> {
        req.handle = Self::new_object(dev, req.size, file)?;
        req.size = req.size.next_multiple_of(page::PAGE_SIZE as u64);
        Ok(0)
    }

    pub(crate) fn gem_create_ext(
        dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_create_ext,
        file: &DrmFile,
    ) -> Result<u32> {
        // Extensions: where to place the buffer (there is only system
        // memory) and its cache attributes (there is one kind of mapping).
        // Protected content is not offered.
        let mut next = req.extensions;
        for _ in 0..MAX_EXTENSIONS {
            if next == 0 {
                break;
            }
            let mut reader = user(next, 16).reader();
            let following: u64 = reader.read()?;
            let name: u32 = reader.read()?;
            if name == uapi::I915_GEM_CREATE_EXT_PROTECTED_CONTENT {
                return Err(ENODEV);
            }
            next = following;
        }
        if next != 0 {
            return Err(E2BIG); // a chain longer than any honest one (or a loop)
        }
        if req.flags != 0 {
            return Err(EINVAL);
        }
        req.handle = Self::new_object(dev, req.size, file)?;
        req.size = req.size.next_multiple_of(page::PAGE_SIZE as u64);
        Ok(0)
    }

    pub(crate) fn mmap_offset(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_mmap_offset,
        file: &DrmFile,
    ) -> Result<u32> {
        // Every kind of mapping asked for is served by the same cached one.
        let bo = Bo::lookup_handle(file, req.handle)?;
        if bo.is_purged() {
            return Err(EINVAL);
        }
        req.offset = bo.create_mmap_offset()?;
        Ok(0)
    }

    /// Handles the parameters a context can be given. Most only tune a
    /// scheduler this driver does not have, and are accepted as they are.
    fn set_param(reg: &RegData<'_>, state: &mut State, id: u32, param: u64, value: u64, size: u32) -> Result {
        let context = state.contexts.get_mut(&id).ok_or(ENOENT)?;
        match param as u32 {
            uapi::I915_CONTEXT_PARAM_ENGINES => {
                // An extension pointer, then (class, instance) pairs.
                let count = (size as usize).checked_sub(8).ok_or(EINVAL)? / 4;
                if count == 0 || count > MAX_ENGINES {
                    return Err(EINVAL);
                }
                let mut reader = user(value, size as usize).reader();
                if reader.read::<u64>()? != 0 {
                    return Err(EINVAL); // no balancing or bonding between engines
                }
                let mut engines = KVec::with_capacity(count, GFP_KERNEL)?;
                for _ in 0..count {
                    let number: u16 = reader.read()?;
                    let instance: u16 = reader.read()?;
                    if instance != 0 {
                        return Err(EINVAL);
                    }
                    engines.push(class(number)?, GFP_KERNEL)?;
                }
                context.engines = Some(engines);
                Ok(())
            }
            uapi::I915_CONTEXT_PARAM_PRIORITY => {
                let priority = value as i64;
                if size != 0 || !(-1023..=1023).contains(&priority) {
                    return Err(EINVAL);
                }
                // Going ahead of everyone else is for the privileged (a
                // compositor, say), as it is with i915.
                if priority > 0 && !kernel::capability::sys_nice() {
                    return Err(EPERM);
                }
                context.priority = priority as i32;
                Ok(())
            }
            uapi::I915_CONTEXT_PARAM_RECOVERABLE
            | uapi::I915_CONTEXT_PARAM_PERSISTENCE
            | uapi::I915_CONTEXT_PARAM_BANNABLE
            | uapi::I915_CONTEXT_PARAM_NO_ERROR_CAPTURE
            | uapi::I915_CONTEXT_PARAM_RINGSIZE
            | uapi::I915_CONTEXT_PARAM_NO_ZEROMAP
            | uapi::I915_CONTEXT_PARAM_VM => Ok(()),
            // Clients try protected content and go on without it.
            uapi::I915_CONTEXT_PARAM_PROTECTED_CONTENT => Err(ENODEV),
            _ => Err(unknown(reg, "context parameter", param)),
        }
    }

    fn new_context(state: &mut State) -> Result<u32> {
        if state.count >= MAX_CONTEXTS {
            return Err(ENOSPC);
        }
        let id = state.next_context;
        // (Ids are never reused: a client that has used them all up gets no more.)
        let next = id.checked_add(1).ok_or(ENOSPC)?;
        state.contexts.try_create_and_insert(id, Context::new(), GFP_KERNEL_ACCOUNT)?;
        state.next_context = next;
        state.count += 1;
        Ok(id)
    }

    pub(crate) fn context_create_ext(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_context_create_ext,
        file: &DrmFile,
    ) -> Result<u32> {
        // Read the extension chain before taking the lock: it is user memory.
        let mut params = KVec::new();
        let mut next = if req.flags & uapi::I915_CONTEXT_CREATE_FLAGS_USE_EXTENSIONS != 0 { req.extensions } else { 0 };
        for _ in 0..MAX_EXTENSIONS {
            if next == 0 {
                break;
            }
            // struct i915_user_extension, then struct drm_i915_gem_context_param.
            let mut reader = user(next, 56).reader();
            let following: u64 = reader.read()?;
            let name: u32 = reader.read()?;
            if name != uapi::I915_CONTEXT_CREATE_EXT_SETPARAM {
                return Err(EINVAL);
            }
            reader.skip(4 + 16)?;
            let _id: u32 = reader.read()?;
            let size: u32 = reader.read()?;
            let param: u64 = reader.read()?;
            let value: u64 = reader.read()?;
            params.push((param, value, size), GFP_KERNEL)?;
            next = following;
        }
        if next != 0 {
            return Err(E2BIG);
        }
        // Engine maps are user memory too.
        let this = file.inner();
        let mut state = this.state.lock();
        let id = Self::new_context(&mut state)?;
        for &(param, value, size) in params.iter() {
            if let Err(e) = Self::set_param(reg, &mut state, id, param, value, size) {
                state.contexts.remove(&id);
                state.count = state.count.saturating_sub(1);
                return Err(e);
            }
        }
        req.ctx_id = id;
        Ok(0)
    }

    pub(crate) fn context_destroy(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_context_destroy,
        file: &DrmFile,
    ) -> Result<u32> {
        if req.ctx_id == 0 {
            return Err(ENOENT);
        }
        let this = file.inner();
        let mut state = this.state.lock();
        let context = state.contexts.remove(&req.ctx_id).ok_or(ENOENT)?;
        state.count = state.count.saturating_sub(1);
        if wedged() {
            // A GPU out of control may still be using its state images.
            core::mem::forget(context);
        }
        Ok(0)
    }

    pub(crate) fn context_setparam(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_context_param,
        file: &DrmFile,
    ) -> Result<u32> {
        Self::set_param(reg, &mut file.inner().state.lock(), req.ctx_id, req.param, req.value, req.size)?;
        Ok(0)
    }

    pub(crate) fn context_getparam(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_context_param,
        file: &DrmFile,
    ) -> Result<u32> {
        let priority = file.inner().state.lock().contexts.get(&req.ctx_id).ok_or(ENOENT)?.priority;
        req.size = 0;
        req.value = match req.param as u32 {
            uapi::I915_CONTEXT_PARAM_GTT_SIZE => VA_SIZE,
            // The one address space every context of the client shares.
            uapi::I915_CONTEXT_PARAM_VM => 1,
            uapi::I915_CONTEXT_PARAM_RECOVERABLE | uapi::I915_CONTEXT_PARAM_BANNABLE => 1,
            uapi::I915_CONTEXT_PARAM_PRIORITY => priority as i64 as u64,
            uapi::I915_CONTEXT_PARAM_PERSISTENCE
            | uapi::I915_CONTEXT_PARAM_NO_ERROR_CAPTURE
            | uapi::I915_CONTEXT_PARAM_NO_ZEROMAP => 0,
            // Powering down parts of the render engine: not offered.
            uapi::I915_CONTEXT_PARAM_SSEU => return Err(ENODEV),
            _ => return Err(unknown(reg, "context parameter read", req.param)),
        };
        Ok(0)
    }

    pub(crate) fn vm_create(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_vm_control,
        _file: &DrmFile,
    ) -> Result<u32> {
        // A client has one address space; this names it.
        req.vm_id = 1;
        Ok(0)
    }

    pub(crate) fn vm_destroy(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_vm_control,
        _file: &DrmFile,
    ) -> Result<u32> {
        if req.vm_id == 1 { Ok(0) } else { Err(ENOENT) }
    }

    pub(crate) fn execbuffer2(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_execbuffer2,
        file: &DrmFile,
    ) -> Result<u32> {
        let this = file.inner();
        let flags = req.flags;
        let known = uapi::I915_EXEC_RING_MASK as u64
            | uapi::I915_EXEC_BSD_MASK as u64
            | uapi::I915_EXEC_NO_RELOC as u64
            | uapi::I915_EXEC_HANDLE_LUT as u64
            | uapi::I915_EXEC_BATCH_FIRST as u64
            | uapi::I915_EXEC_FENCE_IN as u64
            | uapi::I915_EXEC_FENCE_OUT as u64
            | uapi::I915_EXEC_FENCE_ARRAY as u64
            | uapi::I915_EXEC_USE_EXTENSIONS as u64
            | uapi::I915_EXEC_CONSTANTS_MASK as u64;
        if flags & !known != 0 {
            return Err(unknown(reg, "submission flags", flags & !known));
        }
        let has_fence_in = flags & uapi::I915_EXEC_FENCE_IN as u64 != 0;
        let has_fence_out = flags & uapi::I915_EXEC_FENCE_OUT as u64 != 0;
        let has_fence_array = flags & uapi::I915_EXEC_FENCE_ARRAY as u64 != 0;
        let has_extensions = flags & uapi::I915_EXEC_USE_EXTENSIONS as u64 != 0;
        if has_fence_array && has_extensions {
            return Err(EINVAL);
        }
        let count = req.buffer_count as usize;
        if count == 0 || count > MAX_OBJECTS {
            return Err(EINVAL);
        }

        // The buffers of the batch: handle and the address the client wants
        // each at. Relocations are not offered: every buffer must be pinned.
        let mut wanted = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut reader = user(req.buffers_ptr, count * 56).reader();
        for _ in 0..count {
            let first: u64 = reader.read()?;
            reader.skip(16)?;
            let offset: u64 = reader.read()?;
            let object_flags: u64 = reader.read()?;
            reader.skip(16)?;
            let (handle, relocations) = (first as u32, (first >> 32) as u32);
            if relocations != 0 || object_flags & uapi::EXEC_OBJECT_PINNED as u64 == 0 {
                return Err(unknown(reg, "buffer without a fixed address, flags", object_flags));
            }
            // Addresses come sign-extended from bit 47.
            let write = object_flags & uapi::EXEC_OBJECT_WRITE as u64 != 0;
            wanted.push((handle, offset & (VA_SIZE - 1), write), GFP_KERNEL)?;
        }
        let batch = if flags & uapi::I915_EXEC_BATCH_FIRST as u64 != 0 { 0 } else { count - 1 };
        let (start, length) = (req.batch_start_offset as u64, req.batch_len as u64);

        // Sync objects (binary or timeline) to wait for before, and to signal after.
        let mut fences: KVec<(u32, u32, u64)> = KVec::new();
        if has_fence_array {
            let fence_count = req.num_cliprects as usize;
            if fence_count > MAX_FENCES {
                return Err(EINVAL);
            }
            let mut reader = user(req.cliprects_ptr, fence_count * 8).reader();
            for _ in 0..fence_count {
                let handle: u32 = reader.read()?;
                let what: u32 = reader.read()?;
                fences.push((handle, what, 0), GFP_KERNEL)?;
            }
        } else if has_extensions {
            if req.num_cliprects != 0 {
                return Err(EINVAL);
            }
            let mut next = req.cliprects_ptr;
            for _ in 0..MAX_EXTENSIONS {
                if next == 0 {
                    break;
                }
                // struct drm_i915_gem_execbuffer_ext_timeline_fences (56 bytes):
                // base (next: u64, name: u32, flags: u32, rsvd: [u32; 4] = 32 bytes),
                // fence_count: u64, handles_ptr: u64, value_ptr: u64.
                let mut reader = user(next, 56).reader();
                let following: u64 = reader.read()?;
                let name: u32 = reader.read()?;
                reader.skip(4 + 16)?;
                if name != uapi::DRM_I915_GEM_EXECBUFFER_EXT_TIMELINE_FENCES {
                    return Err(unknown(reg, "execbuffer extension", name as u64));
                }
                let fence_count = usize::try_from(reader.read::<u64>()?).map_err(|_| EINVAL)?;
                let handles_ptr: u64 = reader.read()?;
                let value_ptr: u64 = reader.read()?;
                if fence_count > MAX_FENCES || fences.len().saturating_add(fence_count) > MAX_FENCES {
                    return Err(EINVAL);
                }
                if fence_count > 0 {
                    let mut h_reader = user(handles_ptr, fence_count * 8).reader();
                    let mut v_reader = user(value_ptr, fence_count * 8).reader();
                    for _ in 0..fence_count {
                        let handle: u32 = h_reader.read()?;
                        let what: u32 = h_reader.read()?;
                        let point: u64 = v_reader.read()?;
                        fences.push((handle, what, point), GFP_KERNEL)?;
                    }
                }
                next = following;
            }
            if next != 0 {
                return Err(E2BIG);
            }
        }
        let context_id = req.rsvd1 as u32;
        let (image, vm, which, priority) = {
            let mut state = this.state.lock();
            let state = &mut *state;
            let context = state.contexts.get_mut(&context_id).ok_or(ENOENT)?;
            let selector = (flags & uapi::I915_EXEC_RING_MASK as u64) as usize;
            let which = match &context.engines {
                Some(engines) => *engines.get(selector).ok_or(EINVAL)?,
                None => match selector as u32 {
                    uapi::I915_EXEC_DEFAULT | uapi::I915_EXEC_RENDER => Which::Render,
                    uapi::I915_EXEC_BSD => Which::Video,
                    uapi::I915_EXEC_VEBOX => Which::Enhance,
                    _ => return Err(EINVAL),
                },
            };
            let vm = match &state.vm {
                Some(vm) => vm.clone(),
                None => {
                    let vm = Arc::pin_init(new_mutex!(Vm::new(reg.pdev.as_ref())?), GFP_KERNEL)?;
                    state.vm.insert(vm).clone()
                }
            };
            let slot = &mut context.images[which as usize];
            let image = match slot {
                Some(image) => image.clone(),
                None => {
                    let image = Arc::pin_init(new_mutex!(ContextImage::new(reg.pdev.as_ref(), which)?), GFP_KERNEL)?;
                    slot.insert(image).clone()
                }
            };
            (image, vm, which, context.priority)
        };
        let lane = which as usize;

        // A sync object to wait for holds the fence of an earlier job. If
        // that is a job of this device, the new job is made to follow it
        // (on its own engine, by not being put ahead of it); a job of
        // another device is waited for here.
        let mut after = [0u64; 3];
        if has_fence_in {
            let in_fd = (req.rsvd2 & 0xffff_ffff) as i32;
            if let Some((_, fence_number)) = fence::sync_file_wait(in_fd, msecs_to_jiffies(10_000))? {
                let (number, other) = crate::engine::job_of(fence_number);
                if other < after.len() {
                    after[other] = after[other].max(number);
                }
            }
        }
        for &(handle, what, point) in fences.iter() {
            if what & uapi::I915_EXEC_FENCE_WAIT == 0 {
                continue;
            }
            let Some((_, fence_number, ours)) = syncobj::fence_of_point(file, handle, point)? else { continue };
            if ours {
                let (number, other) = crate::engine::job_of(fence_number);
                if other < after.len() {
                    after[other] = after[other].max(number);
                }
            } else {
                syncobj::wait_point(file, handle, point, msecs_to_jiffies(10_000))?;
            }
        }

        // A client (or process opening many FDs) that submits faster than the
        // GPU works waits here, so pending jobs and pinned memory stay bounded.
        let mut waited = 0;
        loop {
            let fd_ok = {
                let vm = vm.lock();
                if vm.banned() {
                    return Err(EIO);
                }
                vm.pending() < MAX_PENDING
            };
            let quota_ok = fd_ok
                && (crate::engine::pending_total() < MAX_TGID_PENDING
                    || crate::engine::with_engine(&reg.engine, |engine| {
                        let (by_tgid, total) = engine.pending_counts(this.tgid);
                        if by_tgid < MAX_TGID_PENDING && total < MAX_GLOBAL_PENDING {
                            true
                        } else {
                            engine.pump();
                            let (by_tgid, total) = engine.pending_counts(this.tgid);
                            by_tgid < MAX_TGID_PENDING && total < MAX_GLOBAL_PENDING
                        }
                    }));
            if quota_ok {
                break;
            }
            if !fd_ok {
                crate::engine::with_engine(&reg.engine, |e| e.pump());
            }
            waited += 1;
            if waited > 200 {
                return Err(EAGAIN);
            }
            fsleep(Delta::from_millis(1));
        }

        // Place the buffers. A job of this client may be running: it sees
        // new buffers appear, which it has no reason to look at.
        // The handles are looked up under the address space's lock, which
        // closing a handle takes too: a buffer whose handle is closed
        // meanwhile is then either not found here, or unbound by the close
        // after it was bound here, but never left bound without a handle.
        let mut kept = KVec::with_capacity(count, GFP_KERNEL_ACCOUNT)?;
        let mut batch_at = None;
        let vm_gen = {
            let mut vm = vm.lock();
            for (i, &(handle, address, _)) in wanted.iter().enumerate() {
                let bo = Bo::lookup_handle(file, handle)?;
                if bo.is_purged() {
                    return Err(EINVAL);
                }
                if i == batch && bo.is_dumb() {
                    return Err(ENOENT);
                }
                vm.bind(reg.pdev.as_ref(), &bo, address, bo.size())?;
                if i == batch {
                    batch_at = Some((address, bo.size() as u64));
                }
                kept.push(bo, GFP_KERNEL_ACCOUNT)?;
            }
            vm.generation()
        };
        let (batch_base, batch_size) = batch_at.ok_or(EINVAL)?;
        if start % 8 != 0 || start >= batch_size || length > batch_size - start {
            return Err(EINVAL);
        }
        // (Within the buffer, which `bind` found to lie inside the address space.)
        let batch_address = batch_base + start;

        let mut out_fence = if has_fence_out { Some(fence::OutFenceFd::reserve()?) } else { None };

        let installed_fd = crate::engine::with_engine(&reg.engine, |engine| {
            engine.reserve(which)?;
            let (fence, number) = engine.new_fence(&image.lock())?;
            // Whoever waits for one of the buffers, or for a sync object the
            // client named, from now on waits for this job.
            let mut installed_fd = None;
            let announced = (|| -> Result {
                for (bo, &(_, _, write)) in kept.iter().zip(wanted.iter()) {
                    fence::attach(&**bo, &fence, write)?;
                }
                for &(handle, what, point) in fences.iter() {
                    if what & uapi::I915_EXEC_FENCE_SIGNAL != 0 {
                        syncobj::add_point(file, handle, point, &fence)?;
                    }
                }
                if let Some(out) = out_fence.take() {
                    installed_fd = Some(out.install(&fence)?);
                }
                Ok(())
            })();
            // If that failed half-way, some already wait for the fence. It must
            // not signal before the fences of earlier jobs do, so the job goes
            // into the queue all the same, to fail when its turn comes.
            // The jobs on other engines that this one has to follow because of
            // the buffers it shares with them.
            for (bo, &(_, _, write)) in kept.iter().zip(wanted.iter()) {
                bo.schedule(lane, number, write, &mut after);
            }
            vm.lock().job_submitted();
            engine.submit(
                which,
                Job {
                    image,
                    vm,
                    vm_gen,
                    batch: batch_address,
                    objects: kept,
                    fence,
                    error: announced.err(),
                    number,
                    after,
                    priority,
                    tgid: this.tgid,
                    depth: 0,
                    signalled: false,
                    client_busy: this.busy_ns.clone(),
                },
            );
            announced.map(|()| installed_fd)
        })?;
        if let Some(fd) = installed_fd {
            req.rsvd2 = (req.rsvd2 & 0xffff_ffff) | ((fd as u64) << 32);
        }
        Ok(0)
    }

    /// Waits until no job uses `bo`, for at most `millis` (forever if
    /// negative). `ETIME` if the time runs out.
    fn wait_idle(reg: &RegData<'_>, bo: &Bo, millis: i64) -> Result {
        if !fence::busy(bo) {
            return Ok(());
        }
        crate::engine::with_engine(&reg.engine, |e| {
            e.pump();
            if millis != 0 && fence::busy(bo) {
                e.boost();
            }
        });
        if !fence::busy(bo) {
            return Ok(());
        }
        let mut left = if millis < 0 { i64::MAX } else { millis };
        loop {
            if left == 0 {
                return Err(ETIME);
            }
            // In slices, so that a job that hangs is noticed (see `pump`)
            // even if the GPU never interrupts again.
            let slice = left.min(100);
            match fence::wait(bo, msecs_to_jiffies(slice as u32)) {
                Ok(()) => return Ok(()),
                Err(e) if e == ETIME => left -= slice,
                Err(e) => return Err(e),
            }
            // (As if the GPU had interrupted: should an interrupt ever go
            // missing, this is what gets them going again.)
            crate::engine::with_engine(&reg.engine, |e| e.interrupt(true));
            if !fence::busy(bo) {
                return Ok(());
            }
        }
    }

    pub(crate) fn gem_wait(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_wait,
        file: &DrmFile,
    ) -> Result<u32> {
        let bo = Bo::lookup_handle(file, req.bo_handle)?;
        let millis = if req.timeout_ns < 0 { -1 } else { req.timeout_ns.saturating_add(999_999) / 1_000_000 };
        Self::wait_idle(reg, &bo, millis)?;
        Ok(0)
    }

    pub(crate) fn gem_busy(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_busy,
        file: &DrmFile,
    ) -> Result<u32> {
        let bo = Bo::lookup_handle(file, req.handle)?;
        crate::engine::with_engine(&reg.engine, |e| e.pump());
        // (i915 says which engines; clients only ask whether any.)
        req.busy = if fence::busy(&*bo) { 1 << 16 } else { 0 };
        Ok(0)
    }

    pub(crate) fn set_domain(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_set_domain,
        file: &DrmFile,
    ) -> Result<u32> {
        // CPU and GPU share their caches here: nothing to flush. But the
        // caller is about to use the buffer from the CPU, and expects the
        // GPU to be done with it.
        let bo = Bo::lookup_handle(file, req.handle)?;
        Self::wait_idle(reg, &bo, -1)?;
        Ok(0)
    }

    pub(crate) fn madvise(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_madvise,
        file: &DrmFile,
    ) -> Result<u32> {
        let bo = Bo::lookup_handle(file, req.handle)?;
        match req.madv {
            uapi::I915_MADV_DONTNEED => {
                let retained = bo.set_dontneed();
                if retained && !bo.is_dumb() {
                    if !fence::busy(&*bo) {
                        if let Some(vm) = file.inner().unbind(&bo) {
                            crate::engine::with_engine(&reg.engine, |e| e.reap_vm(&vm));
                        }
                    }
                    reg.purge_pool.lock().push(bo);
                }
                req.retained = u32::from(retained);
                Ok(0)
            }
            uapi::I915_MADV_WILLNEED => {
                let retained = bo.set_willneed();
                if retained {
                    reg.purge_pool.lock().remove(&bo);
                }
                req.retained = u32::from(retained);
                Ok(0)
            }
            _ => Err(EINVAL),
        }
    }

    pub(crate) fn get_tiling(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_get_tiling,
        file: &DrmFile,
    ) -> Result<u32> {
        let bo = Bo::lookup_handle(file, req.handle)?;
        req.tiling_mode = bo.tiling();
        req.swizzle_mode = uapi::I915_BIT_6_SWIZZLE_NONE;
        req.phys_swizzle_mode = uapi::I915_BIT_6_SWIZZLE_NONE;
        Ok(0)
    }

    pub(crate) fn set_tiling(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_set_tiling,
        file: &DrmFile,
    ) -> Result<u32> {
        let bo = Bo::lookup_handle(file, req.handle)?;
        match req.tiling_mode {
            uapi::I915_TILING_NONE | uapi::I915_TILING_X | uapi::I915_TILING_Y => {
                bo.set_tiling(req.tiling_mode);
            }
            _ => return Err(EINVAL),
        }
        req.swizzle_mode = uapi::I915_BIT_6_SWIZZLE_NONE;
        Ok(0)
    }

    pub(crate) fn get_aperture(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_gem_get_aperture,
        _file: &DrmFile,
    ) -> Result<u32> {
        req.aper_size = 1 << 32;
        req.aper_available_size = 1 << 32;
        Ok(0)
    }

    pub(crate) fn reg_read(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_reg_read,
        _file: &DrmFile,
    ) -> Result<u32> {
        // The one register user space may read: the render engine's timestamp.
        const RENDER_TIMESTAMP: u64 = 0x2358;
        if req.offset & !3 != RENDER_TIMESTAMP {
            return Err(EINVAL);
        }
        req.val = reg.engine.lock().timestamp(Which::Render)?;
        Ok(0)
    }

    pub(crate) fn reset_stats(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        req: &mut uapi::drm_i915_reset_stats,
        file: &DrmFile,
    ) -> Result<u32> {
        let this = file.inner();
        let state = this.state.lock();
        let context = state.contexts.get(&req.ctx_id).ok_or(ENOENT)?;
        // How many of the context's batches had to be stopped by a reset.
        let mut hung = 0;
        for image in context.images.iter().flatten() {
            hung += image.lock().hung();
        }
        req.reset_count = 0;
        req.batch_active = hung;
        req.batch_pending = 0;
        Ok(0)
    }

    pub(crate) fn query(
        _dev: &I915RsDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_query,
        _file: &DrmFile,
    ) -> Result<u32> {
        let count = req.num_items as usize;
        if req.flags != 0 || count > 64 {
            return Err(EINVAL);
        }
        for i in 0..count {
            // struct drm_i915_query_item: id, length, flags, data pointer.
            // (Wrapping: an address that wraps is just one that cannot be read.)
            let item = req.items_ptr.wrapping_add((i * 24) as u64);
            let mut reader = user(item, 24).reader();
            let id: u64 = reader.read()?;
            let length: i32 = reader.read()?;
            reader.skip(4)?;
            let data: u64 = reader.read()?;
            let answer = Self::query_item(reg, id, length, data);
            let length = match answer {
                Ok(n) => n,
                Err(e) => e.to_errno(),
            };
            user(item.wrapping_add(8), 4).writer().write(&length)?;
        }
        Ok(0)
    }

    /// Answers one query: the size of the answer if `length` is zero, else
    /// the answer itself, written to `data`.
    fn query_item(reg: &RegData<'_>, id: u64, length: i32, data: u64) -> Result<i32> {
        match id as u32 {
            uapi::DRM_I915_QUERY_ENGINE_INFO => {
                // A 16-byte header, then 56 bytes per engine.
                let engines = [
                    uapi::drm_i915_gem_engine_class_I915_ENGINE_CLASS_RENDER,
                    uapi::drm_i915_gem_engine_class_I915_ENGINE_CLASS_VIDEO,
                    uapi::drm_i915_gem_engine_class_I915_ENGINE_CLASS_VIDEO_ENHANCE,
                ];
                let size = 16 + 56 * engines.len();
                if length == 0 {
                    return Ok(size as i32);
                }
                if (length as usize) < size {
                    return Err(EINVAL);
                }
                let mut writer = user(data, size).writer();
                writer.write(&(engines.len() as u32))?;
                writer.write(&[0u32; 3])?;
                for class in engines {
                    writer.write(&(class as u16))?; // class
                    writer.write(&0u16)?; // instance
                    writer.write(&0u32)?;
                    writer.write(&0u64)?; // flags
                    writer.write(&0u64)?; // capabilities
                    writer.write(&[0u64; 4])?; // logical instance, reserved
                }
                Ok(size as i32)
            }
            uapi::DRM_I915_QUERY_TOPOLOGY_INFO => {
                // Eight 16-bit fields, then bit masks: slices, subslices of
                // the one slice, execution units of each of six subslices.
                const SUBSLICES: usize = 6;
                let size = 16 + 1 + 1 + 2 * SUBSLICES;
                if length == 0 {
                    return Ok(size as i32);
                }
                if (length as usize) < size {
                    return Err(EINVAL);
                }
                let (subslices, units) = reg.topology;
                let mut writer = user(data, size).writer();
                // flags, slices, subslices, units per subslice; then where
                // the subslice and unit masks start and how wide each is.
                writer.write(&[0u16, 1, SUBSLICES as u16, 16, 1, 1, 2, 2])?;
                writer.write(&1u8)?;
                writer.write(&subslices)?;
                for subslice in 0..SUBSLICES {
                    writer.write(&if subslices & 1 << subslice != 0 { units } else { 0 })?;
                }
                Ok(size as i32)
            }
            // What memory there is (system memory only) and the blob of
            // hardware facts newer GPUs have: clients do without.
            // Nor are performance counters or firmware-based scheduling here.
            uapi::DRM_I915_QUERY_MEMORY_REGIONS
            | uapi::DRM_I915_QUERY_HWCONFIG_BLOB
            | uapi::DRM_I915_QUERY_PERF_CONFIG
            | uapi::DRM_I915_QUERY_GUC_SUBMISSION_VERSION => Err(ENODEV),
            _ => Err(unknown(reg, "query", id)),
        }
    }

    /// For the numbers of the i915 interface that have no meaning here.
    pub(crate) fn unused(
        _dev: &I915RsDevice<Registered>,
        _reg: &RegData<'_>,
        _req: &mut uapi::drm_i915_rs_unused,
        _file: &DrmFile,
    ) -> Result<u32> {
        Err(ENODEV)
    }
}
