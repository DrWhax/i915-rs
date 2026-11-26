// SPDX-License-Identifier: MIT

//! Per-client state and the ioctls.

use kernel::{
    drm::{
        self,
        gem::{
            shmem,
            BaseObject, //
        },
        Registered, //
    },
    new_mutex,
    page,
    prelude::*,
    sync::{
        atomic::{
            ordering::Relaxed,
            Atomic, //
        },
        Mutex, //
    },
    time::Delta,
    uapi, //
};

use crate::{
    engine::Which,
    driver::{
        RegData,
        VdecDevice,
        VdecDrmDriver, //
    },
    gem::{
        Bo,
        BoArgs, //
    },
    regs::PAGE,
    vm::{
        Vm,
        wedged,
        VA_PAGES, //
    },
};

static NEXT_CLIENT: Atomic<u64> = Atomic::new(1);

/// Longest a batch may run, whatever the client asks for. The engine is
/// shared and the wait cannot be interrupted, so this is also how long one
/// client can hold everyone else up with a batch that never ends.
const MAX_TIMEOUT_MS: u32 = 2_000;

/// One open file: a client with its own GPU address space.
#[pin_data(PinnedDrop)]
pub(crate) struct File {
    id: u64,
    /// Created on first use, when the device is known to be bound.
    #[pin]
    vm: Mutex<Option<Vm>>,
}

pub(crate) type DrmFile = drm::File<File>;

impl drm::file::DriverFile for File {
    type Driver = VdecDrmDriver;

    fn open(_dev: &VdecDevice) -> Result<Pin<KBox<Self>>> {
        KBox::try_pin_init(
            try_pin_init!(Self {
                id: NEXT_CLIENT.fetch_add(1, Relaxed),
                vm <- new_mutex!(None),
            }),
            GFP_KERNEL,
        )
    }
}

#[pinned_drop]
impl PinnedDrop for File {
    fn drop(self: Pin<&mut Self>) {
        // No batch of this client is running: a running EXEC holds the file
        // open. So its buffers and page tables can go, unless a GPU is out
        // of control, in which case nothing it might reach is ever freed.
        if wedged() {
            if let Some(vm) = self.vm.lock().take() {
                vm.leak();
            }
        }
    }
}

impl File {
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    /// Takes `bo` away from the GPU, if it is bound in this client's address space.
    pub(crate) fn unbind(&self, bo: &Bo) {
        if let Some(vm) = &mut *self.vm.lock() {
            vm.unbind(bo);
        }
    }

    pub(crate) fn getparam(
        _dev: &VdecDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_vdec_getparam,
        file: &DrmFile,
    ) -> Result<u32> {
        req.value = match req.param as u32 {
            uapi::I915_VDEC_PARAM_CHIPSET_ID => reg.pdev.device_id().into(),
            uapi::I915_VDEC_PARAM_VA_SIZE => (VA_PAGES as u64) << 12,
            uapi::I915_VDEC_PARAM_SELF_CHECK => {
                // With the engine idle, so that nothing changes underneath.
                let engine = reg.engine.lock();
                engine.self_check()?;
                if let Some(vm) = &*file.inner().vm.lock() {
                    vm.self_check(reg.pdev.as_ref())?;
                }
                0
            }
            _ => return Err(EINVAL),
        };
        Ok(0)
    }

    pub(crate) fn gem_create(
        dev: &VdecDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_vdec_gem_create,
        file: &DrmFile,
    ) -> Result<u32> {
        let size = usize::try_from(req.size).map_err(|_| EINVAL)?;
        let size = page::page_align(size).filter(|&s| s > 0).ok_or(EINVAL)?;
        let pages = u32::try_from(size / PAGE).map_err(|_| EINVAL)?;
        if pages > VA_PAGES {
            return Err(EINVAL);
        }
        let this = file.inner();

        // Buffers the client closed stay allocated until the engine has
        // forgotten them; do that now rather than let them pile up.
        if (*this.vm.lock()).as_ref().is_some_and(Vm::has_retired) {
            let engine = reg.engine.lock();
            engine.invalidate_tlb()?;
            if let Some(vm) = &mut *this.vm.lock() {
                vm.reap();
            }
        }

        let mut guard = this.vm.lock();
        let vm = match &mut *guard {
            Some(vm) => vm,
            none => none.insert(Vm::new(reg.pdev.as_ref())?),
        };
        let first = vm.reserve(pages)?;
        let created = (|| -> Result<u32> {
            let bo = Bo::new(dev, size, shmem::ObjectConfig::default(), BoArgs { owner: this.id, page: first })?;
            let offset = bo.create_mmap_offset()?;
            vm.bind(reg.pdev.as_ref(), (&*bo).into(), first, pages)?;
            req.mmap_offset = offset;
            Ok(0)
        })();
        if let Err(e) = created {
            vm.unreserve(first, pages);
            return Err(e);
        }
        req.gpu_addr = Vm::address(first);
        req.size = size as u64;
        // From here on the address range belongs to the binding.
        let bo = vm.bound_object(first).ok_or(EINVAL)?;
        drop(guard);
        // Creating the handle calls back into `BoData::open`; closing it, into
        // `BoData::close`, which takes the vm lock.
        match bo.create_handle(file) {
            Ok(handle) => {
                if let Some(vm) = &mut *this.vm.lock() {
                    vm.set_handle(first, handle);
                }
                req.handle = handle;
                Ok(0)
            }
            Err(e) => {
                if let Some(vm) = &mut *this.vm.lock() {
                    vm.unbind_page(first);
                }
                Err(e)
            }
        }
    }

    pub(crate) fn exec(
        _dev: &VdecDevice<Registered>,
        reg: &RegData<'_>,
        req: &mut uapi::drm_i915_vdec_exec,
        file: &DrmFile,
    ) -> Result<u32> {
        let this = file.inner();
        let which = Which::from_user(req.engine).ok_or(EINVAL)?;
        let len = req.batch_len as usize;
        let limit = Delta::from_millis(req.timeout_ms.clamp(1, MAX_TIMEOUT_MS).into());

        // One batch at a time: the engine is ours until the batch is done.
        let mut engine = reg.engine.lock();
        let (pml4, batch) = {
            let mut guard = this.vm.lock();
            let vm = (*guard).as_mut().ok_or(ENOENT)?;
            // The handle is looked up in our own records, never in the DRM
            // handle table, which can hold objects that are not ours.
            let (address, size) = vm.lookup(req.handle).ok_or(ENOENT)?;
            if len == 0 || len % 8 != 0 || len > size {
                return Err(EINVAL);
            }
            // The engine is idle. Invalidate its translations, then release
            // what the client unbound earlier.
            engine.invalidate_tlb()?;
            vm.reap();
            (vm.pml4(), address)
        };
        // Without the vm lock, so that the client can close handles
        // meanwhile; those buffers only become scratch for the GPU.
        engine.execute(which, this.id, pml4, batch, limit)?;
        Ok(0)
    }
}
