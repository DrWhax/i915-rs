// SPDX-License-Identifier: MIT

//! Buffers: shmem-backed GEM objects, each bound into the address space of
//! the client that created it for as long as that client holds its handle.

use kernel::{
    drm::gem::{
        self,
        shmem, //
    },
    prelude::*, //
};

use crate::driver::{
    VdecDevice,
    VdecDrmDriver, //
};

#[pin_data]
pub(crate) struct BoData {
    /// Identity of the client that created the buffer.
    pub(crate) owner: u64,
    /// First page of the buffer in that client's address space.
    pub(crate) page: u32,
}

pub(crate) struct BoArgs {
    pub(crate) owner: u64,
    pub(crate) page: u32,
}

impl gem::DriverObject for BoData {
    type Driver = VdecDrmDriver;
    type Args = BoArgs;

    fn new(_dev: &VdecDevice, _size: usize, args: BoArgs) -> impl PinInit<Self, Error> {
        try_pin_init!(Self { owner: args.owner, page: args.page })
    }

    /// A handle is being created. Only the creating client may have one: the
    /// buffer lives in that client's address space and nowhere else.
    fn open(obj: &Bo, file: &gem::DriverFile<Self>) -> Result {
        if file.inner().id() == obj.owner {
            Ok(())
        } else {
            Err(EACCES)
        }
    }

    /// The client closed its handle: the GPU loses the buffer.
    fn close(obj: &Bo, file: &gem::DriverFile<Self>) {
        if file.inner().id() == obj.owner {
            file.inner().unbind(obj.page);
        }
    }
}

pub(crate) type Bo = shmem::Object<BoData>;
