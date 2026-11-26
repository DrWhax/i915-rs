// SPDX-License-Identifier: MIT

//! Buffers: shmem-backed GEM objects. A client binds a buffer into its own
//! address space when it submits a batch that uses it, and loses the binding
//! when it closes its handle.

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
pub(crate) struct BoData {}

impl gem::DriverObject for BoData {
    type Driver = VdecDrmDriver;
    type Args = ();

    fn new(_dev: &VdecDevice, _size: usize, _args: ()) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {})
    }

    /// The client closed a handle to the buffer: the GPU loses it in that
    /// client's address space. (Should the client hold another handle, the
    /// next batch that names the buffer binds it again.)
    fn close(obj: &Bo, file: &gem::DriverFile<Self>) {
        file.inner().unbind(obj);
    }
}

pub(crate) type Bo = shmem::Object<BoData>;
