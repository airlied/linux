// SPDX-License-Identifier: GPL-2.0

use kernel::drm::gem;
use kernel::prelude::*;
use kernel::sync::{SpinLock, static_lock_class};

use crate::driver::{RoxDevice, RoxDrmDriver};

/// The shmem-backed GEM object type used by the driver.
pub(crate) type RoxShmemObject = gem::shmem::Object<RoxObject>;

#[pin_data]
pub(crate) struct RoxObject {
    /// GART VA of this object's page mapping, assigned lazily on the first
    /// GPU access (the ROX_FILL ioctl) and reused afterwards.
    #[pin]
    pub(crate) gpu_addr: SpinLock<Option<u64>>,
}

impl gem::DriverObject for RoxObject {
    type Driver = RoxDrmDriver;
    type Args = ();

    fn new(
        _dev: &RoxDevice,
        _size: usize,
        _args: Self::Args,
    ) -> impl PinInit<Self, Error> {
        try_pin_init!(RoxObject {
            gpu_addr <- SpinLock::new(None, c"rox_obj_gpu_addr", static_lock_class!()),
        })
    }
}
