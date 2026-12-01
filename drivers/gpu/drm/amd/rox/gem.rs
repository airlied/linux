// SPDX-License-Identifier: GPL-2.0

use kernel::drm::gem;
use kernel::prelude::*;

use crate::driver::{RoxDevice, RoxDrmDriver};

#[pin_data]
pub(crate) struct RoxObject {}

impl gem::DriverObject for RoxObject {
    type Driver = RoxDrmDriver;
    type Args = ();

    fn new(_dev: &RoxDevice, _size: usize, _args: Self::Args) -> impl PinInit<Self, Error> {
        try_pin_init!(RoxObject {})
    }
}
