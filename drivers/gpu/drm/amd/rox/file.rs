// SPDX-License-Identifier: GPL-2.0

use kernel::{drm, prelude::*};

use crate::driver::{RoxDevice, RoxDrmDriver};

pub(crate) struct RoxFile;

impl drm::file::DriverFile<'_> for RoxFile {
    type Driver = RoxDrmDriver;

    fn open(
        _device: &RoxDevice<drm::Registered>,
        _reg_data: &crate::driver::RoxRegData<'_>,
    ) -> impl PinInit<Self, Error> {
        Ok(Self)
    }
}
