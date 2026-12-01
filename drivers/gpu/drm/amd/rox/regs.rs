// SPDX-License-Identifier: GPL-2.0

#![allow(dead_code)]

use kernel::io::Io as _;
use kernel::prelude::*;

pub(crate) struct Register<const OFFSET: usize>;

impl<const OFFSET: usize> Register<OFFSET> {
    #[inline]
    pub(crate) fn read(&self, io: &crate::soc15::MmioRegion<'_>) -> Result<u32> {
        io.try_read32(OFFSET)
    }

    #[inline]
    pub(crate) fn write(&self, io: &crate::soc15::MmioRegion<'_>, value: u32) -> Result {
        io.try_write32(value, OFFSET)
    }
}

pub(crate) const MM_INDEX: Register<0x0> = Register;
pub(crate) const MM_INDEX_HI: Register<0x18> = Register;
pub(crate) const MM_DATA: Register<0x4> = Register;

pub(crate) const RCC_CONFIG_MEMSIZE: Register<0x378C> = Register;
