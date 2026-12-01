// SPDX-License-Identifier: GPL-2.0

#![allow(dead_code)]

use kernel::io::{Io as _, Mmio, Region};
use kernel::prelude::*;

pub(crate) struct Register<const OFFSET: usize>;

impl<const OFFSET: usize> Register<OFFSET> {
    #[inline]
    pub(crate) fn read(&self, io: &Mmio<'_, Region>) -> Result<u32> {
        io.try_read32(OFFSET)
    }

    #[inline]
    pub(crate) fn write(&self, io: &Mmio<'_, Region>, value: u32) -> Result {
        io.try_write32(value, OFFSET)
    }
}

/// VRAM size in megabytes.
/// amdgpu dword offset 0xDE3, byte offset 0x378C.
pub(crate) const RCC_CONFIG_MEMSIZE: Register<0x378C> = Register;
