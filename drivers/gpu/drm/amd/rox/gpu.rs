// SPDX-License-Identifier: GPL-2.0

use kernel::io::Io as _;
use kernel::prelude::*;

use crate::regs::RCC_CONFIG_MEMSIZE;

pub(crate) struct GpuInfo {
    pub(crate) vram_size_mb: u32,
}

impl GpuInfo {
    pub(crate) fn new(io: &crate::soc15::MmioRegion<'_>) -> Result<Self> {
        let vram_size_mb = io.try_read(RCC_CONFIG_MEMSIZE)?.vram_size_mb();

        Ok(Self { vram_size_mb })
    }
}
