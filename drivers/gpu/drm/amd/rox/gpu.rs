// SPDX-License-Identifier: GPL-2.0

use kernel::prelude::*;

use crate::regs;

pub(crate) struct GpuInfo {
    pub(crate) vram_size_mb: u32,
}

impl GpuInfo {
    pub(crate) fn new(io: &kernel::io::Mmio<'_, kernel::io::Region>) -> Result<Self> {
        let vram_size_mb = regs::RCC_CONFIG_MEMSIZE.read(io)?;

        Ok(Self { vram_size_mb })
    }
}
