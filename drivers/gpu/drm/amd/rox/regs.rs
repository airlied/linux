// SPDX-License-Identifier: GPL-2.0

use kernel::io::{register, Region};

register! {
    base: Region;

    /// Address for the MM_DATA VRAM access window. Bit 31 selects 64-bit
    /// addressing; the address bits above [30:0] go to MM_INDEX_HI (see
    /// C's amdgpu_device_mm_access).
    pub(crate) MM_INDEX(u32) @ 0x0 {
        31:31   hi_en => bool;
        30:0    addr;
    }

    /// Data window for MM_INDEX-addressed VRAM dwords.
    pub(crate) MM_DATA(u32) @ 0x4 {
        31:0    value => u32;
    }

    /// Upper address bits for MM_INDEX (bits 63:31 of the VRAM offset).
    pub(crate) MM_INDEX_HI(u32) @ 0x18 {
        31:0    value => u32;
    }

    /// VRAM size in megabytes (amdgpu dword offset 0xDE3).
    pub(crate) RCC_CONFIG_MEMSIZE(u32) @ 0x378C {
        31:0    vram_size_mb => u32;
    }
}
