// SPDX-License-Identifier: GPL-2.0

//! Minimal GART: a VMID0 page table giving the GPU access to coherent
//! system-memory buffers.
//!
//! The page table lives in **VRAM** (written by the CPU through the
//! MM_INDEX/MM_DATA BAR5 window) — mirroring the C driver's VRAM-table
//! support (`amdgpu_gmc_get_pde_for_bo`'s VRAM case). The window sits at
//! GPU VA 0 like the C driver's BEST_FIT placement, and buffers are mapped
//! at bump-allocated VAs pointing at their DMA addresses.

use kernel::bitfield;
use kernel::io::Io as _;
use kernel::num::Bounded;
use kernel::prelude::*;

const PAGE_SIZE: u64 = 4096;

bitfield! {
    /// gfx12 GART PTE encoding. The base flags match `gmc_v12_0.c`
    /// `gart_pte_flags` (IS_PTE | MTYPE_UC | EXECUTABLE), the per-page
    /// flags match `amdgpu_ttm_tt_pte_flags` for cached sysmem pages
    /// (VALID | SYSTEM | SNOOPED | READABLE | WRITEABLE). The page
    /// address is always 4K-aligned, so its low offset bits double as
    /// the flag field.
    pub(crate) struct Pte(u64) {
        0:0     valid => bool;
        1:1     system => bool;
        2:2     snooped => bool;
        4:4     executable => bool;
        5:5     readable => bool;
        6:6     writeable => bool;
        /// Page-aligned physical address, in page units.
        51:12   page;
        /// Memory type (3 = UC).
        55:54   mtype;
        63:63   is_pte => bool;
    }
}

impl Pte {
    /// A VRAM PTE: IS_PTE | MTYPE_UC | RW | EXEC | VALID (no
    /// SYSTEM/SNOOPED). `phys` is in the VM walker's physical space.
    fn vram(phys: u64) -> Result<Self> {
        Ok(Self::zeroed()
            .with_is_pte(true)
            .with_const_mtype::<3>()
            .with_writeable(true)
            .with_readable(true)
            .with_executable(true)
            .with_valid(true)
            .with_page(Bounded::<u64, 40>::try_new(phys >> 12).ok_or(EINVAL)?))
    }

    /// A cached-system-memory PTE: the VRAM flags plus SYSTEM | SNOOPED.
    fn sysmem(phys: u64) -> Result<Self> {
        Ok(Self::vram(phys)?.with_system(true).with_snooped(true))
    }
}

pub(crate) struct Gart {
    /// MC address of the page table in VRAM (for reference/diagnostics).
    table_mc: u64,
    /// Offset of the page table within the BAR0 VRAM aperture (for CPU
    /// access — BAR0 offset 0 maps to MC `vram_start` on dGPUs).
    table_bar_off: usize,
    size: u64,
    next: u64,
    /// VRAM MC base (start of FB_LOCATION).
    vram_start: u64,
    /// The VM walker's physical-address space for VRAM: PTBs and VRAM PTEs
    /// hold `vram_base_offset + (mc - vram_start)`, NOT raw MC addresses
    /// (C: gmc_v12_0_get_vm_pde and the amdgpu_vm PTE path; the base is
    /// `MMMC_VM_FB_OFFSET << 24`, 0 on this part while vram_start is
    /// 0x8000000000). System PTEs (SYSTEM bit) keep raw DMA addresses.
    vram_base_offset: u64,
}

impl Gart {
    /// Create a GART covering GPU VAs [0, size) with a flat page table at
    /// VRAM MC address `table_mc` (BAR0 offset `table_bar_off`). Page 0 is
    /// reserved (never mapped) so no buffer lands at GPU VA 0.
    pub(crate) fn new_vram(
        table_mc: u64,
        table_bar_off: usize,
        size: u64,
        vram_start: u64,
        vram_base_offset: u64,
    ) -> Self {
        Self {
            table_mc,
            table_bar_off,
            size,
            next: PAGE_SIZE,
            vram_start,
            vram_base_offset,
        }
    }

    /// The value to program into `VM_CONTEXT0_PAGE_TABLE_BASE_ADDR`:
    /// mirrors `amdgpu_gmc_pd_addr`'s VRAM case — the MC address remapped
    /// into the walker's space (`vram_base_offset + mc - vram_start`, see
    /// gmc_v12_0_get_vm_pde) with VALID (bit 0) set.
    pub(crate) fn ptb(&self) -> u64 {
        let phys = self.vram_base_offset + self.table_mc - self.vram_start;
        phys | 1
    }

    /// Convert a VRAM MC address into the walker's physical-address space
    /// (see `vram_base_offset`). System-memory addresses are NOT remapped.
    fn vram_to_pt_phys(&self, mc_addr: u64) -> u64 {
        self.vram_base_offset + mc_addr - self.vram_start
    }

    /// First GPU VA of the GART window (always 0).
    pub(crate) fn base(&self) -> u64 {
        0
    }

    /// Last GPU VA of the GART window (inclusive).
    pub(crate) fn end(&self) -> u64 {
        self.size - 1
    }

    fn write_pte(
        &self,
        vram_io: crate::soc15::MmioRegion<'_>,
        index: usize,
        pte: u64,
    ) -> Result {
        let off = self.table_bar_off + index * 8;
        vram_io.try_write32(pte as u32, off)?;
        vram_io.try_write32((pte >> 32) as u32, off + 4)
    }

    /// Dump the first `n` PTEs for diagnostics.
    pub(crate) fn dump_first_ptes(&self, vram_io: crate::soc15::MmioRegion<'_>, n: usize) {
        for i in 0..n {
            let off = self.table_bar_off + i * 8;
            let (lo, hi) = (vram_io.try_read32(off), vram_io.try_read32(off + 4));
            let pte = match (lo, hi) {
                (Ok(lo), Ok(hi)) => ((hi as u64) << 32) | lo as u64,
                _ => 0xDEAD_BEEF_DEAD_BEEF,
            };
            pr_info!("rox: GART PTE[{:04}] = {:#018x}\n", i, pte);
        }
    }

    /// Map a VRAM page (MC address `mc_addr`) at a fresh GART VA with a
    /// VRAM PTE (no SYSTEM bit) — for testing engine→VRAM writes.
    pub(crate) fn map_vram_page(
        &mut self,
        vram_io: crate::soc15::MmioRegion<'_>,
        mc_addr: u64,
    ) -> Result<u64> {
        self.next = (self.next + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        let end = self.next + PAGE_SIZE;
        if end > self.size {
            return Err(ENOMEM);
        }

        let gpu_addr = self.base() + self.next;
        let first = (self.next / PAGE_SIZE) as usize;

        // The address field is in the walker's space, not raw MC.
        let pte: u64 = Pte::vram(self.vram_to_pt_phys(mc_addr))?.into();
        self.write_pte(vram_io, first, pte)?;

        self.next = end;
        Ok(gpu_addr)
    }

    /// Map a set of physically-scattered pages (e.g. a shmem GEM object's
    /// sgt runs: `(dma address, byte length)`, page-aligned) at a fresh
    /// contiguous GART VA range. Returns the base GPU VA.
    pub(crate) fn map_scattered(
        &mut self,
        vram_io: crate::soc15::MmioRegion<'_>,
        runs: &[(u64, usize)],
        total_len: u64,
    ) -> Result<u64> {
        self.next = (self.next + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        let len = (total_len + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        let end = self.next.checked_add(len).ok_or(ENOMEM)?;
        if end > self.size {
            pr_err!(
                "rox: GART exhausted (need {} bytes, {} left)\n",
                len,
                self.size - self.next
            );
            return Err(ENOMEM);
        }

        let gpu_addr = self.base() + self.next;
        let mut index = (self.next / PAGE_SIZE) as usize;

        for &(dma, run_len) in runs {
            let mut remaining = run_len as u64;
            let mut addr = dma;
            while remaining > 0 {
                let pte: u64 = Pte::sysmem(addr)?.into();
                self.write_pte(vram_io, index, pte)?;
                index += 1;
                addr += PAGE_SIZE;
                remaining = remaining.saturating_sub(PAGE_SIZE);
            }
        }

        self.next = end;
        Ok(gpu_addr)
    }

    /// Repoint the PTE for an already-mapped `gpu_addr` at a different VRAM
    /// MC page (diagnostics: makes the engine fetch known VRAM content
    /// through the existing GART VA).
    pub(crate) fn repoint(
        &mut self,
        vram_io: crate::soc15::MmioRegion<'_>,
        gpu_addr: u64,
        mc_addr: u64,
    ) -> Result {
        let index = (gpu_addr / PAGE_SIZE) as usize;
        // Same encoding as map_vram_page.
        let pte: u64 = Pte::vram(self.vram_to_pt_phys(mc_addr))?.into();
        self.write_pte(vram_io, index, pte)
    }

    /// Read back the PTE for `gpu_addr` through the MM_INDEX window.
    /// NOTE: MM_INDEX addresses are 0-based VRAM offsets (see C's
    /// `amdgpu_device_mm_access`), NOT MC addresses — the table's BAR0
    /// offset doubles as its MM_INDEX address.
    pub(crate) fn read_pte_soc(
        &self,
        soc: &crate::soc15::SocAccessor<'_>,
        gpu_addr: u64,
    ) -> u64 {
        let index = (gpu_addr / PAGE_SIZE) as u64;
        let lo = soc
            .vram_read32(self.table_bar_off as u64 + index * 8)
            .unwrap_or(0xDEAD_BEEF);
        let hi = soc
            .vram_read32(self.table_bar_off as u64 + index * 8 + 4)
            .unwrap_or(0xDEAD_BEEF);
        ((hi as u64) << 32) | lo as u64
    }

    /// Map `dma_addr..+len` into the aperture and return the GPU VA
    /// (bump allocator, 4K-aligned, like `amdgpu_gart_bind`).
    pub(crate) fn map(
        &mut self,
        vram_io: crate::soc15::MmioRegion<'_>,
        dma_addr: u64,
        len: u64,
    ) -> Result<u64> {
        self.map_aligned(vram_io, dma_addr, len, PAGE_SIZE)
    }

    /// Map with a custom alignment (power of two, at least 4K).
    pub(crate) fn map_aligned(
        &mut self,
        vram_io: crate::soc15::MmioRegion<'_>,
        dma_addr: u64,
        len: u64,
        align: u64,
    ) -> Result<u64> {
        let align = align.max(PAGE_SIZE);
        debug_assert!(align.is_power_of_two());
        self.next = (self.next + align - 1) & !(align - 1);
        let len = (len + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        let end = self.next.checked_add(len).ok_or(ENOMEM)?;
        if end > self.size {
            pr_err!(
                "rox: GART exhausted (need {} bytes, {} left)\n",
                len,
                self.size - self.next
            );
            return Err(ENOMEM);
        }

        let gpu_addr = self.base() + self.next;
        let first = (self.next / PAGE_SIZE) as usize;
        let pages = (len / PAGE_SIZE) as usize;

        for i in 0..pages {
            let pte: u64 = Pte::sysmem(dma_addr + (i as u64) * PAGE_SIZE)?.into();
            self.write_pte(vram_io, first + i, pte)?;
        }

        self.next = end;
        Ok(gpu_addr)
    }
}
