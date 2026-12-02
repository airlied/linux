// SPDX-License-Identifier: GPL-2.0

use kernel::bitfield;
use kernel::io::{Io, IoBackend, Mmio, MmioBackend, MmioRaw, Region};
use kernel::num::Bounded;
use kernel::prelude::*;

use crate::discovery::{DiscoveryInfo, HwIp};

/// An MMIO view over a BAR (or any raw iomem region).
pub(crate) type MmioRegion<'a> = Mmio<'a, Region>;

/// Build an MMIO view over a raw iomem base and size.
///
/// # Safety
///
/// `base` must point at a valid iomem mapping that stays mapped for the
/// lifetime of the returned view's lifetime parameter (in practice: a
/// devres-owned PCI BAR, valid for the whole bound scope of the device).
pub(crate) fn raw_mmio(base: usize, size: usize) -> Result<MmioRegion<'static>> {
    let raw = MmioRaw::new_region(base, size)?;
    // SAFETY: per the safety contract of this function.
    Ok(unsafe { Mmio::from_raw(raw) })
}

/// Extract the raw iomem base address of an MMIO view, for reconstructing
/// views later through [`raw_mmio`].
pub(crate) fn mmio_base(view: MmioRegion<'_>) -> usize {
    // The pointer is not dereferenced here — only its address is used, and
    // `MmioBackend` pointers are the iomem mapping addresses.
    <MmioBackend as IoBackend>::as_ptr(view).addr()
}

pub(crate) struct SocAccessor<'a> {
    io: MmioRegion<'a>,
    discovery: &'a DiscoveryInfo,
    pcie_index_byte: usize,
    pcie_data_byte: usize,
    // Read by the (currently dead) PCIE_PORT accessors below.
    rsmu_index_byte: usize,
    rsmu_data_byte: usize,
}

impl<'a> SocAccessor<'a> {
    pub(crate) fn new(io: MmioRegion<'a>, discovery: &'a DiscoveryInfo) -> Result<Self> {

        // General out-of-BAR fallback window: BIF_BX1_PCIE_INDEX2/PCIE_DATA2
        // (NBIO segment 5, dwords 0x800e/0x800f) — this is what the C driver's
        // amdgpu_device_rreg falls back to (amdgpu_device_indirect_rreg).
        let nbio_seg5_base = discovery
            .base_address(HwIp::Nbio, 0, 5)
            .ok_or(ENODEV)? as usize;

        Ok(Self {
            io,
            discovery,
            pcie_index_byte: (nbio_seg5_base + BIF_BX1_PCIE_INDEX2 as usize) * 4,
            pcie_data_byte: (nbio_seg5_base + BIF_BX1_PCIE_DATA2 as usize) * 4,
            rsmu_index_byte: (nbio_seg5_base + BIF_BX_PF1_RSMU_INDEX as usize) * 4,
            rsmu_data_byte: (nbio_seg5_base + BIF_BX_PF1_RSMU_DATA as usize) * 4,
        })
    }

    pub(crate) fn rreg32(
        &self,
        hw_ip: HwIp,
        instance: u8,
        reg_dword: u32,
        base_idx: usize,
    ) -> Result<u32> {
        let base = self
            .discovery
            .base_address(hw_ip, instance, base_idx)
            .ok_or(ENODEV)?;

        let dword_addr = base as usize + reg_dword as usize;
        let byte_offset = dword_addr * 4;

        // The view bounds-checks; out-of-BAR registers go through the
        // PCIE indirect window.
        match self.io.try_read32(byte_offset) {
            Ok(v) => Ok(v),
            Err(_) => self.rreg32_pcie(dword_addr),
        }
    }

    pub(crate) fn wreg32(
        &self,
        hw_ip: HwIp,
        instance: u8,
        reg_dword: u32,
        base_idx: usize,
        value: u32,
    ) -> Result {
        let base = self
            .discovery
            .base_address(hw_ip, instance, base_idx)
            .ok_or(ENODEV)?;

        let dword_addr = base as usize + reg_dword as usize;
        let byte_offset = dword_addr * 4;

        match self.io.try_write32(value, byte_offset) {
            Ok(()) => Ok(()),
            Err(_) => self.wreg32_pcie(dword_addr, value),
        }
    }

    pub(crate) fn base_address(&self, hw_ip: HwIp, instance: u8, segment: usize) -> Option<u32> {
        self.discovery.base_address(hw_ip, instance, segment)
    }

    /// HDP flush through the NBIO MMIO remap hole
    /// (mirrors amdgpu_hdp_generic_flush on NBIO v7.11).
    pub(crate) fn hdp_flush(&self) -> Result {
        self.io.try_write32(0, MMIO_REG_HOLE_OFFSET)
    }

    /// Read a dword from VRAM through the MM_INDEX/MM_DATA window. The
    /// address is a 0-based VRAM offset (like C's `amdgpu_device_mm_access`
    /// and our discovery reads), NOT an MC address. Note: writes through
    /// this window do NOT reach VRAM on this part (they read back as
    /// zero), so it is read-only in practice; use the BAR0 aperture for
    /// writes.
    pub(crate) fn vram_read32(&self, vram_off: u64) -> Result<u32> {
        self.mm_index_set(vram_off)?;
        self.io.try_read(crate::regs::MM_DATA).map(|v| v.value())
    }

    /// Write a dword to VRAM (MC address) through the MM_INDEX/MM_DATA
    /// window — does not work on this part (see `vram_read32`); kept for
    /// future experimentation.
    #[expect(dead_code)]
    pub(crate) fn vram_write32(&self, mc_addr: u64, val: u32) -> Result {
        self.mm_index_set(mc_addr)?;
        self.io.try_write_reg(crate::regs::MM_DATA::zeroed().with_value(val))
    }

    /// Point the MM_INDEX/MM_DATA window at `vram_off` (a 0-based VRAM
    /// offset) for 64-bit addressing.
    fn mm_index_set(&self, vram_off: u64) -> Result {
        self.io.try_write_reg(crate::regs::MM_INDEX::zeroed()
            .with_hi_en(true)
            .with_addr(
                Bounded::<u32, 31>::try_new((vram_off & 0x7FFF_FFFF) as u32).ok_or(EINVAL)?,
            ))?;
        self.io.try_write_reg(
            crate::regs::MM_INDEX_HI::zeroed().with_value((vram_off >> 31) as u32),
        )
    }

    // The indirect windows take SMN byte addresses (the C driver passes
    // reg * 4 to both amdgpu_device_indirect_rreg and the PCIE_PORT helpers).
    fn rreg32_pcie(&self, dword_addr: usize) -> Result<u32> {
        self.io.try_write32((dword_addr * 4) as u32, self.pcie_index_byte)?;
        let _ = self.io.try_read32(self.pcie_index_byte)?;
        self.io.try_read32(self.pcie_data_byte)
    }

    fn wreg32_pcie(&self, dword_addr: usize, value: u32) -> Result {
        self.io.try_write32((dword_addr * 4) as u32, self.pcie_index_byte)?;
        let _ = self.io.try_read32(self.pcie_index_byte)?;
        self.io.try_write32(value, self.pcie_data_byte)
    }

    /// Read a register through the PCIE_PORT (RSMU) window
    /// (mirrors amdgpu_device_pcie_port_rreg). Currently unused — the NBIF
    /// 6.3.1 doorbell routing registers are directly MMIO-mapped — but kept
    /// for future out-of-BAR GDC register access.
    #[expect(dead_code)]
    pub(crate) fn rreg32_pcie_port(&self, dword_addr: usize) -> Result<u32> {
        self.io.try_write32((dword_addr * 4) as u32, self.rsmu_index_byte)?;
        let _ = self.io.try_read32(self.rsmu_index_byte)?;
        self.io.try_read32(self.rsmu_data_byte)
    }

    /// Write a register through the PCIE_PORT (RSMU) window
    /// (mirrors amdgpu_device_pcie_port_wreg).
    #[expect(dead_code)]
    pub(crate) fn wreg32_pcie_port(&self, dword_addr: usize, value: u32) -> Result {
        self.io.try_write32((dword_addr * 4) as u32, self.rsmu_index_byte)?;
        let _ = self.io.try_read32(self.rsmu_index_byte)?;
        self.io.try_write32(value, self.rsmu_data_byte)
    }
}

// NBIF v6.3.1 register offsets — the NBIO found on GC 12.0.x parts
// (nbif_v6_3_1.c is the C reference). All at NBIO instance 0; the segment
// (discovery base index) is noted per group.

// MMIO_REG_HOLE_OFFSET from nbif_v6_3_1.c (0x80000 - PAGE_SIZE) — remap
// window inside BAR5 used for the HDP flush
// (KFD_MMIO_REMAP_HDP_MEM_FLUSH_CNTL == 0).
const MMIO_REG_HOLE_OFFSET: usize = 0x7F000;

// NBIO segment 2 registers (directly MMIO-mapped):
// BIF_BX0_REMAP_HDP_{MEM,REG}_FLUSH_CNTL — programmed with the MMIO hole
// offsets they should alias (nbif_v6_3_1_remap_hdp_registers).
const BIF_BX0_REMAP_HDP_MEM_FLUSH_CNTL: u32 = 0x012d;
const BIF_BX0_REMAP_HDP_REG_FLUSH_CNTL: u32 = 0x012e;
// RCC_DEV0_EPF0_0_RCC_DOORBELL_APER_EN, BIF_DOORBELL_APER_EN is bit 0.
const RCC_DOORBELL_APER_EN: u32 = 0x00c0;
// GDC S2A (system-to-atomic) doorbell routing entries
// (nbif_v6_3_1_{gc_doorbell_init,sdma_doorbell_range}).
const GDC_S2A0_S2A_DOORBELL_ENTRY_0_CTRL: u32 = 0x01cb;
const GDC_S2A0_S2A_DOORBELL_ENTRY_2_CTRL: u32 = 0x01cd;
const GDC_S2A0_S2A_DOORBELL_ENTRY_3_CTRL: u32 = 0x01ce;

// NBIO segment 5 registers:
// BIF_BX1_PCIE_INDEX2/PCIE_DATA2 — general SMN indirect window.
const BIF_BX1_PCIE_INDEX2: u32 = 0x800e;
const BIF_BX1_PCIE_DATA2: u32 = 0x800f;
// BIF_BX_PF1_RSMU_INDEX/RSMU_DATA — PCIE_PORT window.
const BIF_BX_PF1_RSMU_INDEX: u32 = 0x8014;
const BIF_BX_PF1_RSMU_DATA: u32 = 0x8015;
// RCC_DEV0_EPF2_STRAP2 — STRAP_NO_SOFT_RESET_DEV0_F2 is bit 7.
const RCC_DEV0_EPF2_STRAP2: u32 = 0xd102;

/// Early NBIO setup, mirroring soc24_common_hw_init for the parts rox needs:
/// run nbio init_registers, enable the doorbell aperture and remap the HDP
/// flush registers into the MMIO hole so [`SocAccessor::hdp_flush`] works.
pub(crate) fn soc_common_init(soc: &SocAccessor<'_>) -> Result {
    // nbif_v6_3_1_init_registers: clear STRAP_NO_SOFT_RESET_DEV0_F2.
    if let Ok(strap2) = soc.rreg32(HwIp::Nbio, 0, RCC_DEV0_EPF2_STRAP2, 5) {
        soc.wreg32(HwIp::Nbio, 0, RCC_DEV0_EPF2_STRAP2, 5, strap2 & !0x80)?;
    }

    // Enable the doorbell aperture (nbif_v6_3_1_enable_doorbell_aperture).
    let aper = soc.rreg32(HwIp::Nbio, 0, RCC_DOORBELL_APER_EN, 2)?;
    soc.wreg32(HwIp::Nbio, 0, RCC_DOORBELL_APER_EN, 2, aper | 1)?;

    // Remap the HDP flush registers into the MMIO hole
    // (nbif_v6_3_1_remap_hdp_registers).
    soc.wreg32(
        HwIp::Nbio,
        0,
        BIF_BX0_REMAP_HDP_MEM_FLUSH_CNTL,
        2,
        MMIO_REG_HOLE_OFFSET as u32,
    )?;
    soc.wreg32(
        HwIp::Nbio,
        0,
        BIF_BX0_REMAP_HDP_REG_FLUSH_CNTL,
        2,
        (MMIO_REG_HOLE_OFFSET + 4) as u32,
    )?;

    Ok(())
}

bitfield! {
    /// GDC S2A doorbell routing entry (nbif_v6_3_1). Entry 1 routes the IH
    /// doorbell, entry 2 the SDMA doorbells; the field layout is shared.
    pub(crate) struct S2aDoorbellEntry(u32) {
        /// S2A_DOORBELL_PORTx_ENABLE.
        0:0     enable => bool;
        /// S2A_DOORBELL_PORTx_AWID.
        5:1     awid;
        /// RANGE_OFFSET, in doorbell dwords.
        16:7    range_offset;
        /// RANGE_SIZE, in doorbell dwords.
        24:17   range_size;
        /// AWADDR_31_28_VALUE.
        31:28   awaddr_31_28;
    }
}

/// Route the GC (CP/MEC) doorbells through the GDC S2A entries
/// (mirrors nbif_v6_3_1_gc_doorbell_init — the C driver calls this from
/// gfx_v12_0_hw_init whenever the nbio implements it, which NBIF 6.3.1 does).
/// Route the GC (CP/MEC) doorbells through the GDC S2A entries
/// (mirrors nbif_v6_3_1_gc_doorbell_init — the C driver calls this from
/// gfx_v12_0_hw_init whenever the nbio implements it, which NBIF 6.3.1 does).
pub(crate) fn gc_doorbell_init(soc: &SocAccessor<'_>) -> Result {
    soc.wreg32(
        HwIp::Nbio,
        0,
        GDC_S2A0_S2A_DOORBELL_ENTRY_0_CTRL,
        2,
        0x3000_0007,
    )?;
    soc.wreg32(
        HwIp::Nbio,
        0,
        GDC_S2A0_S2A_DOORBELL_ENTRY_3_CTRL,
        2,
        0x3000_000d,
    )?;
    Ok(())
}

/// Route the SDMA doorbells through GDC S2A entry 2
/// (mirrors nbif_v6_3_1_sdma_doorbell_range). `doorbell_index` and
/// `doorbell_size` are in doorbell dwords.
pub(crate) fn sdma_doorbell_range(
    soc: &SocAccessor<'_>,
    use_doorbell: bool,
    doorbell_index: u32,
    doorbell_size: u32,
) -> Result {
    let mut entry = S2aDoorbellEntry::from(
        soc.rreg32(HwIp::Nbio, 0, GDC_S2A0_S2A_DOORBELL_ENTRY_2_CTRL, 2)?,
    );

    if use_doorbell {
        entry = entry
            .with_enable(true)
            .with_const_awid::<0xe>()
            .with_range_offset(Bounded::<u32, 10>::try_new(doorbell_index).ok_or(EINVAL)?)
            .with_range_size(Bounded::<u32, 8>::try_new(doorbell_size).ok_or(EINVAL)?)
            .with_const_awaddr_31_28::<0x3>();
    } else {
        entry = entry.with_range_size(Bounded::<u32, 8>::try_new(0).ok_or(EINVAL)?);
    }

    soc.wreg32(
        HwIp::Nbio,
        0,
        GDC_S2A0_S2A_DOORBELL_ENTRY_2_CTRL,
        2,
        entry.into(),
    )
}
