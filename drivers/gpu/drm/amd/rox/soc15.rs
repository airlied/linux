// SPDX-License-Identifier: GPL-2.0

use kernel::io::{Io, Mmio, Region};
use kernel::prelude::*;

use crate::discovery::{DiscoveryInfo, HwIp};

/// An MMIO view over a BAR (or any raw iomem region).
pub(crate) type MmioRegion<'a> = Mmio<'a, Region>;

pub(crate) struct SocAccessor<'a> {
    io: MmioRegion<'a>,
    discovery: &'a DiscoveryInfo,
    pcie_index_byte: usize,
    pcie_data_byte: usize,
}

impl<'a> SocAccessor<'a> {
    pub(crate) fn new(io: MmioRegion<'a>, discovery: &'a DiscoveryInfo) -> Result<Self> {
        let nbio_seg1_base = discovery
            .base_address(HwIp::Nbio, 0, 1)
            .ok_or(ENODEV)? as usize;

        let pcie_index_byte = nbio_seg1_base * 4;
        let pcie_data_byte = (nbio_seg1_base + 1) * 4;

        Ok(Self {
            io,
            discovery,
            pcie_index_byte,
            pcie_data_byte,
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

    #[expect(dead_code)]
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

    #[expect(dead_code)]
    pub(crate) fn base_address(&self, hw_ip: HwIp, instance: u8, segment: usize) -> Option<u32> {
        self.discovery.base_address(hw_ip, instance, segment)
    }

    fn rreg32_pcie(&self, dword_addr: usize) -> Result<u32> {
        self.io.try_write32(dword_addr as u32, self.pcie_index_byte)?;
        let _ = self.io.try_read32(self.pcie_index_byte)?;
        self.io.try_read32(self.pcie_data_byte)
    }

    fn wreg32_pcie(&self, dword_addr: usize, value: u32) -> Result {
        self.io.try_write32(dword_addr as u32, self.pcie_index_byte)?;
        let _ = self.io.try_read32(self.pcie_index_byte)?;
        self.io.try_write32(value, self.pcie_data_byte)
    }
}
