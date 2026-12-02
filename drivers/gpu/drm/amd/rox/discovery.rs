// SPDX-License-Identifier: GPL-2.0

use kernel::alloc::flags::*;
use kernel::alloc::{KBox, KVec};
use kernel::io::Io as _;
use kernel::num::Bounded;
use kernel::prelude::*;

use crate::regs::{MM_DATA, MM_INDEX, MM_INDEX_HI};

const BINARY_SIGNATURE: u32 = 0x2821_1407;
const DISCOVERY_TABLE_SIGNATURE: u32 = 0x5344_5049;
const DISCOVERY_TMR_SIZE: usize = 10 << 10;
const DISCOVERY_TMR_OFFSET: u64 = 64 << 10;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum HwIp {
    Gc,
    Hdp,
    Sdma0,
    Sdma1,
    Sdma2,
    Sdma3,
    Lsdma,
    Mmhub,
    Athub,
    Nbio,
    Mp0,
    Mp1,
    Uvd,
    Vce,
    Vpe,
    Df,
    Dce,
    Osssys,
    Smuio,
    Pwr,
    Nbif,
    Thm,
    Clk,
    Umc,
    Xgmi,
    Dci,
    Pcie,
    Isp,
    Atu,
}

impl HwIp {
    fn from_hw_id(hw_id: u16) -> &'static [HwIp] {
        match hw_id {
            11 => &[HwIp::Gc],
            41 => &[HwIp::Hdp],
            42 => &[HwIp::Sdma0],
            43 => &[HwIp::Sdma1],
            68 => &[HwIp::Sdma2],
            69 => &[HwIp::Sdma3],
            91 => &[HwIp::Lsdma],
            34 => &[HwIp::Mmhub],
            35 => &[HwIp::Athub],
            108 => &[HwIp::Nbio, HwIp::Nbif],
            255 => &[HwIp::Mp0],
            1 => &[HwIp::Mp1],
            12 => &[HwIp::Uvd],
            32 => &[HwIp::Vce],
            21 => &[HwIp::Vpe],
            46 => &[HwIp::Df],
            271 => &[HwIp::Dce],
            40 => &[HwIp::Osssys],
            4 => &[HwIp::Smuio],
            10 => &[HwIp::Pwr],
            3 => &[HwIp::Thm],
            6 => &[HwIp::Clk],
            150 => &[HwIp::Umc],
            200 => &[HwIp::Xgmi],
            15 => &[HwIp::Dci],
            70 => &[HwIp::Pcie],
            44 => &[HwIp::Isp],
            294 => &[HwIp::Atu],
            _ => &[],
        }
    }

    pub(crate) fn name(&self) -> &'static str {
        match self {
            HwIp::Gc => "GC",
            HwIp::Hdp => "HDP",
            HwIp::Sdma0 => "SDMA0",
            HwIp::Sdma1 => "SDMA1",
            HwIp::Sdma2 => "SDMA2",
            HwIp::Sdma3 => "SDMA3",
            HwIp::Lsdma => "LSDMA",
            HwIp::Mmhub => "MMHUB",
            HwIp::Athub => "ATHUB",
            HwIp::Nbio => "NBIO",
            HwIp::Mp0 => "MP0",
            HwIp::Mp1 => "MP1",
            HwIp::Uvd => "UVD/VCN",
            HwIp::Vce => "VCE",
            HwIp::Vpe => "VPE",
            HwIp::Df => "DF",
            HwIp::Dce => "DCE",
            HwIp::Osssys => "OSSSYS",
            HwIp::Smuio => "SMUIO",
            HwIp::Pwr => "PWR",
            HwIp::Nbif => "NBIF",
            HwIp::Thm => "THM",
            HwIp::Clk => "CLK",
            HwIp::Umc => "UMC",
            HwIp::Xgmi => "XGMI",
            HwIp::Dci => "DCI",
            HwIp::Pcie => "PCIE",
            HwIp::Isp => "ISP",
            HwIp::Atu => "ATU",
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct IpVersion {
    pub(crate) major: u8,
    pub(crate) minor: u8,
    pub(crate) revision: u8,
    pub(crate) variant: u8,
    pub(crate) sub_revision: u8,
}

impl IpVersion {
    pub(crate) fn pack(&self) -> u32 {
        ((self.major as u32) << 24)
            | ((self.minor as u32) << 16)
            | ((self.revision as u32) << 8)
            | ((self.variant as u32) << 4)
            | (self.sub_revision as u32)
    }
}

pub(crate) struct IpBlock {
    pub(crate) hw_ip: HwIp,
    pub(crate) instance: u8,
    pub(crate) version: IpVersion,
    pub(crate) base_addresses: KVec<u32>,
}

pub(crate) struct DiscoveryInfo {
    pub(crate) ip_blocks: KVec<IpBlock>,
}

impl DiscoveryInfo {
    pub(crate) fn find(&self, hw_ip: HwIp, instance: u8) -> Option<&IpBlock> {
        self.ip_blocks
            .iter()
            .find(|b| b.hw_ip == hw_ip && b.instance == instance)
    }

    #[expect(unused)]
    pub(crate) fn ip_version(&self, hw_ip: HwIp, instance: u8) -> Option<u32> {
        self.find(hw_ip, instance).map(|b| b.version.pack())
    }

    pub(crate) fn base_address(&self, hw_ip: HwIp, instance: u8, segment: usize) -> Option<u32> {
        self.find(hw_ip, instance)
            .and_then(|b| b.base_addresses.get(segment).copied())
    }
}

struct BinaryReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> BinaryReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn read_u8(&mut self) -> Result<u8> {
        let val = *self.data.get(self.pos).ok_or(EINVAL)?;
        self.pos += 1;
        Ok(val)
    }

    fn read_u16_le(&mut self) -> Result<u16> {
        let bytes = self.data.get(self.pos..self.pos + 2).ok_or(EINVAL)?;
        self.pos += 2;
        Ok(u16::from_le_bytes([bytes[0], bytes[1]]))
    }

    fn read_u32_le(&mut self) -> Result<u32> {
        let bytes = self.data.get(self.pos..self.pos + 4).ok_or(EINVAL)?;
        self.pos += 4;
        Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    fn read_u64_le(&mut self) -> Result<u64> {
        let bytes = self.data.get(self.pos..self.pos + 8).ok_or(EINVAL)?;
        self.pos += 8;
        Ok(u64::from_le_bytes([
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        ]))
    }

    #[expect(dead_code)]
    fn skip(&mut self, n: usize) -> Result {
        let new_pos = self.pos.checked_add(n).ok_or(EINVAL)?;
        if new_pos > self.data.len() {
            return Err(EINVAL);
        }
        self.pos = new_pos;
        Ok(())
    }

    fn seek(&mut self, pos: usize) -> Result {
        if pos > self.data.len() {
            return Err(EINVAL);
        }
        self.pos = pos;
        Ok(())
    }
}

fn read_vram_indirect(
    io: &crate::soc15::MmioRegion<'_>,
    offset: u64,
    len: usize,
) -> Result<KVec<u8>> {
    let mut buf = KVec::with_capacity(len, GFP_KERNEL)?;
    let mut last_hi = u32::MAX;

    let aligned_len = (len + 3) & !3;

    for i in (0..aligned_len).step_by(4) {
        let addr = offset + i as u64;
        let hi = (addr >> 31) as u32;

        io.try_write_reg(MM_INDEX::zeroed()
            .with_hi_en(true)
            .with_addr(Bounded::<u32, 31>::try_new((addr & 0x7FFF_FFFF) as u32).ok_or(EINVAL)?))?;
        if hi != last_hi {
            io.try_write_reg(MM_INDEX_HI::zeroed().with_value(hi))?;
            last_hi = hi;
        }
        let val = io.try_read(MM_DATA)?.value();

        let bytes = val.to_le_bytes();
        let remaining = len.saturating_sub(i);
        let copy_len = remaining.min(4);
        buf.extend_from_slice(&bytes[..copy_len], GFP_KERNEL)?;
    }

    Ok(buf)
}

fn validate_binary_header(buf: &[u8]) -> Result<(u16, usize)> {
    let mut r = BinaryReader::new(buf);

    let signature = r.read_u32_le()?;
    if signature != BINARY_SIGNATURE {
        pr_err!("rox: invalid discovery signature: {:#x}\n", signature);
        return Err(EINVAL);
    }

    let version_major = r.read_u16_le()?;
    let _version_minor = r.read_u16_le()?;
    let checksum = r.read_u16_le()?;
    let binary_size = r.read_u16_le()? as usize;

    if binary_size > DISCOVERY_TMR_SIZE || binary_size < 12 {
        pr_err!("rox: invalid discovery binary size: {}\n", binary_size);
        return Err(EINVAL);
    }

    let computed: u16 = buf[10..binary_size]
        .iter()
        .fold(0u16, |acc, &b| acc.wrapping_add(b as u16));
    if computed != checksum {
        pr_err!(
            "rox: discovery checksum mismatch: computed {:#x}, expected {:#x}\n",
            computed,
            checksum
        );
        return Err(EINVAL);
    }

    Ok((version_major, binary_size))
}

fn get_ip_table_offset(buf: &[u8], version_major: u16) -> Result<usize> {
    let mut r = BinaryReader::new(buf);

    let offset = if version_major >= 2 {
        r.seek(16)?;
        r.read_u16_le()? as usize
    } else {
        r.seek(12)?;
        r.read_u16_le()? as usize
    };

    Ok(offset)
}

fn parse_ip_blocks(
    buf: &[u8],
    ip_table_offset: usize,
    binary_size: usize,
) -> Result<KVec<IpBlock>> {
    let mut r = BinaryReader::new(buf);

    r.seek(ip_table_offset)?;
    let ip_signature = r.read_u32_le()?;
    if ip_signature != DISCOVERY_TABLE_SIGNATURE {
        pr_err!("rox: invalid IP discovery signature: {:#x}\n", ip_signature);
        return Err(EINVAL);
    }

    let ip_version = r.read_u16_le()?;
    let _ip_size = r.read_u16_le()?;
    let _ip_id = r.read_u32_le()?;
    let num_dies = r.read_u16_le()? as usize;

    if num_dies > 16 {
        pr_err!("rox: too many dies: {}\n", num_dies);
        return Err(EINVAL);
    }

    let mut die_offsets = [0u16; 16];
    for entry in die_offsets.iter_mut() {
        let _die_id = r.read_u16_le()?;
        *entry = r.read_u16_le()?;
    }

    let base_addr_64_bit = if ip_version >= 4 {
        let flags = r.read_u8()?;
        flags & 1 != 0
    } else {
        false
    };

    let addr_entry_size: usize = if base_addr_64_bit { 8 } else { 4 };

    let mut ip_blocks = KVec::new();

    for die_idx in 0..num_dies {
        let die_offset = die_offsets[die_idx] as usize;
        if die_offset == 0 || die_offset >= binary_size {
            continue;
        }

        r.seek(die_offset)?;
        let _die_id = r.read_u16_le()?;
        let num_ips = r.read_u16_le()? as usize;

        let mut ip_offset = die_offset + 4;

        for _ in 0..num_ips {
            r.seek(ip_offset)?;

            let hw_id = r.read_u16_le()?;
            let instance_number = r.read_u8()?;
            let num_base_address = r.read_u8()? as usize;
            let major = r.read_u8()?;
            let minor = r.read_u8()?;
            let revision = r.read_u8()?;
            let flags_byte = r.read_u8()?;

            let sub_revision = flags_byte & 0x0F;
            let variant = (flags_byte >> 4) & 0x0F;

            let version = IpVersion {
                major,
                minor,
                revision,
                variant,
                sub_revision,
            };

            let mut base_addresses = KVec::with_capacity(num_base_address, GFP_KERNEL)?;
            for _ in 0..num_base_address {
                let addr = if base_addr_64_bit {
                    (r.read_u64_le()? & 0x3FFF_FFFF) as u32
                } else {
                    r.read_u32_le()?
                };
                base_addresses.push(addr, GFP_KERNEL)?;
            }

            ip_offset += 8 + num_base_address * addr_entry_size;

            let hw_ips = HwIp::from_hw_id(hw_id);
            for &hw_ip in hw_ips {
                let mut addrs = KVec::with_capacity(base_addresses.len(), GFP_KERNEL)?;
                addrs.extend_from_slice(base_addresses.as_slice(), GFP_KERNEL)?;

                ip_blocks.push(
                    IpBlock {
                        hw_ip,
                        instance: instance_number,
                        version,
                        base_addresses: addrs,
                    },
                    GFP_KERNEL,
                )?;
            }
        }
    }

    Ok(ip_blocks)
}

pub(crate) fn parse_discovery(
    io: &crate::soc15::MmioRegion<'_>,
    vram_size_mb: u32,
) -> Result<KBox<DiscoveryInfo>> {
    let vram_offset = ((vram_size_mb as u64) << 20)
        .checked_sub(DISCOVERY_TMR_OFFSET)
        .ok_or(EINVAL)?;

    let buf = read_vram_indirect(io, vram_offset, DISCOVERY_TMR_SIZE)?;

    let (version_major, binary_size) = validate_binary_header(buf.as_slice())?;
    let ip_table_offset = get_ip_table_offset(buf.as_slice(), version_major)?;

    if ip_table_offset >= binary_size {
        pr_err!(
            "rox: IP discovery table offset {:#x} out of range\n",
            ip_table_offset
        );
        return Err(EINVAL);
    }

    let ip_blocks = parse_ip_blocks(buf.as_slice(), ip_table_offset, binary_size)?;

    let info = DiscoveryInfo { ip_blocks };
    Ok(KBox::new(info, GFP_KERNEL)?)
}
