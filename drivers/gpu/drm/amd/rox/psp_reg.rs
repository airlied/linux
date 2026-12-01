// SPDX-License-Identifier: GPL-2.0

// MP0/MPASP C2PMSG register offsets (dword offsets relative to MP0 base).
// These are mailbox registers used for PSP <-> CPU communication.
// Values from mp_14_0_2_offset.h / mp_13_0_2_offset.h (same offsets, BASE_IDX=0).

// Bootloader status / command registers
#[allow(unused)]
pub(crate) const C2PMSG_33: u32 = 0x0061;
pub(crate) const C2PMSG_35: u32 = 0x0063;
pub(crate) const C2PMSG_36: u32 = 0x0064;

// Ring buffer registers (used in phase 5c)
#[allow(unused)]
pub(crate) const C2PMSG_64: u32 = 0x0080;
#[allow(unused)]
pub(crate) const C2PMSG_67: u32 = 0x0083;
#[allow(unused)]
pub(crate) const C2PMSG_69: u32 = 0x0085;
#[allow(unused)]
pub(crate) const C2PMSG_70: u32 = 0x0086;
#[allow(unused)]
pub(crate) const C2PMSG_71: u32 = 0x0087;

// Sign of life register
pub(crate) const C2PMSG_81: u32 = 0x0091;

// Bootloader command IDs (from enum psp_bootloader_cmd in amdgpu_psp.h)
pub(crate) const PSP_BL_LOAD_SYSDRV: u32 = 0x0001_0000;
pub(crate) const PSP_BL_LOAD_SOSDRV: u32 = 0x0002_0000;
pub(crate) const PSP_BL_LOAD_KEY_DB: u32 = 0x0008_0000;
pub(crate) const PSP_BL_LOAD_SOC_DRV: u32 = 0x000B_0000;
pub(crate) const PSP_BL_LOAD_DBG_DRV: u32 = 0x000C_0000;
pub(crate) const PSP_BL_LOAD_INTF_DRV: u32 = 0x000D_0000;
pub(crate) const PSP_BL_LOAD_RAS_DRV: u32 = 0x000E_0000;
pub(crate) const PSP_BL_LOAD_IPKEYMGR_DRV: u32 = 0x000F_0000;
pub(crate) const PSP_BL_LOAD_SPL: u32 = 0x1000_0000;
