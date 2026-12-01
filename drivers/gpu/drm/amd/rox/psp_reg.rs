// SPDX-License-Identifier: GPL-2.0

// MP0 C2PMSG register offsets (dword offsets relative to MP0 base).
// These are mailbox registers used for PSP <-> CPU communication.

// Bootloader status / command registers
pub(crate) const MP0_SMN_C2PMSG_33: u32 = 0x00a1;
pub(crate) const MP0_SMN_C2PMSG_35: u32 = 0x00a3;
pub(crate) const MP0_SMN_C2PMSG_36: u32 = 0x00a4;
pub(crate) const MP0_SMN_C2PMSG_37: u32 = 0x00a5;
pub(crate) const MP0_SMN_C2PMSG_38: u32 = 0x00a6;

// Ring buffer registers
pub(crate) const MP0_SMN_C2PMSG_64: u32 = 0x00c0;
pub(crate) const MP0_SMN_C2PMSG_67: u32 = 0x00c3;
pub(crate) const MP0_SMN_C2PMSG_69: u32 = 0x00c5;
pub(crate) const MP0_SMN_C2PMSG_70: u32 = 0x00c6;
pub(crate) const MP0_SMN_C2PMSG_71: u32 = 0x00c7;

// Sign of life register
pub(crate) const MP0_SMN_C2PMSG_81: u32 = 0x00d1;

// Bootloader command IDs
pub(crate) const PSP_BL_LOAD_SYSDRV: u32 = 0x0001_0000;
pub(crate) const PSP_BL_LOAD_SOSDRV: u32 = 0x0002_0000;
pub(crate) const PSP_BL_LOAD_KEY_DB: u32 = 0x0008_0000;
pub(crate) const PSP_BL_LOAD_SPL: u32 = 0x0009_0000;
pub(crate) const PSP_BL_LOAD_SOC_DRV: u32 = 0x000B_0000;
pub(crate) const PSP_BL_LOAD_INTF_DRV: u32 = 0x000C_0000;
pub(crate) const PSP_BL_LOAD_DBG_DRV: u32 = 0x000D_0000;
pub(crate) const PSP_BL_LOAD_RAS_DRV: u32 = 0x0027_0000;

// Bootloader status bits
pub(crate) const PSP_BL_READY: u32 = 1 << 31;
pub(crate) const PSP_BL_PASS: u32 = 1 << 30;
