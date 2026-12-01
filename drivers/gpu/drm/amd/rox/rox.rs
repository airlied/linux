// SPDX-License-Identifier: GPL-2.0

//! ROX DRM Driver for AMD GFX11/12 GPUs

mod discovery;
mod driver;
mod file;
mod gem;
mod gpu;
mod psp;
#[allow(unused)]
mod psp_reg;
mod regs;
mod soc15;
mod ttm;

use crate::driver::RoxDriver;

kernel::module_pci_driver! {
    type: RoxDriver,
    name: "rox",
    authors: ["ROX Driver Authors"],
    description: "AMD ROX GPU driver (GFX11/12)",
    license: "GPL v2",
}
