// SPDX-License-Identifier: GPL-2.0

use kernel::{
    alloc::KBox,
    alloc::flags::GFP_KERNEL,
    device::Core,
    drm,
    drm::gem,
    io::IoBase,
    irq,
    pci,
    pci::{Class, ClassMask, Vendor},
    prelude::*,
    sync::Arc,
    sync::aref::ARef,
};
use core::pin::Pin;

use crate::{discovery, discovery::HwIp, fence, file::RoxFile, gem::RoxObject, gfx, gmc, gpu::GpuInfo, ih, psp, sdma, soc15, ttm};

pub(crate) type RoxDevice<Ctx = drm::Normal> = drm::Device<RoxDrmDriver, Ctx>;

pub(crate) struct RoxDrmDriver;

pub(crate) struct RoxDriver;

pub(crate) struct RoxPciData<'bound> {
    #[expect(unused)]
    drm: ARef<RoxDevice>,
    #[expect(unused)]
    reg: Pin<KBox<drm::Registration<'bound, RoxDrmDriver>>>,
    /// The devres BAR guards. Dropping a Devres revokes and releases the
    /// BAR mapping — they MUST stay alive for the whole binding.
    #[expect(unused)]
    bar: pci::DevresBar,
    #[expect(unused)]
    doorbell_bar: pci::DevresBar,
    #[expect(unused)]
    vram_bar: pci::DevresBar,
    /// The GART page table must stay alive as long as the GPU uses GART
    /// translations.
    #[expect(unused)]
    gart: crate::gart::Gart,
    #[expect(unused)]
    ih: ih::Ih<'bound>,
    #[expect(unused)]
    ih_irq: Arc<irq::Registration<'bound, ih::IhIrq>>,
    #[expect(unused)]
    fence: Pin<KBox<fence::FenceDriver<'bound>>>,
    #[expect(unused)]
    sdma_ring: sdma::SdmaRing<'bound>,
    #[expect(unused)]
    gfx_ring: gfx::GfxRing<'bound>,
    #[expect(unused)]
    gpu_info: GpuInfo,
    #[expect(unused)]
    discovery: KBox<discovery::DiscoveryInfo>,
    #[expect(unused)]
    psp_ring: psp::PspRing<'bound>,
}

/// DRM registration data (what the ioctls get alongside the device).
pub(crate) struct RoxRegData<'a> {
    _unused: core::marker::PhantomData<&'a ()>,
}

const INFO: drm::DriverInfo = drm::DriverInfo {
    major: 0,
    minor: 0,
    patchlevel: 1,
    name: c"rox",
    desc: c"AMD ROX GPU Driver (GFX11/12)",
};

kernel::pci_device_table!(
    PCI_TABLE,
    <RoxDriver as pci::Driver>::IdInfo,
    [
        (
            pci::DeviceId::from_class_and_vendor(
                Class::DISPLAY_VGA,
                ClassMask::Full,
                Vendor::ATI
            ),
            ()
        ),
        (
            pci::DeviceId::from_class_and_vendor(
                Class::DISPLAY_OTHER,
                ClassMask::Full,
                Vendor::ATI
            ),
            ()
        ),
        (
            pci::DeviceId::from_class_and_vendor(
                Class::ACCELERATOR_PROCESSING,
                ClassMask::Full,
                Vendor::ATI
            ),
            ()
        ),
    ]
);

#[vtable]
impl pci::Driver for RoxDriver {
    type IdInfo = ();
    type Data<'bound> = RoxPciData<'bound>;
    const ID_TABLE: pci::IdTable<Self::IdInfo> = &PCI_TABLE;

    fn probe<'bound>(
        pdev: &'bound pci::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        dev_info!(pdev, "Probing ROX GPU driver.\n");

        pdev.enable_device_mem()?;
        pdev.set_master();

        let bar = pdev.iomap_region(5, c"rox")?;
        let bar_view = bar.as_view();

        let gpu_info = GpuInfo::new(&bar_view)?;
        dev_info!(pdev, "VRAM: {} MB\n", gpu_info.vram_size_mb);

        let discovery = discovery::parse_discovery(&bar_view, gpu_info.vram_size_mb)?;

        for block in discovery.ip_blocks.iter() {
            dev_info!(
                pdev,
                "  IP: {} instance {} v{}.{}.{}\n",
                block.hw_ip.name(),
                block.instance,
                block.version.major,
                block.version.minor,
                block.version.revision
            );
        }

        let soc = soc15::SocAccessor::new(bar_view, &discovery)?;
        // Log the PSP bootloader state before any NBIO/MMHUB initialization
        // so we can tell whether our own early writes affect it.
        psp::log_bl_state(&soc);
        soc15::soc_common_init(&soc)?;
        let strap0 = soc.rreg32(HwIp::Nbio, 0, 0x0000, 2)?;
        dev_info!(pdev, "NBIO strap0: {:#x}\n", strap0);

        let psp_fw = psp::load_sos_firmware(pdev.as_ref(), &discovery)?;
        dev_info!(pdev, "PSP SOS firmware parsed successfully.\n");

        psp::boot_psp(&soc, pdev.as_ref(), &psp_fw)?;
        dev_info!(pdev, "PSP booted successfully.\n");

        let mut psp_ring = psp::ring_create(&soc, pdev.as_ref())?;
        dev_info!(pdev, "PSP ring buffer ready.\n");

        // The GART page table lives in VRAM (written through BAR0);
        // gmc_init only records the table location — the whole PSP phase
        // below runs under the untouched AGESA MMHUB state (ctx0
        // disabled = passthrough), which is the configuration the PSP
        // bootloader and TOS provably work in.
        let vram_bar = pdev.iomap_region(0, c"rox_vram")?;
        let vram_view = vram_bar.as_view();
        let doorbell_bar = pdev.iomap_region(2, c"rox_doorbell")?;
        let (gmc_info, mut gart) =
            gmc::gmc_init(&soc, vram_view, gpu_info.vram_size_mb)?;
        dev_info!(
            pdev,
            "GMC info: VRAM MC {:#x}-{:#x}\n",
            gmc_info.vram_start,
            gmc_info.vram_end
        );

        let vram_size = (gpu_info.vram_size_mb as u64) * 1024 * 1024;
        psp::psp_load_toc(&soc, &mut psp_ring, pdev.as_ref(), &psp_fw, &discovery)?;

        psp::psp_tmr_init(&soc, &mut psp_ring, vram_size, &discovery)?;
        dev_info!(pdev, "PSP TMR setup complete.\n");

        psp::psp_load_ip_firmware(&soc, &mut psp_ring, pdev.as_ref(), &psp_fw, &discovery)?;
        dev_info!(pdev, "IP firmware loaded.\n");

        psp::smu_disable_gfxoff(&soc)?;

        gfx::imu_init(&soc)?;

        gmc::wait_for_rlc_autoload(&soc)?;

        // The PSP phase is complete — program both hubs with our GART
        // (C's gmc hw_init enables BOTH hubs before any engine runs).
        gmc::mmhub_program(&soc, &gmc_info, &gart)?;
        dev_info!(pdev, "MMHUB programmed.\n");

        gmc::gfxhub_init(&soc, &gmc_info, &gart)?;
        dev_info!(pdev, "GFXHUB programmed.\n");

        // Fence driver: a GPU-written sequence-number slot plus a
        // waitqueue, completed from the IH handler on SDMA trap and CP EOP
        // IVs. Must exist before the IH handler is built.
        let fence_init = fence::FenceDriver::new(pdev.as_ref(), vram_view, &mut gart)?;
        let fence = KBox::pin_init(fence_init, GFP_KERNEL)?;
        dev_info!(pdev, "Fence driver initialized.\n");

        // IH ring bring-up, BEFORE the engines: engine ring tests complete
        // via interrupts, so the handler must already be registered.
        let ih = ih::ih_init(&soc, pdev.as_ref(), vram_view, &mut gart)?;
        dev_info!(pdev, "IH initialized.\n");

        let irq_req = pdev.msi_irq()?;
        // NOTE: the handler is passed as its `Result` — `Result<T, E>`
        // implements `PinInit<T, E>`, which is what the registration takes.
        let doorbell_view = doorbell_bar.as_view();
        let handler = ih::IhIrq::new(&soc, &ih, bar_view, doorbell_view, &fence);
        // SAFETY: the registration (and its handler) is dropped with the
        // driver data when the device is unbound.
        let ih_irq = Arc::pin_init(
            unsafe {
                irq::Registration::new(irq_req, irq::Flags::TRIGGER_NONE, c"rox-ih", handler)
            },
            GFP_KERNEL,
        )?;
        ih::ih_enable_intr(&soc)?;
        dev_info!(pdev, "IH IRQ registered.\n");

        // C driver order: GC hw_init (golden registers, RS64 config, RLC,
        // CP/KIQ resume) BEFORE SDMA hw_init.
        let mut gfx_ring = gfx::gfx_init(
            &soc,
            pdev.as_ref(),
            vram_view,
            pdev.revision_id(),
            &mut gart,
            &discovery,
        )?;
        dev_info!(pdev, "GFX KIQ ring initialized.\n");

        gfx::gfx_ring_test(&soc, &mut gfx_ring, doorbell_view, &fence)?;

        // SDMA hw_init (C: sdma_v7_0_start after the GC block).
        let mut sdma_ring = {
            let num_sdma = discovery
                .ip_blocks
                .iter()
                .filter(|b| {
                    matches!(
                        b.hw_ip,
                        HwIp::Sdma0 | HwIp::Sdma1 | HwIp::Sdma2 | HwIp::Sdma3
                    )
                })
                .count() as u32;
            sdma::sdma_init(&soc, pdev.as_ref(), vram_view, &mut gart, num_sdma)?
        };
        dev_info!(pdev, "SDMA ring initialized.\n");

        sdma::sdma_ring_test(&soc, &mut gart, vram_view, gmc_info.vram_start, &mut sdma_ring, doorbell_view, "post-GFX-init", &fence)?;

        let bar_devres = bar.into_devres()?;
        let doorbell_devres = doorbell_bar.into_devres()?;
        let vram_devres = vram_bar.into_devres()?;

        let drm_dev = drm::UnregisteredDevice::<RoxDrmDriver>::new(pdev)?;

        // Run TTM verification test using the DRM device's vma_manager.
        ttm::ttm_test(drm_dev.as_raw(), &gpu_info)?;
        dev_info!(pdev, "TTM test passed.\n");

        dev_info!(pdev, "ROX initialized.\n");

        // SAFETY: `RoxPciData` (which owns the registration) is dropped
        // when the device is unbound; it is never leaked.
        let reg = KBox::pin_init(
            unsafe {
                drm::Registration::new(
                    pdev.as_ref(),
                    drm_dev,
                    RoxRegData { _unused: core::marker::PhantomData },
                )
            },
            GFP_KERNEL,
        )?;

        Ok(RoxPciData {
            drm: reg.device().into(),
            reg,
            bar: bar_devres,
            doorbell_bar: doorbell_devres,
            vram_bar: vram_devres,
            gart,
            ih,
            ih_irq,
            fence,
            sdma_ring,
            gfx_ring,
            gpu_info,
            discovery,
            psp_ring,
        })
    }
}

#[vtable]
impl drm::Driver for RoxDrmDriver {
    type RegistrationData<'a> = RoxRegData<'a>;
    type File<'a> = RoxFile;
    type Object = gem::Object<RoxObject>;
    type ParentDevice<Ctx: kernel::device::DeviceContext> = pci::Device<Ctx>;

    const INFO: drm::DriverInfo = INFO;
    const FEAT_RENDER: bool = true;

    kernel::declare_drm_ioctls! {}
}
