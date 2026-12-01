// SPDX-License-Identifier: GPL-2.0

use kernel::{
    alloc::KBox,
    alloc::flags::GFP_KERNEL,
    device::Core,
    device::DeviceContext,
    drm,
    drm::gem,
    drm::ioctl,
    io::{Io as _, IoBase},
    irq,
    pci,
    pci::{Class, ClassMask, Vendor},
    prelude::*,
    sync::Arc,
    sync::SpinLock,
    sync::aref::ARef,
    sync::static_lock_class,
};
use core::pin::Pin;

use crate::{discovery, discovery::HwIp, fence, file::RoxFile, gem::RoxObject, gfx, gmc, gpu::GpuInfo, ih, psp, sdma, soc15, ttm};

pub(crate) type RoxDevice<Ctx = drm::Normal> = drm::Device<RoxDrmDriver, Ctx>;

pub(crate) struct RoxDrmDriver;

pub(crate) struct RoxDriver;

/// Data owned by the PCI driver (the binding), holding every GPU resource
/// alive. The DRM registration lives inside it (pinned on the heap).
pub(crate) struct RoxPciData<'bound> {
    #[expect(unused)]
    drm: ARef<RoxDevice>,
    #[expect(unused)]
    reg: Pin<KBox<drm::Registration<'bound, RoxDrmDriver>>>,
    #[expect(unused)]
    gpu_info: GpuInfo,
    #[expect(unused)]
    discovery: KBox<discovery::DiscoveryInfo>,
    /// Shared GPU context: the devres BAR guards, the GART and SDMA ring
    /// (lock-guarded) and a pointer to the fence driver — what the ioctls
    /// need to talk to the GPU.
    /// The devres BAR guards. Dropping a Devres revokes and releases the
    /// BAR mapping — they MUST stay alive for the whole binding or every
    /// raw iomem address handed out to the ioctls (and the IH handler)
    /// goes stale.
    #[expect(unused)]
    bar: pci::DevresBar,
    #[expect(unused)]
    doorbell_bar: pci::DevresBar,
    #[expect(unused)]
    vram_bar: pci::DevresBar,
    #[expect(unused)]
    gpu_shared: Pin<KBox<RoxGpuShared<'bound>>>,
    #[expect(unused)]
    psp_ring: psp::PspRing<'bound>,
    #[expect(unused)]
    gfx_ring: gfx::GfxRing<'bound>,
    #[expect(unused)]
    ih: ih::Ih<'bound>,
    #[expect(unused)]
    ih_irq: Arc<irq::Registration<'bound, ih::IhIrq>>,
    #[expect(unused)]
    fence: Pin<KBox<fence::FenceDriver<'bound>>>,
}

/// The GPU state shared between probe and the DRM ioctls. The BARs stay
/// devres-mapped for the lifetime of the binding, so the raw iomem
/// addresses remain valid; the fence driver is owned by `RoxPciData`,
/// which outlives the DRM registration.
#[pin_data]
pub(crate) struct RoxGpuShared<'bound> {
    /// BAR5 (register space) iomem base and size.
    pub(crate) mmio_base: usize,
    pub(crate) mmio_size: usize,
    /// BAR0 (VRAM aperture) iomem base and size — GART PTE writes.
    pub(crate) vram_base: usize,
    pub(crate) vram_size: usize,
    /// BAR2 (doorbell) iomem base and size.
    pub(crate) doorbell_base: usize,
    pub(crate) doorbell_size: usize,
    #[pin]
    pub(crate) gart: SpinLock<crate::gart::Gart>,
    #[pin]
    pub(crate) sdma_ring: SpinLock<SendSdmaRing<'bound>>,
    pub(crate) discovery: *const discovery::DiscoveryInfo,
    /// SAFETY contract: points at the fence driver owned by `RoxPciData`;
    /// the ioctls only run while the DRM registration (and hence the
    /// binding) is alive. Stretched to 'static for the IH handler, which
    /// the irq core requires to be 'static.
    pub(crate) fence: *const fence::FenceDriver<'static>,
}

impl<'bound> RoxGpuShared<'bound> {
    /// The MMIO (BAR5) view. Err(ENODEV) after the device is unbound.
    pub(crate) fn mmio(&self) -> Result<crate::soc15::MmioRegion<'_>> {
        crate::soc15::raw_mmio(self.mmio_base, self.mmio_size)
    }

    /// The VRAM aperture (BAR0) view.
    pub(crate) fn vram(&self) -> Result<crate::soc15::MmioRegion<'_>> {
        crate::soc15::raw_mmio(self.vram_base, self.vram_size)
    }

    /// The doorbell (BAR2) view.
    pub(crate) fn doorbell(&self) -> Result<crate::soc15::MmioRegion<'_>> {
        crate::soc15::raw_mmio(self.doorbell_base, self.doorbell_size)
    }

    /// The discovery tables.
    pub(crate) fn discovery(&self) -> &'bound discovery::DiscoveryInfo {
        // SAFETY: `RoxPciData` owns the discovery and the registration
        // (through which ioctls arrive) for the whole binding.
        unsafe { &*self.discovery }
    }

    /// The fence driver.
    pub(crate) fn fence(&self) -> &'bound fence::FenceDriver<'_> {
        // SAFETY: see the field's safety contract.
        unsafe { &*self.fence }
    }
}

/// `SdmaRing` contains `Coherent` buffers and is not automatically `Send`;
/// it is plain owned memory with no thread affinity.
pub(crate) struct SendSdmaRing<'bound>(pub(crate) sdma::SdmaRing<'bound>);
// SAFETY: the ring is a plain owner of coherent memory and register
// offsets; access is serialized by the enclosing SpinLock.
unsafe impl<'bound> Send for SendSdmaRing<'bound> {}

// SAFETY: the raw pointers target resources owned by `RoxPciData`, which
// outlives the DRM registration and therefore any access through this
// struct; everything else is lock-protected.
unsafe impl<'bound> Send for RoxGpuShared<'bound> {}
unsafe impl<'bound> Sync for RoxGpuShared<'bound> {}

/// DRM registration data: what the ioctls get, alongside the device.
pub(crate) struct RoxRegData {
    pub(crate) gpu: *const RoxGpuShared<'static>,
}

// SAFETY: `gpu` points at the `RoxGpuShared` owned by `RoxPciData`, which
// outlives the DRM registration; the DRM core only accesses the
// registration data while the device is registered.
unsafe impl Send for RoxRegData {}
unsafe impl Sync for RoxRegData {}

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
        let doorbell_bar = pdev.iomap_region(2, c"rox_doorbell")?;
        let bar_view = bar.as_view();
        let doorbell_view = doorbell_bar.as_view();

        // Remove firmware framebuffers (simpledrm/efifb) that conflict with
        // the device's PCI BARs — the whole-VRAM BAR0 overlaps the EFI
        // framebuffer, so requesting it would fail with -EBUSY. This is the
        // same call amdgpu makes before requesting its regions
        // (amdgpu_device_init). NOTE: the text console goes away with the
        // framebuffer driver; rox does not provide a display.
        // SAFETY: `pdev.as_raw()` is a valid `struct pci_dev *` for the
        // duration of the call, and `c"rox".as_char_ptr()` is a valid
        // NUL-terminated string.
        let ret = unsafe {
            kernel::bindings::aperture_remove_conflicting_pci_devices(
                pdev.as_raw(),
                c"rox".as_char_ptr(),
            )
        };
        if ret != 0 {
            dev_warn!(pdev, "failed to remove conflicting framebuffers: {}\n", ret);
        }

        let vram_bar = pdev.iomap_region(0, c"rox_vram")?;
        let vram_view = vram_bar.as_view();
        dev_info!(pdev, "BAR0 (VRAM aperture): {:#x} bytes\n", vram_view.size());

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

        // Create the GART (table allocation only — no MMHUB writes). The
        // whole PSP phase below runs under the untouched AGESA MMHUB state
        // (ctx0 disabled = passthrough), which is the configuration the PSP
        // bootloader and TOS provably work in; the MMHUB is programmed with
        // our GART only afterwards (mmhub_program).
        let (gmc_info, mut gart) = gmc::gmc_init(&soc, vram_view, gpu_info.vram_size_mb)?;
        dev_info!(
            pdev,
            "GMC info: VRAM MC {:#x}-{:#x}\n",
            gmc_info.vram_start,
            gmc_info.vram_end
        );

        let psp_fw = psp::load_sos_firmware(pdev.as_ref(), &discovery)?;
        dev_info!(pdev, "PSP SOS firmware parsed successfully.\n");

        psp::boot_psp(&soc, pdev.as_ref(), &psp_fw)?;
        dev_info!(pdev, "PSP booted successfully.\n");

        let mut psp_ring = psp::ring_create(&soc, pdev.as_ref())?;
        dev_info!(pdev, "PSP ring buffer ready.\n");

        let vram_size = (gpu_info.vram_size_mb as u64) * 1024 * 1024;
        psp::psp_load_toc(&soc, &mut psp_ring, pdev.as_ref(), &psp_fw, &discovery)?;

        psp::psp_tmr_init(&soc, &mut psp_ring, vram_size, &discovery)?;
        dev_info!(pdev, "PSP TMR setup complete.\n");

        psp::psp_tmr_init(&soc, &mut psp_ring, vram_size, &discovery)?;
        dev_info!(pdev, "PSP TMR setup complete.\n");

        // Read BOOTLOAD_STATUS before PSP firmware loading.
        let bootload_before = soc.rreg32(HwIp::Gc, 0, 0x4e7c, 1)?;
        dev_info!(pdev, "BOOTLOAD_STATUS before IP fw load: {:#x}\n", bootload_before);

        psp::psp_load_ip_firmware(&soc, &mut psp_ring, pdev.as_ref(), &psp_fw, &discovery)?;
        dev_info!(pdev, "IP firmware loaded.\n");

        // Read BOOTLOAD_STATUS immediately after AUTOLOAD_RLC.
        let bootload_after = soc.rreg32(HwIp::Gc, 0, 0x4e7c, 1)?;
        dev_info!(pdev, "BOOTLOAD_STATUS after IP fw load: {:#x}\n", bootload_after);

        psp::smu_disable_gfxoff(&soc)?;

        gfx::imu_init(&soc)?;

        gmc::wait_for_rlc_autoload(&soc)?;

        // The PSP phase is complete — now program the MMHUB with our GART.
        // The identity PTEs written during the PSP phase (staging, ring,
        // cmd, fence buffers) go live here, so the TOS can keep fetching if
        // it ever needs to.
        gmc::mmhub_program(&soc, &gmc_info, &gart)?;
        dev_info!(pdev, "MMHUB programmed.\n");

        // Program the GFXHUB immediately after the MMHUB — mirrors C's gmc
        // hw_init, which enables BOTH hubs' GART before any engine runs.
        // CRITICAL on gfx12: the SDMA is a GC-domain client (its registers
        // live in the GC space) and its queue fetches / writebacks / packet
        // data go through the GFXHUB, not the MMHUB. With the GFXHUB still
        // in its AGESA state (ctx0 disabled = raw-address passthrough), the
        // SDMA reads phys 0x1000 for GART VA 0x1000 — a zero page that
        // decodes as endless NOPs (rptr sails to wptr, writes vanish into
        // low RAM, zero faults).
        gmc::gfxhub_init(&soc, &gmc_info, &gart)?;
        dev_info!(pdev, "GFXHUB programmed.\n");

        // Fence driver: a GPU-written sequence-number slot plus a
        // waitqueue, completed from the IH handler on SDMA trap and CP EOP
        // IVs. Must exist before the IH handler is built.
        let fence_init = fence::FenceDriver::new(pdev.as_ref(), vram_view, &mut gart)?;
        let fence = KBox::pin_init(fence_init, GFP_KERNEL)?;
        dev_info!(pdev, "Fence driver initialized.\n");

        // IH ring bring-up, BEFORE the engines (C inits the IH block early
        // too): the KIQ ring test below completes via the CP EOP interrupt,
        // so the handler must already be registered.
        let ih = ih::ih_init(&soc, pdev.as_ref(), vram_view, &mut gart)?;
        dev_info!(pdev, "IH initialized.\n");

        let irq_req = pdev.msi_irq()?;
        // NOTE: the handler is passed as its `Result` — `Result<T, E>`
        // implements `PinInit<T, E>`, which is what the registration takes.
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

        // C driver order: GC hw_init BEFORE SDMA hw_init.
        let mut gfx_ring =
            gfx::gfx_init(&soc, pdev.as_ref(), vram_view, pdev.revision_id(), &mut gart, &discovery)?;
        dev_info!(pdev, "GFX KIQ ring initialized.\n");

        gfx::gfx_ring_test(&soc, &mut gfx_ring, doorbell_view, &fence)?;

        // SDMA hw_init (C: sdma_v7_0_start after the GC block).
        let mut sdma_ring = {
            // Count SDMA instances from the discovery table (matches the C
            // driver's sdma.num_instances, used for the NBIO doorbell range).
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

        // The ring test now blocks on the fence waitqueue until the IH
        // handler signals completion; report how many IVs it processed.
        pr_info!(
            "rox: IH handler processed {} entries total\n",
            ih_irq.handler().entries()
        );

        // Capture the BAR iomem addresses before the Bars go into devres —
        // the ioctls re-create views over these (soc15::raw_mmio).
        let mmio_base = soc15::mmio_base(bar_view);
        let mmio_size = bar_view.size();
        let doorbell_base = soc15::mmio_base(doorbell_view);
        let doorbell_size = doorbell_view.size();
        let vram_base = soc15::mmio_base(vram_view);
        let vram_size = vram_view.size();

        // SAFETY: the fence driver and discovery are owned by `RoxPciData`
        // for the whole binding; the ioctls (and the IH handler) only run
        // while the device is bound. `RoxGpuShared` is invariant over its
        // lifetime, so the pointer stretch needs a transmute.
        let fence_ptr =
            (&*fence as *const fence::FenceDriver<'_> as usize) as *const fence::FenceDriver<'static>;
        let discovery_ptr = &*discovery as *const discovery::DiscoveryInfo;
        let gpu_shared = KBox::pin_init(
            try_pin_init!(RoxGpuShared {
                mmio_base,
                mmio_size,
                vram_base,
                vram_size,
                doorbell_base,
                doorbell_size,
                gart <- SpinLock::new(gart, c"rox_gart", static_lock_class!()),
                sdma_ring <- SpinLock::new(
                    SendSdmaRing(sdma_ring),
                    c"rox_sdma_ring",
                    static_lock_class!(),
                ),
                discovery: discovery_ptr,
                fence: fence_ptr,
            }),
            GFP_KERNEL,
        )?;
        // SAFETY: same contract as the field: RoxPciData owns it for the
        // whole binding; ioctls only run while registered. Invariant
        // lifetime — transmute.
        let gpu_ptr =
            (&*gpu_shared as *const RoxGpuShared<'_> as usize) as *const RoxGpuShared<'static>;

        let bar_devres = bar.into_devres()?;
        let doorbell_devres = doorbell_bar.into_devres()?;
        let vram_devres = vram_bar.into_devres()?;

        let drm_dev = drm::UnregisteredDevice::<RoxDrmDriver>::new(pdev)?;

        // Run TTM verification test using the DRM device's vma_manager.
        ttm::ttm_test(drm_dev.as_raw(), &gpu_info)?;
        dev_info!(pdev, "TTM test passed.\n");

        dev_info!(pdev, "ROX initialized.\n");

        // SAFETY: `RoxPciData` (which owns the registration) is dropped
        // when the device is unbound; it is never leaked, so the
        // registration's borrowed data stays valid.
        let reg = KBox::pin_init(
            unsafe {
                drm::Registration::new(pdev.as_ref(), drm_dev, RoxRegData { gpu: gpu_ptr })
            },
            GFP_KERNEL,
        )?;

        Ok(RoxPciData {
            drm: reg.device().into(),
            reg,
            bar: bar_devres,
            doorbell_bar: doorbell_devres,
            vram_bar: vram_devres,
            gpu_info,
            discovery,
            gpu_shared,
            psp_ring,
            gfx_ring,
            ih,
            ih_irq,
            fence,
        })
    }
}

#[vtable]
impl drm::Driver for RoxDrmDriver {
    type RegistrationData<'a> = RoxRegData;
    type File<'a> = RoxFile;
    type Object = gem::shmem::Object<RoxObject>;
    type ParentDevice<Ctx: DeviceContext> = pci::Device<Ctx>;

    const INFO: drm::DriverInfo = INFO;
    const FEAT_RENDER: bool = true;

    kernel::declare_drm_ioctls! {
        (ROX_GEM_CREATE, rox_gem_create, ioctl::AUTH | ioctl::RENDER_ALLOW, RoxFile::gem_create),
        (ROX_GEM_INFO, rox_gem_info, ioctl::AUTH | ioctl::RENDER_ALLOW, RoxFile::gem_info),
        (ROX_FILL, rox_fill, ioctl::AUTH | ioctl::RENDER_ALLOW, RoxFile::fill),
    }
}
