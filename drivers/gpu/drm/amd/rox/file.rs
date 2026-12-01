// SPDX-License-Identifier: GPL-2.0

use kernel::alloc::flags::*;
use kernel::drm;
use kernel::drm::gem::BaseObject;
use kernel::drm::gem::IntoGEMObject;
use kernel::prelude::*;
use kernel::uapi;

use crate::driver::{RoxDevice, RoxDrmDriver, RoxGpuShared, RoxRegData};
use crate::gem::RoxShmemObject;
use crate::soc15::{self};
use crate::sdma;

pub(crate) struct RoxFile;

impl drm::file::DriverFile<'_> for RoxFile {
    type Driver = RoxDrmDriver;

    fn open(
        _device: &RoxDevice<drm::Registered>,
        _reg_data: &RoxRegData,
    ) -> impl PinInit<Self, Error> {
        Ok(Self)
    }
}

impl RoxFile {
    /// IOCTL: ROX_GEM_CREATE — create a shmem-backed GEM object.
    pub(crate) fn gem_create(
        dev: &RoxDevice<drm::Registered>,
        _reg_data: &RoxRegData,
        req: &mut uapi::rox_gem_create,
        file: &drm::File<RoxDrmDriver>,
    ) -> Result<u32> {
        let obj = RoxShmemObject::new(
            dev,
            req.size.try_into()?,
            kernel::drm::gem::shmem::ObjectConfig {
                map_wc: false,
                parent_resv_obj: None,
            },
            (),
        )?;
        req.handle = obj.create_handle(file)?;
        Ok(0)
    }

    /// IOCTL: ROX_GEM_INFO — query size and the mmap offset.
    pub(crate) fn gem_info(
        _dev: &RoxDevice<drm::Registered>,
        _reg_data: &RoxRegData,
        req: &mut uapi::rox_gem_info,
        file: &drm::File<RoxDrmDriver>,
    ) -> Result<u32> {
        let obj = RoxShmemObject::lookup_handle(file, req.handle)?;
        req.size = obj.size() as u64;
        req.offset = obj.create_mmap_offset()?;
        Ok(0)
    }

    /// IOCTL: ROX_FILL — fill a GEM object with a 32-bit pattern via the
    /// SDMA, synchronized by an interrupt-driven fence.
    ///
    /// The object's pages are mapped into the GART by PAGE PHYSICAL
    /// address (derived from the kernel vmap via vmalloc_to_pfn): the
    /// shmem sgt's DMA addresses proved NOT to correspond to the pages
    /// the CPU maps (fills landed at the sgt targets — the GPU could
    /// read them back — while the pages stayed zero), so something in
    /// the DMA mapping path (most likely an IOMMU) does not apply to
    /// the GPU's own GART-translated writes.
    pub(crate) fn fill(
        _dev: &RoxDevice<drm::Registered>,
        reg_data: &RoxRegData,
        req: &mut uapi::rox_fill,
        file: &drm::File<RoxDrmDriver>,
    ) -> Result<u32> {
        // SAFETY: the pointer is valid for the whole registration (see
        // RoxRegData's safety contract).
        let gpu: &RoxGpuShared<'_> = unsafe { &*reg_data.gpu };
        let obj = RoxShmemObject::lookup_handle(file, req.handle)?;
        let size = obj.size();

        // The shmem object embeds drm_gem_object as its first field, so
        // the raw GEM pointer doubles as the shmem pointer.
        let shmem = obj.as_raw().cast::<kernel::bindings::drm_gem_shmem_object>();

        // Pin the pages (the sgt keeps them pinned for our lifetime) and
        // vmap the object — the kernel mapping gives us the page physical
        // addresses and a CPU-side readback path.
        //
        // SAFETY: `shmem` is valid for as long as `obj` is alive;
        // get_pages_sgt pins the pages, and the vmap/unmap pair is
        // bracketed by the reservation lock.
        let sgt = unsafe { kernel::bindings::drm_gem_shmem_get_pages_sgt(shmem) };
        if sgt.is_null() {
            return Err(ENOMEM);
        }
        let vaddr: *const u8 = unsafe {
            let resv = (*obj.as_raw()).resv;
            kernel::bindings::dma_resv_lock(resv, core::ptr::null_mut());
            let mut map = core::mem::zeroed::<kernel::bindings::iosys_map>();
            let ret = kernel::bindings::drm_gem_shmem_vmap_locked(shmem, &mut map);
            kernel::bindings::dma_resv_unlock(resv);
            if ret != 0 {
                return Err(ENOMEM);
            }
            map.__bindgen_anon_1.vaddr.cast()
        };

        // Per-page physical addresses from the vmap.
        let npages = size.div_ceil(4096);
        let mut phys_pages = KVec::new();
        for i in 0..npages {
            // SAFETY: the vmap covers `size` bytes; each page is mapped.
            let pfn = unsafe {
                kernel::bindings::vmalloc_to_pfn(vaddr.add(i * 4096).cast())
            };
            phys_pages
                .push(pfn << 12, GFP_KERNEL)
                .map_err(|_| ENOMEM)?;
        }

        // Walk the scatterlist into (dma address, byte length) runs. With
        // the system IOMMU translating this device (the default DMA
        // domain), these dma addresses are IOVAs the IOMMU routes to the
        // pages — the GPU's GART-translated writes must use them (this is
        // amdgpu's model: its GART PTEs hold ttm->dma_address values).
        let mut dma_runs = KVec::new();
        let mut total = 0usize;
        unsafe {
            let mut sg = (*sgt).sgl;
            while !sg.is_null() && total < size {
                if (*sg).page_link & 0x1 != 0 {
                    return Err(EINVAL); // SG_CHAIN
                }
                let len = (*sg).dma_length as usize;
                if len > 0 {
                    dma_runs
                        .push(((*sg).dma_address, len), GFP_KERNEL)
                        .map_err(|_| ENOMEM)?;
                    total += len;
                }
                if (*sg).page_link & 0x2 != 0 {
                    break; // SG_END
                }
                sg = sg.add(1);
            }
        }
        if total < size {
            return Err(EINVAL);
        }
        pr_info!(
            "rox: fill: {:#x} bytes, {} pages: phys[0]={:#x} dma[0]={:#x} (mapping dma)\n",
            size,
            npages,
            phys_pages[0],
            dma_runs[0].0
        );

        // Map the pages (by DMA address) into the GART (once), recording
        // the VA in the object.
        let mut newly_mapped = false;
        let gpu_addr = {
            let mut ga = obj.gpu_addr.lock();
            match *ga {
                Some(a) => a,
                None => {
                    let a = gpu
                        .gart
                        .lock()
                        .map_scattered(gpu.vram()?, &dma_runs, size as u64)?;
                    *ga = Some(a);
                    newly_mapped = true;
                    a
                }
            }
        };

        // Re-create the MMIO accessor over the raw BAR address.
        let mmio = gpu.mmio()?;
        let soc = soc15::SocAccessor::new(mmio, gpu.discovery())?;

        // Fresh PTEs need both hubs' TLBs flushed (the L2 caches page-table
        // lines — see the note in sdma_init).
        if newly_mapped {
            crate::gmc::flush_gfxhub_tlb(&soc)?;
            crate::gmc::flush_mmhub_tlb(&soc)?;
            let pte0 = gpu.gart.lock().read_pte_soc(&soc, gpu_addr);
            pr_info!("rox: fill: PTE[{:#x}]={:#018x}\n", gpu_addr, pte0);
        }

        // Submit the fill and wait for the fence (interrupt-driven).
        let fence = gpu.fence();
        let doorbell = gpu.doorbell()?;
        let runs_va: [(u64, usize); 1] = [(0, size)];
        let seqno;
        {
            let mut ring = gpu.sdma_ring.lock();
            seqno = sdma::sdma_fill(
                &soc,
                &mut ring.0,
                doorbell,
                fence,
                gpu_addr,
                &runs_va,
                req.value as u32,
            )?;
        }
        fence.wait(seqno, 1000)?;

        // DIAGNOSTIC: GPU readback of the object's first 32 bytes (CPV=0
        // copy into the fence buffer) and CPU readback via the vmap.
        {
            let scratch = fence.gpu_addr() + 0x100;
            let seq;
            {
                let mut ring = gpu.sdma_ring.lock();
                seq = sdma::sdma_copy_readback(
                    &mut ring.0,
                    doorbell,
                    fence,
                    gpu_addr,
                    scratch,
                )?;
            }
            match fence.wait(seq, 300) {
                Ok(()) => pr_info!(
                    "rox: fill diag [GPU readback of object VA {:#x}]: {:#x} {:#x} {:#x} {:#x}\n",
                    gpu_addr,
                    fence.debug_read32(0x100),
                    fence.debug_read32(0x104),
                    fence.debug_read32(0x108),
                    fence.debug_read32(0x10c)
                ),
                Err(_) => pr_err!("rox: fill diag [GPU readback]: fence TIMEOUT\n"),
            }
        }
        let d0 = unsafe { core::ptr::read_volatile(vaddr.cast::<u32>()) };
        let d1 = unsafe { core::ptr::read_volatile(vaddr.add(4).cast::<u32>()) };
        pr_info!(
            "rox: fill diag [vmap readback]: {:#x} {:#x}\n",
            d0,
            d1
        );

        // Release the vmap.
        unsafe {
            let resv = (*obj.as_raw()).resv;
            kernel::bindings::dma_resv_lock(resv, core::ptr::null_mut());
            let mut map = kernel::bindings::iosys_map {
                __bindgen_anon_1: kernel::bindings::iosys_map__bindgen_ty_1 {
                    vaddr: vaddr as *mut _,
                },
                is_iomem: false,
            };
            kernel::bindings::drm_gem_shmem_vunmap_locked(shmem, &mut map);
            kernel::bindings::dma_resv_unlock(resv);
        }

        pr_info!(
            "rox: filled {} bytes with {:#x} (fence seqno {})\n",
            size,
            req.value as u32,
            seqno
        );
        Ok(0)
    }
}
