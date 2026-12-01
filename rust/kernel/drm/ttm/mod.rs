// SPDX-License-Identifier: GPL-2.0 OR MIT

//! DRM TTM (Translation Table Manager) abstractions.
//!
//! C header: [`include/drm/ttm/ttm_device.h`](srctree/include/drm/ttm/ttm_device.h)

mod bo;
mod device;
mod operation;
mod placement;
mod resource;
mod tt;

pub use bo::TtmBo;
pub use device::{TtmDevice, TtmDeviceOps};
pub use operation::TtmOperationCtx;
pub use placement::{PL_FLAG_CONTIGUOUS, PL_FLAG_TOPDOWN, PL_SYSTEM, PL_TT, PL_VRAM, TtmPlace, TtmPlacement};
pub use resource::{TtmResource, TtmResourceManager, TtmResourceManagerOps};
pub use tt::TtmTt;
