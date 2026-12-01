// SPDX-License-Identifier: GPL-2.0 OR MIT

//! TTM operation context.

use crate::bindings;

/// Context for TTM operations that may need to wait or evict.
#[repr(transparent)]
pub struct TtmOperationCtx(bindings::ttm_operation_ctx);

impl TtmOperationCtx {
    /// Create a new operation context.
    pub fn new(interruptible: bool) -> Self {
        Self(bindings::ttm_operation_ctx {
            interruptible,
            no_wait_gpu: false,
            gfp_retry_mayfail: true,
            allow_res_evict: false,
            resv: core::ptr::null_mut(),
            bytes_moved: 0,
        })
    }

    pub(crate) fn as_raw_mut(&mut self) -> *mut bindings::ttm_operation_ctx {
        &mut self.0
    }
}
