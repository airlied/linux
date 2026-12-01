// SPDX-License-Identifier: GPL-2.0 OR MIT

//! TTM translation table (system memory backing).

use crate::{bindings, error::to_result, prelude::*};

/// A TTM translation table managing system memory backing pages.
///
/// # Invariants
///
/// `self.0` is a valid, initialized `struct ttm_tt`.
#[repr(transparent)]
pub struct TtmTt(bindings::ttm_tt);

impl TtmTt {
    /// Initialize a TT for a buffer object.
    ///
    /// # Safety
    ///
    /// `bo` must be a valid pointer to an initialized `ttm_buffer_object`.
    pub unsafe fn init(
        tt: *mut bindings::ttm_tt,
        bo: *mut bindings::ttm_buffer_object,
        page_flags: u32,
        caching: bindings::ttm_caching,
    ) -> Result {
        // SAFETY: Caller guarantees `bo` and `tt` are valid.
        to_result(unsafe { bindings::ttm_tt_init(tt, bo, page_flags, caching, 0) })
    }

    /// Get the raw C representation of the translation table.
    pub fn as_raw(&self) -> *const bindings::ttm_tt {
        &self.0
    }

    /// Get the mutable raw C representation of the translation table.
    pub fn as_raw_mut(&mut self) -> *mut bindings::ttm_tt {
        &mut self.0
    }
}

impl Drop for TtmTt {
    fn drop(&mut self) {
        // SAFETY: The type invariant guarantees `self.0` is valid and initialized.
        unsafe { bindings::ttm_tt_fini(&mut self.0) };
    }
}
