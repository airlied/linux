// SPDX-License-Identifier: GPL-2.0

#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_resource.h>
#include <drm/ttm/ttm_tt.h>

#if IS_ENABLED(CONFIG_DRM_TTM)

__rust_helper int rust_helper_ttm_bo_reserve(struct ttm_buffer_object *bo,
					     bool interruptible, bool no_wait,
					     struct ww_acquire_ctx *ticket)
{
	return ttm_bo_reserve(bo, interruptible, no_wait, ticket);
}

__rust_helper void rust_helper_ttm_bo_unreserve(struct ttm_buffer_object *bo)
{
	ttm_bo_unreserve(bo);
}

__rust_helper void rust_helper_ttm_set_driver_manager(struct ttm_device *bdev,
						      int type,
						      struct ttm_resource_manager *manager)
{
	ttm_set_driver_manager(bdev, type, manager);
}

__rust_helper void
rust_helper_ttm_resource_manager_set_used(struct ttm_resource_manager *man,
					  bool used)
{
	ttm_resource_manager_set_used(man, used);
}

__rust_helper void
rust_helper_ttm_resource_manager_cleanup(struct ttm_resource_manager *man)
{
	ttm_resource_manager_cleanup(man);
}

__rust_helper void rust_helper_ttm_bo_move_null(struct ttm_buffer_object *bo,
						struct ttm_resource *new_mem)
{
	ttm_bo_move_null(bo, new_mem);
}

#endif /* CONFIG_DRM_TTM */
