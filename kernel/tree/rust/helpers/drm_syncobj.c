// SPDX-License-Identifier: GPL-2.0

#include <drm/drm_syncobj.h>
#include <linux/dma-fence.h>

__rust_helper void rust_helper_drm_syncobj_put(struct drm_syncobj *obj)
{
	drm_syncobj_put(obj);
}

__rust_helper void rust_helper_dma_fence_put(struct dma_fence *fence)
{
	dma_fence_put(fence);
}
