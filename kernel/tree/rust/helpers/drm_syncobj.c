// SPDX-License-Identifier: GPL-2.0

#include <drm/drm_syncobj.h>
#include <linux/dma-fence.h>
#include <linux/mm.h>

__rust_helper void rust_helper_drm_syncobj_put(struct drm_syncobj *obj)
{
	drm_syncobj_put(obj);
}

__rust_helper void rust_helper_dma_fence_put(struct dma_fence *fence)
{
	dma_fence_put(fence);
}

__rust_helper struct dma_fence *rust_helper_dma_fence_get(struct dma_fence *fence)
{
	return dma_fence_get(fence);
}

__rust_helper void rust_helper_dma_fence_set_error(struct dma_fence *fence, int error)
{
	dma_fence_set_error(fence, error);
}

__rust_helper unsigned long rust_helper_totalram_pages(void)
{
	return totalram_pages();
}
