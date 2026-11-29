// SPDX-License-Identifier: GPL-2.0

#include <drm/drm_syncobj.h>
#include <linux/dma-fence.h>
#include <linux/errno.h>
#include <linux/fcntl.h>
#include <linux/file.h>
#include <linux/mm.h>
#include <linux/sync_file.h>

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

__rust_helper struct dma_fence *rust_helper_sync_file_get_fence(int fd)
{
	return sync_file_get_fence(fd);
}

__rust_helper int rust_helper_sync_file_reserve_fd(void)
{
	return get_unused_fd_flags(O_CLOEXEC);
}

__rust_helper void rust_helper_sync_file_release_fd(int fd)
{
	put_unused_fd((unsigned int)fd);
}

__rust_helper int rust_helper_sync_file_install(int fd, struct dma_fence *fence)
{
	struct sync_file *sf = sync_file_create(fence);

	if (!sf)
		return -ENOMEM;
	fd_install((unsigned int)fd, sf->file);
	return 0;
}
