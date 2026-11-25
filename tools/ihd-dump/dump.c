// LD_PRELOAD shim: records every i915 execbuffer a process submits.
// Development tool for capturing iHD's command stream; not part of the driver.
//
// For exec number N it writes to $IHD_DUMP_DIR:
//   NNNN.txt       one "exec" line, then one "obj" line per buffer
//   NNNN.pre.I     contents of buffer I before submission
//   NNNN.post.I    contents of buffer I after the GPU finished
//   log.txt        context / engine-map events
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <i915_drm.h>

#define MAXH 65536
static struct { uint64_t size; uint64_t userptr; } tab[MAXH];
static int (*real_ioctl)(int, unsigned long, void *);
static const char *dir;
static FILE *logf;
static unsigned exec_no;

static void init(void) {
    if (real_ioctl) return;
    real_ioctl = dlsym(RTLD_NEXT, "ioctl");
    dir = getenv("IHD_DUMP_DIR");
    if (dir) {
        char p[4096];
        snprintf(p, sizeof p, "%s/log.txt", dir);
        logf = fopen(p, "a");
    }
}

static void log_engines(uint32_t ctx, const struct drm_i915_gem_context_param *p) {
    if (!logf || p->param != I915_CONTEXT_PARAM_ENGINES || p->size < 8) return;
    const struct i915_context_param_engines *e = (void *)(uintptr_t)p->value;
    unsigned n = (p->size - 8) / sizeof(e->engines[0]);
    fprintf(logf, "ctx %u engines ext=%#llx", ctx, (unsigned long long)e->extensions);
    for (unsigned i = 0; i < n; i++)
        fprintf(logf, " %d:%d", (int16_t)e->engines[i].engine_class, (int16_t)e->engines[i].engine_instance);
    fprintf(logf, "\n");
    fflush(logf);
}

static void dump_obj(int fd, uint32_t h, const char *phase, int idx) {
    if (h >= MAXH || !tab[h].size) return;
    char p[4096];
    snprintf(p, sizeof p, "%s/%04u.%s.%d", dir, exec_no, phase, idx);
    FILE *f = fopen(p, "wb");
    if (!f) return;
    struct drm_i915_gem_wait w = { .bo_handle = h, .timeout_ns = -1 };
    real_ioctl(fd, DRM_IOCTL_I915_GEM_WAIT, &w);
    if (tab[h].userptr) {
        fwrite((void *)(uintptr_t)tab[h].userptr, 1, tab[h].size, f);
    } else {
        struct drm_i915_gem_mmap_offset m = { .handle = h, .flags = I915_MMAP_OFFSET_WC };
        if (real_ioctl(fd, DRM_IOCTL_I915_GEM_MMAP_OFFSET, &m) == 0) {
            void *q = mmap(NULL, tab[h].size, PROT_READ, MAP_SHARED, fd, m.offset);
            if (q != MAP_FAILED) {
                fwrite(q, 1, tab[h].size, f);
                munmap(q, tab[h].size);
            }
        }
    }
    fclose(f);
}

static int do_exec(int fd, unsigned long req, struct drm_i915_gem_execbuffer2 *eb) {
    struct drm_i915_gem_exec_object2 *o = (void *)(uintptr_t)eb->buffers_ptr;
    char p[4096];
    snprintf(p, sizeof p, "%s/%04u.txt", dir, exec_no);
    FILE *f = fopen(p, "w");
    for (unsigned i = 0; i < eb->buffer_count; i++) dump_obj(fd, o[i].handle, "pre", i);
    int r = real_ioctl(fd, req, eb);
    int err = errno;
    if (f) {
        fprintf(f, "exec ret=%d errno=%d ctx=%llu flags=%#llx batch_start=%u batch_len=%u count=%u\n", r, r ? err : 0,
                (unsigned long long)eb->rsvd1, (unsigned long long)eb->flags,
                eb->batch_start_offset, eb->batch_len, eb->buffer_count);
        for (unsigned i = 0; i < eb->buffer_count; i++)
            fprintf(f, "obj %u handle=%u size=%llu addr=%#llx flags=%#llx relocs=%u userptr=%d\n", i,
                    o[i].handle, o[i].handle < MAXH ? (unsigned long long)tab[o[i].handle].size : 0,
                    (unsigned long long)o[i].offset, (unsigned long long)o[i].flags,
                    o[i].relocation_count, o[i].handle < MAXH && tab[o[i].handle].userptr != 0);
        fclose(f);
    }
    for (unsigned i = 0; i < eb->buffer_count; i++) dump_obj(fd, o[i].handle, "post", i);
    exec_no++;
    errno = err;
    return r;
}

int ioctl(int fd, unsigned long req, ...) {
    va_list ap;
    va_start(ap, req);
    void *arg = va_arg(ap, void *);
    va_end(ap);
    init();
    if (!dir || _IOC_TYPE(req) != DRM_IOCTL_BASE) return real_ioctl(fd, req, arg);

    unsigned nr = _IOC_NR(req);
    if (nr == DRM_COMMAND_BASE + DRM_I915_GEM_EXECBUFFER2) return do_exec(fd, req, arg);

    int r = real_ioctl(fd, req, arg);
    if (r) return r;
    if (nr == DRM_COMMAND_BASE + DRM_I915_GEM_CREATE) {
        struct drm_i915_gem_create *c = arg;
        if (c->handle < MAXH) { tab[c->handle].size = c->size; tab[c->handle].userptr = 0; }
    } else if (nr == DRM_COMMAND_BASE + DRM_I915_GEM_CREATE_EXT) {
        struct drm_i915_gem_create_ext *c = arg;
        if (c->handle < MAXH) { tab[c->handle].size = c->size; tab[c->handle].userptr = 0; }
    } else if (nr == DRM_COMMAND_BASE + DRM_I915_GEM_USERPTR) {
        struct drm_i915_gem_userptr *u = arg;
        if (u->handle < MAXH) { tab[u->handle].size = u->user_size; tab[u->handle].userptr = u->user_ptr; }
    } else if (nr == 0x09) { // DRM_IOCTL_GEM_CLOSE
        struct drm_gem_close *c = arg;
        if (c->handle < MAXH) tab[c->handle].size = 0;
    } else if (nr == DRM_COMMAND_BASE + DRM_I915_GEM_CONTEXT_CREATE && _IOC_SIZE(req) >= 16) {
        struct drm_i915_gem_context_create_ext *c = arg;
        if (logf) { fprintf(logf, "ctx %u create flags=%#x\n", c->ctx_id, c->flags); fflush(logf); }
        if (c->flags & I915_CONTEXT_CREATE_FLAGS_USE_EXTENSIONS)
            for (struct i915_user_extension *x = (void *)(uintptr_t)c->extensions; x; x = (void *)(uintptr_t)x->next_extension)
                if (x->name == I915_CONTEXT_CREATE_EXT_SETPARAM)
                    log_engines(c->ctx_id, &((struct drm_i915_gem_context_create_ext_setparam *)x)->param);
    } else if (nr == DRM_COMMAND_BASE + DRM_I915_GEM_CONTEXT_SETPARAM) {
        struct drm_i915_gem_context_param *p = arg;
        log_engines(p->ctx_id, p);
    }
    return r;
}
