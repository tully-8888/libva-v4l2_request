/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Offline verification that surfaces carrying an internal AV1 film-grain
 * scaler backing (fgs_backing) can be recycled as decode targets in MMAP
 * and mismatched-DMABUF contexts, while genuine early-exported surfaces
 * (fgs_backing == false) keep their layout protection. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>
#include "v4l2_request.h"

#define AX12 v4l2_fourcc('A', 'X', '1', '2')
#define AX03 v4l2_fourcc('A', 'X', '0', '3')

/* Plane length QUERYBUF reports; EXPBUF hands out memfds of it when
 * memfd_exports is set, /dev/null otherwise. */
static uint32_t mock_plane_len = 64 * 64 * 3 / 2;
static bool memfd_exports;
static unsigned int create_bufs_calls;
static unsigned int dqbuf_cap_calls;
static unsigned int dqbuf_out_calls;
static uint32_t next_created_index;

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    (void)fd;
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    switch (request) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *cap = arg;
        cap->capabilities = V4L2_CAP_VIDEO_M2M_MPLANE;
        return 0;
    }
    case VIDIOC_G_FMT:
    case VIDIOC_S_FMT: {
        struct v4l2_format *fmt = arg;
        if (V4L2_TYPE_IS_MULTIPLANAR(fmt->type)) {
            struct v4l2_pix_format_mplane *pix = &fmt->fmt.pix_mp;
            if (!pix->num_planes)
                pix->num_planes = 1;
            if (!pix->plane_fmt[0].bytesperline)
                pix->plane_fmt[0].bytesperline = pix->width;
            if (!pix->plane_fmt[0].sizeimage)
                pix->plane_fmt[0].sizeimage =
                    pix->plane_fmt[0].bytesperline * pix->height * 3 / 2;
        }
        return 0;
    }
    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *rb = arg;
        if (rb->count > 0 && rb->count > V4L2R_FGS_SLOTS)
            rb->count = V4L2R_FGS_SLOTS;
        return 0;
    }
    case VIDIOC_CREATE_BUFS: {
        struct v4l2_create_buffers *cb = arg;
        create_bufs_calls++;
        cb->index = next_created_index++;
        return 0;
    }
    case VIDIOC_QUERYBUF: {
        struct v4l2_buffer *buf = arg;
        if (V4L2_TYPE_IS_MULTIPLANAR(buf->type)) {
            buf->length = 1;
            buf->m.planes[0].length = mock_plane_len;
            buf->m.planes[0].m.mem_offset = 0;
        } else {
            buf->length = mock_plane_len;
        }
        return 0;
    }
    case VIDIOC_EXPBUF: {
        struct v4l2_exportbuffer *eb = arg;
        int expfd = memfd_exports ? memfd_create("mock-capture", MFD_CLOEXEC) :
                    open("/dev/null", O_RDWR | O_CLOEXEC);
        if (expfd < 0)
            return -1;
        if (memfd_exports && ftruncate(expfd, mock_plane_len) < 0) {
            close(expfd);
            return -1;
        }
        eb->fd = expfd;
        return 0;
    }
    case VIDIOC_STREAMON:
    case VIDIOC_STREAMOFF:
    case VIDIOC_QBUF:
        return 0;
    case VIDIOC_DQBUF: {
        struct v4l2_buffer *buf = arg;
        buf->index = 0;
        buf->flags = 0;
        if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
            dqbuf_cap_calls++;
        else if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
            dqbuf_out_calls++;
        return 0;
    }
    default:
        errno = ENOTTY;
        return -1;
    }
}

static void init_mock_driver(struct v4l2r_driver *drv)
{
    memset(drv, 0, sizeof(*drv));
    drv->nb_decoders = 1;
    drv->encoders_probed = true;
    pthread_mutex_init(&drv->mutex, NULL);
    drv->converter_probed = true;
    drv->has_converter = true;
    snprintf(drv->decoders[0].video_path, sizeof(drv->decoders[0].video_path),
             "/dev/null");
    drv->decoders[0].pixelformats[0] = V4L2_PIX_FMT_NV12;
    drv->decoders[0].nb_pixelformats = 1;
    snprintf(drv->converter.video_path, sizeof(drv->converter.video_path),
             "/dev/null");
    drv->converter.pixelformats[0] = V4L2_PIX_FMT_NV12;
    drv->converter.nb_pixelformats = 1;
}

static void init_mock_context(struct v4l2r_context *ctx,
                              struct v4l2r_driver *drv,
                              enum v4l2_memory capture_memory,
                              uint32_t capture_pixfmt)
{
    memset(ctx, 0, sizeof(*ctx));
    pthread_mutex_init(&ctx->mutex, NULL);
    ctx->drv = drv;
    ctx->decoder = &drv->decoders[0];
    ctx->video_fd = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(ctx->video_fd >= 0);
    ctx->media_fd = -1;
    ctx->streaming = true;
    ctx->capture_memory = capture_memory;
    ctx->picture_width = 64;
    ctx->picture_height = 64;
    ctx->capture_format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    ctx->capture_format.fmt.pix_mp.pixelformat = capture_pixfmt;
    ctx->capture_format.fmt.pix_mp.width = 64;
    ctx->capture_format.fmt.pix_mp.height = 64;
    ctx->capture_format.fmt.pix_mp.num_planes = 1;
    ctx->capture_format.fmt.pix_mp.plane_fmt[0].bytesperline = 64;
    ctx->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = 64 * 64 * 3 / 2;
    for (unsigned int i = 0; i < V4L2R_MAX_CAPTURE_BUFFERS; i++) {
        for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++)
            ctx->captures[i].dmabuf_fd[p] = -1;
    }
}

static void cleanup_mock_context(struct v4l2r_context *ctx)
{
    v4l2r_fgs_destroy(ctx);
    for (unsigned int i = 0; i < ctx->nb_captures; i++) {
        for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++) {
            if (ctx->captures[i].dmabuf_fd[p] >= 0)
                close(ctx->captures[i].dmabuf_fd[p]);
        }
    }
    if (ctx->video_fd >= 0)
        close(ctx->video_fd);
    pthread_mutex_destroy(&ctx->mutex);
    pthread_mutex_destroy(&ctx->drv->mutex);
}

/* Case 1: MMAP decode context reuses a surface that previously held an
 * internal FGS scaler backing (both unexported FFmpeg-style and post-FGS
 * exported mpv-style), including waiting for an in-flight async FGS job. */
static void test_mmap_reuse_fgs_surface(bool mark_exported, bool preallocated)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface src = {
        .id = 1,
        .width = 64,
        .height = 64,
        .capture_index = 0,
        .decode_status = VA_STATUS_SUCCESS,
    };
    struct v4l2r_surface dst = {
        .id = 2,
        .width = 64,
        .height = 64,
        .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };

    create_bufs_calls = 0;
    dqbuf_cap_calls = 0;
    dqbuf_out_calls = 0;
    next_created_index = 1;

    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_MMAP, V4L2_PIX_FMT_NV12);
    ctx.codec = &v4l2r_codec_av1;
    src.ctx = &ctx;
    dst.ctx = &ctx;

    /* Pre-populate capture buffer #0 for src so v4l2r_fgs_run can export it. */
    ctx.nb_captures = 1;
    ctx.captures[0].surface = &src;
    ctx.captures[0].nb_planes = 1;
    ctx.captures[0].plane_size[0] = 64 * 64 * 3 / 2;
    ctx.captures[0].dmabuf_fd[0] = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(ctx.captures[0].dmabuf_fd[0] >= 0);

    if (preallocated) {
        assert(v4l2r_surface_alloc_scaler_backing(&drv, &dst, V4L2_PIX_FMT_NV12,
                                                  64, 64, 64,
                                                  64 * 64 * 3 / 2) ==
               VA_STATUS_SUCCESS);
        dst.backing->fgs_backing = false;
        dst.backing->derive_probe = true;
    }

    /* Run async FGS into dst (uses non-request M2M fallback since converter
     * has no AV1 film grain control in this mock, still 4-slot async). */
    VAStatus st = v4l2r_fgs_schedule(&ctx, &src, &dst, NULL, false);
    assert(st == VA_STATUS_SUCCESS);
    assert(dst.fgs_pending);

    if (mark_exported) {
        st = v4l2r_fgs_wait(&dst);
        assert(st == VA_STATUS_SUCCESS);
        assert(!dst.fgs_pending);
        assert(dst.backing != NULL);
        assert(dst.backing->fgs_backing);
        assert(!dst.backing->derive_probe);
        dst.backing->exported = true;
    }

    /* Now recycle dst as a decode target in the MMAP context. */
    st = v4l2r_context_bind_surface(&ctx, &dst);
    assert(st == VA_STATUS_SUCCESS);
    assert(!dst.fgs_pending);
    assert(dqbuf_cap_calls == 1);
    assert(dqbuf_out_calls == 1);
    if (mark_exported)
        assert(dst.backing && dst.backing->exported && dst.backing->fgs_backing);
    else
        assert(!dst.backing);
    assert(dst.capture_index >= 0);

    v4l2r_surface_free_backing(&dst);
    cleanup_mock_context(&ctx);
}

/* Case 2: Genuine early-exported non-FGS surface (fgs_backing == false) is
 * still rejected in an MMAP context instead of silently freeing the client's
 * pre-exported backing. */
static void test_mmap_preserves_early_export_rejection(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface surf = {
        .id = 3,
        .width = 64,
        .height = 64,
        .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };

    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_MMAP, V4L2_PIX_FMT_NV12);

    VAStatus st = v4l2r_surface_alloc_backing(&drv, &surf);
    assert(st == VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);
    assert(!surf.backing->fgs_backing);
    surf.backing->exported = true;

    st = v4l2r_context_bind_surface(&ctx, &surf);
    assert(st != VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);

    v4l2r_surface_free_backing(&surf);
    cleanup_mock_context(&ctx);
}

/* Case 3: DMABUF decode context with mismatched pixelformat (e.g. AX12)
 * releases an unexported internal FGS backing (NV12) and allocates a
 * capture-matching backing. */
static void test_dmabuf_replaces_mismatched_fgs_backing(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface surf = {
        .id = 4,
        .width = 64,
        .height = 64,
        .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };

    next_created_index = 0;
    init_mock_driver(&drv);
    drv.decoders[0].pixelformats[0] = v4l2_fourcc('A', 'X', '1', '2');
    init_mock_context(&ctx, &drv, V4L2_MEMORY_DMABUF,
                      v4l2_fourcc('A', 'X', '1', '2'));

    VAStatus st = v4l2r_surface_alloc_scaler_backing(&drv, &surf,
                                                     V4L2_PIX_FMT_NV12,
                                                     64, 64, 64, 64 * 64 * 3 / 2);
    assert(st == VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);
    assert(surf.backing->fgs_backing);
    assert(!surf.backing->exported);

    st = v4l2r_context_bind_surface(&ctx, &surf);
    assert(st == VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);
    assert(!surf.backing->fgs_backing);
    assert(surf.backing->pixelformat == v4l2_fourcc('A', 'X', '1', '2'));
    assert(surf.capture_index >= 0);

    v4l2r_surface_free_backing(&surf);
    cleanup_mock_context(&ctx);
}

static void test_av1_linear_threshold(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_context *ctx;
    struct v4l2r_surface s = {
        .id = 4, .width = 1920, .height = 1080, .capture_index = -1,
        .usage_hint = VA_SURFACE_ATTRIB_USAGE_HINT_DECODER,
    };
    uint32_t cid;

    init_mock_driver(&drv);
    v4l2r_handles_init(&drv.contexts, V4L2R_ID_OFFSET_CONTEXT);
    drv.converter.has_av1_film_grain = true;
    snprintf(drv.converter.media_path, sizeof(drv.converter.media_path), "/dev/null");
    cid = v4l2r_handles_alloc(&drv.contexts, sizeof(*ctx));
    assert(cid != 0);
    ctx = v4l2r_handles_get(&drv, &drv.contexts, cid);
    assert(ctx != NULL);
    ctx->drv = &drv;
    ctx->profile = VAProfileAV1Profile0;
    ctx->is_avd = true;
    ctx->picture_width = 1920;
    ctx->picture_height = 1080;

    drv.converter.capture_pixelformats[0] = V4L2_PIX_FMT_NV12;
    drv.converter.capture_pixelformats[1] = AX12;
    drv.converter.nb_capture_pixelformats = 2;

    assert(v4l2r_av1_linear_export(&drv, &s));
    ctx->picture_width = s.width = 3840;
    ctx->picture_height = s.height = 2160;
    assert(v4l2r_av1_linear_export(&drv, &s));
    /* 32px-padded 4K (3840x2176) stays linear consistently across both gates. */
    ctx->picture_height = s.height = 2176;
    assert(v4l2r_av1_linear_export(&drv, &s));
    ctx->picture_height = s.height = 2160;
    ctx->picture_width = s.width = 4096;
    assert(!v4l2r_av1_linear_export(&drv, &s));
    ctx->picture_width = s.width = 7680;
    ctx->picture_height = s.height = 4320;
    assert(!v4l2r_av1_linear_export(&drv, &s));

    v4l2r_handles_free(&drv.contexts, cid);
    v4l2r_handles_destroy(&drv.contexts);
    pthread_mutex_destroy(&drv.mutex);
}

static void test_interchange_fgs_in_place(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_surface surf = {
        .id = 5, .width = 1920, .height = 1080, .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };
    struct v4l2r_surface_backing *b = calloc(1, sizeof(*b));
    /* AX12 1920x1080 and 1920x1088: 60x34 luma tiles, 60x34 chroma tiles. */
    const uint32_t ax12_1080_size = 0x1fe000 + 0x20000 + 0xff000 + 0x8000;

    assert(b);
    init_mock_driver(&drv);
    for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
        b->dmabuf_fd[i] = -1;
    b->dmabuf_fd[0] = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(b->dmabuf_fd[0] >= 0);
    b->pixelformat = AX12;
    b->width = 1920;
    b->height = 1088;
    b->pitch = 1920;
    b->nb_planes = 1;
    b->plane_size[0] = ax12_1080_size + 4096;
    b->exported = true;
    surf.backing = b;

    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, AX12, 1920, 1080,
                                              61440, ax12_1080_size) ==
           VA_STATUS_SUCCESS);
    assert(surf.backing == b && b->exported && !b->fgs_backing);

    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, V4L2_PIX_FMT_NV12,
                                              1920, 1080, 1920,
                                              1920 * 1080 * 3 / 2) ==
           VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
    assert(surf.backing == b);

    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, AX12, 1920, 1120,
                                              61440, 0) ==
           VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);

    b->plane_size[0] = ax12_1080_size - 128;
    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, AX12, 1920, 1080,
                                              61440, 0) ==
           VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
    b->plane_size[0] = ax12_1080_size;

    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, AX03, 1920, 1080,
                                              0, 0) ==
           VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);

    b->exported = false;
    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, AX12, 1920, 1080,
                                              61440, ax12_1080_size) ==
           VA_STATUS_SUCCESS);
    assert(surf.backing == b && b->fgs_backing);

    v4l2r_surface_free_backing(&surf);
    pthread_mutex_destroy(&drv.mutex);
}

#if HAVE_V4L2_PIX_FMT_P010
static void test_linear_probe_reuse_p010(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_surface surf = {
        .id = 6, .width = 1920, .height = 1088, .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };
    struct v4l2r_surface_backing *b = calloc(1, sizeof(*b));
    const uint32_t pitch = 1920 * 2;
    const uint32_t size = pitch * 1088 * 3 / 2;

    assert(b);
    init_mock_driver(&drv);
    for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
        b->dmabuf_fd[i] = -1;
    b->dmabuf_fd[0] = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(b->dmabuf_fd[0] >= 0);
    b->pixelformat = V4L2_PIX_FMT_P010;
    b->width = 1920;
    b->height = 1088;
    b->pitch = pitch;
    b->nb_planes = 1;
    b->plane_size[0] = size;
    b->exported = true;
    b->derive_probe = false;
    b->fgs_backing = false;
    surf.backing = b;

    /* Pre-exported non-FGS linear backing must stay protected. */
    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, V4L2_PIX_FMT_P010,
                                              1920, 1088, pitch, size) ==
           VA_STATUS_SUCCESS);
    assert(surf.backing == b && b->exported && !b->fgs_backing);

    /* Unexported derive_probe linear backing matching the scaler output must
     * be promoted to fgs_backing so later decode reuse can release it. */
    b->exported = false;
    b->derive_probe = true;
    assert(v4l2r_surface_alloc_scaler_backing(&drv, &surf, V4L2_PIX_FMT_P010,
                                              1920, 1088, pitch, size) ==
           VA_STATUS_SUCCESS);
    assert(surf.backing == b && b->fgs_backing && !b->derive_probe);

    v4l2r_surface_free_backing(&surf);
    pthread_mutex_destroy(&drv.mutex);
}
#endif


static struct v4l2r_surface_backing *import_nv12(unsigned int height,
                                                 uint32_t pixelformat,
                                                 uint8_t **map_out,
                                                 size_t *size_out)
{
    int fd = memfd_create("av1-import", MFD_CLOEXEC);
    assert(fd >= 0);
    size_t len = 64 * height * 3 / 2;
    assert(ftruncate(fd, (off_t)len) == 0);
    uint8_t *m = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    assert(m != MAP_FAILED);
    memset(m, 0xaa, len);
    *map_out = m;
    *size_out = len;

    struct v4l2r_surface_backing *b = calloc(1, sizeof(*b));
    assert(b != NULL);
    for (int i = 0; i < VIDEO_MAX_PLANES; i++)
        b->dmabuf_fd[i] = -1;
    b->dmabuf_fd[0] = fd;
    b->pixelformat = pixelformat;
    b->width = 64;
    b->height = height;
    b->pitch = 64;
    b->nb_planes = 1;
    b->plane_size[0] = len;
    b->imported = true;
    b->exported = true;
    b->plane_pitch[0] = 64;
    b->plane_pitch[1] = 64;
    b->plane_offset[1] = 64 * height;
    return b;
}

static void test_dmabuf_shadow_for_imported_layout(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface surf = {
        .id = 6, .width = 64, .height = 72, .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };
    struct v4l2r_frame_view view;
    uint8_t *client;
    size_t client_size;

    next_created_index = 0;
    mock_plane_len = 64 * 80 * 3 / 2;
    memfd_exports = true;
    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_DMABUF, V4L2_PIX_FMT_NV12);
    ctx.picture_height = 72;
    ctx.capture_format.fmt.pix_mp.height = 80;
    ctx.capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = mock_plane_len;
    ctx.output_format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    ctx.output_format.fmt.pix_mp.width = 64;
    ctx.output_format.fmt.pix_mp.height = 72;

    struct v4l2r_surface_backing *imported =
        import_nv12(72, V4L2_PIX_FMT_NV12, &client, &client_size);
    surf.backing = imported;

    assert(v4l2r_context_bind_surface(&ctx, &surf) == VA_STATUS_SUCCESS);
    assert(surf.capture_index >= 0);
    assert(surf.backing == imported);
    assert(surf.shadow && surf.shadow->height == 80);

    assert(v4l2r_surface_capture_view(&surf, true, &view) == VA_STATUS_SUCCESS);
    assert(view.map[0] == surf.shadow->map[0]);
    for (size_t i = 0; i < mock_plane_len; i++)
        ((uint8_t *)view.map[0])[i] = (uint8_t)(i * 13 + 7);

    assert(v4l2r_surface_copy_shadow(&surf) == VA_STATUS_SUCCESS);
    for (unsigned int y = 0; y < 72; y++)
        assert(memcmp(client + y * 64, (uint8_t *)view.map[0] + y * 64, 64) == 0);
    for (unsigned int y = 0; y < 36; y++)
        assert(memcmp(client + 64 * 72 + y * 64,
                      (uint8_t *)view.map[0] + 64 * 80 + y * 64, 64) == 0);

    munmap(client, client_size);
    v4l2r_surface_free_backing(&surf);
    assert(!surf.shadow && !surf.backing);
    cleanup_mock_context(&ctx);

    struct v4l2r_surface direct = {
        .id = 8, .width = 64, .height = 72, .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };
    next_created_index = 0;
    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_DMABUF, V4L2_PIX_FMT_NV12);
    ctx.capture_format.fmt.pix_mp.height = 80;
    ctx.capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = mock_plane_len;
    direct.backing = import_nv12(80, V4L2_PIX_FMT_NV12, &client, &client_size);
    direct.backing->height = 72;
    assert(v4l2r_context_bind_surface(&ctx, &direct) == VA_STATUS_SUCCESS);
    assert(direct.capture_index >= 0 && !direct.shadow);
    v4l2r_context_release_capture(&ctx, direct.capture_index);
    assert(v4l2r_surface_alloc_scaler_backing(&drv, &direct, V4L2_PIX_FMT_NV12,
                                              64, 80, 0, mock_plane_len) ==
           VA_STATUS_SUCCESS);
    direct.backing->plane_offset[1] = 64 * 72;
    assert(v4l2r_surface_alloc_scaler_backing(&drv, &direct, V4L2_PIX_FMT_NV12,
                                              64, 80, 0, mock_plane_len) ==
           VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
    munmap(client, client_size);
    v4l2r_surface_free_backing(&direct);
    cleanup_mock_context(&ctx);

    struct v4l2r_surface other = {
        .id = 7, .width = 64, .height = 72, .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };
    next_created_index = 0;
    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_DMABUF, V4L2_PIX_FMT_NV12);
    ctx.capture_format.fmt.pix_mp.height = 80;
    ctx.capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = mock_plane_len;
    other.backing = import_nv12(72, V4L2_PIX_FMT_P010, &client, &client_size);
    assert(v4l2r_context_bind_surface(&ctx, &other) != VA_STATUS_SUCCESS);
    assert(!other.shadow);
    munmap(client, client_size);
    v4l2r_surface_free_backing(&other);
    cleanup_mock_context(&ctx);

    mock_plane_len = 64 * 64 * 3 / 2;
    memfd_exports = false;
}

int main(void)
{
    struct rlimit core = { 0, 0 };
    assert(!setrlimit(RLIMIT_CORE, &core));

    test_mmap_reuse_fgs_surface(false, false);
    test_mmap_reuse_fgs_surface(true, false);
    test_mmap_reuse_fgs_surface(true, true);
    test_mmap_preserves_early_export_rejection();
    test_dmabuf_replaces_mismatched_fgs_backing();
    test_av1_linear_threshold();
    test_interchange_fgs_in_place();
    test_dmabuf_shadow_for_imported_layout();
#if HAVE_V4L2_PIX_FMT_P010
    test_linear_probe_reuse_p010();
#endif
    return 0;
}
