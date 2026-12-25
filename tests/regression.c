/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Exercise the real VA entrypoints with an in-memory V4L2 device. No hardware. */
#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/mman.h>
#include <unistd.h>
#include <linux/media.h>
#include <va/va_drmcommon.h>
#include "v4l2_request.h"

static struct v4l2r_driver drv;
static struct v4l2r_context ctx;
static struct VADriverContext va;
static struct v4l2r_surface *surface;
static VASurfaceID sid;
static int capture_available, capture_flags, poll_ready = 1, queued;
static int dequeue_errno = EAGAIN;
static int output_available, output_index, capture_index;
static short poll_extra;
/* A dma-buf the client holds, whether the kernel has a write fence on it, and
 * what happens while EndPicture sleeps until the client may read it. */
static struct VADriverVTable held_table;
static VAContextID held_context;
static int held_fd = -1, naps;
/* The format converter finishes a job as soon as someone dequeues it. */
static int converter_fd = -2;
static bool write_fence, refuse_streamoff;
static unsigned int output_stops, capture_stops, converter_dequeues;
static int (*on_nap)(struct pollfd *fd);
static unsigned char pixels[64 * 6];
static VAStatus failed_flush(struct v4l2r_context *context, struct v4l2r_surface *target)
{
    (void)context; (void)target;
    return VA_STATUS_ERROR_INVALID_BUFFER;
}

static VAStatus submit_target(struct v4l2r_context *context)
{
    static unsigned char bitstream[V4L2R_OUTPUT_BUFFERS][64];

    context->pic.output->addr = bitstream[context->pic.output->index];
    return v4l2r_decode(context, NULL, 0, true, true);
}

/* Slice-based: every slice is a request of its own. */
static VAStatus submit_slice(struct v4l2r_context *context, bool first, bool last)
{
    static unsigned char bitstream[V4L2R_OUTPUT_BUFFERS][64];

    if (!first)
        assert(v4l2r_picture_next_output(context) == VA_STATUS_SUCCESS);
    context->pic.output->addr = bitstream[context->pic.output->index];
    return v4l2r_decode(context, NULL, 0, first, last);
}

static VAStatus submit_two_slices(struct v4l2r_context *context)
{
    VAStatus status = submit_slice(context, true, false);

    return status == VA_STATUS_SUCCESS ? submit_slice(context, false, true) : status;
}

static VAStatus submit_last_slice(struct v4l2r_context *context)
{
    return submit_slice(context, false, true);
}

/* A codec that queues a frame with the next one, or when somebody needs it. */
static struct v4l2r_picture held_back;
static bool refuse_held_back;
static VAStatus hold_back(struct v4l2r_context *context)
{
    held_back = context->pic;
    return VA_STATUS_SUCCESS;
}

static VAStatus submit_held_back(struct v4l2r_context *context, struct v4l2r_surface *target)
{
    struct v4l2r_picture open = context->pic;
    VAStatus status = VA_STATUS_ERROR_INVALID_BUFFER;

    if (held_back.target != target)
        return VA_STATUS_SUCCESS;
    context->pic = held_back;
    held_back.target = NULL;
    if (!refuse_held_back)
        status = submit_target(context);
    context->pic = open;
    return status;
}

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    if (request == MEDIA_REQUEST_IOC_REINIT || request == MEDIA_REQUEST_IOC_QUEUE)
        return 0;
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);
    if (request == VIDIOC_STREAMOFF) {
        if (V4L2_TYPE_IS_OUTPUT(*(enum v4l2_buf_type *)arg))
            output_stops++;
        else
            capture_stops++;
        if (refuse_streamoff) {
            errno = EIO;
            return -1;
        }
        return 0;
    }
    if (request == VIDIOC_DQBUF) {
        struct v4l2_buffer *b = arg;
        if (fd == converter_fd) {
            converter_dequeues++;
            b->index = 0;
            return 0;
        }
        if (V4L2_TYPE_IS_OUTPUT(b->type) && output_available) {
            output_available = 0;
            b->index = output_index;
            return 0;
        }
        if (V4L2_TYPE_IS_OUTPUT(b->type) || !capture_available) {
            errno = dequeue_errno;
            return -1;
        }
        capture_available = 0;
        b->index = capture_index;
        b->flags = capture_flags;
        return 0;
    }
    if (request == VIDIOC_QBUF) {
        queued++;
        return 0;
    }
    fprintf(stderr, "unexpected ioctl %#lx\n", request);
    abort();
}

int __wrap_poll(struct pollfd *fds, nfds_t count, int timeout)
{
    /* A dma-buf is not readable while a write fence is pending on it. */
    if (write_fence && count == 1 && fds->fd == held_fd &&
        fds->events == POLLIN && !timeout)
        return 0;
    for (nfds_t i = 0; i < count; i++)
        fds[i].revents = poll_ready ? fds[i].events | poll_extra : 0;
    return poll_ready ? (int)count : 0;
}

/* Fortified glibc builds may call this instead of the public poll symbol. */
int __wrap___poll_chk(struct pollfd *fds, nfds_t count, int timeout, size_t size)
{
    assert(count <= size / sizeof(*fds));
    return __wrap_poll(fds, count, timeout);
}

int __wrap_ppoll(struct pollfd *fds, nfds_t count, const struct timespec *timeout,
                 const sigset_t *mask)
{
    assert(count == 1 && timeout && !mask);
    /* Other threads must be able to use the display meanwhile. */
    assert(!pthread_mutex_trylock(&drv.api_mutex));
    assert(!pthread_mutex_unlock(&drv.api_mutex));
    naps++;
    if (on_nap)
        return on_nap(fds);
    if (!poll_ready || refuse_streamoff) {
        assert(!nanosleep(timeout, NULL));
        return 0;
    }
    return __wrap_poll(fds, count, 1);
}

int __wrap___ppoll_chk(struct pollfd *fds, nfds_t count, const struct timespec *timeout,
                       const sigset_t *mask, size_t size)
{
    assert(count <= size / sizeof(*fds));
    return __wrap_ppoll(fds, count, timeout, mask);
}

static int nap_until_finished(struct pollfd *fd)
{
    capture_available = 1;
    fd->revents = POLLIN;
    return 1;
}

/* The queue fails right behind this frame, while the next one is queued. */
static int nap_until_queue_error(struct pollfd *fd)
{
    V4L2R_CONTEXT(&drv, held_context)->queued_capture |= 2;
    dequeue_errno = EIO;
    return nap_until_finished(fd);
}

static int nap_until_fenced(struct pollfd *fd)
{
    (void)fd;
    write_fence = true;
    return 0;
}

/* A signal is no reason to give up, a poll that cannot work is. */
static int nap_until_interrupted(struct pollfd *fd)
{
    if (naps > 1)
        return nap_until_finished(fd);
    errno = EINTR;
    return -1;
}

static int nap_until_refused(struct pollfd *fd)
{
    (void)fd;
    errno = ENOMEM;
    return -1;
}

/* Another thread's call takes the finished frame out of the queue. */
static int nap_until_taken(struct pollfd *fd)
{
    VASurfaceStatus status;

    (void)fd;
    capture_available = 1;
    assert(held_table.vaQuerySurfaceStatus(&va, sid, &status) == VA_STATUS_SUCCESS);
    assert(status == VASurfaceReady);
    return 0;
}

/* Another thread destroys an object, and creates one that gets the same ID. */
static void replace_surface(void)
{
    VASurfaceID id;

    assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, 3, 3,
                               &id, 1, NULL, 0) == VA_STATUS_SUCCESS);
    assert(id == sid);
    surface = V4L2R_SURFACE(&drv, sid);
}

/* The converter is busy with a frame of the new surface. */
static int nap_until_converting_another(struct pollfd *fd)
{
    struct v4l2r_context *c = V4L2R_CONTEXT(&drv, held_context);

    (void)fd;
    capture_available = 1;
    replace_surface();
    assert(!c->conv->busy);
    surface->ctx = c;
    surface->convert_pending = true;
    c->conv->jobs[0].surface = surface;
    c->conv->busy = 1;
    return 0;
}

static VAImage held_image;
static void create_image(void)
{
    VAImageFormat format = { .fourcc = VA_FOURCC_NV12 };

    assert(v4l2r_CreateImage(&va, &format, 3, 3, &held_image) == VA_STATUS_SUCCESS);
}

/* DestroyImage is independent of the display lock. Try to free the image
 * from the surface-ready callback after the transfer has looked it up. */
static unsigned int flushes;
static VAStatus destroy_during_transfer(struct v4l2r_context *context,
                                        struct v4l2r_surface *target)
{
    assert(context == &ctx && target == surface);
    if (++flushes > 1)
        assert(v4l2r_DestroyImage(&va, held_image.image_id) == VA_STATUS_ERROR_SURFACE_BUSY);
    return VA_STATUS_SUCCESS;
}

static void replace_image(void)
{
    const VAImageID id = held_image.image_id;

    assert(v4l2r_DestroyImage(&va, id) == VA_STATUS_SUCCESS);
    create_image();
    assert(held_image.image_id == id);
}

static int nap_until_surface_replaced(struct pollfd *fd)
{
    (void)fd;
    capture_available = 1;
    replace_surface();
    return 0;
}

static int nap_until_image_replaced(struct pollfd *fd)
{
    replace_image();
    return nap_until_finished(fd);
}

/* The thread that collects a queued encode ends it, and then replaces what the
 * waiting call named. */
static struct v4l2r_context *encoder;
static void (*on_encoded)(void);
int __wrap_pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex)
{
    assert(cond == &drv.enc_cond && mutex == &drv.api_mutex && encoder);
    encoder->enc->pending = encoder->enc->io_active = false;
    assert(!pthread_mutex_unlock(mutex));
    naps++;
    on_encoded();
    assert(!pthread_mutex_lock(mutex));
    return 0;
}

/* The calls that wait for a surface, those that wait for its decode first. */
enum { SYNC, EXPORT, DERIVE, GET, DECODE_WAITERS, QUERY = DECODE_WAITERS, PUT, WAITERS };
static VAStatus call_waiter(int which)
{
    VADRMPRIMESurfaceDescriptor desc;
    VASurfaceStatus status;
    VAImage derived;

    switch (which) {
    case SYNC:
        return held_table.vaSyncSurface(&va, sid);
    case EXPORT:
        return held_table.vaExportSurfaceHandle(&va, sid,
            VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2, 0, &desc);
    case DERIVE:
        return held_table.vaDeriveImage(&va, sid, &derived);
    case GET:
        return held_table.vaGetImage(&va, sid, 0, 0, 3, 3, held_image.image_id);
    case QUERY:
        return held_table.vaQuerySurfaceStatus(&va, sid, &status);
    case PUT:
        return held_table.vaPutImage(&va, sid, held_image.image_id, 0, 0, 3, 3, 0, 0, 3, 3);
    }
    abort();
}

static int nap_until_broken(struct pollfd *fd)
{
    fd->revents = poll_extra = POLLERR;
    return 1;
}

static int nap_until_destroyed(struct pollfd *fd)
{
    (void)fd;
    capture_available = 1;
    assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
    return 0;
}

/* A context decoding into a surface whose dma-buf the client already holds. */
static struct v4l2r_context *setup_client_held(void)
{
    static const struct v4l2r_codec codec = { .end_picture = submit_target };
    VADRMPRIMESurfaceDescriptor desc;
    struct v4l2r_context *c;

    v4l2r_lock_surface_api(&held_table);
    held_context = v4l2r_handles_alloc(&drv.contexts, sizeof(*c));
    c = V4L2R_CONTEXT(&drv, held_context);
    assert(c && !pthread_mutex_init(&c->mutex, NULL));
    c->id = held_context;
    c->drv = &drv;
    c->codec = &codec;
    c->streaming = true;
    c->video_fd = memfd_create("decoder", MFD_CLOEXEC);
    assert(c->video_fd >= 0);
    c->media_fd = -1;
    c->output_format = ctx.output_format;
    c->capture_format = ctx.capture_format;
    c->capture_memory = V4L2_MEMORY_DMABUF;
    c->nb_captures = 1;
    c->captures[0] = ctx.captures[0];
    c->captures[0].map[0] = NULL;
    for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
        c->output[i].index = i;
        c->output[i].request_fd = -1;
    }
    surface->ctx = c;

    surface->backing = calloc(1, sizeof(*surface->backing));
    assert(surface->backing);
    *surface->backing = (struct v4l2r_surface_backing) {
        .pixelformat = V4L2_PIX_FMT_NV12, .width = 4, .height = 4, .pitch = 64,
        .nb_planes = 1, .plane_size = { sizeof(pixels) },
    };
    for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
        surface->backing->dmabuf_fd[i] = -1;
    held_fd = memfd_create("frame", MFD_CLOEXEC);
    surface->backing->dmabuf_fd[0] = dup(held_fd);
    assert(held_fd >= 0 && surface->backing->dmabuf_fd[0] >= 0);
    c->captures[0].dmabuf_fd[0] = held_fd;

    assert(held_table.vaExportSurfaceHandle(&va, sid, VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
                                            0, &desc) == VA_STATUS_SUCCESS);
    assert(!close(desc.objects[0].fd));
    return c;
}

static struct v4l2r_convert *setup_converter(struct v4l2r_context *c)
{
    struct v4l2r_convert *conv = calloc(1, sizeof(*conv));

    assert(conv);
    conv->fd = converter_fd = memfd_create("converter", MFD_CLOEXEC);
    conv->output_format = conv->capture_format = c->capture_format;
    assert(conv->fd >= 0);
    return c->conv = conv;
}

static void decode_client_held(void)
{
    assert(held_table.vaBeginPicture(&va, held_context, sid) == VA_STATUS_SUCCESS);
    assert(held_table.vaEndPicture(&va, held_context) == VA_STATUS_SUCCESS);
}

static void setup(void)
{
    assert(!pthread_mutex_init(&drv.mutex, NULL));
    assert(!pthread_mutex_init(&drv.api_mutex, NULL));
    assert(!pthread_mutex_init(&ctx.mutex, NULL));
    assert(!v4l2r_handles_init(&drv.surfaces, V4L2R_ID_OFFSET_SURFACE));
    assert(!v4l2r_handles_init(&drv.images, V4L2R_ID_OFFSET_IMAGE));
    assert(!v4l2r_handles_init(&drv.buffers, V4L2R_ID_OFFSET_BUFFER));
    assert(!v4l2r_handles_init(&drv.contexts, V4L2R_ID_OFFSET_CONTEXT));
    va.pDriverData = &drv;
    assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, 3, 3,
                               &sid, 1, NULL, 0) == VA_STATUS_SUCCESS);
    surface = V4L2R_SURFACE(&drv, sid);
    surface->ctx = &ctx;
    surface->capture_index = 0;
    ctx.drv = &drv;
    ctx.video_fd = 100;
    ctx.streaming = true;
    ctx.nb_captures = 1;
    ctx.capture_memory = V4L2_MEMORY_MMAP;
    ctx.capture_format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    ctx.capture_format.fmt.pix_mp = (struct v4l2_pix_format_mplane) {
        .width = 4, .height = 4, .pixelformat = V4L2_PIX_FMT_NV12,
        .num_planes = 1, .plane_fmt = {{ .bytesperline = 64, .sizeimage = sizeof(pixels) }},
    };
    ctx.captures[0].surface = surface;
    ctx.captures[0].nb_planes = 1;
    ctx.captures[0].plane_size[0] = sizeof(pixels);
    ctx.captures[0].map[0] = pixels;
    for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
        ctx.captures[0].dmabuf_fd[i] = -1;
    ctx.captures[0].dmabuf_fd[0] = 101;
    ctx.output_format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    for (unsigned i = 0; i < sizeof(pixels); i++)
        pixels[i] = (unsigned char)i;
}

static void teardown(void)
{
    v4l2r_handles_destroy(&drv.surfaces);
    v4l2r_handles_destroy(&drv.images);
    v4l2r_handles_destroy(&drv.buffers);
    v4l2r_handles_destroy(&drv.contexts);
    pthread_mutex_destroy(&ctx.mutex);
    pthread_mutex_destroy(&drv.mutex);
    pthread_mutex_destroy(&drv.api_mutex);
}

int main(int argc, char **argv)
{
    struct rlimit core = {0, 0};
    assert(!setrlimit(RLIMIT_CORE, &core));
    assert(argc == 2);
    setup();
    if (!strcmp(argv[1], "decode-error") || !strcmp(argv[1], "export-error") ||
        !strcmp(argv[1], "submission-error")) {
        ctx.queued_capture = 1;
        ctx.submitted = 1;
        surface->status = VASurfaceRendering;
        capture_available = 1;
        capture_flags = V4L2_BUF_FLAG_ERROR;
        VAStatus expected = VA_STATUS_ERROR_DECODING_ERROR;
        if (!strcmp(argv[1], "submission-error")) {
            /* An earlier slice completes successfully after EndPicture
             * rejected the incomplete picture. It must remain failed. */
            capture_flags = 0;
            surface->decode_status = expected = VA_STATUS_ERROR_INVALID_BUFFER;
        }
        if (strcmp(argv[1], "export-error")) {
            assert(v4l2r_SyncSurface(&va, sid) == expected);
            assert(v4l2r_SyncSurface(&va, sid) == expected);
            assert(ctx.completed == 1 && ctx.queued_capture == 0);
            /* Failed pictures still complete and their buffer can be reused. */
            assert(v4l2r_context_bind_surface(&ctx, surface) == VA_STATUS_SUCCESS);
            unsigned char bitstream[64] = {0};
            ctx.output[0].addr = bitstream;
            ctx.pic.output = &ctx.output[0];
            ctx.pic.target = surface;
            assert(v4l2r_decode(&ctx, NULL, 0, true, true) == VA_STATUS_SUCCESS);
            capture_available = 1;
            capture_flags = 0;
            assert(v4l2r_SyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        } else {
            VADRMPRIMESurfaceDescriptor desc;
            assert(v4l2r_ExportSurfaceHandle(&va, sid,
                VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2, 0, &desc) ==
                VA_STATUS_ERROR_DECODING_ERROR);
        }
    } else if (!strcmp(argv[1], "reuse-timeout") || !strcmp(argv[1], "reader-timeout") ||
               !strcmp(argv[1], "refwait-timeout")) {
        poll_ready = 0;
        if (!strcmp(argv[1], "reuse-timeout"))
            ctx.queued_capture = 1;
        if (!strcmp(argv[1], "refwait-timeout")) {
            ctx.queued_capture = 2;
            ctx.captures[0].last_ref_seq = 1;
        }
        assert(v4l2r_context_bind_surface(&ctx, surface) != VA_STATUS_SUCCESS);
        assert(queued == 0);
    } else if (!strcmp(argv[1], "export-timeout")) {
        poll_ready = 0;
        ctx.queued_capture = 1;
        VADRMPRIMESurfaceDescriptor desc;
        assert(v4l2r_ExportSurfaceHandle(&va, sid,
            VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2, 0, &desc) == VA_STATUS_ERROR_OPERATION_FAILED);
    } else if (!strcmp(argv[1], "flush-error")) {
        struct v4l2r_codec codec = { .flush = failed_flush };
        ctx.codec = &codec;
        assert(v4l2r_SyncSurface(&va, sid) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(argv[1], "image-dimensions")) {
        VAImage image;
        VAImageFormat format = { .fourcc = VA_FOURCC_NV12 };
        assert(v4l2r_CreateImage(&va, &format, -1, 3, &image) == VA_STATUS_ERROR_INVALID_PARAMETER);
        assert(v4l2r_CreateImage(&va, &format, 0, 3, &image) == VA_STATUS_ERROR_INVALID_PARAMETER);
        assert(v4l2r_CreateImage(&va, &format, INT_MAX, INT_MAX, &image) == VA_STATUS_ERROR_INVALID_PARAMETER);
    } else if (!strcmp(argv[1], "odd-image-copy")) {
        VAImage image;
        VAImageFormat format = { .fourcc = VA_FOURCC_NV12 };
        assert(v4l2r_CreateImage(&va, &format, 3, 3, &image) == VA_STATUS_SUCCESS);
        struct v4l2r_buffer *b = V4L2R_BUFFER(&drv, image.buf);
        memset(b->data, 0, image.data_size);
        assert(v4l2r_GetImage(&va, sid, 0, 0, 3, 3, image.image_id) == VA_STATUS_SUCCESS);
        /* Odd widths still need both components of the last chroma pair. */
        assert(!memcmp((char *)b->data + image.offsets[1], pixels + 64 * 4, 4));
        assert(v4l2r_DestroyImage(&va, image.image_id) == VA_STATUS_SUCCESS);
#if HAVE_V4L2_PIX_FMT_P010
    } else if (!strcmp(argv[1], "image-bounds")) {
        VAImage image;
        VAImageFormat format = { .fourcc = VA_FOURCC_P010 };
        ctx.capture_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_P010;
        assert(v4l2r_CreateImage(&va, &format, 3, 3, &image) == VA_STATUS_SUCCESS);
        struct v4l2r_buffer *b = V4L2R_BUFFER(&drv, image.buf);
        memset(b->data, 0, image.data_size);
        assert(v4l2r_GetImage(&va, sid, 0, 0, 3, 3, image.image_id) == VA_STATUS_SUCCESS);
        assert(!memcmp((char *)b->data + image.offsets[1], pixels + 64 * 4, 8));
        ctx.captures[0].plane_size[0] = 64 * 4 + 1;
        assert(v4l2r_GetImage(&va, sid, 0, 0, 3, 3, image.image_id) != VA_STATUS_SUCCESS);
        assert(v4l2r_PutImage(&va, sid, image.image_id, 0, 0, 3, 3, 0, 0, 3, 3) != VA_STATUS_SUCCESS);
        ctx.captures[0].plane_size[0] = sizeof(pixels);
        b->element_size = 1;
        assert(v4l2r_GetImage(&va, sid, 0, 0, 3, 3, image.image_id) != VA_STATUS_SUCCESS);
        assert(v4l2r_DestroyImage(&va, image.image_id) == VA_STATUS_SUCCESS);
#endif
    } else if (!strcmp(argv[1], "buffer-zero")) {
        VABufferID id;
        assert(v4l2r_CreateBuffer(&va, VA_INVALID_ID, VAImageBufferType, 16, 1, NULL, &id) == VA_STATUS_SUCCESS);
        assert(v4l2r_BufferSetNumElements(&va, id, 0) == VA_STATUS_ERROR_INVALID_PARAMETER);
        assert(v4l2r_DestroyBuffer(&va, id) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "output-grown")) {
        output_available = 1;
        output_index = 9;
        ctx.output[0].index = output_index;
        ctx.queued_output = 1u << output_index;
        poll_ready = 0;
        assert(v4l2r_picture_begin(&ctx, surface) == VA_STATUS_SUCCESS);
        assert(ctx.queued_output == 0);
    } else if (!strcmp(argv[1], "request-timeout")) {
        ctx.queued_request = 1;
        poll_ready = 0;
        ctx.captures[0].dmabuf_fd[0] = -1;
        ctx.pic.output = &ctx.output[0];
        ctx.pic.target = surface;
        assert(v4l2r_decode(&ctx, NULL, 0, true, true) != VA_STATUS_SUCCESS);
        assert(queued == 0 && ctx.queued_request == 1);
    } else if (!strcmp(argv[1], "invalid-poll")) {
        poll_extra = POLLNVAL;
        ctx.queued_capture = 1;
        assert(v4l2r_SyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(v4l2r_wait_completed(&ctx, 1) == VA_STATUS_ERROR_OPERATION_FAILED);
        ctx.queued_capture = 0;
        ctx.queued_output = 1;
        assert(v4l2r_picture_begin(&ctx, surface) == VA_STATUS_ERROR_OPERATION_FAILED);
        ctx.queued_output = 0;
        ctx.queued_request = 1;
        ctx.captures[0].dmabuf_fd[0] = -1;
        ctx.pic.output = &ctx.output[0];
        ctx.pic.target = surface;
        assert(v4l2r_decode(&ctx, NULL, 0, true, true) != VA_STATUS_SUCCESS);
        assert(queued == 0 && ctx.queued_request == 1);
    } else if (!strcmp(argv[1], "bitstream-overflow")) {
        ctx.pic.output = &ctx.output[0];
        assert(v4l2r_append_output(&ctx, pixels, SIZE_MAX) == VA_STATUS_ERROR_INVALID_BUFFER);
        ctx.output[0].bytesused = UINT32_MAX - 1;
        assert(v4l2r_append_output(&ctx, pixels, 1) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(argv[1], "derive-bounds")) {
        VAImage image;
        ctx.captures[0].plane_size[0] = 1;
        assert(v4l2r_DeriveImage(&va, sid, &image) == VA_STATUS_ERROR_OPERATION_FAILED);
    } else if (!strcmp(argv[1], "context-lifetime") ||
               !strcmp(argv[1], "context-error") || !strcmp(argv[1], "context-timeout")) {
        struct VADriverVTable table = {0};
        v4l2r_lock_surface_api(&table);
        VAContextID cid = v4l2r_handles_alloc(&drv.contexts, sizeof(ctx));
        struct v4l2r_context *life = V4L2R_CONTEXT(&drv, cid);
        assert(life);
        assert(!pthread_mutex_init(&life->mutex, NULL));
        life->drv = &drv;
        life->streaming = true;
        life->video_fd = -1;
        life->media_fd = -1;
        life->capture_format = ctx.capture_format;
        life->capture_memory = V4L2_MEMORY_MMAP;
        life->nb_captures = 1;
        life->captures[0] = ctx.captures[0];
        for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++)
            life->output[i].request_fd = -1;
        int fd = memfd_create("frame", MFD_CLOEXEC);
        assert(fd >= 0 && !ftruncate(fd, sizeof(pixels)));
        void *mapping = mmap(NULL, sizeof(pixels), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        assert(mapping != MAP_FAILED);
        memcpy(mapping, pixels, sizeof(pixels));
        life->captures[0].dmabuf_fd[0] = fd;
        life->captures[0].map[0] = mapping;
        surface->ctx = life;
        VAImage derived, copied;
        VAImageFormat format = { .fourcc = VA_FOURCC_NV12 };
        assert(table.vaDeriveImage(&va, sid, &derived) == VA_STATUS_SUCCESS);
        life->queued_capture = 1;
        life->submitted = 1;
        surface->status = VASurfaceRendering;
        capture_available = 1;
        VAStatus expected = VA_STATUS_SUCCESS;
        if (!strcmp(argv[1], "context-error")) {
            capture_flags = V4L2_BUF_FLAG_ERROR;
            expected = VA_STATUS_ERROR_DECODING_ERROR;
        } else if (!strcmp(argv[1], "context-timeout")) {
            capture_available = poll_ready = 0;
            expected = VA_STATUS_ERROR_OPERATION_FAILED;
        }
        assert(table.vaDestroyContext(&va, cid) == VA_STATUS_SUCCESS);
        assert(!surface->ctx && surface->backing);
        for (unsigned int i = 1; i < VIDEO_MAX_PLANES; i++)
            assert(surface->backing->dmabuf_fd[i] == -1);
        assert(surface->status == VASurfaceReady);
        assert(table.vaSyncSurface(&va, sid) == expected);
        assert(v4l2r_CreateImage(&va, &format, 3, 3, &copied) == VA_STATUS_SUCCESS);
        assert(table.vaGetImage(&va, sid, 0, 0, 3, 3, copied.image_id) == expected);
        void *map;
        assert(v4l2r_MapBuffer(&va, derived.buf, &map) == VA_STATUS_SUCCESS);
        assert(!memcmp(map, pixels, 3));
        assert(v4l2r_DestroyImage(&va, derived.image_id) == VA_STATUS_SUCCESS);
        assert(v4l2r_DestroyImage(&va, copied.image_id) == VA_STATUS_SUCCESS);
        assert(table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "dmabuf-endpicture-sync") ||
               !strcmp(argv[1], "mmap-endpicture-sync")) {
        struct VADriverVTable table = {0};
        struct v4l2r_codec codec = { .end_picture = submit_target };
        VAContextID cid = v4l2r_handles_alloc(&drv.contexts, sizeof(ctx));
        struct v4l2r_context *c = V4L2R_CONTEXT(&drv, cid);
        VASurfaceID second_id;
        VASurfaceStatus status;

        v4l2r_lock_surface_api(&table);
        assert(c);
        assert(!pthread_mutex_init(&c->mutex, NULL));
        c->id = cid;
        c->drv = &drv;
        c->codec = &codec;
        c->streaming = true;
        c->video_fd = ctx.video_fd;
        c->output_format = ctx.output_format;
        c->capture_format = ctx.capture_format;
        c->captures[0] = ctx.captures[0];
        c->capture_memory = !strcmp(argv[1], "dmabuf-endpicture-sync") ?
                            V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
        for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
            c->output[i].index = i;
            c->output[i].request_fd = 103 + i;
        }
        surface->ctx = c;

        assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, 3, 3,
                                   &second_id, 1, NULL, 0) == VA_STATUS_SUCCESS);
        struct v4l2r_surface *second = V4L2R_SURFACE(&drv, second_id);
        assert(second);
        second->ctx = c;
        second->capture_index = 1;
        c->nb_captures = 2;
        c->captures[1] = c->captures[0];
        c->captures[1].surface = second;
        c->captures[1].dmabuf_fd[0] = 102;

        /* Submit another surface before the first CAPTURE is readable. */
        assert(table.vaBeginPicture(&va, cid, sid) == VA_STATUS_SUCCESS);
        assert(table.vaEndPicture(&va, cid) == VA_STATUS_SUCCESS);
        assert(table.vaQuerySurfaceStatus(&va, sid, &status) == VA_STATUS_SUCCESS);
        assert(status == VASurfaceRendering);
        assert(table.vaBeginPicture(&va, cid, second_id) == VA_STATUS_SUCCESS);
        assert(table.vaEndPicture(&va, cid) == VA_STATUS_SUCCESS);
        assert(c->queued_capture == 3 && !c->failed);

        /* The client synchronizes each target before reading. */
        capture_available = 1;
        assert(table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(surface->status == VASurfaceReady && c->queued_capture == 2);
        assert(second->status == VASurfaceRendering);
        capture_index = 1;
        capture_available = 1;
        capture_flags = V4L2_BUF_FLAG_ERROR;
        assert(table.vaSyncSurface(&va, second_id) == VA_STATUS_ERROR_DECODING_ERROR);
        assert(!c->failed && c->queued_capture == 0);
        assert(table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);

        /* A timeout is reported by the reader, after a successful submit. */
        assert(table.vaBeginPicture(&va, cid, sid) == VA_STATUS_SUCCESS);
        assert(table.vaEndPicture(&va, cid) == VA_STATUS_SUCCESS);
        assert(!c->in_picture && !c->failed && c->queued_capture == 1);
        poll_ready = 0;
        assert(table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(c->failed && surface->decode_status == VA_STATUS_ERROR_OPERATION_FAILED);
        pthread_mutex_destroy(&c->mutex);
    } else if (!strcmp(argv[1], "client-held-finish")) {
        /* No kernel fence: the frame is finished when EndPicture returns. */
        struct v4l2r_context *c = setup_client_held();
        on_nap = nap_until_finished;
        decode_client_held();
        assert(naps == 1 && !c->queued_capture && surface->status == VASurfaceReady);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);

        /* EndPicture still reports the submission, vaSyncSurface the decode.
         * The client also holds what it imported... */
        surface->backing->exported = false;
        surface->backing->imported = true;
        capture_flags = V4L2_BUF_FLAG_ERROR;
        decode_client_held();
        assert(naps == 2 && !c->queued_capture && !c->failed);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_DECODING_ERROR);
        /* ...but not what never left the driver: do not wait for that. */
        surface->backing->imported = false;
        capture_flags = 0;
        decode_client_held();
        assert(naps == 2 && c->queued_capture == 1);
        surface->backing->exported = true;
        capture_available = 1;
        on_nap = nap_until_broken;
        decode_client_held();
        assert(naps == 3 && c->failed);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-error") ||
               !strcmp(argv[1], "sync-unlocked-error")) {
        /* The frame is finished, but the wait for it met an error: report it. */
        struct v4l2r_context *c = setup_client_held();
        surface->backing->exported = strcmp(argv[1], "sync-unlocked-error") != 0;
        on_nap = nap_until_queue_error;
        decode_client_held();
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(naps == 1 && c->failed && !c->queued_capture && c->completed == 1);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-fence")) {
        /* The kernel fences the dma-buf shortly after the submission. */
        struct v4l2r_context *c = setup_client_held();
        on_nap = nap_until_fenced;
        decode_client_held();
        assert(naps == 1 && c->queued_capture == 1);
        assert(surface->status == VASurfaceRendering);
        /* It is for the client's GPU. vaSyncSurface waits for the frame. */
        on_nap = nap_until_finished;
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(naps == 2 && !c->queued_capture);

        /* It is already there: do not sleep, and leave the decode running. */
        decode_client_held();
        assert(naps == 2 && c->queued_capture == 1);
        capture_available = 1;
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-slices")) {
        /* The first slice's fence says nothing about the last one. */
        static const struct v4l2r_codec slices = { .end_picture = submit_two_slices };
        struct v4l2r_context *c = setup_client_held();
        const struct v4l2r_codec *frames = c->codec;
#if HAVE_V4L2_M2M_HOLD_CAPTURE_BUF
        c->output_capabilities = V4L2_BUF_CAP_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
#endif
        c->codec = &slices;
        write_fence = true;
        on_nap = nap_until_finished;
        decode_client_held();
        assert(naps == 1 && !c->queued_capture && surface->status == VASurfaceReady);
        /* That of a picture in one request covers all of it. */
        c->codec = frames;
        decode_client_held();
        assert(naps == 1 && c->queued_capture == 1);
        capture_available = 1;
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-capture")) {
        /* The client decodes first, and exports the CAPTURE buffer itself. */
        VADRMPRIMESurfaceDescriptor desc;
        struct v4l2r_context *c = setup_client_held();
        v4l2r_surface_free_backing(surface);
        c->capture_memory = V4L2_MEMORY_MMAP;
        decode_client_held();
        assert(!naps && c->queued_capture == 1);
        capture_available = 1;
        assert(held_table.vaExportSurfaceHandle(&va, sid,
            VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2, 0, &desc) == VA_STATUS_SUCCESS);
        assert(!close(desc.objects[0].fd));
        assert(!surface->backing && surface->capture_index == 0);
        on_nap = nap_until_finished;
        decode_client_held();
        assert(naps == 1 && !c->queued_capture);
        /* The memory stays with the surface, and so does the client's hold. */
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(surface->backing && surface->backing->exported && !surface->capture_exported);
        assert(v4l2r_surface_client_held(&drv, surface));
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-poll-error")) {
        char *log = NULL;
        size_t size;
        FILE *sink = open_memstream(&log, &size);
        struct v4l2r_context *c = setup_client_held();
        assert(sink);
        v4l2r_diag_configure(&(struct v4l2r_diag_options) {
            .mode = V4L2R_DIAG_MODE_JSON, .sink = sink });
        on_nap = nap_until_interrupted;
        decode_client_held();
        assert(naps == 2 && !c->failed && !c->queued_capture);
        on_nap = nap_until_refused;
        decode_client_held();
        assert(naps == 3 && c->failed);
        assert(output_stops == 1 && capture_stops == 1 && !c->queued_capture);
        assert(c->completed == 1 && surface->status == VASurfaceReady);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(!fflush(sink) && strstr(log, "ENOMEM") && !strstr(log, "ETIMEDOUT"));
        v4l2r_diag_configure(NULL);
        assert(!fclose(sink));
        free(log);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-timeout")) {
        struct v4l2r_context *c = setup_client_held();
        int decoder = c->video_fd;
        c->output[1].request_fd = dup(decoder);
        assert(c->output[1].request_fd >= 0);
        c->output[1].size = sizeof(pixels);
        c->output[1].addr = mmap(NULL, sizeof(pixels), PROT_READ, MAP_SHARED, decoder, 0);
        assert(c->output[1].addr != MAP_FAILED);
        refuse_streamoff = true;
        decode_client_held();
        assert(!c->output[1].addr && c->output[1].request_fd == -1);
        assert(naps && c->failed && !c->queued_capture && !c->completed);
        assert(output_stops == 1 && capture_stops == 1 && c->video_fd == -1);
        assert(fcntl(decoder, F_GETFD) < 0 && errno == EBADF);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "convert-destroy")) {
        /* The converter is still writing the frame when the queue fails. It
         * must be done with the surface before that is freed. */
        struct v4l2r_context *c = setup_client_held();
        struct v4l2r_convert *conv = setup_converter(c);
        surface->backing->exported = false;
        decode_client_held();
        c->queued_capture |= 2;
        capture_available = 1;
        dequeue_errno = EIO;
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
        assert(c->failed && conv->next_slot == 1 && !conv->busy);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-convert")) {
        /* The same before EndPicture hands the frame to the client. The error
         * of the decode stays. */
        struct v4l2r_context *c = setup_client_held();
        struct v4l2r_convert *conv = setup_converter(c);
        on_nap = nap_until_queue_error;
        decode_client_held();
        assert(naps == 1 && c->failed && conv->next_slot == 1);
        assert(!conv->busy && !conv->failed && !surface->convert_pending);
        assert(converter_dequeues == 2 && !conv->jobs[0].surface);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_OPERATION_FAILED);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-replaced")) {
        /* Do not wait for the new surface that has the ID of the old one. */
        struct v4l2r_context *c = setup_client_held();
        struct v4l2r_convert *conv = setup_converter(c);
        on_nap = nap_until_converting_another;
        decode_client_held();
        assert(naps == 1 && !c->failed);
        assert(conv->busy == 1 && surface->convert_pending);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "client-held-destroy")) {
        /* Another thread destroys the context while EndPicture sleeps. */
        setup_client_held();
        on_nap = nap_until_destroyed;
        decode_client_held();
        assert(naps == 1 && !surface->ctx);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "sync-unlocked")) {
        /* Whoever waits for a frame leaves the display to the other threads. */
        struct v4l2r_context *c = setup_client_held();
        surface->backing->exported = false;
        on_nap = nap_until_finished;
        decode_client_held();
        assert(!naps && c->queued_capture == 1);
        /* A frame queued later does not prolong the wait. */
        c->queued_capture |= 2;
        c->submitted++;
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(naps == 1 && c->queued_capture == 2);
        on_nap = nap_until_taken;
        decode_client_held();
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(naps == 2 && c->queued_capture == 2);
        c->queued_capture = 0;
        on_nap = nap_until_destroyed;
        decode_client_held();
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(naps == 3 && !surface->ctx);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "sync-open-picture")) {
        /* Only the client can finish an open picture: do not wait for it. */
        static const struct v4l2r_codec slices = { .end_picture = submit_last_slice };
        struct v4l2r_context *c = setup_client_held();
#if HAVE_V4L2_M2M_HOLD_CAPTURE_BUF
        c->output_capabilities = V4L2_BUF_CAP_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
#endif
        c->codec = &slices;
        create_image();
        assert(held_table.vaBeginPicture(&va, held_context, sid) == VA_STATUS_SUCCESS);
        assert(submit_slice(c, true, false) == VA_STATUS_SUCCESS && c->queued_capture == 1);
        for (int i = 0; i < DECODE_WAITERS; i++)
            assert(call_waiter(i) == VA_STATUS_ERROR_SURFACE_BUSY);
        /* The same for the surface that gets the film grain. */
        c->pic.display_target = surface;
        c->pic.target = NULL;
        assert(call_waiter(SYNC) == VA_STATUS_ERROR_SURFACE_BUSY);
        c->pic.target = surface;
        c->pic.display_target = NULL;
        assert(!naps && !c->failed);
        on_nap = nap_until_finished;
        assert(held_table.vaEndPicture(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(naps == 1 && !c->queued_capture);
        assert(v4l2r_DestroyImage(&va, held_image.image_id) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "sync-held-back")) {
        /* A frame the codec holds back is submitted first, then waited for
         * without the display lock like any other. */
        static const struct v4l2r_codec codec = {
            .end_picture = hold_back, .flush = submit_held_back };
        struct v4l2r_context *c = setup_client_held();
        c->codec = &codec;
        on_nap = nap_until_finished;
        decode_client_held();
        assert(!naps && !c->queued_capture && held_back.target == surface);
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_SUCCESS);
        assert(naps == 1 && c->completed == 1 && !c->queued_capture);
        /* The codec reports a failed submission once. Do not lose it. */
        refuse_held_back = true;
        decode_client_held();
        assert(held_table.vaSyncSurface(&va, sid) == VA_STATUS_ERROR_INVALID_BUFFER);
        assert(naps == 1);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "image-transfer")) {
        static const struct v4l2r_codec codec = { .flush = destroy_during_transfer };
        ctx.codec = &codec;
        v4l2r_lock_surface_api(&held_table);
        create_image();
        assert(call_waiter(GET) == VA_STATUS_SUCCESS);
        assert(call_waiter(PUT) == VA_STATUS_SUCCESS);
        assert(flushes == 3);
        assert(v4l2r_DestroyImage(&va, held_image.image_id) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "sync-replaced")) {
        struct v4l2r_context *c = setup_client_held();
        v4l2r_surface_free_backing(surface);
        c->capture_memory = V4L2_MEMORY_MMAP;
        create_image();
        for (int i = 0; i < DECODE_WAITERS; i++) {
            on_nap = NULL;
            c->queued_output = 0; /* The device has read the bitstream. */
            decode_client_held();
            assert(naps == i && c->queued_capture == 1);
            on_nap = nap_until_surface_replaced;
            assert(call_waiter(i) == VA_STATUS_ERROR_INVALID_SURFACE);
            assert(naps == i + 1 && !surface->ctx && !surface->image_refs);
        }
        c->queued_output = 0;
        decode_client_held();
        on_nap = nap_until_image_replaced;
        assert(call_waiter(GET) == VA_STATUS_ERROR_INVALID_IMAGE);
        assert(naps == DECODE_WAITERS + 1 && !c->failed);
        assert(v4l2r_DestroyImage(&va, held_image.image_id) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroyContext(&va, held_context) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else if (!strcmp(argv[1], "encode-replaced")) {
        VAContextID id = v4l2r_handles_alloc(&drv.contexts, sizeof(*encoder));
        encoder = V4L2R_CONTEXT(&drv, id);
        assert(encoder && (encoder->enc = calloc(1, sizeof(*encoder->enc))));
        v4l2r_lock_surface_api(&held_table);
        surface->ctx = NULL;
        surface->capture_index = -1;
        create_image();
        for (int i = 0; i < WAITERS; i++) {
            encoder->enc->pending = encoder->enc->io_active = true;
            encoder->enc->pending_src_id = sid;
            on_encoded = replace_surface;
            assert(call_waiter(i) == VA_STATUS_ERROR_INVALID_SURFACE);
            assert(naps == i + 1 && !surface->backing && !surface->image_refs);
        }
        on_encoded = replace_image;
        for (int i = 0; i < 2; i++) {
            encoder->enc->pending = encoder->enc->io_active = true;
            assert(call_waiter(i ? PUT : GET) == VA_STATUS_ERROR_INVALID_IMAGE);
        }
        assert(naps == WAITERS + 2 && !surface->backing);
        free(encoder->enc);
        encoder->enc = NULL;
        assert(v4l2r_DestroyImage(&va, held_image.image_id) == VA_STATUS_SUCCESS);
        assert(held_table.vaDestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    } else {
        abort();
    }
    teardown();
    return 0;
}
