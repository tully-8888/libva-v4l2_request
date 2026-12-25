/*
 * Format converter chain: decoder-only CAPTURE formats (the packed 10-bit
 * NV15 produced by Rockchip decoders) are converted to NV12 with a plain
 * V4L2 mem2mem device (the Rockchip RGA), fully in hardware.
 *
 * The decoder's CAPTURE buffer is imported into the converter's OUTPUT
 * queue and the surface's standalone NV12 backing into its CAPTURE queue,
 * both as dma-bufs, so no pixel ever passes through the CPU. Conversions
 * are kicked as soon as a decode finishes (from the CAPTURE dequeue path)
 * and overlap subsequent decodes; readers wait for the result through
 * v4l2r_surface_ready().
 *
 * The same converter also backs the VAEntrypointVideoProc implementation
 * at the end of this file: surface-to-surface blits with rotation,
 * mirroring and scaling (VAProcPipelineParameterBuffer). When the source
 * surface sits behind a conversion chain, the blit reads the raw decoder
 * output directly, folding the 10-to-8-bit downconversion and the rotation
 * into a single pass.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/dma-buf.h>
#include <linux/media.h>
#include <linux/videodev2.h>
#include <linux/v4l2-controls.h>

#include <drm_fourcc.h>
#include "v4l2_request.h"

#define V4L2R_CONVERT_TIMEOUT_MS 2000

/* Dimension limits of the converter's crop/compose rectangles (the mainline
 * Rockchip RGA driver rejects anything smaller than 34 pixels and frames
 * larger than 8192). */
#define V4L2R_VPP_MIN_DIM 34
#define V4L2R_VPP_MAX_DIM 8192

VAStatus v4l2r_convert_setup(struct v4l2r_context *ctx)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_convert *conv;
	struct v4l2_requestbuffers reqbufs;
	enum v4l2_buf_type type;
	uint32_t src_pixelformat = v4l2r_format_pixelformat(&ctx->capture_format);
	uint32_t width = v4l2r_format_width(&ctx->capture_format);
	uint32_t height = v4l2r_format_height(&ctx->capture_format);

	if (!v4l2r_converter_supports(drv, src_pixelformat))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	/* Importing into the converter needs a single memory plane. */
	if (v4l2r_format_num_planes(&ctx->capture_format) != 1)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	conv = calloc(1, sizeof(*conv));
	if (!conv)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	conv->fd = open(drv->converter.video_path, O_RDWR | O_NONBLOCK);
	if (conv->fd < 0)
		goto fail;

	/* Source side mirrors the decoder's CAPTURE format exactly; both
	 * drivers derive the layout with v4l2_fill_pixfmt_mp(), so matching
	 * pixelformat and size means matching strides and offsets. */
	conv->output_format = (struct v4l2_format) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
	};
	conv->output_format.fmt.pix_mp.pixelformat = src_pixelformat;
	conv->output_format.fmt.pix_mp.width = width;
	conv->output_format.fmt.pix_mp.height = height;
	conv->output_format.fmt.pix_mp.num_planes = 1;
	if (ioctl(conv->fd, VIDIOC_S_FMT, &conv->output_format) < 0)
		goto fail;

	if (conv->output_format.fmt.pix_mp.pixelformat != src_pixelformat ||
	    conv->output_format.fmt.pix_mp.width != width ||
	    conv->output_format.fmt.pix_mp.height != height ||
	    v4l2r_format_bytesperline(&conv->output_format) !=
	    v4l2r_format_bytesperline(&ctx->capture_format)) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_UNSUPPORTED,
			   "converter-setup", 0,
			   "converter source layout mismatch for %.4s %ux%u",
			   (const char *)&src_pixelformat, width, height);
		goto fail;
	}

	conv->capture_format = (struct v4l2_format) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
	};
	conv->capture_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	conv->capture_format.fmt.pix_mp.width = width;
	conv->capture_format.fmt.pix_mp.height = height;
	conv->capture_format.fmt.pix_mp.num_planes = 1;
	if (ioctl(conv->fd, VIDIOC_S_FMT, &conv->capture_format) < 0)
		goto fail;

	if (conv->capture_format.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12 ||
	    conv->capture_format.fmt.pix_mp.width != width ||
	    conv->capture_format.fmt.pix_mp.height != height ||
	    conv->capture_format.fmt.pix_mp.num_planes != 1) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_UNSUPPORTED,
			   "converter-setup", 0,
			   "converter cannot produce NV12 at %ux%u", width, height);
		goto fail;
	}

	reqbufs = (struct v4l2_requestbuffers) {
		.count = V4L2R_CONVERT_SLOTS,
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(conv->fd, VIDIOC_REQBUFS, &reqbufs) < 0 ||
	    reqbufs.count < V4L2R_CONVERT_SLOTS)
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = V4L2R_CONVERT_SLOTS,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(conv->fd, VIDIOC_REQBUFS, &reqbufs) < 0 ||
	    reqbufs.count < V4L2R_CONVERT_SLOTS)
		goto fail;

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (ioctl(conv->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (ioctl(conv->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;

	for (unsigned int i = 0; i < V4L2R_CONVERT_SLOTS; i++)
		conv->jobs[i].capture_index = -1;

	ctx->conv = conv;

	v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO, "converter-setup", 0,
		   "converting %.4s to NV12 via %s [%s]",
		   (const char *)&src_pixelformat, drv->converter.video_path,
		   drv->converter.card);

	return VA_STATUS_SUCCESS;

fail:
	if (conv->fd >= 0)
		close(conv->fd);
	free(conv);
	return VA_STATUS_ERROR_OPERATION_FAILED;
}

void v4l2r_convert_destroy(struct v4l2r_context *ctx)
{
	struct v4l2r_convert *conv = ctx->conv;

	if (!conv)
		return;

	/* Surfaces can outlive their context. Abandoned jobs are not output. */
	for (unsigned int i = 0; i < V4L2R_CONVERT_SLOTS; i++) {
		if ((conv->busy & (1u << i)) && conv->jobs[i].surface) {
			if (conv->jobs[i].surface->decode_status == VA_STATUS_SUCCESS)
				conv->jobs[i].surface->decode_status = VA_STATUS_ERROR_OPERATION_FAILED;
			conv->jobs[i].surface->convert_pending = false;
		}
	}

	/* Closing the fd tears down the m2m context including any queued
	 * jobs; importer-side dma-buf references are dropped with it. */
	if (conv->fd >= 0)
		close(conv->fd);
	free(conv);
	ctx->conv = NULL;
}

/* Cancel importer ownership before callers may destroy/reuse the surfaces.
 * Keep the failed chain explicit; this is not a kernel recovery attempt. */
static void convert_fail(struct v4l2r_context *ctx, struct v4l2r_surface *surface)
{
	struct v4l2r_convert *conv = ctx->conv;
	conv->failed = true;
	if (conv->fd >= 0) {
		close(conv->fd);
		conv->fd = -1;
	}
	if (surface && surface->decode_status == VA_STATUS_SUCCESS)
		surface->decode_status = VA_STATUS_ERROR_OPERATION_FAILED;
	for (unsigned int i = 0; i < V4L2R_CONVERT_SLOTS; i++) {
		struct v4l2r_surface *s = conv->jobs[i].surface;
		if ((conv->busy & (1u << i)) && s) {
			if (s->decode_status == VA_STATUS_SUCCESS)
				s->decode_status = VA_STATUS_ERROR_OPERATION_FAILED;
			s->convert_pending = false;
		}
		conv->jobs[i].surface = NULL;
		conv->jobs[i].capture_index = -1;
	}
	conv->busy = 0;
}

static int dequeue_until(int fd, struct v4l2_buffer *buffer, uint64_t deadline, bool wait)
{
	for (;;) {
		if (ioctl(fd, VIDIOC_DQBUF, buffer) == 0)
			return 0;
		int ret = -errno;
		if (ret != -EINTR && (ret != -EAGAIN || !wait))
			return ret;
		if (v4l2r_now_ns() >= deadline)
			return -ETIMEDOUT;
		if (ret == -EAGAIN) {
			ret = v4l2r_poll_until(fd,
				V4L2_TYPE_IS_OUTPUT(buffer->type) ? POLLOUT : POLLIN, deadline);
			if (ret < 0)
				return ret;
		}
	}
}

/*
 * CPU readback of an Apple Interchange (AX12/AX03) frame: the scaler reads
 * the compressed layout and writes its linear twin (NV12/P010) into one
 * MMAP buffer, synchronously. Interchange is a display layout; this keeps
 * vaGetImage() working for clients that download frames while it is on.
 * On success dst describes the mapped linear frame until
 * v4l2r_converter_readback_release().
 */
VAStatus v4l2r_converter_readback(struct v4l2r_driver *drv,
				  const struct v4l2r_frame_view *src,
				  struct v4l2r_frame_view *dst,
				  struct v4l2r_readback *rb)
{
	struct v4l2_format out_fmt = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE };
	struct v4l2_format cap_fmt = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	struct v4l2_requestbuffers reqbufs;
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_buffer buffer;
	enum v4l2_buf_type type;
	uint32_t linear;
	uint64_t deadline, ix_size;

	rb->fd = -1;
	rb->dmabuf = -1;
	rb->map = NULL;
	rb->length = 0;

	/* The scaler reads the layout from the start of the one object. */
	if (!src->info || !src->info->interchange || src->dmabuf_fd[0] < 0 ||
	    !v4l2r_interchange_views_match(src, src, &ix_size))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	linear = V4L2_PIX_FMT_NV12;
#if HAVE_V4L2_PIX_FMT_P010
	if (src->info->bit_depth > 8)
		linear = V4L2_PIX_FMT_P010;
#else
	if (src->info->bit_depth > 8)
		return VA_STATUS_ERROR_OPERATION_FAILED;
#endif
	if (!v4l2r_converter_supports(drv, src->pixelformat) ||
	    !v4l2r_converter_writes(drv, linear))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	rb->fd = open(drv->converter.video_path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (rb->fd < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	out_fmt.fmt.pix_mp.pixelformat = src->pixelformat;
	out_fmt.fmt.pix_mp.width = src->width;
	out_fmt.fmt.pix_mp.height = src->height;
	out_fmt.fmt.pix_mp.num_planes = 1;
	if (ioctl(rb->fd, VIDIOC_S_FMT, &out_fmt) < 0 ||
	    out_fmt.fmt.pix_mp.pixelformat != src->pixelformat ||
	    out_fmt.fmt.pix_mp.width != src->width ||
	    out_fmt.fmt.pix_mp.height != src->height ||
	    out_fmt.fmt.pix_mp.num_planes != 1 ||
	    out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage > src->plane_size[0])
		goto fail;

	cap_fmt.fmt.pix_mp.pixelformat = linear;
	cap_fmt.fmt.pix_mp.width = src->width;
	cap_fmt.fmt.pix_mp.height = src->height;
	cap_fmt.fmt.pix_mp.num_planes = 1;
	if (ioctl(rb->fd, VIDIOC_S_FMT, &cap_fmt) < 0 ||
	    cap_fmt.fmt.pix_mp.pixelformat != linear ||
	    cap_fmt.fmt.pix_mp.width != src->width ||
	    cap_fmt.fmt.pix_mp.height != src->height ||
	    cap_fmt.fmt.pix_mp.num_planes != 1)
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = 1, .type = out_fmt.type, .memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(rb->fd, VIDIOC_REQBUFS, &reqbufs) < 0 || reqbufs.count < 1)
		goto fail;
	reqbufs = (struct v4l2_requestbuffers) {
		.count = 1, .type = cap_fmt.type, .memory = V4L2_MEMORY_MMAP,
	};
	if (ioctl(rb->fd, VIDIOC_REQBUFS, &reqbufs) < 0 || reqbufs.count < 1)
		goto fail;

	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.index = 0, .type = cap_fmt.type, .memory = V4L2_MEMORY_MMAP,
		.length = 1, .m.planes = planes,
	};
	if (ioctl(rb->fd, VIDIOC_QUERYBUF, &buffer) < 0 ||
	    planes[0].length < cap_fmt.fmt.pix_mp.plane_fmt[0].sizeimage)
		goto fail;
	rb->length = planes[0].length;
	rb->map = mmap(NULL, rb->length, PROT_READ, MAP_SHARED, rb->fd,
		       planes[0].m.mem_offset);
	if (rb->map == MAP_FAILED) {
		rb->map = NULL;
		goto fail;
	}
	struct v4l2_exportbuffer expbuf = {
		.type = cap_fmt.type, .index = 0, .plane = 0,
		.flags = O_RDONLY | O_CLOEXEC,
	};
	if (ioctl(rb->fd, VIDIOC_EXPBUF, &expbuf) < 0)
		goto fail;
	rb->dmabuf = expbuf.fd;

	type = out_fmt.type;
	if (ioctl(rb->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	type = cap_fmt.type;
	if (ioctl(rb->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;

	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = src->dmabuf_fd[0];
	planes[0].length = src->plane_size[0];
	planes[0].bytesused = out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
	buffer = (struct v4l2_buffer) {
		.index = 0, .type = out_fmt.type, .memory = V4L2_MEMORY_DMABUF,
		.length = 1, .m.planes = planes,
	};
	if (ioctl(rb->fd, VIDIOC_QBUF, &buffer) < 0)
		goto fail;

	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.index = 0, .type = cap_fmt.type, .memory = V4L2_MEMORY_MMAP,
		.length = 1, .m.planes = planes,
	};
	if (ioctl(rb->fd, VIDIOC_QBUF, &buffer) < 0)
		goto fail;

	deadline = v4l2r_now_ns() + UINT64_C(2000000000);
	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.type = cap_fmt.type, .memory = V4L2_MEMORY_MMAP,
		.length = 1, .m.planes = planes,
	};
	if (dequeue_until(rb->fd, &buffer, deadline, true) < 0 ||
	    (buffer.flags & V4L2_BUF_FLAG_ERROR))
		goto fail;

	memset(dst, 0, sizeof(*dst));
	dst->info = v4l2r_format_by_pixelformat(linear);
	if (!dst->info)
		goto fail;
	dst->pixelformat = linear;
	dst->width = cap_fmt.fmt.pix_mp.width;
	dst->height = cap_fmt.fmt.pix_mp.height;
	dst->pitch = cap_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
	dst->drm_modifier = dst->info->drm_modifier;
	dst->nb_planes = 1;
	dst->plane_size[0] = rb->length;
	dst->dmabuf_fd[0] = rb->dmabuf;
	dst->map[0] = rb->map;
	return VA_STATUS_SUCCESS;

fail:
	v4l2r_converter_readback_release(rb);
	return VA_STATUS_ERROR_OPERATION_FAILED;
}

void v4l2r_converter_readback_release(struct v4l2r_readback *rb)
{
	if (rb->map)
		munmap(rb->map, rb->length);
	if (rb->dmabuf >= 0)
		close(rb->dmabuf);	/* an importer keeps its own reference */
	if (rb->fd >= 0)
		close(rb->fd);	/* releasing the queue stops streaming */
	rb->dmabuf = -1;
	rb->map = NULL;
	rb->length = 0;
	rb->fd = -1;
}

/*
 * Reap finished conversions. Nonblocking unless wait is set, in which case
 * at least one in-flight job is waited for. Returns the number of reaped
 * jobs or a negative error. ctx->mutex must be held.
 */
static int convert_reap(struct v4l2r_context *ctx, bool wait)
{
	struct v4l2r_convert *conv = ctx->conv;
	int reaped = 0;
	uint64_t deadline = v4l2r_now_ns() + (uint64_t)V4L2R_CONVERT_TIMEOUT_MS * 1000000;

	if (conv->failed)
		return -EIO;

	while (conv->busy) {
		struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
		struct v4l2_buffer buffer = {
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			.memory = V4L2_MEMORY_DMABUF,
			.length = 1,
			.m.planes = planes,
		};

		int ret = dequeue_until(conv->fd, &buffer, deadline, wait && !reaped);
		if (ret == -EAGAIN)
			break;
		if (ret < 0) {
			convert_fail(ctx, NULL);
			return ret;
		}

		if (buffer.index >= V4L2R_CONVERT_SLOTS ||
		    !(conv->busy & (1u << buffer.index)) ||
		    (buffer.flags & V4L2_BUF_FLAG_ERROR)) {
			convert_fail(ctx, NULL);
			return -EIO;
		}
		unsigned int slot = buffer.index;

		/* The paired source buffer completes with the job. */
		memset(planes, 0, sizeof(planes));
		buffer = (struct v4l2_buffer) {
			.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			.memory = V4L2_MEMORY_DMABUF,
			.length = 1,
			.m.planes = planes,
		};
		ret = dequeue_until(conv->fd, &buffer, deadline, true);
		if (ret < 0 || buffer.index != slot || (buffer.flags & V4L2_BUF_FLAG_ERROR)) {
			/* The slot's source stays queued, so reusing the slot
			 * would fail anyway; disable the chain explicitly. */
			if (ret >= 0)
				ret = -EIO;

			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_KERNEL,
				   "converter-dequeue", ret,
				   "failed to dequeue converter source: %s",
				   strerror(-ret));
			convert_fail(ctx, NULL);
			return ret;
		}
		if (conv->jobs[slot].surface)
			conv->jobs[slot].surface->convert_pending = false;
		conv->jobs[slot].surface = NULL;
		conv->jobs[slot].capture_index = -1;
		conv->busy &= ~(1u << slot);
		reaped++;
	}

	return reaped;
}

void v4l2r_convert_kick(struct v4l2r_context *ctx, int capture_index)
{
	struct v4l2r_convert *conv = ctx->conv;
	struct v4l2r_capture_buffer *capture;
	struct v4l2r_surface *surface;
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_buffer buffer;
	unsigned int slot;

	if (!conv)
		return;
	if (capture_index < 0 || capture_index >= (int)ctx->nb_captures)
		return;

	capture = &ctx->captures[capture_index];
	surface = capture->surface;
	if (!surface)
		return;

	if (conv->failed || convert_reap(ctx, false) < 0) {
		convert_fail(ctx, surface);
		return;
	}

	/* All slots busy: wait one out. */
	while (conv->busy & (1u << conv->next_slot)) {
		int ret = convert_reap(ctx, true);

		if (ret < 0) {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   v4l2r_diag_errno_category(ret),
				   "converter-wait", ret, "format converter stalled");
			convert_fail(ctx, surface);
			return;
		}
	}
	slot = conv->next_slot;
	conv->next_slot = (slot + 1) % V4L2R_CONVERT_SLOTS;

	if (v4l2r_surface_convert_backing(ctx->drv, surface) !=
	    VA_STATUS_SUCCESS) {
		if (!conv->failed)
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   V4L2R_DIAG_ALLOCATION, "converter-backing", 0,
				   "no conversion backing for surface, output will be wrong");
		convert_fail(ctx, surface);
		return;
	}

	if (v4l2r_export_capture_dmabufs(ctx, capture, capture_index) < 0) {
		convert_fail(ctx, surface);
		return;
	}

	/* For DMABUF the plane length must carry the dma-buf size: the
	 * kernel validates bytesused against it before resolving the fd
	 * (and the decoder's buffer is larger than the image anyway). */
	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = capture->dmabuf_fd[0];
	planes[0].length = capture->plane_size[0];
	planes[0].bytesused =
		conv->output_format.fmt.pix_mp.plane_fmt[0].sizeimage;
	buffer = (struct v4l2_buffer) {
		.index = slot,
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (ioctl(conv->fd, VIDIOC_QBUF, &buffer) < 0) {
		int ret = -errno;

		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_KERNEL,
			   "converter-queue", ret,
			   "failed to queue converter source: %s", strerror(-ret));
		convert_fail(ctx, surface);
		return;
	}

	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = surface->backing->dmabuf_fd[0];
	planes[0].length = surface->backing->plane_size[0];
	buffer = (struct v4l2_buffer) {
		.index = slot,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (ioctl(conv->fd, VIDIOC_QBUF, &buffer) < 0) {
		int ret = -errno;

		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_KERNEL,
			   "converter-queue", ret,
			   "failed to queue converter destination: %s",
			   strerror(-ret));
		convert_fail(ctx, surface);
		return;
	}

	conv->jobs[slot].capture_index = capture_index;
	conv->jobs[slot].surface = surface;
	conv->busy |= 1u << slot;
	surface->convert_pending = true;
}

VAStatus v4l2r_convert_drain_index(struct v4l2r_context *ctx, int capture_index)
{
	struct v4l2r_convert *conv = ctx->conv;
	bool in_flight = true;
	VAStatus status = VA_STATUS_SUCCESS;

	if (!conv)
		return VA_STATUS_SUCCESS;
	if (conv->failed)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	pthread_mutex_lock(&ctx->mutex);
	while (in_flight) {
		in_flight = false;
		for (unsigned int i = 0; i < V4L2R_CONVERT_SLOTS; i++) {
			if ((conv->busy & (1u << i)) &&
			    conv->jobs[i].capture_index == capture_index) {
				in_flight = true;
				break;
			}
		}

		if (in_flight && convert_reap(ctx, true) < 0) {
			status = VA_STATUS_ERROR_OPERATION_FAILED;
			break;
		}
	}
	pthread_mutex_unlock(&ctx->mutex);
	return status;
}

void v4l2r_convert_drain_surface(struct v4l2r_context *ctx,
				 const struct v4l2r_surface *surface)
{
	struct v4l2r_convert *conv = ctx->conv;
	bool in_flight = true;

	if (!conv)
		return;

	pthread_mutex_lock(&ctx->mutex);
	while (in_flight) {
		in_flight = false;
		for (unsigned int i = 0; i < V4L2R_CONVERT_SLOTS; i++) {
			if ((conv->busy & (1u << i)) &&
			    conv->jobs[i].surface == surface)
				in_flight = true;
		}

		/* A failure cancels all jobs. */
		if (in_flight && convert_reap(ctx, true) < 0)
			break;
	}
	pthread_mutex_unlock(&ctx->mutex);
}

VAStatus v4l2r_convert_wait(struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx = surface->ctx;
	VAStatus status = VA_STATUS_SUCCESS;

	if (surface->decode_status != VA_STATUS_SUCCESS)
		return surface->decode_status;
	if (!ctx || !ctx->conv)
		return VA_STATUS_SUCCESS;

	pthread_mutex_lock(&ctx->mutex);
	while (surface->convert_pending) {
		int ret = convert_reap(ctx, true);

		if (ret < 0) {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   v4l2r_diag_errno_category(ret),
				   "converter-wait", ret,
				   "failed waiting for format conversion");
			surface->convert_pending = false;
			status = VA_STATUS_ERROR_OPERATION_FAILED;
			break;
		}

		/* Nothing in flight can clear the flag anymore. */
		if (!ctx->conv->busy && surface->convert_pending) {
			convert_fail(ctx, surface);
			status = VA_STATUS_ERROR_OPERATION_FAILED;
			break;
		}
	}
	pthread_mutex_unlock(&ctx->mutex);

	return status;
}

/*
 * --- video processing (VAEntrypointVideoProc) ---
 *
 * Surface-to-surface blits on the format converter, driven through the
 * standard VA video processing pipeline: the source surface, its region,
 * the output region on the target surface, the rotation angle and the
 * mirroring directions all come from a VAProcPipelineParameterBuffer.
 * Rotation and mirroring map onto the converter's V4L2_CID_ROTATE/HFLIP/
 * VFLIP controls, the regions onto its crop/compose rectangles, and the
 * blit itself is one synchronous mem2mem job per vaEndPicture(), imported
 * dma-buf to imported dma-buf.
 */

VAStatus v4l2r_QueryVideoProcFilters(VADriverContextP va_ctx,
				     VAContextID context_id,
				     VAProcFilterType *filters,
				     unsigned int *num_filters)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	(void)filters;

	if (!V4L2R_CONTEXT_GET(drv, context_id))
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	/* Rotation and mirroring are pipeline parameters, not filters; no
	 * parametrized filters are offered. */
	*num_filters = 0;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_QueryVideoProcFilterCaps(VADriverContextP va_ctx,
					VAContextID context_id,
					VAProcFilterType type,
					void *filter_caps,
					unsigned int *num_filter_caps)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	(void)type;
	(void)filter_caps;

	if (!V4L2R_CONTEXT_GET(drv, context_id))
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	*num_filter_caps = 0;
	return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
}

VAStatus v4l2r_QueryVideoProcPipelineCaps(VADriverContextP va_ctx,
					  VAContextID context_id,
					  VABufferID *filters,
					  unsigned int num_filters,
					  VAProcPipelineCaps *pipeline_caps)
{
	/* Arrays the caps point into must outlive the call. */
	static VAProcColorStandardType color_standards[] = {
		VAProcColorStandardBT601,
		VAProcColorStandardBT709,
		VAProcColorStandardBT2020,
	};
	static uint32_t pixel_formats[] = {
		VA_FOURCC_NV12,
	};
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	(void)filters;

	if (!V4L2R_CONTEXT_GET(drv, context_id))
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	if (num_filters)
		return VA_STATUS_ERROR_UNSUPPORTED_FILTER;

	memset(pipeline_caps, 0, sizeof(*pipeline_caps));

	pipeline_caps->rotation_flags = (1 << VA_ROTATION_NONE) |
					(1 << VA_ROTATION_90) |
					(1 << VA_ROTATION_180) |
					(1 << VA_ROTATION_270);
	pipeline_caps->mirror_flags = VA_MIRROR_HORIZONTAL |
				      VA_MIRROR_VERTICAL;

	pipeline_caps->input_color_standards = color_standards;
	pipeline_caps->num_input_color_standards =
		sizeof(color_standards) / sizeof(color_standards[0]);
	pipeline_caps->output_color_standards = color_standards;
	pipeline_caps->num_output_color_standards =
		pipeline_caps->num_input_color_standards;

	pipeline_caps->input_pixel_format = pixel_formats;
	pipeline_caps->num_input_pixel_formats = 1;
	pipeline_caps->output_pixel_format = pixel_formats;
	pipeline_caps->num_output_pixel_formats = 1;

	pipeline_caps->min_input_width = V4L2R_VPP_MIN_DIM;
	pipeline_caps->min_input_height = V4L2R_VPP_MIN_DIM;
	pipeline_caps->max_input_width = V4L2R_VPP_MAX_DIM;
	pipeline_caps->max_input_height = V4L2R_VPP_MAX_DIM;
	pipeline_caps->min_output_width = V4L2R_VPP_MIN_DIM;
	pipeline_caps->min_output_height = V4L2R_VPP_MIN_DIM;
	pipeline_caps->max_output_width = V4L2R_VPP_MAX_DIM;
	pipeline_caps->max_output_height = V4L2R_VPP_MAX_DIM;

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_vpp_create(struct v4l2r_context *ctx)
{
	if (!v4l2r_converter_available(ctx->drv))
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;

	ctx->vpp = calloc(1, sizeof(*ctx->vpp));
	if (!ctx->vpp)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	ctx->vpp->fd = -1;

	return VA_STATUS_SUCCESS;
}

static void vpp_teardown(struct v4l2r_vpp *vpp)
{
	if (vpp->fd >= 0) {
		close(vpp->fd);
		vpp->fd = -1;
	}
}

void v4l2r_vpp_destroy(struct v4l2r_context *ctx)
{
	if (!ctx->vpp)
		return;

	vpp_teardown(ctx->vpp);
	free(ctx->vpp);
	ctx->vpp = NULL;
}

VAStatus v4l2r_vpp_begin_picture(struct v4l2r_context *ctx,
				 struct v4l2r_surface *target)
{
	ctx->pic.target = target;
	ctx->in_picture = true;
	ctx->vpp->have_params = false;

	return VA_STATUS_SUCCESS;
}

/* Convert the per-picture ARGB border to NV12 using the advertised
 * output matrices. Unspecified video defaults to studio-range BT.601. */
static void vpp_set_background(struct v4l2r_vpp *vpp,
			       const VAProcPipelineParameterBuffer *params)
{
	uint32_t argb = params->output_background_color;
	bool hd = params->output_color_standard == VAProcColorStandardBT709 ||
		(params->output_color_standard == VAProcColorStandardExplicit &&
		 params->output_color_properties.matrix_coefficients == 1);
	bool wide = params->output_color_standard == VAProcColorStandardBT2020 ||
		(params->output_color_standard == VAProcColorStandardExplicit &&
		 params->output_color_properties.matrix_coefficients == 9);
	bool full = params->output_color_properties.color_range == VA_SOURCE_RANGE_FULL;
	vpp->background = argb;
	if (!(argb >> 24))
		return;
	int red = (argb >> 16) & 255, green = (argb >> 8) & 255, blue = argb & 255;
	int kr = wide ? 2627 : hd ? 2126 : 2990;
	int kb = wide ? 593 : hd ? 722 : 1140;
	int luma = kr * red + (10000 - kr - kb) * green + kb * blue;
	int64_t scale = full ? 255 : 224;
	int64_t du = 2 * (10000 - kb) * 255;
	int64_t dv = 2 * (10000 - kr) * 255;

	vpp->bg_yuv[0] = (full ? 0 : 16) +
		(luma * (full ? 255 : 219) + 1275000) / 2550000;
	vpp->bg_yuv[1] = (128 * du + scale * (10000 * blue - luma) + (du - 1) / 2) / du;
	vpp->bg_yuv[2] = (128 * dv + scale * (10000 * red - luma) + (dv - 1) / 2) / dv;
}

VAStatus v4l2r_vpp_render_buffer(struct v4l2r_context *ctx,
				 struct v4l2r_buffer *buf)
{
	struct v4l2r_vpp *vpp = ctx->vpp;
	struct v4l2r_surface *target = ctx->pic.target;
	const VAProcPipelineParameterBuffer *params;
	struct v4l2r_surface *surface;

	if (buf->type != VAProcPipelineParameterBufferType)
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	if (v4l2r_buffer_bytes(buf) < sizeof(*params))
		return VA_STATUS_ERROR_INVALID_BUFFER;
	params = buf->data;

	if (params->num_filters)
		return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
	if (params->rotation_state > VA_ROTATION_270 ||
	    (params->mirror_state &
	     ~(uint32_t)(VA_MIRROR_HORIZONTAL | VA_MIRROR_VERTICAL)))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	surface = V4L2R_SURFACE_GET(ctx->drv, params->surface);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	/* The region pointers are only valid during this call; keep copies
	 * (defaulted to the full surfaces) for vaEndPicture(). */
	vpp->src_surface = surface;
	if (params->surface_region)
		vpp->src_region = *params->surface_region;
	else
		vpp->src_region = (VARectangle) {
			0, 0, surface->width, surface->height,
		};
	if (params->output_region)
		vpp->dst_region = *params->output_region;
	else
		vpp->dst_region = (VARectangle) {
			0, 0, target->width, target->height,
		};
	/* The scaler passes through YUV levels. Convert only when both
	 * ranges are explicit and different, never for unknown metadata. */
	uint8_t in = params->input_color_properties.color_range;
	uint8_t out = params->output_color_properties.color_range;
	vpp->range_target = ((in == VA_SOURCE_RANGE_FULL && out == VA_SOURCE_RANGE_REDUCED) ||
			     (in == VA_SOURCE_RANGE_REDUCED && out == VA_SOURCE_RANGE_FULL)) ?
			    out : VA_SOURCE_RANGE_UNKNOWN;
	vpp_set_background(vpp, params);
	vpp->rotation = params->rotation_state;
	vpp->mirror = params->mirror_state;
	vpp->have_params = true;

	return VA_STATUS_SUCCESS;
}

static bool vpp_region_valid(const VARectangle *region,
			     uint32_t width, uint32_t height)
{
	return region->x >= 0 && region->y >= 0 &&
	       region->width >= V4L2R_VPP_MIN_DIM &&
	       region->height >= V4L2R_VPP_MIN_DIM &&
	       (uint32_t)region->x + region->width <= width &&
	       (uint32_t)region->y + region->height <= height;
}

/*
 * Set one side of the converter to the buffer's layout. The converter
 * derives its line stride from the format width alone, so when the
 * buffer's stride differs (its allocator aligned the line up), the format
 * is re-set with the width that yields the buffer's stride - the active
 * area is confined by the crop/compose rectangle, not the format.
 */
static int vpp_set_format(int fd, enum v4l2_buf_type type,
			  uint32_t pixelformat, uint32_t width,
			  uint32_t height, uint32_t pitch,
			  struct v4l2_format *format)
{
	for (unsigned int attempt = 0; attempt < 2; attempt++) {
		*format = (struct v4l2_format) { .type = type };
		format->fmt.pix_mp.pixelformat = pixelformat;
		format->fmt.pix_mp.width = width;
		format->fmt.pix_mp.height = height;
		format->fmt.pix_mp.num_planes = 1;
		if (ioctl(fd, VIDIOC_S_FMT, format) < 0)
			return -errno;

		if (format->fmt.pix_mp.pixelformat != pixelformat ||
		    format->fmt.pix_mp.height != height ||
		    format->fmt.pix_mp.num_planes != 1)
			return -EINVAL;

		if (v4l2r_format_bytesperline(format) == pitch)
			return 0;

		if (attempt || !v4l2r_format_bytesperline(format))
			break;

		/* Stride scales linearly with the width for the packed
		 * single-plane YUV formats used here. */
		width = (uint32_t)((uint64_t)width * pitch /
				   v4l2r_format_bytesperline(format));
	}

	return -EINVAL;
}

static int vpp_set_control(int fd, uint32_t id, int32_t value)
{
	struct v4l2_control control = {
		.id = id,
		.value = value,
	};

	return ioctl(fd, VIDIOC_S_CTRL, &control) < 0 ? -errno : 0;
}

static int vpp_set_rect(int fd, enum v4l2_buf_type type, uint32_t target,
			const VARectangle *region, VARectangle *effective)
{
	struct v4l2_selection selection = {
		.type = type,
		.target = target,
		.r = {
			.left = region->x,
			.top = region->y,
			.width = region->width,
			.height = region->height,
		},
	};

	if (ioctl(fd, VIDIOC_S_SELECTION, &selection) < 0)
		return -errno;

	if (effective) {
		const struct v4l2_rect *r = &selection.r;

		if (r->left < 0 || r->top < 0 || r->left > INT16_MAX ||
		    r->top > INT16_MAX || !r->width || !r->height ||
		    r->width > UINT16_MAX || r->height > UINT16_MAX)
			return -ERANGE;
		*effective = (VARectangle){r->left, r->top, r->width, r->height};
	}
	return 0;
}

/*
 * (Re)configure the converter for the source and destination buffer
 * layouts. Formats cannot change while buffers are allocated, so a layout
 * change tears the instance down and starts over; in practice a video
 * processing context sees one layout for its whole life.
 */
static VAStatus vpp_configure(struct v4l2r_context *ctx,
			      const struct v4l2r_frame_view *src,
			      const struct v4l2r_frame_view *dst)
{
	struct v4l2r_vpp *vpp = ctx->vpp;
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2_requestbuffers reqbufs;
	enum v4l2_buf_type type;

	if (vpp->fd >= 0 &&
	    vpp->src_pixelformat == src->pixelformat &&
	    vpp->src_width == src->width && vpp->src_height == src->height &&
	    vpp->src_pitch == src->pitch &&
	    vpp->dst_width == dst->width && vpp->dst_height == dst->height &&
	    vpp->dst_pitch == dst->pitch &&
	    vpp->applied_rotation == vpp->rotation &&
	    vpp->applied_mirror == vpp->mirror &&
	    !memcmp(&vpp->applied_src_region, &vpp->src_region,
		    sizeof(vpp->src_region)) &&
	    !memcmp(&vpp->applied_dst_region, &vpp->dst_region,
		    sizeof(vpp->dst_region)))
		return VA_STATUS_SUCCESS;

	vpp_teardown(vpp);

	vpp->fd = open(drv->converter.video_path, O_RDWR | O_NONBLOCK);
	if (vpp->fd < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (vpp_set_format(vpp->fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			   src->pixelformat, src->width, src->height,
			   src->pitch, &vpp->output_format) < 0 ||
	    vpp_set_format(vpp->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			   V4L2_PIX_FMT_NV12, dst->width, dst->height,
			   dst->pitch, &vpp->capture_format) < 0) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_UNSUPPORTED,
			   "vpp-setup", 0,
			   "converter cannot process %.4s %ux%u to NV12 %ux%u",
			   (const char *)&src->pixelformat, src->width,
			   src->height, dst->width, dst->height);
		goto fail;
	}

	/* The whole destination image must fit the imported dma-buf. */
	if (vpp->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage >
	    dst->plane_size[0])
		goto fail;

	/* VA rotation is clockwise, as is the converter's; VA mirroring is
	 * applied after the rotation, in output coordinates, matching the
	 * hardware's combined rotate+mirror addressing. */
	if (vpp_set_control(vpp->fd, V4L2_CID_ROTATE,
			    (int32_t)vpp->rotation * 90) < 0 ||
	    vpp_set_control(vpp->fd, V4L2_CID_HFLIP,
			    !!(vpp->mirror & VA_MIRROR_HORIZONTAL)) < 0 ||
	    vpp_set_control(vpp->fd, V4L2_CID_VFLIP,
			    !!(vpp->mirror & VA_MIRROR_VERTICAL)) < 0 ||
	    vpp_set_rect(vpp->fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			 V4L2_SEL_TGT_CROP, &vpp->src_region, NULL) < 0 ||
	    vpp_set_rect(vpp->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			 V4L2_SEL_TGT_COMPOSE, &vpp->dst_region,
			 &vpp->effective_dst_region) < 0 ||
	    !vpp_region_valid(&vpp->effective_dst_region, dst->width, dst->height))
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = 1,
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(vpp->fd, VIDIOC_REQBUFS, &reqbufs) < 0 || !reqbufs.count)
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = 1,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(vpp->fd, VIDIOC_REQBUFS, &reqbufs) < 0 || !reqbufs.count)
		goto fail;

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (ioctl(vpp->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (ioctl(vpp->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;

	vpp->src_pixelformat = src->pixelformat;
	vpp->src_width = src->width;
	vpp->src_height = src->height;
	vpp->src_pitch = src->pitch;
	vpp->dst_width = dst->width;
	vpp->dst_height = dst->height;
	vpp->dst_pitch = dst->pitch;
	vpp->applied_rotation = vpp->rotation;
	vpp->applied_mirror = vpp->mirror;
	vpp->applied_src_region = vpp->src_region;
	vpp->applied_dst_region = vpp->dst_region;

	v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO, "vpp-setup", 0,
		   "processing %.4s %ux%u to NV12 %ux%u via %s [%s]",
		   (const char *)&src->pixelformat, src->width, src->height,
		   dst->width, dst->height, drv->converter.video_path,
		   drv->converter.card);

	return VA_STATUS_SUCCESS;

fail:
	vpp_teardown(vpp);
	return VA_STATUS_ERROR_OPERATION_FAILED;
}

/* Queue the source and destination dma-bufs and wait the job out. */
static VAStatus vpp_run(struct v4l2r_vpp *vpp,
			const struct v4l2r_frame_view *src,
			const struct v4l2r_frame_view *dst)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_buffer buffer;
	uint64_t deadline = v4l2r_now_ns() + (uint64_t)V4L2R_CONVERT_TIMEOUT_MS * 1000000;

	/* For DMABUF the plane length must carry the dma-buf size: the
	 * kernel validates bytesused against it before resolving the fd
	 * (and decoder buffers are larger than the image anyway). */
	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = src->dmabuf_fd[0];
	planes[0].length = src->plane_size[0];
	planes[0].bytesused =
		vpp->output_format.fmt.pix_mp.plane_fmt[0].sizeimage;
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (ioctl(vpp->fd, VIDIOC_QBUF, &buffer) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = dst->dmabuf_fd[0];
	planes[0].length = dst->plane_size[0];
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (ioctl(vpp->fd, VIDIOC_QBUF, &buffer) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (dequeue_until(vpp->fd, &buffer, deadline, true) < 0 ||
	    buffer.index != 0 || (buffer.flags & V4L2_BUF_FLAG_ERROR))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (dequeue_until(vpp->fd, &buffer, deadline, true) < 0 ||
	    buffer.index != 0 || (buffer.flags & V4L2_BUF_FLAG_ERROR))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	return VA_STATUS_SUCCESS;
}

static int vpp_cpu_sync(int fd, uint64_t flags)
{
	struct dma_buf_sync sync = { .flags = flags | DMA_BUF_SYNC_RW };
	int ret;

	do {
		ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
	} while (ret < 0 && errno == EINTR);
	return ret;
}

/* Map the nominal NV12 intervals [16,235] and [16,240] to [0,255]
 * or back, rounding once. Clip superblack and superwhite on expansion. */
static void vpp_range_lut(uint8_t table[256], unsigned int plane, uint8_t target)
{
	unsigned int span = plane ? 224 : 219;

	for (unsigned int x = 0; x < 256; x++) {
		if (target == VA_SOURCE_RANGE_REDUCED)
			table[x] = 16 + (x * span + 127) / 255;
		else if (x <= 16)
			table[x] = 0;
		else if (x >= 16 + span)
			table[x] = 255;
		else
			table[x] = ((x - 16) * 255 + span / 2) / span;
	}
}

/* Finish the composed pixels and border in one CPU access after DQBUF.
 * The ARGB border is already expressed in the output range. */
static VAStatus vpp_finish_nv12(struct v4l2r_vpp *vpp,
			       const struct v4l2r_frame_view *dst)
{
	/* The scaler may align COMPOSE to chroma boundaries. Use the
	 * negotiated rectangle for CPU work, keeping the request as the
	 * cache key for the next frame. */
	const VARectangle *r = &vpp->effective_dst_region;
	unsigned int alpha = vpp->background >> 24;
	uint32_t w = dst->width, h = dst->height;
	uint8_t *base = dst->map[0];
	unsigned int pitch[2] = {dst->pitch, dst->pitch};
	uint64_t offset[2] = {0, (uint64_t)dst->pitch * h};
	unsigned int widths[2] = {w, (w + 1u) & ~1u};
	unsigned int rows[2] = {h, (h + 1u) / 2};

	if (!base || base == MAP_FAILED)
		return VA_STATUS_ERROR_OPERATION_FAILED;
	for (unsigned int p = 0; p < 2; p++) {
		if (dst->has_layout) {
			if (dst->plane_obj[p])
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
			pitch[p] = dst->plane_pitch[p];
			offset[p] = dst->plane_offset[p];
		}
		if (pitch[p] < widths[p] ||
		    offset[p] + (uint64_t)(rows[p] - 1) * pitch[p] +
			    widths[p] > dst->plane_size[0])
			return VA_STATUS_ERROR_INVALID_PARAMETER;
	}

	if (vpp_cpu_sync(dst->dmabuf_fd[0], DMA_BUF_SYNC_START) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;
	for (unsigned int p = 0; p < 2; p++) {
		unsigned int top = r->y >> p;
		unsigned int bottom = (r->y + r->height + p) >> p;
		unsigned int left = r->x & ~p;
		unsigned int right = (r->x + r->width + p) & ~p;
		uint8_t table[256];

		if (vpp->range_target)
			vpp_range_lut(table, p, vpp->range_target);

		for (unsigned int y = 0; y < rows[p]; y++) {
			uint8_t *row = base + offset[p] + (size_t)y * pitch[p];
			bool inside = y >= top && y < bottom;

			if (inside && vpp->range_target)
				for (unsigned int x = left; x < right; x++)
					row[x] = table[row[x]];
			if (!alpha)
				continue;

			for (unsigned int side = 0; side < (inside ? 2u : 1u); side++) {
				unsigned int start = side ? right : 0;
				unsigned int end = inside && !side ? left : widths[p];

				if (!p && alpha == 255) {
					memset(row + start, vpp->bg_yuv[0], end - start);
					continue;
				}
				for (unsigned int x = start; x < end; x++) {
					unsigned int c = vpp->bg_yuv[p ? 1 + (x & 1) : 0];
					row[x] = (c * alpha + row[x] * (255 - alpha) + 127) / 255;
				}
			}
		}
	}
	return vpp_cpu_sync(dst->dmabuf_fd[0], DMA_BUF_SYNC_END) < 0 ?
		VA_STATUS_ERROR_OPERATION_FAILED : VA_STATUS_SUCCESS;
}

VAStatus v4l2r_vpp_end_picture(struct v4l2r_context *ctx)
{
	struct v4l2r_vpp *vpp = ctx->vpp;
	struct v4l2r_surface *src = vpp->src_surface;
	struct v4l2r_surface *dst = ctx->pic.target;
	struct v4l2r_frame_view src_view, dst_view;
	VAStatus status;

	if (!vpp->have_params || !dst || !src)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	/* The exported dma-buf carries no fence: wait for the source pixels
	 * (a held-back decode, the decode itself, a pending conversion). */
	status = v4l2r_surface_ready(src);
	if (status != VA_STATUS_SUCCESS)
		return status;

	/* Behind a conversion chain, read the raw decoder output (packed
	 * 10-bit NV15) instead of the converted backing: the rotation and
	 * the downconversion then happen in the same pass. Only without a
	 * horizontal crop offset - the converter addresses crop columns in
	 * whole bytes, which cannot land mid-byte in packed 10-bit layouts. */
	if (src->ctx && src->ctx->conv && src->capture_index >= 0 &&
	    vpp->src_region.x == 0)
		status = v4l2r_surface_capture_view(src, false, &src_view);
	else
		status = v4l2r_surface_view(ctx->drv, src, false, &src_view);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (src_view.nb_planes != 1 ||
	    !v4l2r_converter_supports(ctx->drv, src_view.pixelformat))
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	status = v4l2r_surface_view(ctx->drv, dst, false, &dst_view);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (dst_view.nb_planes != 1 ||
	    dst_view.pixelformat != V4L2_PIX_FMT_NV12)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	/* The source region is in pre-rotation coordinates (the converter
	 * crops the source), the output region in destination coordinates
	 * (it composes into the destination) - both as VA-API defines them. */
	if (!vpp_region_valid(&vpp->src_region, src_view.width,
			      src_view.height) ||
	    !vpp_region_valid(&vpp->dst_region, dst_view.width,
			      dst_view.height))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	pthread_mutex_lock(&ctx->mutex);

	status = vpp_configure(ctx, &src_view, &dst_view);
	if (status != VA_STATUS_SUCCESS)
		goto done;

	bool fill = (vpp->background >> 24) &&
		(vpp->effective_dst_region.width != dst_view.width ||
		 vpp->effective_dst_region.height != dst_view.height);
	bool finish = fill || vpp->range_target;
	if (finish) {
		status = v4l2r_surface_view(ctx->drv, dst, true, &dst_view);
		if (status != VA_STATUS_SUCCESS)
			goto done;
	}
	status = vpp_run(vpp, &src_view, &dst_view);
	if (status == VA_STATUS_SUCCESS && finish)
		status = vpp_finish_nv12(vpp, &dst_view);
	if (status == VA_STATUS_SUCCESS) {
		/* A valid retry replaces the failed destination's contents. */
		dst->decode_status = VA_STATUS_SUCCESS;
		dst->status = VASurfaceReady;
	}

done:
	if (status != VA_STATUS_SUCCESS) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_KERNEL,
			   "vpp-blit", 0, "video processing blit failed");
		/* Start from a clean converter instance next time. */
		vpp_teardown(vpp);
	}
	pthread_mutex_unlock(&ctx->mutex);

	return status;
}

/* --- AV1 Film Grain Synthesis (M2M scaler + Request API, deferred async) --- */

#define V4L2R_FGS_PENDING_MAX 32

struct v4l2r_fgs_pending {
	bool active;
	struct v4l2r_surface *src;
	int src_capture_index;
	struct v4l2r_surface *dst;
#if HAVE_V4L2_CTRL_AV1
	struct v4l2_ctrl_av1_film_grain fg;
#endif
	bool apply_grain;
};

struct v4l2r_fgs {
	int video_fd;
	int media_fd;
	int request_fds[V4L2R_FGS_SLOTS];
	struct v4l2_format output_format;
	struct v4l2_format capture_format;
	unsigned int nb_slots;
	unsigned int next_slot;
	uint32_t busy;
	struct {
		int src_capture_index;
		struct v4l2r_surface *dst;
	} jobs[V4L2R_FGS_SLOTS];
	struct v4l2r_fgs_pending pending[V4L2R_FGS_PENDING_MAX];
	bool configured;
	bool use_requests;
};

static void fgs_clear_inflight_locked(struct v4l2r_fgs *fgs, bool mark_failed)
{
	for (unsigned int i = 0; i < V4L2R_FGS_SLOTS; i++) {
		if (fgs->jobs[i].dst) {
			if (mark_failed &&
			    fgs->jobs[i].dst->decode_status == VA_STATUS_SUCCESS)
				fgs->jobs[i].dst->decode_status =
					VA_STATUS_ERROR_OPERATION_FAILED;
			fgs->jobs[i].dst->status = VASurfaceReady;
			fgs->jobs[i].dst->fgs_pending = false;
			fgs->jobs[i].dst = NULL;
		}
		fgs->jobs[i].src_capture_index = -1;
	}
	fgs->busy = 0;
	fgs->next_slot = 0;
}

static void fgs_teardown_locked(struct v4l2r_fgs *fgs, bool mark_failed)
{
	if (!fgs)
		return;

	if (fgs->configured && fgs->video_fd >= 0) {
		enum v4l2_buf_type type;
		struct v4l2_requestbuffers reqbufs = {
			.count = 0,
			.memory = V4L2_MEMORY_DMABUF,
		};

		type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		ioctl(fgs->video_fd, VIDIOC_STREAMOFF, &type);
		type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		ioctl(fgs->video_fd, VIDIOC_STREAMOFF, &type);

		reqbufs.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		ioctl(fgs->video_fd, VIDIOC_REQBUFS, &reqbufs);
		reqbufs.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		ioctl(fgs->video_fd, VIDIOC_REQBUFS, &reqbufs);
	}

	fgs_clear_inflight_locked(fgs, mark_failed);

	for (unsigned int i = 0; i < V4L2R_FGS_SLOTS; i++) {
		if (fgs->request_fds[i] >= 0) {
			close(fgs->request_fds[i]);
			fgs->request_fds[i] = -1;
		}
	}
	if (fgs->media_fd >= 0)
		close(fgs->media_fd);
	if (fgs->video_fd >= 0)
		close(fgs->video_fd);

	fgs->video_fd = -1;
	fgs->media_fd = -1;
	fgs->nb_slots = 0;
	fgs->configured = false;
	fgs->use_requests = false;
}

static int fgs_reap_one_locked(struct v4l2r_fgs *fgs, bool blocking)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_buffer cap_buf, out_buf;
	uint64_t deadline;
	unsigned int slot;

	if (!fgs || !fgs->busy)
		return 0;

	memset(planes, 0, sizeof(planes));
	cap_buf = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};

	if (!blocking) {
		if (ioctl(fgs->video_fd, VIDIOC_DQBUF, &cap_buf) < 0)
			return (errno == EAGAIN || errno == EINTR) ? 0 : -errno;
		deadline = v4l2r_now_ns() +
			   (uint64_t)V4L2R_CONVERT_TIMEOUT_MS * 1000000;
	} else {
		deadline = v4l2r_now_ns() +
			   (uint64_t)V4L2R_CONVERT_TIMEOUT_MS * 1000000;
		int ret = dequeue_until(fgs->video_fd, &cap_buf, deadline, true);
		if (ret < 0)
			return ret;
	}

	slot = cap_buf.index;

	memset(planes, 0, sizeof(planes));
	out_buf = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	int out_ret = dequeue_until(fgs->video_fd, &out_buf, deadline, true);

	if (slot < V4L2R_FGS_SLOTS) {
		if (fgs->use_requests && fgs->request_fds[slot] >= 0) {
			v4l2r_poll_until(fgs->request_fds[slot], POLLPRI,
					 deadline);
			if (ioctl(fgs->request_fds[slot],
				  MEDIA_REQUEST_IOC_REINIT) < 0) {
				close(fgs->request_fds[slot]);
				fgs->request_fds[slot] = -1;
				(void)ioctl(fgs->media_fd,
					    MEDIA_IOC_REQUEST_ALLOC,
					    &fgs->request_fds[slot]);
			}
		}
		if (fgs->jobs[slot].dst) {
			if (out_ret < 0 ||
			    (cap_buf.flags & V4L2_BUF_FLAG_ERROR) ||
			    (out_buf.flags & V4L2_BUF_FLAG_ERROR))
				fgs->jobs[slot].dst->decode_status =
					VA_STATUS_ERROR_OPERATION_FAILED;
			fgs->jobs[slot].dst->status = VASurfaceReady;
			fgs->jobs[slot].dst->fgs_pending = false;
			fgs->jobs[slot].dst = NULL;
		}
		fgs->jobs[slot].src_capture_index = -1;
		fgs->busy &= ~(1u << slot);
	}

	if (out_ret < 0)
		return out_ret;
	if (slot >= fgs->nb_slots || (cap_buf.flags & V4L2_BUF_FLAG_ERROR) ||
	    (out_buf.flags & V4L2_BUF_FLAG_ERROR))
		return -EIO;
	return 1;
}

static bool fgs_dst_in_flight_locked(const struct v4l2r_fgs *fgs,
				     const struct v4l2r_surface *dst)
{
	for (unsigned int i = 0; i < V4L2R_FGS_SLOTS; i++) {
		if ((fgs->busy & (1u << i)) && fgs->jobs[i].dst == dst)
			return true;
	}
	return false;
}

static bool fgs_index_in_flight_locked(const struct v4l2r_fgs *fgs,
				       int capture_index)
{
	if (capture_index < 0)
		return false;
	for (unsigned int i = 0; i < V4L2R_FGS_SLOTS; i++) {
		if ((fgs->busy & (1u << i)) &&
		    fgs->jobs[i].src_capture_index == capture_index)
			return true;
	}
	return false;
}

static VAStatus fgs_drain_inflight_all_locked(struct v4l2r_fgs *fgs)
{
	while (fgs && fgs->busy) {
		int ret = fgs_reap_one_locked(fgs, true);
		if (ret < 0) {
			fgs_teardown_locked(fgs, true);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
	}
	return VA_STATUS_SUCCESS;
}

static VAStatus fgs_drain_inflight_index_locked(struct v4l2r_fgs *fgs,
						int capture_index)
{
	while (fgs && fgs_index_in_flight_locked(fgs, capture_index)) {
		int ret = fgs_reap_one_locked(fgs, true);
		if (ret < 0) {
			fgs_teardown_locked(fgs, true);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
	}
	return VA_STATUS_SUCCESS;
}

void v4l2r_fgs_fail_locked(struct v4l2r_context *ctx)
{
	struct v4l2r_fgs *fgs = ctx ? ctx->fgs : NULL;

	if (!fgs)
		return;

	for (unsigned int i = 0; i < V4L2R_FGS_PENDING_MAX; i++) {
		if (fgs->pending[i].active) {
			struct v4l2r_surface *dst = fgs->pending[i].dst;

			if (dst) {
				if (dst->decode_status == VA_STATUS_SUCCESS)
					dst->decode_status =
						VA_STATUS_ERROR_OPERATION_FAILED;
				dst->status = VASurfaceReady;
				dst->fgs_pending = false;
			}
			fgs->pending[i].active = false;
			fgs->pending[i].src = NULL;
			fgs->pending[i].dst = NULL;
			fgs->pending[i].src_capture_index = -1;
		}
	}
	fgs_teardown_locked(fgs, true);
}

void v4l2r_fgs_destroy(struct v4l2r_context *ctx)
{
	if (!ctx->fgs)
		return;

	pthread_mutex_lock(&ctx->mutex);
	v4l2r_fgs_fail_locked(ctx);
	free(ctx->fgs);
	ctx->fgs = NULL;
	pthread_mutex_unlock(&ctx->mutex);
}

#if HAVE_V4L2_CTRL_AV1
static VAStatus fgs_configure_locked(struct v4l2r_context *ctx,
				     struct v4l2r_fgs *fgs,
				     const struct v4l2r_frame_view *src,
				     uint32_t dst_pixfmt,
				     bool use_requests,
				     bool allow_blocking)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2_requestbuffers reqbufs;
	enum v4l2_buf_type type;
	unsigned int out_count, cap_count;

	if (fgs->configured &&
	    fgs->use_requests == use_requests &&
	    fgs->output_format.fmt.pix_mp.pixelformat == src->pixelformat &&
	    fgs->output_format.fmt.pix_mp.width == src->width &&
	    fgs->output_format.fmt.pix_mp.height == src->height &&
	    fgs->capture_format.fmt.pix_mp.pixelformat == dst_pixfmt &&
	    fgs->capture_format.fmt.pix_mp.width == src->width &&
	    fgs->capture_format.fmt.pix_mp.height == src->height)
		return VA_STATUS_SUCCESS;

	if (fgs->busy) {
		while (fgs->busy) {
			int ret = fgs_reap_one_locked(fgs, false);
			if (ret < 0) {
				fgs_teardown_locked(fgs, true);
				break;
			}
			if (ret == 0)
				break;
		}
		if (fgs->busy) {
			if (!allow_blocking)
				return VA_STATUS_ERROR_SURFACE_BUSY;
			(void)fgs_drain_inflight_all_locked(fgs);
		}
	}
	fgs_teardown_locked(fgs, false);

	fgs->video_fd = open(drv->converter.video_path,
			     O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (fgs->video_fd < 0)
		goto fail;

	if (use_requests) {
		fgs->media_fd = open(drv->converter.media_path,
				     O_RDWR | O_CLOEXEC);
		if (fgs->media_fd < 0)
			goto fail;
	}

	fgs->output_format = (struct v4l2_format) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
	};
	fgs->output_format.fmt.pix_mp.pixelformat = src->pixelformat;
	fgs->output_format.fmt.pix_mp.width = src->width;
	fgs->output_format.fmt.pix_mp.height = src->height;
	fgs->output_format.fmt.pix_mp.num_planes = 1;
	if (ioctl(fgs->video_fd, VIDIOC_S_FMT, &fgs->output_format) < 0)
		goto fail;

	if (fgs->output_format.fmt.pix_mp.pixelformat != src->pixelformat ||
	    fgs->output_format.fmt.pix_mp.width != src->width ||
	    fgs->output_format.fmt.pix_mp.height != src->height ||
	    fgs->output_format.fmt.pix_mp.num_planes != 1 ||
	    src->plane_size[0] < fgs->output_format.fmt.pix_mp.plane_fmt[0].sizeimage)
		goto fail;

	if (!src->info->interchange) {
		if (fgs->output_format.fmt.pix_mp.plane_fmt[0].bytesperline != src->pitch)
			goto fail;
		if (src->has_layout) {
			uint64_t expected_uv_off = (uint64_t)src->pitch * src->height;

			if (!v4l2r_modifier_is_linear(src->drm_modifier) ||
			    src->plane_obj[0] != 0 || src->plane_obj[1] != 0 ||
			    src->plane_offset[0] != 0 ||
			    src->plane_pitch[0] != src->pitch ||
			    src->plane_pitch[1] != src->pitch ||
			    src->plane_offset[1] != expected_uv_off)
				goto fail;
		}
	}

	fgs->capture_format = (struct v4l2_format) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
	};
	fgs->capture_format.fmt.pix_mp.pixelformat = dst_pixfmt;
	fgs->capture_format.fmt.pix_mp.width = src->width;
	fgs->capture_format.fmt.pix_mp.height = src->height;
	fgs->capture_format.fmt.pix_mp.num_planes = 1;
	if (ioctl(fgs->video_fd, VIDIOC_S_FMT, &fgs->capture_format) < 0)
		goto fail;

	if (fgs->capture_format.fmt.pix_mp.pixelformat != dst_pixfmt ||
	    fgs->capture_format.fmt.pix_mp.width != src->width ||
	    fgs->capture_format.fmt.pix_mp.height != src->height ||
	    fgs->capture_format.fmt.pix_mp.num_planes != 1)
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = V4L2R_FGS_SLOTS,
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(fgs->video_fd, VIDIOC_REQBUFS, &reqbufs) < 0 ||
	    reqbufs.count < 1)
		goto fail;
	out_count = reqbufs.count;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = V4L2R_FGS_SLOTS,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (ioctl(fgs->video_fd, VIDIOC_REQBUFS, &reqbufs) < 0 ||
	    reqbufs.count < 1)
		goto fail;
	cap_count = reqbufs.count;

	fgs->nb_slots = out_count < cap_count ? out_count : cap_count;
	if (fgs->nb_slots > V4L2R_FGS_SLOTS)
		fgs->nb_slots = V4L2R_FGS_SLOTS;

	if (use_requests) {
		for (unsigned int i = 0; i < fgs->nb_slots; i++) {
			if (ioctl(fgs->media_fd, MEDIA_IOC_REQUEST_ALLOC,
				  &fgs->request_fds[i]) < 0 ||
			    fgs->request_fds[i] < 0)
				goto fail;
		}
	}

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (ioctl(fgs->video_fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (ioctl(fgs->video_fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;

	fgs->configured = true;
	fgs->use_requests = use_requests;
	return VA_STATUS_SUCCESS;

fail:
	fgs_teardown_locked(fgs, false);
	return VA_STATUS_ERROR_OPERATION_FAILED;
}

static VAStatus fgs_submit_m2m_locked(struct v4l2r_context *ctx,
				      struct v4l2r_fgs *fgs,
				      const struct v4l2r_frame_view *src,
				      int src_capture_index,
				      struct v4l2r_surface *dst,
				      const struct v4l2_ctrl_av1_film_grain *fg,
				      bool use_requests,
				      bool allow_blocking)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_buffer buffer;
	uint32_t dst_bpl = fgs->capture_format.fmt.pix_mp.plane_fmt[0].bytesperline;
	uint32_t dst_size = fgs->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage;
	uint32_t dst_pixfmt = fgs->capture_format.fmt.pix_mp.pixelformat;
	unsigned int slot;
	VAStatus status;

	/* Reap any already-finished slots without blocking. */
	while (fgs->busy) {
		int r = fgs_reap_one_locked(fgs, false);
		if (r < 0)
			return VA_STATUS_ERROR_OPERATION_FAILED;
		if (r == 0)
			break;
	}

	/* Ensure dst itself does not still have an in-flight FGS write. */
	while (fgs_dst_in_flight_locked(fgs, dst)) {
		if (!allow_blocking)
			return VA_STATUS_ERROR_SURFACE_BUSY;
		if (fgs_reap_one_locked(fgs, true) < 0)
			return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	slot = fgs->next_slot;
	if (fgs->busy & (1u << slot)) {
		if (!allow_blocking) {
			bool found = false;

			for (unsigned int i = 0; i < fgs->nb_slots; i++) {
				if (!(fgs->busy & (1u << i))) {
					slot = i;
					found = true;
					break;
				}
			}
			if (!found)
				return VA_STATUS_ERROR_SURFACE_BUSY;
		} else {
			while (fgs->busy & (1u << slot)) {
				if (fgs_reap_one_locked(fgs, true) < 0)
					return VA_STATUS_ERROR_OPERATION_FAILED;
			}
		}
	}

	status = v4l2r_surface_alloc_scaler_backing(ctx->drv, dst, dst_pixfmt,
						    src->width, src->height,
						    dst_bpl, dst_size);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (use_requests) {
		struct v4l2_ctrl_av1_film_grain zero_fg = {0};
		const struct v4l2_ctrl_av1_film_grain *cfg = fg ? fg : &zero_fg;
		struct v4l2_ext_control ctrl = {
			.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
			.ptr = (void *)cfg,
			.size = sizeof(*cfg),
		};
		struct v4l2_ext_controls ctrls = {
			.which = V4L2_CTRL_WHICH_REQUEST_VAL,
			.request_fd = fgs->request_fds[slot],
			.count = 1,
			.controls = &ctrl,
		};

		if (fgs->request_fds[slot] < 0) {
			if (ioctl(fgs->media_fd, MEDIA_IOC_REQUEST_ALLOC,
				  &fgs->request_fds[slot]) < 0 ||
			    fgs->request_fds[slot] < 0)
				return VA_STATUS_ERROR_OPERATION_FAILED;
			ctrls.request_fd = fgs->request_fds[slot];
		}

		if (ioctl(fgs->video_fd, VIDIOC_S_EXT_CTRLS, &ctrls) < 0) {
			v4l2r_trace("AV1 FGS: S_EXT_CTRLS failed: %s\n",
				    strerror(errno));
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
	}

	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = src->dmabuf_fd[0];
	planes[0].length = src->plane_size[0];
	planes[0].bytesused =
		fgs->output_format.fmt.pix_mp.plane_fmt[0].sizeimage;
	buffer = (struct v4l2_buffer) {
		.index = slot,
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (use_requests) {
		buffer.flags = V4L2_BUF_FLAG_REQUEST_FD;
		buffer.request_fd = fgs->request_fds[slot];
	}
	if (ioctl(fgs->video_fd, VIDIOC_QBUF, &buffer) < 0) {
		v4l2r_trace("AV1 FGS: QBUF(OUT slot=%u req=%d) failed: %s\n",
			    slot, use_requests, strerror(errno));
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = dst->backing->dmabuf_fd[0];
	planes[0].length = dst->backing->plane_size[0];
	buffer = (struct v4l2_buffer) {
		.index = slot,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (ioctl(fgs->video_fd, VIDIOC_QBUF, &buffer) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (use_requests) {
		if (ioctl(fgs->request_fds[slot], MEDIA_REQUEST_IOC_QUEUE) < 0) {
			v4l2r_trace("AV1 FGS: MEDIA_REQUEST_IOC_QUEUE failed: %s\n",
				    strerror(errno));
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
	}

	fgs->jobs[slot].src_capture_index = src_capture_index;
	fgs->jobs[slot].dst = dst;
	fgs->busy |= (1u << slot);
	fgs->next_slot = (slot + 1) % fgs->nb_slots;
	dst->fgs_pending = true;

	return VA_STATUS_SUCCESS;
}

struct fgs_linear_planes {
	uint8_t *y;
	uint8_t *uv;
	uint32_t y_pitch;
	uint32_t uv_pitch;
};

static bool fgs_resolve_linear_planes(const struct v4l2r_frame_view *view,
				      size_t y_row_bytes, size_t uv_row_bytes,
				      uint32_t height, uint32_t uv_height,
				      struct fgs_linear_planes *out)
{
	unsigned int y_obj = 0, uv_obj = 0;
	uint64_t y_off = 0, uv_off;
	uint32_t y_pitch, uv_pitch;
	uint64_t y_end, uv_end;

	if (!view->info || view->info->interchange)
		return false;
	if (view->has_layout && !v4l2r_modifier_is_linear(view->drm_modifier))
		return false;

	if (view->has_layout) {
		y_obj = view->plane_obj[0];
		uv_obj = view->plane_obj[1];
		y_off = view->plane_offset[0];
		uv_off = view->plane_offset[1];
		y_pitch = view->plane_pitch[0];
		uv_pitch = view->plane_pitch[1];
	} else {
		y_pitch = view->pitch;
		uv_pitch = view->pitch;
		uv_off = (uint64_t)y_pitch * view->height;
	}

	if (y_obj >= view->nb_planes || uv_obj >= view->nb_planes)
		return false;
	if (!view->map[y_obj] || !view->map[uv_obj])
		return false;
	if (y_pitch < y_row_bytes || uv_pitch < uv_row_bytes)
		return false;

	y_end = y_off + (height ? (uint64_t)(height - 1) * y_pitch + y_row_bytes : 0);
	uv_end = uv_off + (uv_height ? (uint64_t)(uv_height - 1) * uv_pitch + uv_row_bytes : 0);
	if (y_end < y_off || y_end > view->plane_size[y_obj])
		return false;
	if (uv_end < uv_off || uv_end > view->plane_size[uv_obj])
		return false;

	out->y = (uint8_t *)view->map[y_obj] + y_off;
	out->uv = (uint8_t *)view->map[uv_obj] + uv_off;
	out->y_pitch = y_pitch;
	out->uv_pitch = uv_pitch;
	return true;
}

static VAStatus fgs_cpu_fallback_copy(struct v4l2r_context *ctx,
				      struct v4l2r_surface *src,
				      struct v4l2r_surface *dst)
{
	struct v4l2r_frame_view src_view, dst_view;
	struct fgs_linear_planes sp, dp;
	size_t y_row_bytes, uv_row_bytes;
	uint32_t width, height, uv_height;
	VAStatus status;

	if (src->capture_index >= 0)
		status = v4l2r_surface_capture_view(src, true, &src_view);
	else
		status = v4l2r_surface_view(ctx->drv, src, true, &src_view);
	if (status != VA_STATUS_SUCCESS)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	/* A vaDeriveImage() probe (FFmpeg tests one on an unused pool
	 * surface) leaves linear backing that cannot take an Interchange
	 * copy; the scaler path replaces it, do the same here. */
	if (src_view.info && src_view.info->interchange)
		v4l2r_surface_drop_derive_probe(ctx->drv, dst);

	bool had_backing = dst->backing != NULL;

	status = v4l2r_surface_view(ctx->drv, dst, true, &dst_view);
	if (status != VA_STATUS_SUCCESS)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (dst->backing) {
		pthread_mutex_lock(&ctx->drv->mutex);
		if (!had_backing) {
			dst->backing->av1_display = false;
			dst->backing->derive_probe = false;
			dst->backing->fgs_backing = true;
		} else if (!dst->backing->imported && !dst->backing->exported &&
			   !dst->backing->av1_display && !dst->image_refs &&
			   dst->capture_index < 0) {
			dst->backing->derive_probe = false;
			dst->backing->fgs_backing = true;
		}
		pthread_mutex_unlock(&ctx->drv->mutex);
	}

	/* Interchange is compressed: only a byte copy between identical
	 * layouts keeps it valid. This is the clean frame the scaler copy
	 * would have written; it is what frames past the scaler's size limit
	 * (MSR23: 4096 a side and 3840x2160 pixels, so DCI 4K and 8K) get
	 * when the pool keeps Interchange. */
	if (src_view.info && src_view.info->interchange) {
		uint64_t size;

		if (!v4l2r_interchange_views_match(&src_view, &dst_view, &size))
			return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
		if (!src_view.map[0] || !dst_view.map[0])
			return VA_STATUS_ERROR_OPERATION_FAILED;
		if (dst_view.map[0] != src_view.map[0])
			memcpy(dst_view.map[0], src_view.map[0], size);
		return VA_STATUS_SUCCESS;
	}

	if (src_view.pixelformat != dst_view.pixelformat ||
	    src_view.width != dst_view.width ||
	    src_view.height != dst_view.height)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	width = src_view.width;
	height = src_view.height;
	uv_height = (height + 1) / 2;

	if (src_view.pixelformat == V4L2_PIX_FMT_NV12) {
		y_row_bytes = width;
		uv_row_bytes = ((size_t)width + 1) & ~(size_t)1;
	}
#if HAVE_V4L2_PIX_FMT_P010
	else if (src_view.pixelformat == V4L2_PIX_FMT_P010) {
		y_row_bytes = (size_t)width * 2;
		uv_row_bytes = (((size_t)width + 1) & ~(size_t)1) * 2;
	}
#endif
	else {
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	}

	if (!fgs_resolve_linear_planes(&src_view, y_row_bytes, uv_row_bytes,
				       height, uv_height, &sp) ||
	    !fgs_resolve_linear_planes(&dst_view, y_row_bytes, uv_row_bytes,
				       height, uv_height, &dp))
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	for (uint32_t y = 0; y < height; y++)
		memcpy(dp.y + (size_t)y * dp.y_pitch,
		       sp.y + (size_t)y * sp.y_pitch, y_row_bytes);
	for (uint32_t y = 0; y < uv_height; y++)
		memcpy(dp.uv + (size_t)y * dp.uv_pitch,
		       sp.uv + (size_t)y * sp.uv_pitch, uv_row_bytes);

	return VA_STATUS_SUCCESS;
}

/* Execute a pending FGS job whose source decode has already completed.
 * Caller holds ctx->mutex. When allow_blocking is false, returns
 * VA_STATUS_ERROR_SURFACE_BUSY without clearing p->active if hardware
 * submission or reconfiguration would wait. When allow_cpu_fallback is
 * false, defers CPU fallback copy as well. */
/*
 * Pick the scaler destination format for a film grain (or clean copy) job.
 *
 * A display surface may already hold Apple Interchange (AX12/AX03): an
 * imported or exported Interchange pool, which clients may export before
 * the first picture signals grain. When the scaler writes Interchange the
 * job lands in that same layout: no linear twin, no reallocation under an
 * exported descriptor. (AV1 pools up to 4K are linear, see
 * v4l2r_av1_keeps_linear().)
 * A surface that already has linear backing keeps NV12/P010; older scalers
 * that only read Interchange keep the linear destination too.
 */
static uint32_t fgs_dst_pixfmt(struct v4l2r_driver *drv,
			       const struct v4l2r_frame_view *src,
			       const struct v4l2r_surface *dst)
{
	const struct v4l2r_format_info *src_info = src->info;
	bool tenbit = src->pixelformat == V4L2_PIX_FMT_APPLE_AX03 ||
		      src->pixelformat == V4L2_PIX_FMT_P010 ||
		      (src_info && src_info->bit_depth > 8);
	uint32_t interchange = tenbit ? V4L2_PIX_FMT_APPLE_AX03 :
					V4L2_PIX_FMT_APPLE_AX12;
	uint32_t linear = V4L2_PIX_FMT_NV12;

#if HAVE_V4L2_PIX_FMT_P010
	if (tenbit)
		linear = V4L2_PIX_FMT_P010;
#endif

	if (dst->backing) {
		uint32_t have = dst->backing->pixelformat;

		if (have == interchange && v4l2r_converter_writes(drv, have))
			return have;
		return linear;
	}

	if (src_info && src_info->interchange &&
	    src->pixelformat == interchange &&
	    v4l2r_converter_writes(drv, interchange))
		return interchange;

	return linear;
}

static VAStatus fgs_execute_pending_locked(struct v4l2r_context *ctx,
					   struct v4l2r_fgs *fgs,
					   struct v4l2r_fgs_pending *p,
					   bool allow_blocking,
					   bool allow_cpu_fallback)
{
	struct v4l2r_surface *src = p->src;
	struct v4l2r_surface *dst = p->dst;
	struct v4l2r_frame_view src_view;
	uint32_t dst_pixfmt;
	int src_capture_index = p->src_capture_index;
	bool dst_layout_mismatch = false;
	VAStatus status;

	if (!src || !dst) {
		p->active = false;
		return VA_STATUS_ERROR_INVALID_SURFACE;
	}

	if (src->decode_status != VA_STATUS_SUCCESS) {
		dst->decode_status = src->decode_status;
		dst->status = VASurfaceReady;
		dst->fgs_pending = false;
		p->active = false;
		return src->decode_status;
	}

	if (src->ctx == ctx && src->capture_index >= 0) {
		src_capture_index = src->capture_index;
		status = v4l2r_surface_capture_view(src, false, &src_view);
	} else {
		src_capture_index = -1;
		status = v4l2r_surface_view(ctx->drv, src, false, &src_view);
	}
	if (status != VA_STATUS_SUCCESS) {
		dst->decode_status = status;
		dst->status = VASurfaceReady;
		dst->fgs_pending = false;
		p->active = false;
		return status;
	}

	/* If dst was previously bound to a decoder CAPTURE buffer, detach it
	 * so v4l2r_surface_view() presents the FGS backing instead. */
	/* A clean split frame has one VA ID but two distinct buffers.
	 * Its CAPTURE slot remains a live reference after presentation. */
	if (dst != src && dst->ctx == ctx && dst->capture_index >= 0) {
		if (fgs_index_in_flight_locked(fgs, dst->capture_index)) {
			if (!allow_blocking)
				return VA_STATUS_ERROR_SURFACE_BUSY;
			status = fgs_drain_inflight_index_locked(fgs,
								 dst->capture_index);
			if (status != VA_STATUS_SUCCESS) {
				dst->decode_status = status;
				dst->status = VASurfaceReady;
				dst->fgs_pending = false;
				p->active = false;
				return status;
			}
		}
		v4l2r_context_release_capture(ctx, dst->capture_index);
	}

	dst_pixfmt = fgs_dst_pixfmt(ctx->drv, &src_view, dst);

	/* Primary path: zero-copy async M2M FGS via scaler + Request API. */
	if ((p->apply_grain || (fgs->configured && fgs->use_requests)) &&
	    src_view.nb_planes == 1 &&
	    v4l2r_converter_has_av1_fgs(ctx->drv) &&
	    v4l2r_converter_supports(ctx->drv, src_view.pixelformat)) {
		status = fgs_configure_locked(ctx, fgs, &src_view,
					      dst_pixfmt, true, allow_blocking);
		if (status == VA_STATUS_SUCCESS)
			status = fgs_submit_m2m_locked(ctx, fgs, &src_view,
						       src_capture_index, dst,
						       p->apply_grain ? &p->fg : NULL,
						       true, allow_blocking);
		if (status == VA_STATUS_SUCCESS) {
			p->active = false;
			v4l2r_trace("AV1 FGS %.4s -> %.4s %ux%u via %s + %s (grain=%d seed=%u)\n",
				    (const char *)&src_view.pixelformat,
				    (const char *)&dst_pixfmt,
				    src_view.width, src_view.height,
				    ctx->drv->converter.video_path,
				    ctx->drv->converter.media_path,
				    p->apply_grain, p->fg.grain_seed);
			return VA_STATUS_SUCCESS;
		}
		if (!allow_blocking && status == VA_STATUS_ERROR_SURFACE_BUSY)
			return VA_STATUS_ERROR_SURFACE_BUSY;
		if (status == VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT) {
			dst_layout_mismatch = true;
		} else {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_KERNEL,
				   "av1-fgs", 0,
				   "hardware AV1 FGS via %s failed, falling back to clean frame copy",
				   ctx->drv->converter.video_path);
			fgs_teardown_locked(fgs, true);
		}
	}

	/* Fallback 1: non-FGS M2M clean copy via scaler (handles AX12/AX03). */
	if (!dst_layout_mismatch && src_view.nb_planes == 1 &&
	    v4l2r_converter_supports(ctx->drv, src_view.pixelformat)) {
		status = fgs_configure_locked(ctx, fgs, &src_view,
					      dst_pixfmt, false, allow_blocking);
		if (status == VA_STATUS_SUCCESS)
			status = fgs_submit_m2m_locked(ctx, fgs, &src_view,
						       src_capture_index, dst,
						       NULL, false, allow_blocking);
		if (status == VA_STATUS_SUCCESS) {
			p->active = false;
			return VA_STATUS_SUCCESS;
		}
		if (!allow_blocking && status == VA_STATUS_ERROR_SURFACE_BUSY)
			return VA_STATUS_ERROR_SURFACE_BUSY;
		if (status == VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT)
			dst_layout_mismatch = true;
		else
			fgs_teardown_locked(fgs, true);
	}

	/* Defer CPU fallback out of non-blocking decode dequeue. */
	if (!allow_cpu_fallback)
		return VA_STATUS_ERROR_SURFACE_BUSY;

	/* Fallback 2: CPU copy for linear formats honoring pitches and offsets. */
	v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_UNSUPPORTED,
		   "av1-fgs-fallback", 0,
		   "AV1 FGS scaler unavailable, attempting linear CPU copy");
	status = fgs_cpu_fallback_copy(ctx, src, dst);
	p->active = false;
	dst->decode_status = status;
	dst->status = VASurfaceReady;
	dst->fgs_pending = false;
	return status;
}

static struct v4l2r_fgs_pending *
fgs_find_pending_dst_locked(struct v4l2r_fgs *fgs,
			    const struct v4l2r_surface *dst)
{
	for (unsigned int i = 0; i < V4L2R_FGS_PENDING_MAX; i++) {
		if (fgs->pending[i].active && fgs->pending[i].dst == dst)
			return &fgs->pending[i];
	}
	return NULL;
}

VAStatus v4l2r_fgs_schedule(struct v4l2r_context *ctx,
			    struct v4l2r_surface *src,
			    struct v4l2r_surface *dst,
			    const struct v4l2_ctrl_av1_film_grain *fg,
			    bool apply_grain)
{
	struct v4l2r_fgs *fgs;
	struct v4l2r_fgs_pending *slot = NULL;

	if (!src || !dst)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	pthread_mutex_lock(&ctx->mutex);
	if (!ctx->fgs) {
		ctx->fgs = calloc(1, sizeof(*ctx->fgs));
		if (ctx->fgs) {
			ctx->fgs->video_fd = -1;
			ctx->fgs->media_fd = -1;
			for (unsigned int i = 0; i < V4L2R_FGS_SLOTS; i++) {
				ctx->fgs->request_fds[i] = -1;
				ctx->fgs->jobs[i].src_capture_index = -1;
			}
		}
	}
	fgs = ctx->fgs;
	if (!fgs) {
		pthread_mutex_unlock(&ctx->mutex);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}

	/* Reuse an existing pending slot for the same dst, or allocate a free one. */
	slot = fgs_find_pending_dst_locked(fgs, dst);
	if (!slot) {
		for (unsigned int i = 0; i < V4L2R_FGS_PENDING_MAX; i++) {
			if (!fgs->pending[i].active) {
				slot = &fgs->pending[i];
				break;
			}
		}
	}
	if (!slot) {
		pthread_mutex_unlock(&ctx->mutex);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	slot->active = true;
	slot->src = src;
	slot->src_capture_index = (src->ctx == ctx) ? src->capture_index : -1;
	slot->dst = dst;
	if (fg)
		slot->fg = *fg;
	else
		memset(&slot->fg, 0, sizeof(slot->fg));
	slot->apply_grain = apply_grain;

	dst->ctx = ctx;
	dst->status = VASurfaceRendering;
	dst->decode_status = VA_STATUS_SUCCESS;
	dst->fgs_pending = true;
	pthread_mutex_unlock(&ctx->mutex);

	return VA_STATUS_SUCCESS;
}

static void fgs_reap_nonblocking_locked(struct v4l2r_fgs *fgs)
{
	while (fgs && fgs->busy) {
		int ret = fgs_reap_one_locked(fgs, false);
		if (ret < 0) {
			fgs_teardown_locked(fgs, true);
			break;
		}
		if (ret == 0)
			break;
	}
}

static void fgs_pump_pending_locked(struct v4l2r_context *ctx,
				    bool allow_cpu_fallback)
{
	struct v4l2r_fgs *fgs = ctx ? ctx->fgs : NULL;

	if (!fgs)
		return;

	for (unsigned int i = 0; i < V4L2R_FGS_PENDING_MAX; i++) {
		struct v4l2r_fgs_pending *p = &fgs->pending[i];

		if (!p->active)
			continue;
		if (p->src_capture_index >= 0 &&
		    (ctx->queued_capture & (UINT64_C(1) << p->src_capture_index)))
			continue;
		if (p->dst && p->dst->ctx == ctx && p->dst->capture_index >= 0 &&
		    (ctx->queued_capture & (UINT64_C(1) << p->dst->capture_index)))
			continue;
		(void)fgs_execute_pending_locked(ctx, fgs, p, false,
						 allow_cpu_fallback);
	}
}

void v4l2r_fgs_kick_locked(struct v4l2r_context *ctx, int capture_index)
{
	struct v4l2r_fgs *fgs = ctx ? ctx->fgs : NULL;

	if (!fgs || capture_index < 0)
		return;

	fgs_reap_nonblocking_locked(fgs);
	fgs_pump_pending_locked(ctx, false);
}

void v4l2r_fgs_reap(struct v4l2r_context *ctx)
{
	if (!ctx || !ctx->fgs)
		return;

	pthread_mutex_lock(&ctx->mutex);
	fgs_reap_nonblocking_locked(ctx->fgs);
	fgs_pump_pending_locked(ctx, true);
	fgs_reap_nonblocking_locked(ctx->fgs);
	pthread_mutex_unlock(&ctx->mutex);
}

VAStatus v4l2r_fgs_wait(struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx = surface ? surface->ctx : NULL;
	VAStatus status = VA_STATUS_SUCCESS;

	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (!ctx || !ctx->fgs) {
		surface->fgs_pending = false;
		return surface->decode_status;
	}

	for (;;) {
		pthread_mutex_lock(&ctx->mutex);
		if (!surface->fgs_pending || !ctx->fgs) {
			status = surface->decode_status;
			pthread_mutex_unlock(&ctx->mutex);
			return status;
		}

		struct v4l2r_fgs *fgs = ctx->fgs;
		struct v4l2r_fgs_pending *p = fgs_find_pending_dst_locked(fgs, surface);

		if (p) {
			int src_idx = p->src_capture_index;
			int dst_idx = (surface->ctx == ctx) ? surface->capture_index : -1;

			if (src_idx >= 0 &&
			    (ctx->queued_capture & (UINT64_C(1) << src_idx))) {
				pthread_mutex_unlock(&ctx->mutex);
				status = v4l2r_sync_capture(ctx, src_idx);
				if (status != VA_STATUS_SUCCESS) {
					pthread_mutex_lock(&ctx->mutex);
					p = ctx->fgs ? fgs_find_pending_dst_locked(ctx->fgs, surface) : NULL;
					if (p)
						p->active = false;
					surface->decode_status = status;
					surface->status = VASurfaceReady;
					surface->fgs_pending = false;
					pthread_mutex_unlock(&ctx->mutex);
					return status;
				}
				continue;
			}
			if (dst_idx >= 0 &&
			    (ctx->queued_capture & (UINT64_C(1) << dst_idx))) {
				pthread_mutex_unlock(&ctx->mutex);
				status = v4l2r_sync_capture(ctx, dst_idx);
				if (status != VA_STATUS_SUCCESS) {
					pthread_mutex_lock(&ctx->mutex);
					p = ctx->fgs ? fgs_find_pending_dst_locked(ctx->fgs, surface) : NULL;
					if (p)
						p->active = false;
					surface->decode_status = status;
					surface->status = VASurfaceReady;
					surface->fgs_pending = false;
					pthread_mutex_unlock(&ctx->mutex);
					return status;
				}
				continue;
			}

			status = fgs_execute_pending_locked(ctx, fgs, p, true, true);
			if (!surface->fgs_pending) {
				status = surface->decode_status;
				pthread_mutex_unlock(&ctx->mutex);
				return status;
			}
		}

		if (surface->fgs_pending && fgs->busy) {
			int ret = fgs_reap_one_locked(fgs, true);
			if (ret < 0) {
				fgs_teardown_locked(fgs, true);
				status = VA_STATUS_ERROR_OPERATION_FAILED;
				pthread_mutex_unlock(&ctx->mutex);
				return status;
			}
			pthread_mutex_unlock(&ctx->mutex);
			continue;
		}

		surface->fgs_pending = false;
		surface->status = VASurfaceReady;
		status = surface->decode_status;
		pthread_mutex_unlock(&ctx->mutex);
		return status;
	}
}

static VAStatus fgs_drain_matching(struct v4l2r_context *ctx,
				   int capture_index,
				   const struct v4l2r_surface *src_surface)
{
	VAStatus status = VA_STATUS_SUCCESS;

	if (!ctx || !ctx->fgs)
		return VA_STATUS_SUCCESS;

	for (;;) {
		struct v4l2r_fgs_pending *match = NULL;

		pthread_mutex_lock(&ctx->mutex);
		if (!ctx->fgs) {
			pthread_mutex_unlock(&ctx->mutex);
			return status;
		}

		for (unsigned int i = 0; i < V4L2R_FGS_PENDING_MAX; i++) {
			struct v4l2r_fgs_pending *p = &ctx->fgs->pending[i];

			if (!p->active)
				continue;
			if ((capture_index >= 0 &&
			     p->src_capture_index == capture_index) ||
			    (src_surface && p->src == src_surface)) {
				match = p;
				break;
			}
		}

		if (!match) {
			if (capture_index >= 0) {
				VAStatus ds = fgs_drain_inflight_index_locked(
					ctx->fgs, capture_index);
				if (status == VA_STATUS_SUCCESS)
					status = ds;
			}
			pthread_mutex_unlock(&ctx->mutex);
			return status;
		}

		int src_idx = match->src_capture_index;
		struct v4l2r_surface *dst = match->dst;
		int dst_idx = (dst && dst->ctx == ctx) ? dst->capture_index : -1;

		if (src_idx >= 0 &&
		    (ctx->queued_capture & (UINT64_C(1) << src_idx))) {
			pthread_mutex_unlock(&ctx->mutex);
			VAStatus ss = v4l2r_sync_capture(ctx, src_idx);
			if (ss != VA_STATUS_SUCCESS) {
				pthread_mutex_lock(&ctx->mutex);
				if (ctx->fgs && match->active && match->dst == dst) {
					match->active = false;
					if (dst) {
						dst->decode_status = ss;
						dst->status = VASurfaceReady;
						dst->fgs_pending = false;
					}
				}
				pthread_mutex_unlock(&ctx->mutex);
				if (status == VA_STATUS_SUCCESS)
					status = ss;
			}
			continue;
		}
		if (dst_idx >= 0 &&
		    (ctx->queued_capture & (UINT64_C(1) << dst_idx))) {
			pthread_mutex_unlock(&ctx->mutex);
			(void)v4l2r_sync_capture(ctx, dst_idx);
			continue;
		}

		(void)fgs_execute_pending_locked(ctx, ctx->fgs, match, true, true);
		pthread_mutex_unlock(&ctx->mutex);
	}
}

VAStatus v4l2r_fgs_drain_index(struct v4l2r_context *ctx, int capture_index)
{
	if (!ctx || !ctx->fgs || capture_index < 0)
		return VA_STATUS_SUCCESS;
	return fgs_drain_matching(ctx, capture_index, NULL);
}

VAStatus v4l2r_fgs_drain_surface(struct v4l2r_context *ctx,
				 struct v4l2r_surface *surface)
{
	if (!ctx || !ctx->fgs || !surface)
		return VA_STATUS_SUCCESS;
	return fgs_drain_matching(ctx, surface->capture_index, surface);
}

void v4l2r_fgs_drain_all(struct v4l2r_context *ctx)
{
	if (!ctx || !ctx->fgs)
		return;

	for (;;) {
		struct v4l2r_fgs_pending *match = NULL;

		pthread_mutex_lock(&ctx->mutex);
		if (!ctx->fgs) {
			pthread_mutex_unlock(&ctx->mutex);
			return;
		}
		for (unsigned int i = 0; i < V4L2R_FGS_PENDING_MAX; i++) {
			if (ctx->fgs->pending[i].active) {
				match = &ctx->fgs->pending[i];
				break;
			}
		}
		if (!match) {
			(void)fgs_drain_inflight_all_locked(ctx->fgs);
			pthread_mutex_unlock(&ctx->mutex);
			return;
		}
		(void)fgs_execute_pending_locked(ctx, ctx->fgs, match, true, true);
		pthread_mutex_unlock(&ctx->mutex);
	}
}
#else
void v4l2r_fgs_kick_locked(struct v4l2r_context *ctx, int capture_index)
{
	(void)ctx;
	(void)capture_index;
}

void v4l2r_fgs_reap(struct v4l2r_context *ctx)
{
	(void)ctx;
}

VAStatus v4l2r_fgs_wait(struct v4l2r_surface *surface)
{
	if (surface)
		surface->fgs_pending = false;
	return surface ? surface->decode_status : VA_STATUS_SUCCESS;
}

VAStatus v4l2r_fgs_drain_index(struct v4l2r_context *ctx, int capture_index)
{
	(void)ctx;
	(void)capture_index;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_fgs_drain_surface(struct v4l2r_context *ctx,
				 struct v4l2r_surface *surface)
{
	(void)ctx;
	(void)surface;
	return VA_STATUS_SUCCESS;
}

void v4l2r_fgs_drain_all(struct v4l2r_context *ctx)
{
	(void)ctx;
}
#endif
