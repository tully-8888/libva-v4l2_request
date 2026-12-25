/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Offline unit tests for AV1 film grain synthesis review fixes:
 * - no-grain unspecified current_display_picture ignored
 * - non-blocking EndPicture with deferred/async FGS and SyncSurface ordering
 * - imported display surface layout validation (scaler) and row-by-row CPU copy
 * - DestroySurfaces lifetime protection for active AV1 display_target
 */
#define _GNU_SOURCE
#include <assert.h>
#include <drm_fourcc.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/media.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <va/va_drmcommon.h>
#include "v4l2_request.h"

#define TEST_W 128
#define TEST_H 64
#define TEST_SIZE (TEST_W * TEST_H * 3 / 2)

/* --- in-memory mock decoder + mock scaler --- */

static int dec_video_fd = -1;
static int dec_media_fd = -1;

static bool dec_capture_ready = true;
static bool scaler_capture_ready = true;

static unsigned int dec_fifo_out[64], dec_fifo_out_head, dec_fifo_out_tail;
static unsigned int dec_fifo_cap[64], dec_fifo_cap_head, dec_fifo_cap_tail;
static unsigned int scaler_fifo_out[64], scaler_fifo_out_head, scaler_fifo_out_tail;
static unsigned int scaler_fifo_cap[64], scaler_fifo_cap_head, scaler_fifo_cap_tail;

static unsigned int dec_dqbuf_cap_calls;
static unsigned int scaler_qbuf_out_calls;
static int scaler_dst_fd[2];
static unsigned int scaler_qbuf_cap_calls;
static unsigned int scaler_dqbuf_out_calls;
static unsigned int scaler_dqbuf_cap_calls;
static unsigned int scaler_req_queue_calls;
static unsigned int scaler_poll_calls;
static unsigned int dec_naps;
static bool dec_write_fence, dec_error, dec_dq_error;
static unsigned int scaler_stops;
static uint32_t scaler_cap_pixfmt;

static int mock_src_memfd = -1;
static uint8_t *mock_src_map;

static int alloc_dummy_fd(void)
{
	int fd = open("/dev/null", O_RDWR | O_CLOEXEC);
	assert(fd >= 0);
	return fd;
}

static void reset_mock_state(void)
{
	dec_naps = 0;
	dec_write_fence = dec_error = dec_dq_error = false;
	scaler_stops = 0;
	dec_capture_ready = true;
	scaler_capture_ready = true;
	dec_fifo_out_head = dec_fifo_out_tail = 0;
	dec_fifo_cap_head = dec_fifo_cap_tail = 0;
	scaler_fifo_out_head = scaler_fifo_out_tail = 0;
	scaler_fifo_cap_head = scaler_fifo_cap_tail = 0;
	dec_dqbuf_cap_calls = 0;
	scaler_qbuf_out_calls = 0;
	scaler_qbuf_cap_calls = 0;
	scaler_dqbuf_out_calls = 0;
	scaler_dqbuf_cap_calls = 0;
	scaler_req_queue_calls = 0;
	scaler_poll_calls = 0;
	scaler_cap_pixfmt = 0;
}

static struct v4l2r_context *ctx;

static bool is_decoder_fd(int fd)
{
	if (fd < 0)
		return false;
	if (fd == dec_video_fd || fd == dec_media_fd)
		return true;
	if (ctx) {
		for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
			if (ctx->output[i].request_fd == fd)
				return true;
		}
	}
	return false;
}

int __wrap_ioctl(int fd, unsigned long request, ...)
{
	va_list ap;
	va_start(ap, request);
	void *arg = va_arg(ap, void *);
	va_end(ap);

	switch (request) {
	case VIDIOC_QUERYCAP: {
		struct v4l2_capability *cap = arg;
		cap->capabilities = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
		return 0;
	}
	case VIDIOC_G_FMT:
	case VIDIOC_S_FMT: {
		struct v4l2_format *fmt = arg;
		if (request == VIDIOC_S_FMT && !is_decoder_fd(fd) &&
		    fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			scaler_cap_pixfmt = fmt->fmt.pix_mp.pixelformat;
		if (V4L2_TYPE_IS_MULTIPLANAR(fmt->type)) {
			struct v4l2_pix_format_mplane *pix = &fmt->fmt.pix_mp;
			if (!pix->num_planes)
				pix->num_planes = 1;
			pix->plane_fmt[0].bytesperline = pix->width;
			pix->plane_fmt[0].sizeimage =
				pix->plane_fmt[0].bytesperline * pix->height * 3 / 2;
		}
		return 0;
	}
	case VIDIOC_REQBUFS: {
		struct v4l2_requestbuffers *rb = arg;
		if (rb->count > V4L2R_FGS_SLOTS)
			rb->count = V4L2R_FGS_SLOTS;
		return 0;
	}
	case VIDIOC_EXPBUF: {
		struct v4l2_exportbuffer *eb = arg;
		if (is_decoder_fd(fd) && mock_src_memfd >= 0) {
			eb->fd = fcntl(mock_src_memfd, F_DUPFD_CLOEXEC, 0);
		} else {
			eb->fd = alloc_dummy_fd();
		}
		assert(eb->fd >= 0);
		return 0;
	}
	case MEDIA_IOC_REQUEST_ALLOC: {
		int *req_fd = arg;
		*req_fd = alloc_dummy_fd();
		return 0;
	}
	case MEDIA_REQUEST_IOC_REINIT:
		return 0;
	case MEDIA_REQUEST_IOC_QUEUE:
		if (!is_decoder_fd(fd))
			scaler_req_queue_calls++;
		return 0;
	case VIDIOC_S_EXT_CTRLS:
	case VIDIOC_STREAMON:
		return 0;
	case VIDIOC_STREAMOFF:
		if (!is_decoder_fd(fd))
			scaler_stops++;
		return 0;
	case VIDIOC_QBUF: {
		const struct v4l2_buffer *b = arg;
		if (is_decoder_fd(fd)) {
			if (V4L2_TYPE_IS_OUTPUT(b->type))
				dec_fifo_out[dec_fifo_out_tail++ % 64] = b->index;
			else
				dec_fifo_cap[dec_fifo_cap_tail++ % 64] = b->index;
		} else {
			if (V4L2_TYPE_IS_OUTPUT(b->type)) {
				scaler_qbuf_out_calls++;
				scaler_fifo_out[scaler_fifo_out_tail++ % 64] = b->index;
			} else {
				if (scaler_qbuf_cap_calls < 2)
					scaler_dst_fd[scaler_qbuf_cap_calls] = b->m.planes[0].m.fd;
				scaler_qbuf_cap_calls++;
				scaler_fifo_cap[scaler_fifo_cap_tail++ % 64] = b->index;
			}
		}
		return 0;
	}
	case VIDIOC_DQBUF: {
		struct v4l2_buffer *b = arg;
		if (is_decoder_fd(fd)) {
			if (V4L2_TYPE_IS_OUTPUT(b->type)) {
				if (dec_fifo_out_head == dec_fifo_out_tail) {
					errno = EAGAIN;
					return -1;
				}
				b->index = dec_fifo_out[dec_fifo_out_head++ % 64];
			} else {
				if (dec_dq_error) {
					errno = EIO;
					return -1;
				}
				if (!dec_capture_ready ||
				    dec_fifo_cap_head == dec_fifo_cap_tail) {
					errno = EAGAIN;
					return -1;
				}
				b->index = dec_fifo_cap[dec_fifo_cap_head++ % 64];
				dec_dqbuf_cap_calls++;
			}
		} else {
			if (V4L2_TYPE_IS_OUTPUT(b->type)) {
				if (scaler_fifo_out_head == scaler_fifo_out_tail) {
					errno = EAGAIN;
					return -1;
				}
				b->index = scaler_fifo_out[scaler_fifo_out_head++ % 64];
				scaler_dqbuf_out_calls++;
			} else {
				if (!scaler_capture_ready ||
				    scaler_fifo_cap_head == scaler_fifo_cap_tail) {
					errno = EAGAIN;
					return -1;
				}
				b->index = scaler_fifo_cap[scaler_fifo_cap_head++ % 64];
				scaler_dqbuf_cap_calls++;
			}
		}
		b->flags = is_decoder_fd(fd) && !V4L2_TYPE_IS_OUTPUT(b->type) &&
			   dec_error ? V4L2_BUF_FLAG_ERROR : 0;
		return 0;
	}
	default:
		errno = ENOTTY;
		return -1;
	}
}

int __wrap_poll(struct pollfd *fds, nfds_t count, int timeout)
{
	/* The decode's write fence is pending on every dma-buf. */
	if (dec_write_fence && count == 1 && fds->events == POLLIN && !timeout)
		return 0;
	for (nfds_t i = 0; i < count; i++) {
		if (!is_decoder_fd(fds[i].fd))
			scaler_poll_calls++;
		fds[i].revents = fds[i].events;
	}
	return (int)count;
}

int __wrap___poll_chk(struct pollfd *fds, nfds_t count, int timeout, size_t size)
{
	assert(count <= size / sizeof(*fds));
	return __wrap_poll(fds, count, timeout);
}

/* EndPicture sleeps until the decoder has finished the frame. */
int __wrap_ppoll(struct pollfd *fds, nfds_t count, const struct timespec *timeout,
		 const sigset_t *mask)
{
	assert(count == 1 && fds->fd == dec_video_fd && timeout && !mask);
	dec_naps++;
	dec_capture_ready = true;
	fds->revents = fds->events;
	return 1;
}

int __wrap___ppoll_chk(struct pollfd *fds, nfds_t count, const struct timespec *timeout,
		       const sigset_t *mask, size_t size)
{
	assert(count <= size / sizeof(*fds));
	return __wrap_ppoll(fds, count, timeout, mask);
}

/* --- test harness --- */

static struct v4l2r_driver drv;
static struct VADriverContext va;
static VAContextID ctx_id;
static unsigned char output_mem[V4L2R_OUTPUT_BUFFERS][4096];

static void setup_ctx(bool enable_scaler, bool enable_fgs)
{
	memset(&drv, 0, sizeof(drv));
	memset(&va, 0, sizeof(va));
	reset_mock_state();

	assert(!pthread_mutex_init(&drv.mutex, NULL));
	assert(!pthread_mutex_init(&drv.api_mutex, NULL));
	assert(!v4l2r_handles_init(&drv.configs, V4L2R_ID_OFFSET_CONFIG));
	assert(!v4l2r_handles_init(&drv.contexts, V4L2R_ID_OFFSET_CONTEXT));
	assert(!v4l2r_handles_init(&drv.surfaces, V4L2R_ID_OFFSET_SURFACE));
	assert(!v4l2r_handles_init(&drv.buffers, V4L2R_ID_OFFSET_BUFFER));
	assert(!v4l2r_handles_init(&drv.images, V4L2R_ID_OFFSET_IMAGE));

	drv.converter_probed = true;
	drv.has_converter = enable_scaler;
	if (enable_scaler) {
		snprintf(drv.converter.video_path, sizeof(drv.converter.video_path),
			 "/dev/null");
		snprintf(drv.converter.media_path, sizeof(drv.converter.media_path),
			 "/dev/null");
		drv.converter.pixelformats[0] = V4L2_PIX_FMT_NV12;
		drv.converter.nb_pixelformats = 1;
		drv.converter.has_av1_film_grain = enable_fgs;
	}

	va.pDriverData = &drv;

	ctx_id = v4l2r_handles_alloc(&drv.contexts, sizeof(*ctx));
	assert(ctx_id != VA_INVALID_ID);
	ctx = V4L2R_CONTEXT(&drv, ctx_id);
	assert(ctx);
	ctx->drv = &drv;
	ctx->id = ctx_id;
	ctx->codec = &v4l2r_codec_av1;
	assert(!pthread_mutex_init(&ctx->mutex, NULL));

	dec_video_fd = alloc_dummy_fd();
	dec_media_fd = alloc_dummy_fd();
	ctx->video_fd = dec_video_fd;
	ctx->media_fd = dec_media_fd;
	ctx->av1_submit_at_end = true;
	ctx->streaming = true;
	ctx->output_streaming = true;
	ctx->capture_memory = V4L2_MEMORY_MMAP;

	ctx->output_format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	ctx->output_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_AV1_FRAME;
	ctx->output_format.fmt.pix_mp.width = TEST_W;
	ctx->output_format.fmt.pix_mp.height = TEST_H;
	ctx->output_format.fmt.pix_mp.num_planes = 1;
	ctx->output_format.fmt.pix_mp.plane_fmt[0].sizeimage = sizeof(output_mem[0]);

	ctx->capture_format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	ctx->capture_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	ctx->capture_format.fmt.pix_mp.width = TEST_W;
	ctx->capture_format.fmt.pix_mp.height = TEST_H;
	ctx->capture_format.fmt.pix_mp.num_planes = 1;
	ctx->capture_format.fmt.pix_mp.plane_fmt[0].bytesperline = TEST_W;
	ctx->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = TEST_SIZE;

	for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
		ctx->output[i].index = i;
		ctx->output[i].addr = output_mem[i];
		ctx->output[i].size = sizeof(output_mem[i]);
		ctx->output[i].request_fd = alloc_dummy_fd();
	}

	ctx->codec_priv = calloc(1, ctx->codec->priv_size);
	assert(ctx->codec_priv);
	assert(ctx->codec->init(ctx) == VA_STATUS_SUCCESS);
}

static VASurfaceID alloc_bound_surface(void)
{
	VASurfaceID id = v4l2r_handles_alloc(&drv.surfaces, sizeof(struct v4l2r_surface));
	struct v4l2r_surface *s = V4L2R_SURFACE(&drv, id);
	unsigned int idx = ctx->nb_captures++;

	assert(id != VA_INVALID_ID && s && idx < V4L2R_MAX_CAPTURE_BUFFERS);
	s->id = id;
	s->ctx = ctx;
	s->width = TEST_W;
	s->height = TEST_H;
	s->rt_format = VA_RT_FORMAT_YUV420;
	s->capture_index = (int)idx;
	s->status = VASurfaceReady;
	s->decode_status = VA_STATUS_SUCCESS;

	ctx->captures[idx].surface = s;
	ctx->captures[idx].nb_planes = 1;
	ctx->captures[idx].plane_size[0] = TEST_SIZE;
	for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++)
		ctx->captures[idx].dmabuf_fd[p] = -1;
	if (mock_src_map)
		ctx->captures[idx].map[0] = mock_src_map;
	return id;
}

static VASurfaceID alloc_unbound_surface(void)
{
	VASurfaceID id = v4l2r_handles_alloc(&drv.surfaces, sizeof(struct v4l2r_surface));
	struct v4l2r_surface *s = V4L2R_SURFACE(&drv, id);

	assert(id != VA_INVALID_ID && s);
	s->id = id;
	s->width = TEST_W;
	s->height = TEST_H;
	s->rt_format = VA_RT_FORMAT_YUV420;
	s->capture_index = -1;
	s->status = VASurfaceReady;
	s->decode_status = VA_STATUS_SUCCESS;
	return id;
}

static void teardown_ctx(void)
{
	v4l2r_fgs_destroy(ctx);
	if (ctx->codec && ctx->codec->uninit)
		ctx->codec->uninit(ctx);
	free(ctx->codec_priv);
	for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
		if (ctx->output[i].request_fd >= 0)
			close(ctx->output[i].request_fd);
	}
	for (unsigned int i = 0; i < ctx->nb_captures; i++) {
		for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++) {
			if (ctx->captures[i].dmabuf_fd[p] >= 0)
				close(ctx->captures[i].dmabuf_fd[p]);
		}
	}
	if (dec_video_fd >= 0)
		close(dec_video_fd);
	if (dec_media_fd >= 0)
		close(dec_media_fd);
	dec_video_fd = -1;
	dec_media_fd = -1;
	pthread_mutex_destroy(&ctx->mutex);

	unsigned int iter = 0;
	struct v4l2r_surface *s;
	while ((s = v4l2r_handles_next(&drv.surfaces, &iter, NULL)))
		v4l2r_surface_free_backing(s);

	v4l2r_handles_destroy(&drv.images);
	v4l2r_handles_destroy(&drv.buffers);
	v4l2r_handles_destroy(&drv.surfaces);
	v4l2r_handles_destroy(&drv.contexts);
	v4l2r_handles_destroy(&drv.configs);
	pthread_mutex_destroy(&drv.api_mutex);
	pthread_mutex_destroy(&drv.mutex);
}

static VADecPictureParameterBufferAV1 make_key_pic(VASurfaceID current_frame,
						   VASurfaceID display_pic,
						   bool apply_grain)
{
	VADecPictureParameterBufferAV1 p;
	memset(&p, 0, sizeof(p));
	p.frame_width_minus1 = TEST_W - 1;
	p.frame_height_minus1 = TEST_H - 1;
	p.current_frame = current_frame;
	p.current_display_picture = display_pic;
	p.pic_info_fields.bits.frame_type = 0; /* KEY_FRAME */
	p.pic_info_fields.bits.show_frame = 1;
	p.pic_info_fields.bits.uniform_tile_spacing_flag = 1;
	p.tile_cols = 1;
	p.tile_rows = 1;
	p.width_in_sbs_minus_1[0] = (TEST_W + 63) / 64 - 1;
	p.height_in_sbs_minus_1[0] = (TEST_H + 63) / 64 - 1;
	p.primary_ref_frame = 7;
	for (int i = 0; i < 8; i++)
		p.ref_frame_map[i] = VA_INVALID_SURFACE;
	p.film_grain_info.film_grain_info_fields.bits.apply_grain = apply_grain ? 1 : 0;
	p.film_grain_info.grain_seed = 42;
	return p;
}

static VAStatus render_av1_buffers(const VADecPictureParameterBufferAV1 *pic,
				   bool with_slice)
{
	VABufferID pic_buf = VA_INVALID_ID;
	VABufferID slc_buf = VA_INVALID_ID;
	VABufferID dat_buf = VA_INVALID_ID;
	VAStatus st;

	st = v4l2r_CreateBuffer(&va, ctx_id, VAPictureParameterBufferType,
				sizeof(*pic), 1, (void *)pic, &pic_buf);
	assert(st == VA_STATUS_SUCCESS);
	st = v4l2r_RenderPicture(&va, ctx_id, &pic_buf, 1);
	v4l2r_DestroyBuffer(&va, pic_buf);
	if (st != VA_STATUS_SUCCESS || !with_slice)
		return st;

	static const uint8_t tile_bytes[16] = { 0x12, 0x34, 0x56, 0x78 };
	VASliceParameterBufferAV1 slc;
	memset(&slc, 0, sizeof(slc));
	slc.slice_data_size = sizeof(tile_bytes);
	slc.slice_data_offset = 0;
	slc.slice_data_flag = VA_SLICE_DATA_FLAG_ALL;
	slc.tile_row = 0;
	slc.tile_column = 0;

	st = v4l2r_CreateBuffer(&va, ctx_id, VASliceParameterBufferType,
				sizeof(slc), 1, &slc, &slc_buf);
	assert(st == VA_STATUS_SUCCESS);
	st = v4l2r_CreateBuffer(&va, ctx_id, VASliceDataBufferType,
				sizeof(tile_bytes), 1, (void *)tile_bytes, &dat_buf);
	assert(st == VA_STATUS_SUCCESS);

	VABufferID pair[2] = { slc_buf, dat_buf };
	st = v4l2r_RenderPicture(&va, ctx_id, pair, 2);
	v4l2r_DestroyBuffer(&va, slc_buf);
	v4l2r_DestroyBuffer(&va, dat_buf);
	return st;
}

/* --- Test 1: no-grain unspecified current_display_picture --- */
static void test_no_grain_unspecified_display(void)
{
	setup_ctx(true, true);

	VASurfaceID ref_id = alloc_bound_surface();
	VADecPictureParameterBufferAV1 pic =
		make_key_pic(ref_id, 0xdeadbeefu, false);

	assert(v4l2r_BeginPicture(&va, ctx_id, ref_id) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(ctx->pic.display_target == NULL);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_SyncSurface(&va, ref_id) == VA_STATUS_SUCCESS);

	/* When apply_grain is 1, an unallocated current_display_picture must fail. */
	VADecPictureParameterBufferAV1 bad_pic =
		make_key_pic(ref_id, 0xdeadbeefu, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, ref_id) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&bad_pic, false) == VA_STATUS_ERROR_INVALID_SURFACE);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_ERROR_INVALID_SURFACE);

	teardown_ctx();
	printf("av1-fgs: no-grain-unspecified-display ok\n");
}

/* --- Test 2: non-blocking EndPicture + SyncSurface ordering --- */
static void test_endpicture_nonblocking(void)
{
	setup_ctx(true, true);

	VASurfaceID ref1 = alloc_bound_surface();
	VASurfaceID disp1 = alloc_unbound_surface();
	VASurfaceID ref2 = alloc_bound_surface();
	VASurfaceID disp2 = alloc_unbound_surface();

	/* Hold decode CAPTURE so any blocking wait in EndPicture would hang/fail. */
	dec_capture_ready = false;
	scaler_capture_ready = false;

	VADecPictureParameterBufferAV1 pic1 = make_key_pic(ref1, disp1, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp1) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic1, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);

	/* EndPicture must NOT have dequeued decode CAPTURE or touched scaler! */
	assert(dec_dqbuf_cap_calls == 0);
	assert(scaler_qbuf_out_calls == 0);
	assert(scaler_qbuf_cap_calls == 0);
	assert(scaler_dqbuf_out_calls == 0);
	assert(scaler_dqbuf_cap_calls == 0);

	VASurfaceStatus st = VASurfaceReady;
	assert(v4l2r_QuerySurfaceStatus(&va, disp1, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceRendering);

	/* Subcase A: SyncSurface(display_surface) completes decode + scaler cleanly. */
	dec_capture_ready = true;
	scaler_capture_ready = true;
	assert(v4l2r_SyncSurface(&va, disp1) == VA_STATUS_SUCCESS);
	assert(dec_dqbuf_cap_calls == 1);
	assert(scaler_qbuf_out_calls == 1);
	assert(scaler_qbuf_cap_calls == 1);
	assert(scaler_req_queue_calls == 1);
	assert(scaler_dqbuf_out_calls == 1);
	assert(scaler_dqbuf_cap_calls == 1);
	assert(v4l2r_QuerySurfaceStatus(&va, disp1, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady);

	/* Subcase B: SyncSurface(decode_surface) first, then SyncSurface(display_surface). */
	dec_capture_ready = false;
	scaler_capture_ready = false;
	VADecPictureParameterBufferAV1 pic2 = make_key_pic(ref2, disp2, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, ref2) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic2, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(dec_dqbuf_cap_calls == 1);
	assert(scaler_qbuf_cap_calls == 1);

	/* Decode finishes while scaler is still busy: SyncSurface(ref2) kicks scaler
	 * asynchronously and returns without waiting for scaler completion. */
	dec_capture_ready = true;
	assert(v4l2r_SyncSurface(&va, ref2) == VA_STATUS_SUCCESS);
	assert(dec_dqbuf_cap_calls == 2);
	assert(scaler_qbuf_cap_calls == 2);
	assert(scaler_dqbuf_cap_calls == 1);

	assert(v4l2r_QuerySurfaceStatus(&va, disp2, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceRendering);

	/* Now scaler finishes and SyncSurface(disp2) reaps it cleanly. */
	scaler_capture_ready = true;
	assert(v4l2r_SyncSurface(&va, disp2) == VA_STATUS_SUCCESS);
	assert(scaler_dqbuf_cap_calls == 2);
	assert(scaler_dqbuf_out_calls == 2);
	assert(v4l2r_QuerySurfaceStatus(&va, disp2, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady);

	teardown_ctx();
	printf("av1-fgs: endpicture-nonblocking ok\n");
}

/* --- Helper: import a one-object linear NV12 surface backed by a memfd --- */
static VASurfaceID import_nv12_surface_mod(int fd, uint32_t obj_size,
					   uint64_t modifier,
					   uint32_t y_off, uint32_t y_pitch,
					   uint32_t uv_off, uint32_t uv_pitch)
{
	VADRMPRIMESurfaceDescriptor desc;
	memset(&desc, 0, sizeof(desc));
	desc.fourcc = VA_FOURCC_NV12;
	desc.width = TEST_W;
	desc.height = TEST_H;
	desc.num_objects = 1;
	desc.objects[0].fd = fd;
	desc.objects[0].size = obj_size;
	desc.objects[0].drm_format_modifier = modifier;
	desc.num_layers = 1;
	desc.layers[0].drm_format = DRM_FORMAT_NV12;
	desc.layers[0].num_planes = 2;
	desc.layers[0].object_index[0] = 0;
	desc.layers[0].offset[0] = y_off;
	desc.layers[0].pitch[0] = y_pitch;
	desc.layers[0].object_index[1] = 0;
	desc.layers[0].offset[1] = uv_off;
	desc.layers[0].pitch[1] = uv_pitch;

	VASurfaceAttrib attribs[2];
	memset(attribs, 0, sizeof(attribs));
	attribs[0].type = VASurfaceAttribMemoryType;
	attribs[0].flags = VA_SURFACE_ATTRIB_SETTABLE;
	attribs[0].value.type = VAGenericValueTypeInteger;
	attribs[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
	attribs[1].type = VASurfaceAttribExternalBufferDescriptor;
	attribs[1].flags = VA_SURFACE_ATTRIB_SETTABLE;
	attribs[1].value.type = VAGenericValueTypePointer;
	attribs[1].value.value.p = &desc;

	VASurfaceID id = VA_INVALID_SURFACE;
	assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, TEST_W, TEST_H,
				     &id, 1, attribs, 2) == VA_STATUS_SUCCESS);
	return id;
}

static VASurfaceID import_nv12_surface(int fd, uint32_t obj_size,
				       uint32_t y_off, uint32_t y_pitch,
				       uint32_t uv_off, uint32_t uv_pitch)
{
	return import_nv12_surface_mod(fd, obj_size, DRM_FORMAT_MOD_LINEAR,
				       y_off, y_pitch, uv_off, uv_pitch);
}

/* --- Test 3: imported display surface layout (scaler validation + CPU copy) --- */
static void test_imported_layout(void)
{
	/* Prepare real memfd for decoded linear NV12 source (128x64, pitch 128). */
	mock_src_memfd = memfd_create("fgs-src", MFD_CLOEXEC);
	assert(mock_src_memfd >= 0);
	assert(ftruncate(mock_src_memfd, TEST_SIZE) == 0);
	mock_src_map = mmap(NULL, TEST_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
			    mock_src_memfd, 0);
	assert(mock_src_map != MAP_FAILED);

	for (uint32_t y = 0; y < TEST_H; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			mock_src_map[y * TEST_W + x] = (uint8_t)((y * 17 + x) & 0xff);
	uint8_t *src_uv = mock_src_map + TEST_W * TEST_H;
	for (uint32_t y = 0; y < TEST_H / 2; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			src_uv[y * TEST_W + x] = (uint8_t)((0x80 + y * 13 + x) & 0xff);

	setup_ctx(true, true);

	/* 3A: Scaler DMABUF backing validation rejects nonzero luma offset or
	 * custom pitch, and accepts exact contiguous offset-0 layout. */
	const uint32_t y_off = 4096;
	const uint32_t y_pitch = 192;
	const uint32_t uv_off = y_off + y_pitch * TEST_H + 512;
	const uint32_t uv_pitch = 256;
	const uint32_t dst_obj_size = uv_off + uv_pitch * (TEST_H / 2) + 1024;

	int dst_fd = memfd_create("fgs-dst", MFD_CLOEXEC);
	assert(dst_fd >= 0);
	assert(ftruncate(dst_fd, dst_obj_size) == 0);
	uint8_t *dst_map = mmap(NULL, dst_obj_size, PROT_READ | PROT_WRITE,
				MAP_SHARED, dst_fd, 0);
	assert(dst_map != MAP_FAILED);
	memset(dst_map, 0xA5, dst_obj_size);

	VASurfaceID disp_offset = import_nv12_surface(dst_fd, dst_obj_size,
						      y_off, TEST_W,
						      y_off + TEST_W * TEST_H, TEST_W);
	assert(v4l2r_surface_alloc_scaler_backing(
		&drv, V4L2R_SURFACE(&drv, disp_offset),
		V4L2_PIX_FMT_NV12, TEST_W, TEST_H, TEST_W, TEST_SIZE) ==
	       VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);

	VASurfaceID disp_pitch = import_nv12_surface(dst_fd, dst_obj_size,
						     0, y_pitch,
						     y_pitch * TEST_H, y_pitch);
	assert(v4l2r_surface_alloc_scaler_backing(
		&drv, V4L2R_SURFACE(&drv, disp_pitch),
		V4L2_PIX_FMT_NV12, TEST_W, TEST_H, TEST_W, TEST_SIZE) ==
	       VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);

	VASurfaceID disp_exact = import_nv12_surface(dst_fd, dst_obj_size,
						     0, TEST_W,
						     TEST_W * TEST_H, TEST_W);
	assert(v4l2r_surface_alloc_scaler_backing(
		&drv, V4L2R_SURFACE(&drv, disp_exact),
		V4L2_PIX_FMT_NV12, TEST_W, TEST_H, TEST_W, TEST_SIZE) ==
	       VA_STATUS_SUCCESS);

	/* 3B: Full AV1 decode -> FGS fallback into imported display surface with
	 * nonzero luma offset (4096) + custom Y pitch (192) + custom UV offset
	 * and UV pitch (256). Scaler rejects mismatched layout; CPU fallback
	 * copies row-by-row honoring both offsets and pitches. */
	VASurfaceID ref_id = alloc_bound_surface();
	VASurfaceID disp_custom = import_nv12_surface(dst_fd, dst_obj_size,
						      y_off, y_pitch,
						      uv_off, uv_pitch);

	VADecPictureParameterBufferAV1 pic = make_key_pic(ref_id, disp_custom, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp_custom) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_SyncSurface(&va, disp_custom) == VA_STATUS_SUCCESS);
	/* Scaler must NOT have queued the mismatched imported DMABUF. */
	assert(scaler_qbuf_cap_calls == 0);

	/* Verify sentinel bytes before luma offset are untouched. */
	for (uint32_t i = 0; i < y_off; i++)
		assert(dst_map[i] == 0xA5);

	/* Verify every Y pixel and row padding. */
	for (uint32_t y = 0; y < TEST_H; y++) {
		const uint8_t *row = dst_map + y_off + y * y_pitch;
		for (uint32_t x = 0; x < TEST_W; x++)
			assert(row[x] == (uint8_t)((y * 17 + x) & 0xff));
		for (uint32_t x = TEST_W; x < y_pitch; x++)
			assert(row[x] == 0xA5);
	}

	/* Verify gap between Y and UV is untouched. */
	for (uint32_t i = y_off + y_pitch * TEST_H; i < uv_off; i++)
		assert(dst_map[i] == 0xA5);

	/* Verify every UV pixel and row padding. */
	for (uint32_t y = 0; y < TEST_H / 2; y++) {
		const uint8_t *row = dst_map + uv_off + y * uv_pitch;
		for (uint32_t x = 0; x < TEST_W; x++)
			assert(row[x] == (uint8_t)((0x80 + y * 13 + x) & 0xff));
		for (uint32_t x = TEST_W; x < uv_pitch; x++)
			assert(row[x] == 0xA5);
	}

	munmap(dst_map, dst_obj_size);
	close(dst_fd);
	teardown_ctx();
	munmap(mock_src_map, TEST_SIZE);
	mock_src_map = NULL;
	close(mock_src_memfd);
	mock_src_memfd = -1;
	printf("av1-fgs: imported-layout ok\n");
}

/* --- Test 4: DestroySurfaces protects active AV1 display_target --- */
static void test_destroy_active_display(void)
{
	setup_ctx(true, true);

	/* 4A: Chromium convention (BeginPicture with display surface, current_frame = ref). */
	VASurfaceID ref1 = alloc_bound_surface();
	VASurfaceID disp1 = alloc_unbound_surface();
	VADecPictureParameterBufferAV1 pic1 = make_key_pic(ref1, disp1, true);

	assert(v4l2r_BeginPicture(&va, ctx_id, disp1) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic1, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_DestroySurfaces(&va, &disp1, 1) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(v4l2r_DestroySurfaces(&va, &ref1, 1) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_DestroySurfaces(&va, &disp1, 1) == VA_STATUS_SUCCESS);
	assert(v4l2r_DestroySurfaces(&va, &ref1, 1) == VA_STATUS_SUCCESS);

	/* 4B: FFmpeg convention (BeginPicture with ref, current_display_picture = disp). */
	VASurfaceID ref2 = alloc_bound_surface();
	VASurfaceID disp2 = alloc_unbound_surface();
	VADecPictureParameterBufferAV1 pic2 = make_key_pic(ref2, disp2, true);

	assert(v4l2r_BeginPicture(&va, ctx_id, ref2) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic2, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_DestroySurfaces(&va, &disp2, 1) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(v4l2r_DestroySurfaces(&va, &ref2, 1) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_DestroySurfaces(&va, &disp2, 1) == VA_STATUS_SUCCESS);
	assert(v4l2r_DestroySurfaces(&va, &ref2, 1) == VA_STATUS_SUCCESS);

	teardown_ctx();
	printf("av1-fgs: destroy-active-display ok\n");
}

/* --- Test 5: poll-only QuerySurfaceStatus completes deferred CPU fallback --- */
static void test_poll_only_cpu_fallback(void)
{
	mock_src_memfd = memfd_create("fgs-src-poll", MFD_CLOEXEC);
	assert(mock_src_memfd >= 0);
	assert(ftruncate(mock_src_memfd, TEST_SIZE) == 0);
	mock_src_map = mmap(NULL, TEST_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
			    mock_src_memfd, 0);
	assert(mock_src_map != MAP_FAILED);

	for (uint32_t y = 0; y < TEST_H; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			mock_src_map[y * TEST_W + x] = (uint8_t)((y * 17 + x) & 0xff);
	uint8_t *src_uv = mock_src_map + TEST_W * TEST_H;
	for (uint32_t y = 0; y < TEST_H / 2; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			src_uv[y * TEST_W + x] = (uint8_t)((0x80 + y * 13 + x) & 0xff);

	setup_ctx(true, true);
	ctx->av1_submit_at_end = false;

	const uint32_t y_off = 4096;
	const uint32_t y_pitch = 192;
	const uint32_t uv_off = y_off + y_pitch * TEST_H + 512;
	const uint32_t uv_pitch = 256;
	const uint32_t dst_obj_size = uv_off + uv_pitch * (TEST_H / 2) + 1024;

	int dst_fd = memfd_create("fgs-dst-poll", MFD_CLOEXEC);
	assert(dst_fd >= 0);
	assert(ftruncate(dst_fd, dst_obj_size) == 0);
	uint8_t *dst_map = mmap(NULL, dst_obj_size, PROT_READ | PROT_WRITE,
				MAP_SHARED, dst_fd, 0);
	assert(dst_map != MAP_FAILED);
	memset(dst_map, 0xA5, dst_obj_size);

	VASurfaceID ref_id = alloc_bound_surface();
	VASurfaceID disp_custom = import_nv12_surface(dst_fd, dst_obj_size,
						      y_off, y_pitch,
						      uv_off, uv_pitch);

	dec_capture_ready = false;
	VADecPictureParameterBufferAV1 pic = make_key_pic(ref_id, disp_custom, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp_custom) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);

	VASurfaceStatus st = VASurfaceReady;
	assert(v4l2r_QuerySurfaceStatus(&va, disp_custom, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceRendering);
	assert(dst_map[y_off] == 0xA5);

	/* Decode finishes; polling QuerySurfaceStatus alone must complete CPU copy. */
	dec_capture_ready = true;
	assert(v4l2r_QuerySurfaceStatus(&va, disp_custom, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady);
	assert(scaler_qbuf_cap_calls == 0);

	for (uint32_t y = 0; y < TEST_H; y++) {
		const uint8_t *row = dst_map + y_off + y * y_pitch;
		for (uint32_t x = 0; x < TEST_W; x++)
			assert(row[x] == (uint8_t)((y * 17 + x) & 0xff));
	}
	for (uint32_t y = 0; y < TEST_H / 2; y++) {
		const uint8_t *row = dst_map + uv_off + y * uv_pitch;
		for (uint32_t x = 0; x < TEST_W; x++)
			assert(row[x] == (uint8_t)((0x80 + y * 13 + x) & 0xff));
	}

	assert(v4l2r_SyncSurface(&va, disp_custom) == VA_STATUS_SUCCESS);

	munmap(dst_map, dst_obj_size);
	close(dst_fd);
	teardown_ctx();
	munmap(mock_src_map, TEST_SIZE);
	mock_src_map = NULL;
	close(mock_src_memfd);
	mock_src_memfd = -1;
	printf("av1-fgs: poll-only-cpu-fallback ok\n");
}

/* --- Test 6: mode switch (apply_grain 0->1) never blocks inside EndPicture --- */
static void test_mode_switch_nonblocking(void)
{
	setup_ctx(true, true);

	VASurfaceID ref1 = alloc_bound_surface();
	VASurfaceID ref2 = alloc_bound_surface();
	VASurfaceID ref3 = alloc_bound_surface();
	VASurfaceID disp1 = alloc_unbound_surface();
	VASurfaceID disp2 = alloc_unbound_surface();
	VASurfaceID disp3 = alloc_unbound_surface();

	dec_capture_ready = false;
	scaler_capture_ready = false;

	/* Picture 1 (apply_grain = 0, split via BeginPicture(disp1)) and Picture 2 (apply_grain = 1). */
	VADecPictureParameterBufferAV1 pic1 = make_key_pic(ref1, disp1, false);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp1) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic1, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);

	VADecPictureParameterBufferAV1 pic2 = make_key_pic(ref2, disp2, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, ref2) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic2, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);

	/* Release decode completions for pic1 and pic2 at pic3 EndPicture while
	 * scaler CAPTURE stays busy. Pic1 starts non-request mode; pic2 wants
	 * request mode and MUST defer without polling the scaler inside EndPicture. */
	dec_capture_ready = true;
	scaler_capture_ready = false;
	scaler_poll_calls = 0;
	scaler_cap_pixfmt = 0;

	VADecPictureParameterBufferAV1 pic3 = make_key_pic(ref3, disp3, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, ref3) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic3, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);

	assert(scaler_poll_calls == 0);
	assert(dec_dqbuf_cap_calls == 2);
	assert(scaler_qbuf_cap_calls == 1);
	assert(scaler_req_queue_calls == 0);

	VASurfaceStatus st = VASurfaceReady;
	assert(v4l2r_QuerySurfaceStatus(&va, disp1, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceRendering);
	assert(v4l2r_QuerySurfaceStatus(&va, disp2, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceRendering);
	assert(scaler_poll_calls == 0);

	/* Release scaler CAPTURE: polling disp1/disp2/disp3 completes all 3 cleanly. */
	scaler_capture_ready = true;
	assert(v4l2r_QuerySurfaceStatus(&va, disp1, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady);
	assert(v4l2r_QuerySurfaceStatus(&va, disp2, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady);
	assert(v4l2r_QuerySurfaceStatus(&va, disp3, &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady);

	assert(scaler_qbuf_cap_calls == 3);
	assert(scaler_dqbuf_cap_calls == 3);
	assert(scaler_req_queue_calls == 2);

	teardown_ctx();
	printf("av1-fgs: mode-switch-nonblocking ok\n");
}

/* --- Test 7: DRM_FORMAT_MOD_INVALID linear NV12 imports accepted cleanly --- */
static void test_imported_invalid_modifier(void)
{
#ifdef DRM_FORMAT_MOD_INVALID
	mock_src_memfd = memfd_create("fgs-src-inv", MFD_CLOEXEC);
	assert(mock_src_memfd >= 0);
	assert(ftruncate(mock_src_memfd, TEST_SIZE) == 0);
	mock_src_map = mmap(NULL, TEST_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
			    mock_src_memfd, 0);
	assert(mock_src_map != MAP_FAILED);

	for (uint32_t y = 0; y < TEST_H; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			mock_src_map[y * TEST_W + x] = (uint8_t)((y * 19 + x) & 0xff);
	uint8_t *src_uv = mock_src_map + TEST_W * TEST_H;
	for (uint32_t y = 0; y < TEST_H / 2; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			src_uv[y * TEST_W + x] = (uint8_t)((0x40 + y * 11 + x) & 0xff);

	/* 7A: Contiguous 128x64 NV12 with DRM_FORMAT_MOD_INVALID succeeds on scaler. */
	setup_ctx(true, true);

	int dst_fd = memfd_create("fgs-dst-inv", MFD_CLOEXEC);
	assert(dst_fd >= 0);
	assert(ftruncate(dst_fd, TEST_SIZE) == 0);
	uint8_t *dst_map = mmap(NULL, TEST_SIZE, PROT_READ | PROT_WRITE,
				MAP_SHARED, dst_fd, 0);
	assert(dst_map != MAP_FAILED);
	memset(dst_map, 0xA5, TEST_SIZE);

	VASurfaceID ref1 = alloc_bound_surface();
	VASurfaceID disp_inv = import_nv12_surface_mod(dst_fd, TEST_SIZE,
						       DRM_FORMAT_MOD_INVALID,
						       0, TEST_W,
						       TEST_W * TEST_H, TEST_W);
	assert(v4l2r_surface_alloc_scaler_backing(
		&drv, V4L2R_SURFACE(&drv, disp_inv),
		V4L2_PIX_FMT_NV12, TEST_W, TEST_H, TEST_W, TEST_SIZE) ==
	       VA_STATUS_SUCCESS);

	VADecPictureParameterBufferAV1 pic1 = make_key_pic(ref1, disp_inv, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp_inv) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic1, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_SyncSurface(&va, disp_inv) == VA_STATUS_SUCCESS);
	assert(scaler_qbuf_cap_calls == 1);

	teardown_ctx();

	/* 7B: Contiguous 128x64 NV12 with DRM_FORMAT_MOD_INVALID succeeds on CPU fallback. */
	setup_ctx(false, false);
	memset(dst_map, 0xA5, TEST_SIZE);

	VASurfaceID ref2 = alloc_bound_surface();
	VASurfaceID disp_inv_cpu = import_nv12_surface_mod(dst_fd, TEST_SIZE,
							   DRM_FORMAT_MOD_INVALID,
							   0, TEST_W,
							   TEST_W * TEST_H, TEST_W);
	VADecPictureParameterBufferAV1 pic2 = make_key_pic(ref2, disp_inv_cpu, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp_inv_cpu) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic2, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_SyncSurface(&va, disp_inv_cpu) == VA_STATUS_SUCCESS);
	assert(scaler_qbuf_cap_calls == 0);

	for (uint32_t y = 0; y < TEST_H; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			assert(dst_map[y * TEST_W + x] == (uint8_t)((y * 19 + x) & 0xff));
	uint8_t *dst_uv = dst_map + TEST_W * TEST_H;
	for (uint32_t y = 0; y < TEST_H / 2; y++)
		for (uint32_t x = 0; x < TEST_W; x++)
			assert(dst_uv[y * TEST_W + x] == (uint8_t)((0x40 + y * 11 + x) & 0xff));

	munmap(dst_map, TEST_SIZE);
	close(dst_fd);
	teardown_ctx();
	munmap(mock_src_map, TEST_SIZE);
	mock_src_map = NULL;
	close(mock_src_memfd);
	mock_src_memfd = -1;
#endif
	printf("av1-fgs: imported-invalid-modifier ok\n");
}

/* The pending job detaches dst while bind waits for its completion. */
static void test_rebind_pending_display(void)
{
	setup_ctx(true, true);
	ctx->capture_memory = V4L2_MEMORY_DMABUF;
	VASurfaceID src_id = alloc_bound_surface();
	VASurfaceID dst_id = alloc_bound_surface();
	struct v4l2r_surface *src = V4L2R_SURFACE(&drv, src_id);
	struct v4l2r_surface *dst = V4L2R_SURFACE(&drv, dst_id);
	int index = dst->capture_index;

	scaler_capture_ready = true;
	assert(v4l2r_fgs_schedule(ctx, src, dst, NULL, false) == VA_STATUS_SUCCESS);
	assert(dst->fgs_pending);
	assert(v4l2r_context_bind_surface(ctx, dst) == VA_STATUS_SUCCESS);
	assert(!dst->fgs_pending);
	assert(dst->capture_index == index);
	assert(ctx->captures[index].surface == dst);
	assert(ctx->free_count == 0);
	teardown_ctx();
}

/* Failing a later decode must stop the scaler before dropping its jobs.
 * The earlier, completed reference remains readable. */
static void test_cancel_scaler(void)
{
	setup_ctx(true, true);
	VASurfaceID ref = alloc_bound_surface();
	VASurfaceID disp = alloc_unbound_surface();
	VASurfaceID next = alloc_bound_surface();
	VADRMPRIMESurfaceDescriptor desc;
	VADecPictureParameterBufferAV1 pic = make_key_pic(ref, disp, true);

	scaler_capture_ready = false;
	assert(v4l2r_BeginPicture(&va, ctx_id, ref) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_SyncSurface(&va, ref) == VA_STATUS_SUCCESS);
	assert(scaler_qbuf_cap_calls == 1 && !scaler_dqbuf_cap_calls && !scaler_stops);

	pic = make_key_pic(next, VA_INVALID_SURFACE, false);
	assert(v4l2r_BeginPicture(&va, ctx_id, next) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	dec_dq_error = true;
	assert(v4l2r_SyncSurface(&va, next) == VA_STATUS_ERROR_OPERATION_FAILED);
	assert(scaler_stops == 2 && !scaler_dqbuf_cap_calls);
	assert(v4l2r_SyncSurface(&va, disp) == VA_STATUS_ERROR_OPERATION_FAILED);
	assert(v4l2r_ExportSurfaceHandle(&va, ref, VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
					0, &desc) == VA_STATUS_SUCCESS);
	assert(!close(desc.objects[0].fd));
	teardown_ctx();
}

/* A descriptor exported after decode points directly into the MMAP pool.
 * A display job must never orphan that slot while its surface is live. */
static void test_exported_capture(bool begin_display)
{
	setup_ctx(true, true);
	VASurfaceID ref = alloc_bound_surface();
	VASurfaceID disp = alloc_bound_surface();
	struct v4l2r_surface *d = V4L2R_SURFACE(&drv, disp);
	int index = d->capture_index;
	VADRMPRIMESurfaceDescriptor desc;
	VADecPictureParameterBufferAV1 pic = make_key_pic(disp, VA_INVALID_SURFACE, false);

	assert(v4l2r_BeginPicture(&va, ctx_id, disp) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(v4l2r_ExportSurfaceHandle(&va, disp, VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
					0, &desc) == VA_STATUS_SUCCESS);
	assert(!d->backing && d->capture_exported);
	int fd = ctx->captures[index].dmabuf_fd[0];

	pic = make_key_pic(ref, disp, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, begin_display ? disp : ref) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(ctx->submitted == 1 && !scaler_qbuf_cap_calls && !ctx->free_count);
	assert(d->capture_index == index && ctx->captures[index].surface == d);
	assert(d->capture_exported && !d->backing && ctx->captures[index].dmabuf_fd[0] == fd);
	assert(!close(desc.objects[0].fd));
	teardown_ctx();
}

/* A clean picture after a grain picture has just one VA ID. CAPTURE
 * remains the reference and the scaler writes the linear display buffer. */
static void test_split_clean_display(bool exported_fgs)
{
	setup_ctx(true, true);
	ctx->split_av1 = !exported_fgs;
	VASurfaceID id = alloc_bound_surface();
	struct v4l2r_surface *s = V4L2R_SURFACE(&drv, id);
	int index = s->capture_index;
	struct v4l2r_frame_view view;

	assert(v4l2r_surface_alloc_scaler_backing(&drv, s, V4L2_PIX_FMT_NV12,
		TEST_W, TEST_H, TEST_W, TEST_SIZE) == VA_STATUS_SUCCESS);
	s->backing->av1_display = !exported_fgs;
	s->backing->exported = exported_fgs;
	int fd = s->backing->dmabuf_fd[0];
	VADecPictureParameterBufferAV1 pic = make_key_pic(id, VA_INVALID_SURFACE, false);
	assert(v4l2r_BeginPicture(&va, ctx_id, id) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	if (exported_fgs)
		assert(scaler_dqbuf_cap_calls == 1 && scaler_dst_fd[0] == fd);
	assert(v4l2r_SyncSurface(&va, id) == VA_STATUS_SUCCESS);
	assert(scaler_qbuf_cap_calls == 1);
	assert(s->capture_index == index && ctx->captures[index].surface == s);
	assert(v4l2r_surface_view(&drv, s, false, &view) == VA_STATUS_SUCCESS);
	assert(view.dmabuf_fd[0] == fd);
	assert(ctx->captures[index].dmabuf_fd[0] != fd);
	assert(v4l2r_surface_alloc_scaler_backing(&drv, s, V4L2_PIX_FMT_NV12,
		TEST_W, TEST_H, TEST_W, TEST_SIZE + 1) == VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
	assert(s->backing->dmabuf_fd[0] == fd);
	teardown_ctx();
}

/* Both pre-exported buffers must receive this picture, even when
 * the client keeps the original descriptors and just synchronizes. */
static void test_split_two_targets(bool begin_display, bool ref_exported,
				   bool both, bool error)
{
	setup_ctx(true, true);
	ctx->split_av1 = true;
	VASurfaceID ref = alloc_bound_surface();
	VASurfaceID disp = alloc_unbound_surface();
	struct v4l2r_surface *r = V4L2R_SURFACE(&drv, ref);
	struct v4l2r_surface *d = V4L2R_SURFACE(&drv, disp);
	int index = r->capture_index;

	assert(v4l2r_surface_alloc_scaler_backing(&drv, r, V4L2_PIX_FMT_NV12,
		TEST_W, TEST_H, TEST_W, TEST_SIZE) == VA_STATUS_SUCCESS);
	assert(v4l2r_surface_alloc_scaler_backing(&drv, d, V4L2_PIX_FMT_NV12,
		TEST_W, TEST_H, TEST_W, TEST_SIZE) == VA_STATUS_SUCCESS);
	r->backing->av1_display = d->backing->av1_display = true;
	r->backing->exported = ref_exported;
	d->backing->exported = both;
	dec_error = error;
	int clean = r->backing->dmabuf_fd[0];
	int grain = d->backing->dmabuf_fd[0];
	assert(clean != grain);
	VADecPictureParameterBufferAV1 pic = make_key_pic(ref, disp, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, begin_display ? disp : ref) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	if (both) {
		assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
		assert(!r->fgs_pending && !d->fgs_pending && dec_dqbuf_cap_calls == 1);
		if (error) {
			assert(!scaler_qbuf_cap_calls);
			assert(v4l2r_SyncSurface(&va, ref) == VA_STATUS_ERROR_DECODING_ERROR);
			assert(v4l2r_SyncSurface(&va, disp) == VA_STATUS_ERROR_DECODING_ERROR);
			teardown_ctx();
			return;
		}
		assert(scaler_dqbuf_cap_calls == 2);
	} else if (ref_exported) {
		/* The fence is on the CAPTURE buffer, and the client reads the
		 * clean copy: EndPicture waits for that one. */
		ctx->captures[index].dmabuf_fd[0] = alloc_dummy_fd();
		dec_capture_ready = false;
		dec_write_fence = true;
		assert(!pthread_mutex_lock(&drv.api_mutex));
		assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
		assert(!pthread_mutex_unlock(&drv.api_mutex));
		dec_write_fence = false;
		assert(dec_naps == 1 && dec_dqbuf_cap_calls == 1);
		assert(!r->fgs_pending && r->decode_status == VA_STATUS_SUCCESS);
		assert(scaler_dqbuf_cap_calls &&
		       (scaler_dst_fd[0] == clean || scaler_dst_fd[1] == clean));
	} else {
		assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
		assert(!dec_naps && r->fgs_pending && scaler_qbuf_cap_calls == 0);
	}
	assert(v4l2r_SyncSurface(&va, begin_display ? disp : ref) == VA_STATUS_SUCCESS);
	assert(v4l2r_SyncSurface(&va, begin_display ? ref : disp) == VA_STATUS_SUCCESS);
	assert(scaler_qbuf_cap_calls == 2);
	assert((scaler_dst_fd[0] == clean && scaler_dst_fd[1] == grain) ||
	       (scaler_dst_fd[1] == clean && scaler_dst_fd[0] == grain));
	assert(r->capture_index == index && ctx->captures[index].surface == r);
	struct v4l2r_frame_view view;
	assert(v4l2r_surface_view(&drv, r, false, &view) == VA_STATUS_SUCCESS);
	assert(view.dmabuf_fd[0] == clean);
	teardown_ctx();
}

/* --- Test 8: grain lands in place in an exported Interchange display ---
 * The client exported its AX12 display pool before the first picture
 * signalled grain. A scaler that writes AX12 must take the job into that
 * very backing (no linear twin, no reallocation, no CPU fallback); one that
 * only writes NV12 keeps the layout protection and never reallocates. */
static VASurfaceID alloc_exported_ax12_surface(void)
{
	VASurfaceID id = alloc_unbound_surface();
	struct v4l2r_surface *s = V4L2R_SURFACE(&drv, id);
	struct v4l2r_surface_backing *b = calloc(1, sizeof(*b));

	assert(s && b);
	for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++)
		b->dmabuf_fd[p] = -1;
	b->dmabuf_fd[0] = alloc_dummy_fd();
	b->pixelformat = V4L2_PIX_FMT_APPLE_AX12;
	b->width = TEST_W;
	b->height = TEST_H;
	b->pitch = TEST_W;
	b->nb_planes = 1;
	b->plane_size[0] = 16384;	/* AX12 128x64 needs 12672 */
	b->exported = true;
	s->backing = b;
	return id;
}

static void run_interchange_display(bool scaler_writes_ax12)
{
	setup_ctx(true, true);
	ctx->capture_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_APPLE_AX12;
	drv.converter.pixelformats[1] = V4L2_PIX_FMT_APPLE_AX12;
	drv.converter.nb_pixelformats = 2;
	drv.converter.capture_pixelformats[0] = V4L2_PIX_FMT_NV12;
	drv.converter.nb_capture_pixelformats = 1;
	if (scaler_writes_ax12)
		drv.converter.capture_pixelformats[
			drv.converter.nb_capture_pixelformats++] =
			V4L2_PIX_FMT_APPLE_AX12;

	VASurfaceID ref = alloc_bound_surface();
	VASurfaceID disp = alloc_exported_ax12_surface();
	struct v4l2r_surface *d = V4L2R_SURFACE(&drv, disp);
	struct v4l2r_surface_backing *b = d->backing;
	VADecPictureParameterBufferAV1 pic = make_key_pic(ref, disp, true);

	assert(v4l2r_BeginPicture(&va, ctx_id, disp) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	VAStatus st = v4l2r_SyncSurface(&va, disp);

	/* Never reallocated under the client's descriptor. */
	assert(d->backing == b && b->exported);
	assert(b->pixelformat == V4L2_PIX_FMT_APPLE_AX12);
	if (scaler_writes_ax12) {
		assert(st == VA_STATUS_SUCCESS);
		assert(d->decode_status == VA_STATUS_SUCCESS);
		assert(scaler_cap_pixfmt == V4L2_PIX_FMT_APPLE_AX12);
		assert(scaler_qbuf_cap_calls == 1);
		assert(scaler_req_queue_calls == 1);
		assert(scaler_dqbuf_cap_calls == 1);
	} else {
		/* Linear-only scalers cannot write it: no job is queued. */
		assert(scaler_qbuf_cap_calls == 0);
		assert(d->decode_status != VA_STATUS_SUCCESS);
	}

	teardown_ctx();
}

static void test_interchange_display(void)
{
	run_interchange_display(true);
	run_interchange_display(false);
	printf("av1-fgs: interchange-display ok\n");
}

/*
 * Past the scaler's size limit (MSR23: 4096 a side and 3840x2160 pixels, so
 * DCI 4K and 8K) no scaler job runs and the CPU fallback gets the frame. An
 * Interchange pool must still show the clean frame there: a byte copy
 * between identical compressed layouts, and nothing at all into a layout
 * with another tile grid. Here the scaler writes linear only, which reaches
 * the same fallback.
 */
#define AX12_128x64_SIZE 12672u
#define AX12_OBJ_SIZE 16384u

static void run_interchange_cpu_copy(uint32_t dst_height, bool expect_copy)
{
	int dst_fd;
	uint8_t *dst_map;

	setup_ctx(true, true);
	ctx->capture_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_APPLE_AX12;
	ctx->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = AX12_OBJ_SIZE;
	drv.converter.pixelformats[1] = V4L2_PIX_FMT_APPLE_AX12;
	drv.converter.nb_pixelformats = 2;
	drv.converter.capture_pixelformats[0] = V4L2_PIX_FMT_NV12;
	drv.converter.nb_capture_pixelformats = 1;

	mock_src_memfd = memfd_create("fgs-src-ax12", MFD_CLOEXEC);
	assert(mock_src_memfd >= 0);
	assert(ftruncate(mock_src_memfd, AX12_OBJ_SIZE) == 0);
	mock_src_map = mmap(NULL, AX12_OBJ_SIZE, PROT_READ | PROT_WRITE,
			    MAP_SHARED, mock_src_memfd, 0);
	assert(mock_src_map != MAP_FAILED);
	for (unsigned int i = 0; i < AX12_OBJ_SIZE; i++)
		((uint8_t *)mock_src_map)[i] = (uint8_t)(i * 7 + 3);

	dst_fd = memfd_create("fgs-dst-ax12", MFD_CLOEXEC);
	assert(dst_fd >= 0);
	assert(ftruncate(dst_fd, AX12_OBJ_SIZE) == 0);
	dst_map = mmap(NULL, AX12_OBJ_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
		       dst_fd, 0);
	assert(dst_map != MAP_FAILED);

	VASurfaceID ref = alloc_bound_surface();
	struct v4l2r_surface *r = V4L2R_SURFACE(&drv, ref);
	ctx->captures[r->capture_index].plane_size[0] = AX12_OBJ_SIZE;

	VASurfaceID disp = alloc_exported_ax12_surface();
	struct v4l2r_surface *d = V4L2R_SURFACE(&drv, disp);
	struct v4l2r_surface_backing *b = d->backing;
	close(b->dmabuf_fd[0]);
	b->dmabuf_fd[0] = dst_fd;
	b->height = dst_height;
	b->plane_size[0] = AX12_OBJ_SIZE;

	VADecPictureParameterBufferAV1 pic = make_key_pic(ref, disp, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	VAStatus st = v4l2r_SyncSurface(&va, disp);

	assert(d->backing == b && b->exported);
	assert(scaler_qbuf_cap_calls == 0);
	if (expect_copy) {
		assert(st == VA_STATUS_SUCCESS);
		assert(d->decode_status == VA_STATUS_SUCCESS);
		assert(memcmp(dst_map, mock_src_map, AX12_128x64_SIZE) == 0);
		for (unsigned int i = AX12_128x64_SIZE; i < AX12_OBJ_SIZE; i++)
			assert(dst_map[i] == 0);
	} else {
		assert(d->decode_status != VA_STATUS_SUCCESS);
		for (unsigned int i = 0; i < AX12_OBJ_SIZE; i++)
			assert(dst_map[i] == 0);
	}

	teardown_ctx();
	munmap(dst_map, AX12_OBJ_SIZE);
	munmap(mock_src_map, AX12_OBJ_SIZE);
	mock_src_map = NULL;
	close(mock_src_memfd);
	mock_src_memfd = -1;
}

static void test_interchange_cpu_copy(void)
{
	/* 128x64 and 128x48 share the 4x2 luma tile grid. */
	run_interchange_cpu_copy(TEST_H, true);
	run_interchange_cpu_copy(48, true);
	/* 128x96 has three tile rows: another layout, never written. */
	run_interchange_cpu_copy(96, false);
	printf("av1-fgs: interchange-cpu-copy ok\n");
}

/* --- Test 10: a derive probe never takes an Interchange CPU copy ---
 * FFmpeg tests vaDeriveImage() on an unused pool surface, which leaves a
 * linear probe backing; that surface later becomes a film grain display.
 * When the scaler cannot take the frame (past its size limit; here it
 * cannot read AX12 at all), the CPU copy must drop the probe and look for
 * an Interchange backing, not fail on the probe's layout. */
static void test_interchange_cpu_copy_probe(void)
{
	setup_ctx(true, true);
	ctx->capture_format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_APPLE_AX12;
	ctx->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = AX12_OBJ_SIZE;
	drv.converter.capture_pixelformats[0] = V4L2_PIX_FMT_NV12;
	drv.converter.nb_capture_pixelformats = 1;

	mock_src_memfd = memfd_create("fgs-src-probe", MFD_CLOEXEC);
	assert(mock_src_memfd >= 0);
	assert(ftruncate(mock_src_memfd, AX12_OBJ_SIZE) == 0);
	mock_src_map = mmap(NULL, AX12_OBJ_SIZE, PROT_READ | PROT_WRITE,
			    MAP_SHARED, mock_src_memfd, 0);
	assert(mock_src_map != MAP_FAILED);

	VASurfaceID ref = alloc_bound_surface();
	struct v4l2r_surface *r = V4L2R_SURFACE(&drv, ref);
	ctx->captures[r->capture_index].plane_size[0] = AX12_OBJ_SIZE;

	VASurfaceID disp = alloc_unbound_surface();
	struct v4l2r_surface *d = V4L2R_SURFACE(&drv, disp);
	struct v4l2r_surface_backing *b = calloc(1, sizeof(*b));
	assert(b);
	for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++)
		b->dmabuf_fd[p] = -1;
	b->dmabuf_fd[0] = alloc_dummy_fd();
	b->pixelformat = V4L2_PIX_FMT_NV12;
	b->width = TEST_W;
	b->height = TEST_H;
	b->pitch = TEST_W;
	b->nb_planes = 1;
	b->plane_size[0] = TEST_W * TEST_H * 3 / 2;
	b->derive_probe = true;
	d->backing = b;

	VADecPictureParameterBufferAV1 pic = make_key_pic(ref, disp, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	(void)v4l2r_SyncSurface(&va, disp);

	assert(scaler_qbuf_cap_calls == 0);
	/* The probe is gone. The mock has no decoder to allocate an
	 * Interchange backing from, so the copy fails for that reason,
	 * not on the probe's linear layout. */
	assert(!d->backing || !d->backing->derive_probe);
	assert(d->decode_status != VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);

	teardown_ctx();
	munmap(mock_src_map, AX12_OBJ_SIZE);
	mock_src_map = NULL;
	close(mock_src_memfd);
	mock_src_memfd = -1;
	printf("av1-fgs: interchange-cpu-copy-probe ok\n");
}

static void run_zero_copy_fgs_sync_case(bool submit_at_end, bool imported,
					bool exported, bool expect_sync)
{
	setup_ctx(true, true);
	ctx->av1_submit_at_end = submit_at_end;
	dec_capture_ready = true;
	scaler_capture_ready = true;

	VASurfaceID ref = alloc_bound_surface();
	VASurfaceID disp = alloc_unbound_surface();
	struct v4l2r_surface *d = V4L2R_SURFACE(&drv, disp);

	assert(v4l2r_surface_alloc_scaler_backing(&drv, d, V4L2_PIX_FMT_NV12,
						  TEST_W, TEST_H, TEST_W,
						  TEST_SIZE) ==
	       VA_STATUS_SUCCESS);
	d->backing->imported = imported;
	d->backing->exported = exported;
	if (imported) {
		d->backing->drm_modifier = DRM_FORMAT_MOD_LINEAR;
		d->backing->plane_pitch[0] = TEST_W;
		d->backing->plane_pitch[1] = TEST_W;
		d->backing->plane_offset[0] = 0;
		d->backing->plane_offset[1] = TEST_W * TEST_H;
	}

	VADecPictureParameterBufferAV1 pic = make_key_pic(ref, disp, true);
	assert(v4l2r_BeginPicture(&va, ctx_id, disp) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(v4l2r_EndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);

	if (expect_sync) {
		assert(!d->fgs_pending);
		assert(scaler_qbuf_cap_calls == 1);
		assert(scaler_dqbuf_cap_calls == 1);
	} else {
		assert(d->fgs_pending == submit_at_end);
		assert(scaler_qbuf_cap_calls == 0);
		assert(v4l2r_SyncSurface(&va, disp) == VA_STATUS_SUCCESS);
		assert(!d->fgs_pending);
		assert(scaler_qbuf_cap_calls == 1);
		assert(scaler_dqbuf_cap_calls == 1);
	}

	teardown_ctx();
}

static void test_zero_copy_fgs_sync(void)
{
	run_zero_copy_fgs_sync_case(true, true, false, true);
	run_zero_copy_fgs_sync_case(true, false, true, true);
	run_zero_copy_fgs_sync_case(false, true, false, false);
	run_zero_copy_fgs_sync_case(true, false, false, false);
	printf("av1-fgs: zero-copy-fgs-sync ok\n");
}

/* A call that is refused leaves a held back frame alone. */
static void test_held_back_bad_arguments(void)
{
	struct VADriverVTable table = {0};
	VAImageFormat format = { .fourcc = VA_FOURCC_NV12 };
	VADRMPRIMESurfaceDescriptor desc;
	VAImage image;

	setup_ctx(false, false);
	ctx->av1_submit_at_end = false;
	v4l2r_lock_surface_api(&table);
	VASurfaceID id = alloc_bound_surface();
	assert(v4l2r_CreateImage(&va, &format, TEST_W, TEST_H, &image) == VA_STATUS_SUCCESS);
	VADecPictureParameterBufferAV1 pic = make_key_pic(id, VA_INVALID_SURFACE, false);
	assert(table.vaBeginPicture(&va, ctx_id, id) == VA_STATUS_SUCCESS);
	assert(render_av1_buffers(&pic, true) == VA_STATUS_SUCCESS);
	assert(table.vaEndPicture(&va, ctx_id) == VA_STATUS_SUCCESS);
	assert(!ctx->submitted);

	assert(table.vaExportSurfaceHandle(&va, id, VA_SURFACE_ATTRIB_MEM_TYPE_VA, 0,
		&desc) == VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE);
	assert(table.vaExportSurfaceHandle(&va, id, VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
		0, NULL) == VA_STATUS_ERROR_INVALID_PARAMETER);
	assert(table.vaDeriveImage(&va, id, NULL) == VA_STATUS_ERROR_INVALID_PARAMETER);
	assert(table.vaGetImage(&va, id, 0, 0, TEST_W, TEST_H, VA_INVALID_ID) ==
	       VA_STATUS_ERROR_INVALID_IMAGE);
	assert(table.vaGetImage(&va, id, 1, 0, TEST_W, TEST_H, image.image_id) ==
	       VA_STATUS_ERROR_OPERATION_FAILED);
	assert(table.vaGetImage(&va, id, 0, 0, 0, TEST_H, image.image_id) ==
	       VA_STATUS_ERROR_INVALID_PARAMETER);
	assert(table.vaGetImage(&va, id, 0, 0, TEST_W, TEST_H + 1, image.image_id) ==
	       VA_STATUS_ERROR_OPERATION_FAILED);
	assert(table.vaPutImage(&va, id, image.image_id, 0, 0, TEST_W, TEST_H + 1,
				0, 0, TEST_W, TEST_H + 1) == VA_STATUS_ERROR_OPERATION_FAILED);
	assert(!ctx->submitted && !dec_dqbuf_cap_calls);

	/* It is still there for a call that needs it. */
	assert(table.vaSyncSurface(&va, id) == VA_STATUS_SUCCESS);
	assert(ctx->submitted == 1 && dec_dqbuf_cap_calls == 1);
	assert(v4l2r_DestroyImage(&va, image.image_id) == VA_STATUS_SUCCESS);
	teardown_ctx();
}

int main(int argc, char **argv)
{
	const char *which = argc > 1 ? argv[1] : "all";

	if (!strcmp(which, "all") || !strcmp(which, "cancel-scaler"))
		test_cancel_scaler();
	if (!strcmp(which, "all") || !strcmp(which, "exported-capture")) {
		test_exported_capture(false);
		test_exported_capture(true);
	}
	if (!strcmp(which, "all") || !strcmp(which, "split-both-held"))
		test_split_two_targets(true, true, true, false);
	if (!strcmp(which, "all") || !strcmp(which, "split-decode-error"))
		test_split_two_targets(false, true, true, true);
	if (!strcmp(which, "all") || !strcmp(which, "split-clean-display")) {
		test_split_clean_display(false);
		test_split_clean_display(true);
	}
	if (!strcmp(which, "all") || !strcmp(which, "split-two-targets")) {
		test_split_two_targets(false, false, false, false);
		test_split_two_targets(true, false, false, false);
	}
	if (!strcmp(which, "all") || !strcmp(which, "split-client-held")) {
		test_split_two_targets(false, true, false, false);
		test_split_two_targets(true, true, false, false);
	}
	if (!strcmp(which, "all") || !strcmp(which, "held-back-bad-arguments"))
		test_held_back_bad_arguments();
	if (!strcmp(which, "all") || !strcmp(which, "rebind-pending-display"))
		test_rebind_pending_display();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "no-grain-unspecified-display") == 0)
		test_no_grain_unspecified_display();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "endpicture-nonblocking") == 0)
		test_endpicture_nonblocking();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "imported-layout") == 0)
		test_imported_layout();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "destroy-active-display") == 0)
		test_destroy_active_display();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "poll-only-cpu-fallback") == 0)
		test_poll_only_cpu_fallback();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "mode-switch-nonblocking") == 0)
		test_mode_switch_nonblocking();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "imported-invalid-modifier") == 0)
		test_imported_invalid_modifier();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "interchange-display") == 0)
		test_interchange_display();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "interchange-cpu-copy") == 0)
		test_interchange_cpu_copy();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "interchange-cpu-copy-probe") == 0)
		test_interchange_cpu_copy_probe();
	if (strcmp(which, "all") == 0 ||
	    strcmp(which, "zero-copy-fgs-sync") == 0)
		test_zero_copy_fgs_sync();

	return 0;
}
