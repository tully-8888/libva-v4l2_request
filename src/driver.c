/*
 * Driver entry point, device enumeration and VAConfig handling.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fcntl.h>
#include <link.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <time.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/videodev2.h>
#include <linux/v4l2-controls.h>

#include <drm_fourcc.h>

/* Apple vendor modifiers are missing from older libdrm headers. Spell the
 * Interchange modifier out so it does not depend on the vendor macro. */
#ifndef DRM_FORMAT_MOD_APPLE_INTERCHANGE
#define DRM_FORMAT_MOD_APPLE_INTERCHANGE ((UINT64_C(0x0c) << 56) | 3)
#endif
_Static_assert(DRM_FORMAT_MOD_APPLE_INTERCHANGE == UINT64_C(0x0c00000000000003),
	       "Apple Interchange modifier");

/* DRM_FORMAT_P030 is missing from older libdrm headers (2.4.101 lacks it).
 * The AX03 entry uses its standard fourcc code either way, so Interchange
 * output does not silently stay linear on such a build. */
#ifdef DRM_FORMAT_P030
#define V4L2R_DRM_FORMAT_P030 DRM_FORMAT_P030
#else
#define V4L2R_DRM_FORMAT_P030 fourcc_code('P', '0', '3', '0')
#endif
_Static_assert(V4L2R_DRM_FORMAT_P030 == 0x30333050, "DRM P030 fourcc");

#include "v4l2_request.h"

/* Needs the va.h types pulled in by v4l2_request.h. */
#include <va/va_backend_vpp.h>
#include <va/va_str.h>

/*
 * Verbose per-buffer lifecycle tracing, off unless LIBVA_V4L2_TRACE is set.
 * Each line is prefixed with a CLOCK_MONOTONIC timestamp (seconds.nanoseconds,
 * same clock as the libva LIBVA_TRACE logs) and built in one buffer so lines
 * from the decode and VO threads stay intact and orderable.
 */
static pthread_once_t trace_once = PTHREAD_ONCE_INIT;
static bool trace_enabled;

static void trace_init(void)
{
	trace_enabled = getenv("LIBVA_V4L2_TRACE") != NULL;
}

bool v4l2r_trace_enabled(void)
{
	pthread_once(&trace_once, trace_init);
	return trace_enabled;
}

static pthread_once_t interchange_once = PTHREAD_ONCE_INIT;
static bool interchange_enabled;

static void interchange_init(void)
{
	const char *value = getenv("LIBVA_V4L2_APPLE_INTERCHANGE");

	interchange_enabled = value && !strcmp(value, "1");
}

bool v4l2r_interchange_enabled(void)
{
	pthread_once(&interchange_once, interchange_init);
	return interchange_enabled;
}

void v4l2r_trace(const char *fmt, ...)
{
	struct timespec ts;
	char buf[512];
	va_list args;
	int n;

	if (!v4l2r_trace_enabled())
		return;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	n = snprintf(buf, sizeof(buf), "[%lld.%09ld] libva-v4l2request: ",
		     (long long)ts.tv_sec, ts.tv_nsec);
	if (n < 0 || (size_t)n >= sizeof(buf))
		return;

	va_start(args, fmt);
	vsnprintf(buf + n, sizeof(buf) - n, fmt, args);
	va_end(args);

	fputs(buf, stderr);
}

/* --- codec and format tables --- */

static const struct v4l2r_codec *const codecs[] = {
#if HAVE_V4L2_CTRL_MPEG2
	&v4l2r_codec_mpeg2,
#endif
#if HAVE_V4L2_CTRL_H264
	&v4l2r_codec_h264,
#endif
#if HAVE_V4L2_CTRL_HEVC
	&v4l2r_codec_hevc,
#endif
#if HAVE_V4L2_CTRL_VP8
	&v4l2r_codec_vp8,
#endif
#if HAVE_V4L2_CTRL_VP9
	&v4l2r_codec_vp9,
#endif
#if HAVE_V4L2_CTRL_AV1
	&v4l2r_codec_av1,
#endif
};

const struct v4l2r_codec **v4l2r_codec_list(unsigned int *count)
{
	*count = sizeof(codecs) / sizeof(codecs[0]);
	return (const struct v4l2r_codec **)codecs;
}

/* Whether some codec decodes this coded (OUTPUT) pixelformat. */
static bool codec_takes_pixelformat(uint32_t pixelformat)
{
#if HAVE_V4L2R_CODECS
	for (unsigned int i = 0; i < sizeof(codecs) / sizeof(codecs[0]); i++) {
		if (codecs[i]->pixelformat == pixelformat)
			return true;
	}
#else
	(void)pixelformat;
#endif

	return false;
}

const struct v4l2r_codec *v4l2r_codec_for_profile(VAProfile profile)
{
	/* Empty when no codec UAPI is available; the guard also keeps GCC from
	 * warning about the loop's always-false bound in that configuration. */
#if HAVE_V4L2R_CODECS
	for (unsigned int i = 0; i < sizeof(codecs) / sizeof(codecs[0]); i++) {
		for (unsigned int j = 0; j < codecs[i]->nb_profiles; j++) {
			if (codecs[i]->profiles[j] == profile)
				return codecs[i];
		}
	}
#else
	(void)profile;
#endif

	return NULL;
}

unsigned int v4l2r_profile_bit_depth(VAProfile profile)
{
	switch (profile) {
#if VA_CHECK_VERSION(1, 18, 0)
	case VAProfileH264High10:
#endif
	case VAProfileHEVCMain10:
	case VAProfileVP9Profile2:
		return 10;
	default:
		return 8;
	}
}

unsigned int v4l2r_profile_rt_format(VAProfile profile)
{
	switch (profile) {
#if VA_CHECK_VERSION(1, 18, 0)
	case VAProfileH264High10:
#endif
	case VAProfileHEVCMain10:
	case VAProfileAV1Profile0:
		return VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_YUV420_10;
	case VAProfileVP9Profile2:
		return VA_RT_FORMAT_YUV420_10;
	default:
		return VA_RT_FORMAT_YUV420;
	}
}

static const struct v4l2r_format_info format_infos[] = {
	{ V4L2_PIX_FMT_NV12, DRM_FORMAT_NV12, DRM_FORMAT_MOD_LINEAR,
	  VA_FOURCC_NV12, VA_RT_FORMAT_YUV420, 8, true, false },
#if defined(V4L2_PIX_FMT_NV12_32L32)
	{ V4L2_PIX_FMT_NV12_32L32, DRM_FORMAT_NV12, DRM_FORMAT_MOD_ALLWINNER_TILED,
	  0, VA_RT_FORMAT_YUV420, 8, false, false },
#endif
#if defined(V4L2_PIX_FMT_NV15) && defined(DRM_FORMAT_NV15)
	{ V4L2_PIX_FMT_NV15, DRM_FORMAT_NV15, DRM_FORMAT_MOD_LINEAR,
	  0, VA_RT_FORMAT_YUV420_10, 10, false, false },
#endif
	{ V4L2_PIX_FMT_NV16, DRM_FORMAT_NV16, DRM_FORMAT_MOD_LINEAR,
	  0, VA_RT_FORMAT_YUV422, 8, true, false },
#if defined(V4L2_PIX_FMT_NV20) && defined(DRM_FORMAT_NV20)
	{ V4L2_PIX_FMT_NV20, DRM_FORMAT_NV20, DRM_FORMAT_MOD_LINEAR,
	  0, VA_RT_FORMAT_YUV422_10, 10, false, false },
#endif
#if defined(V4L2_PIX_FMT_P010) && defined(DRM_FORMAT_P010)
	{ V4L2_PIX_FMT_P010, DRM_FORMAT_P010, DRM_FORMAT_MOD_LINEAR,
	  VA_FOURCC_P010, VA_RT_FORMAT_YUV420_10, 10, true, false },
#endif
#if defined(V4L2_PIX_FMT_NV12MT_COL128) && defined(V4L2_PIX_FMT_NV12MT_10_COL128)
	{ V4L2_PIX_FMT_NV12MT_COL128, DRM_FORMAT_NV12, DRM_FORMAT_MOD_BROADCOM_SAND128,
	  0, VA_RT_FORMAT_YUV420, 8, false, false },
#if defined(DRM_FORMAT_P030)
	{ V4L2_PIX_FMT_NV12MT_10_COL128, DRM_FORMAT_P030, DRM_FORMAT_MOD_BROADCOM_SAND128,
	  0, VA_RT_FORMAT_YUV420_10, 10, false, false },
#endif
#endif
#if defined(V4L2_PIX_FMT_NV12_COL128) && defined(V4L2_PIX_FMT_NV12_10_COL128)
	{ V4L2_PIX_FMT_NV12_COL128, DRM_FORMAT_NV12, DRM_FORMAT_MOD_BROADCOM_SAND128,
	  0, VA_RT_FORMAT_YUV420, 8, false, false },
#if defined(DRM_FORMAT_P030)
	{ V4L2_PIX_FMT_NV12_10_COL128, DRM_FORMAT_P030, DRM_FORMAT_MOD_BROADCOM_SAND128,
	  0, VA_RT_FORMAT_YUV420_10, 10, false, false },
#endif
#endif
	/* Apple AVD Interchange: hidden unless v4l2r_interchange_enabled().
	 * Not mappable as a VA image and never sent through the converter. */
	{ V4L2_PIX_FMT_APPLE_AX12, DRM_FORMAT_NV12, DRM_FORMAT_MOD_APPLE_INTERCHANGE,
	  0, VA_RT_FORMAT_YUV420, 8, false, true },
	{ V4L2_PIX_FMT_APPLE_AX03, V4L2R_DRM_FORMAT_P030,
	  DRM_FORMAT_MOD_APPLE_INTERCHANGE,
	  0, VA_RT_FORMAT_YUV420_10, 10, false, true },
#if defined(V4L2_PIX_FMT_YUV420_8_AFBC_16X16_SPLIT)
	{ V4L2_PIX_FMT_YUV420_8_AFBC_16X16_SPLIT, DRM_FORMAT_YUV420_8BIT,
	  DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				  AFBC_FORMAT_MOD_SPARSE | AFBC_FORMAT_MOD_SPLIT),
	  0, VA_RT_FORMAT_YUV420, 8, false, false },
#endif
#if defined(V4L2_PIX_FMT_YUV420_10_AFBC_16X16_SPLIT)
	{ V4L2_PIX_FMT_YUV420_10_AFBC_16X16_SPLIT, DRM_FORMAT_YUV420_10BIT,
	  DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				  AFBC_FORMAT_MOD_SPARSE | AFBC_FORMAT_MOD_SPLIT),
	  0, VA_RT_FORMAT_YUV420_10, 10, false, false },
#endif
};

const struct v4l2r_format_info *v4l2r_format_by_pixelformat(uint32_t pixelformat)
{
	for (unsigned int i = 0; i < sizeof(format_infos) / sizeof(format_infos[0]); i++) {
		if (format_infos[i].pixelformat != pixelformat)
			continue;
		if (format_infos[i].interchange && !v4l2r_interchange_enabled())
			return NULL;
		return &format_infos[i];
	}

	return NULL;
}

uint32_t v4l2r_interchange_twin(uint32_t linear_pixelformat)
{
	uint32_t twin = 0;

	if (!v4l2r_interchange_enabled())
		return 0;

	if (linear_pixelformat == V4L2_PIX_FMT_NV12)
		twin = V4L2_PIX_FMT_APPLE_AX12;
#if HAVE_V4L2_PIX_FMT_P010
	else if (linear_pixelformat == V4L2_PIX_FMT_P010)
		twin = V4L2_PIX_FMT_APPLE_AX03;
#endif

	/* Only twins the format table can export. */
	return twin && v4l2r_format_by_pixelformat(twin) ? twin : 0;
}

bool v4l2r_capture_offers(int fd, uint32_t type, uint32_t pixelformat)
{
	struct v4l2_fmtdesc fmtdesc = {
		.type = type,
	};

	while (ioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) >= 0) {
		if (fmtdesc.pixelformat == pixelformat)
			return true;
		fmtdesc.index++;
	}

	return false;
}

const struct v4l2r_format_info *v4l2r_capture_format_info(struct v4l2r_context *ctx)
{
	/* A failed wait stops the queues. Earlier completed frames still
	 * have the negotiated layout. */
	if (!ctx->streaming && !ctx->completed)
		return NULL;

	return v4l2r_format_by_pixelformat(
		v4l2r_format_pixelformat(&ctx->capture_format));
}

/* --- device enumeration --- */

/* Resolve a character device number to its /dev node via sysfs, avoiding a
 * hard libudev dependency. */
static int devnode_from_devnum(uint32_t major, uint32_t minor, char *path,
			       size_t path_size)
{
	char sys_path[64], line[300];
	FILE *file;
	int ret = -1;

	snprintf(sys_path, sizeof(sys_path), "/sys/dev/char/%u:%u/uevent",
		 major, minor);
	file = fopen(sys_path, "r");
	if (!file)
		return -1;

	while (fgets(line, sizeof(line), file)) {
		if (!strncmp(line, "DEVNAME=", 8)) {
			char *name = line + 8;
			name[strcspn(name, "\n")] = '\0';
			if (strlen(name) + 6 > path_size)
				break;
			snprintf(path, path_size, "/dev/%.250s", name);
			ret = 0;
			break;
		}
	}

	fclose(file);
	return ret;
}

/*
 * Ask the device whether it can decode 10-bit HEVC. There is no V4L2 query for
 * this and the raw CAPTURE formats do not distinguish 8- from 10-bit, so mirror
 * what the decode path does: select the HEVC coded format on the OUTPUT queue,
 * then set a 10-bit HEVC SPS with VIDIOC_S_EXT_CTRLS (no request). Devices that
 * cannot do 10-bit reject the bit depth in try_ctrl with EINVAL (e.g. cedrus on
 * the A64); capable devices accept it.
 *
 * Selecting the coded format first matters: drivers dispatch control validation
 * per selected codec, and some (rkvdec) additionally reject an SPS whose picture
 * size exceeds the current OUTPUT format — so the SPS is sized to the dimensions
 * the device just accepted for the coded format.
 */
#if HAVE_V4L2_CTRL_HEVC
static bool video_device_probe_hevc_10bit(int fd, uint32_t output_type)
{
	bool mplane = V4L2_TYPE_IS_MULTIPLANAR(output_type);
	struct v4l2_format format = { .type = output_type };
	struct v4l2_ctrl_hevc_sps sps = {
		.chroma_format_idc = 1,
		.bit_depth_luma_minus8 = 2,
		.bit_depth_chroma_minus8 = 2,
		.log2_max_pic_order_cnt_lsb_minus4 = 4,
		.log2_diff_max_min_luma_coding_block_size = 3,
		.log2_diff_max_min_luma_transform_block_size = 3,
		.sps_max_dec_pic_buffering_minus1 = 4,
	};
	struct v4l2_ext_control control = {
		.id = V4L2_CID_STATELESS_HEVC_SPS,
		.ptr = &sps,
		.size = sizeof(sps),
	};
	struct v4l2_ext_controls controls = {
		.count = 1,
		.controls = &control,
	};

	if (mplane) {
		format.fmt.pix_mp.width = 1920;
		format.fmt.pix_mp.height = 1088;
		format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
		format.fmt.pix_mp.num_planes = 1;
	} else {
		format.fmt.pix.width = 1920;
		format.fmt.pix.height = 1088;
		format.fmt.pix.pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
	}

	if (ioctl(fd, VIDIOC_S_FMT, &format) < 0)
		return false;

	/* Size the SPS to what the device accepted; some drivers reject an SPS
	 * larger than the current OUTPUT format. */
	if (mplane) {
		sps.pic_width_in_luma_samples = format.fmt.pix_mp.width;
		sps.pic_height_in_luma_samples = format.fmt.pix_mp.height;
	} else {
		sps.pic_width_in_luma_samples = format.fmt.pix.width;
		sps.pic_height_in_luma_samples = format.fmt.pix.height;
	}

	return ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls) == 0;
}
#endif

bool v4l2r_probe_h264_10bit(int fd, uint32_t output_type)
{
#if HAVE_V4L2_CTRL_H264 && VA_CHECK_VERSION(1, 18, 0)
	bool mplane = V4L2_TYPE_IS_MULTIPLANAR(output_type);
	struct v4l2_format format = { .type = output_type };
	struct v4l2_ctrl_h264_sps sps = {
		.profile_idc = 110,
		.level_idc = 40,
		.chroma_format_idc = 1,
		.bit_depth_luma_minus8 = 2,
		.bit_depth_chroma_minus8 = 2,
		.max_num_ref_frames = 4,
		.flags = V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
			 V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE,
	};
	struct v4l2_ext_control control = {
		.id = V4L2_CID_STATELESS_H264_SPS, .ptr = &sps, .size = sizeof(sps),
	};
	struct v4l2_ext_controls controls = { .count = 1, .controls = &control };
	struct v4l2_fmtdesc capture = {
		.type = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
				 V4L2_BUF_TYPE_VIDEO_CAPTURE,
	};
	if (mplane) {
		format.fmt.pix_mp.width = 1920;
		format.fmt.pix_mp.height = 1088;
		format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264_SLICE;
		format.fmt.pix_mp.num_planes = 1;
	} else {
		format.fmt.pix.width = 1920;
		format.fmt.pix.height = 1088;
		format.fmt.pix.pixelformat = V4L2_PIX_FMT_H264_SLICE;
	}
	if (ioctl(fd, VIDIOC_S_FMT, &format) < 0 ||
	    v4l2r_format_pixelformat(&format) != V4L2_PIX_FMT_H264_SLICE)
		return false;
	unsigned int width = mplane ? format.fmt.pix_mp.width : format.fmt.pix.width;
	unsigned int height = mplane ? format.fmt.pix_mp.height : format.fmt.pix.height;
	if (width < 16 || height < 16)
		return false;
	sps.pic_width_in_mbs_minus1 = width / 16 - 1;
	sps.pic_height_in_map_units_minus1 = height / 16 - 1;
	if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls) < 0)
		return false;
	/* Require usable 10-bit output as well as an accepted SPS. An 8-bit
	 * fallback would silently discard the extra precision. */
	while (ioctl(fd, VIDIOC_ENUM_FMT, &capture) >= 0) {
		const struct v4l2r_format_info *info =
			v4l2r_format_by_pixelformat(capture.pixelformat);
		if (info && info->bit_depth == 10 && info->va_fourcc &&
		    info->rt_format == VA_RT_FORMAT_YUV420_10)
			return true;
		capture.index++;
	}
#else
	(void)fd;
	(void)output_type;
#endif
	return false;
}

bool v4l2r_video_device_is_request_decoder(const char *path,
					   struct v4l2r_decoder *decoder)
{
	struct v4l2_capability capability = {0};
	struct v4l2_create_buffers buffers = {0};
	struct v4l2_fmtdesc fmtdesc = {0};
	unsigned int capabilities;
	uint32_t output_type;
	bool coded = false;
	int fd;

	fd = open(path, O_RDWR | O_NONBLOCK);
	if (fd < 0)
		return false;

	if (ioctl(fd, VIDIOC_QUERYCAP, &capability) < 0)
		goto fail;

	capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
		       capability.device_caps : capability.capabilities;

	if (!(capabilities & V4L2_CAP_STREAMING))
		goto fail;

	snprintf(decoder->card, sizeof(decoder->card), "%s", capability.card);

	if (capabilities & V4L2_CAP_VIDEO_M2M_MPLANE)
		output_type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	else if (capabilities & V4L2_CAP_VIDEO_M2M)
		output_type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	else
		goto fail;

	buffers.memory = V4L2_MEMORY_MMAP;
	buffers.format.type = output_type;
	if (ioctl(fd, VIDIOC_CREATE_BUFS, &buffers) < 0)
		goto fail;

	if (!(buffers.capabilities & V4L2_BUF_CAP_SUPPORTS_REQUESTS))
		goto fail;

	/* Collect the coded formats this decoder accepts. */
	decoder->nb_pixelformats = 0;
	fmtdesc.type = output_type;
	while (ioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) >= 0 &&
	       decoder->nb_pixelformats < V4L2R_MAX_PIXELFORMATS) {
		decoder->pixelformats[decoder->nb_pixelformats++] =
			fmtdesc.pixelformat;
		fmtdesc.index++;
	}

	decoder->hevc_10bit = false;
	decoder->h264_10bit = false;
	for (unsigned int i = 0; i < decoder->nb_pixelformats; i++) {
		if (codec_takes_pixelformat(decoder->pixelformats[i]))
			coded = true;
#if HAVE_V4L2_CTRL_HEVC
		if (decoder->pixelformats[i] == V4L2_PIX_FMT_HEVC_SLICE) {
			decoder->hevc_10bit =
				video_device_probe_hevc_10bit(fd, output_type);
		}
#endif
#if HAVE_V4L2_CTRL_H264
		if (decoder->pixelformats[i] == V4L2_PIX_FMT_H264_SLICE)
			decoder->h264_10bit = v4l2r_probe_h264_10bit(fd, output_type);
#endif
	}

	close(fd);
	/*
	 * Requests on OUTPUT alone do not make a decoder: a converter can take
	 * per-frame parameters through requests too (the Apple scaler's AV1
	 * film grain). A decoder reads a coded format some codec handles.
	 */
	return coded;

fail:
	close(fd);
	return false;
}

static void probe_media_device(struct v4l2r_driver *drv, const char *media_path)
{
	struct media_v2_topology topology = {0};
	struct media_v2_interface *interfaces = NULL;
	int media_fd;

	if (drv->nb_decoders >= V4L2R_MAX_DECODERS)
		return;

	media_fd = open(media_path, O_RDWR);
	if (media_fd < 0)
		return;

	if (ioctl(media_fd, MEDIA_IOC_G_TOPOLOGY, &topology) < 0 ||
	    !topology.num_interfaces)
		goto done;

	interfaces = calloc(topology.num_interfaces, sizeof(*interfaces));
	if (!interfaces)
		goto done;

	topology.ptr_interfaces = (uintptr_t)interfaces;
	if (ioctl(media_fd, MEDIA_IOC_G_TOPOLOGY, &topology) < 0)
		goto done;

	for (unsigned int i = 0; i < topology.num_interfaces; i++) {
		struct v4l2r_decoder *decoder = &drv->decoders[drv->nb_decoders];
		char video_path[256];

		if (interfaces[i].intf_type != MEDIA_INTF_T_V4L_VIDEO)
			continue;

		if (devnode_from_devnum(interfaces[i].devnode.major,
					interfaces[i].devnode.minor,
					video_path, sizeof(video_path)) < 0)
			continue;

		if (!v4l2r_video_device_is_request_decoder(video_path, decoder))
			continue;

		snprintf(decoder->media_path, sizeof(decoder->media_path),
			 "%s", media_path);
		snprintf(decoder->video_path, sizeof(decoder->video_path),
			 "%s", video_path);
		drv->nb_decoders++;

		if (drv->nb_decoders >= V4L2R_MAX_DECODERS)
			break;
	}

done:
	free(interfaces);
	close(media_fd);
}

static void enumerate_decoders(struct v4l2r_driver *drv)
{
	const char *env_media = getenv("LIBVA_V4L2_REQUEST_MEDIA_PATH");

	if (env_media) {
		probe_media_device(drv, env_media);
		return;
	}

	for (int i = 0; i < 64 && drv->nb_decoders < V4L2R_MAX_DECODERS; i++) {
		char media_path[32];

		snprintf(media_path, sizeof(media_path), "/dev/media%d", i);
		if (access(media_path, F_OK) < 0)
			continue;

		probe_media_device(drv, media_path);
	}
}

/*
 * A usable format converter is a plain (non-request) mem2mem device that
 * can read at least one decoder-only CAPTURE format and write NV12, e.g.
 * the Rockchip RGA reading packed 10-bit NV15.
 */
enum v4l2r_converter_rank {
	V4L2R_CONVERTER_NONE = 0,
	V4L2R_CONVERTER_FALLBACK,
	V4L2R_CONVERTER_PRIMARY,
};

static enum v4l2r_converter_rank
video_device_is_converter(const char *path, struct v4l2r_converter *conv)
{
	struct v4l2_capability capability = {0};
	struct v4l2_fmtdesc fmtdesc = {0};
	unsigned int capabilities;
	bool nv12_capture = false;
	bool has_non_va_src = false;
	bool has_high_depth_src = false;
	bool raw_yuv_output = false;
	int fd;

	fd = open(path, O_RDWR | O_NONBLOCK);
	if (fd < 0)
		return V4L2R_CONVERTER_NONE;

	if (ioctl(fd, VIDIOC_QUERYCAP, &capability) < 0)
		goto fail;

	capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
		       capability.device_caps : capability.capabilities;

	if (!(capabilities & V4L2_CAP_STREAMING) ||
	    !(capabilities & V4L2_CAP_VIDEO_M2M_MPLANE))
		goto fail;

	snprintf(conv->card, sizeof(conv->card), "%s", capability.card);
	conv->media_path[0] = '\0';
	conv->has_av1_film_grain = false;

	/* Collect the source formats the converter reads. */
	conv->nb_pixelformats = 0;
	fmtdesc.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	while (ioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) >= 0 &&
	       conv->nb_pixelformats < V4L2R_MAX_PIXELFORMATS) {
		const struct v4l2r_format_info *info =
			v4l2r_format_by_pixelformat(fmtdesc.pixelformat);

		conv->pixelformats[conv->nb_pixelformats++] =
			fmtdesc.pixelformat;

		/* Prefer converters that handle formats we cannot hand out
		 * directly (e.g. NV15); keep >8-bit-only converters (e.g. P010)
		 * as a fallback so we do not shadow a fuller converter. */
		if (info && !info->interchange) {
			if (!info->va_fourcc)
				has_non_va_src = true;
			else if (info->bit_depth > 8)
				has_high_depth_src = true;
		}
		if (info && (info->va_fourcc || info->interchange))
			raw_yuv_output = true;

		fmtdesc.index++;
	}

	/* Collect the destination formats too: a scaler that writes Apple
	 * Interchange lets film grain land in the decoder's own layout. */
	conv->nb_capture_pixelformats = 0;
	memset(&fmtdesc, 0, sizeof(fmtdesc));
	fmtdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	while (ioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) >= 0) {
		if (fmtdesc.pixelformat == V4L2_PIX_FMT_NV12)
			nv12_capture = true;
		if (conv->nb_capture_pixelformats < V4L2R_MAX_PIXELFORMATS)
			conv->capture_pixelformats[conv->nb_capture_pixelformats++] =
				fmtdesc.pixelformat;
		fmtdesc.index++;
	}

#if HAVE_V4L2_CTRL_AV1
	if (nv12_capture && raw_yuv_output) {
		struct v4l2_query_ext_ctrl qctrl = {
			.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
		};

		/*
		 * The film grain travels in requests, allocated on the media
		 * device that reports the converter's bus_info.
		 */
		if (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &qctrl) == 0 &&
		    capability.bus_info[0]) {
			for (int m = 0; m < 64; m++) {
				char media_path[32];
				struct media_device_info minfo = {0};
				int mfd;

				snprintf(media_path, sizeof(media_path),
					 "/dev/media%d", m);
				if (access(media_path, F_OK) < 0)
					continue;
				mfd = open(media_path, O_RDWR | O_CLOEXEC);
				if (mfd < 0)
					continue;
				if (ioctl(mfd, MEDIA_IOC_DEVICE_INFO, &minfo) == 0 &&
				    !strcmp(minfo.bus_info,
					    (const char *)capability.bus_info)) {
					snprintf(conv->media_path,
						 sizeof(conv->media_path),
						 "%s", media_path);
					conv->has_av1_film_grain = true;
					close(mfd);
					break;
				}
				close(mfd);
			}
		}
	}
#endif

	close(fd);
	if (!nv12_capture)
		return V4L2R_CONVERTER_NONE;
	if (has_non_va_src || conv->has_av1_film_grain)
		return V4L2R_CONVERTER_PRIMARY;
	if (has_high_depth_src)
		return V4L2R_CONVERTER_FALLBACK;
	return V4L2R_CONVERTER_NONE;

fail:
	close(fd);
	return V4L2R_CONVERTER_NONE;
}

/* Called lazily via v4l2r_converter_available(), with drv->mutex held. */
static void enumerate_converters(struct v4l2r_driver *drv)
{
	struct v4l2r_converter fallback = {0};
	bool has_fallback = false;

	if (getenv("V4L2R_NO_CONVERT"))
		return;

	for (int i = 0; i < 64; i++) {
		struct v4l2r_converter candidate = {0};
		enum v4l2r_converter_rank rank;
		char video_path[32];
		bool is_decoder = false;

		snprintf(video_path, sizeof(video_path), "/dev/video%d", i);
		if (access(video_path, F_OK) < 0)
			continue;

		for (unsigned int j = 0; j < drv->nb_decoders; j++) {
			if (!strcmp(drv->decoders[j].video_path, video_path)) {
				is_decoder = true;
				break;
			}
		}
		if (is_decoder)
			continue;

		rank = video_device_is_converter(video_path, &candidate);
		if (rank == V4L2R_CONVERTER_NONE)
			continue;

		snprintf(candidate.video_path, sizeof(candidate.video_path),
			 "%s", video_path);
		if (rank == V4L2R_CONVERTER_PRIMARY) {
			drv->converter = candidate;
			drv->has_converter = true;
			v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO,
				   "converter-detect", 0,
				   "detected format converter %s [%s]",
				   video_path, drv->converter.card);
			return;
		}

		if (!has_fallback) {
			fallback = candidate;
			has_fallback = true;
		}
	}

	if (has_fallback) {
		drv->converter = fallback;
		drv->has_converter = true;
		v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO,
			   "converter-detect", 0,
			   "detected format converter %s [%s]",
			   drv->converter.video_path, drv->converter.card);
	}
}

/*
 * Probe for a converter on first use. Scanning the video device nodes
 * costs a few dozen opens/ioctls, so it is deferred until something can
 * actually use the result: plain 8-bit playback and vainfo never trigger
 * it.
 */
bool v4l2r_converter_available(struct v4l2r_driver *drv)
{
	pthread_mutex_lock(&drv->mutex);
	if (!drv->converter_probed) {
		enumerate_converters(drv);
		drv->converter_probed = true;
	}
	pthread_mutex_unlock(&drv->mutex);

	return drv->has_converter;
}

bool v4l2r_converter_supports(struct v4l2r_driver *drv, uint32_t pixelformat)
{
	if (!v4l2r_converter_available(drv))
		return false;

	for (unsigned int i = 0; i < drv->converter.nb_pixelformats; i++) {
		if (drv->converter.pixelformats[i] == pixelformat)
			return true;
	}

	return false;
}

bool v4l2r_converter_writes(struct v4l2r_driver *drv, uint32_t pixelformat)
{
	if (!v4l2r_converter_available(drv))
		return false;

	for (unsigned int i = 0; i < drv->converter.nb_capture_pixelformats; i++) {
		if (drv->converter.capture_pixelformats[i] == pixelformat)
			return true;
	}

	return false;
}

bool v4l2r_converter_has_av1_fgs(struct v4l2r_driver *drv)
{
	return v4l2r_converter_available(drv) &&
	       drv->converter.has_av1_film_grain &&
	       drv->converter.media_path[0] != '\0';
}

static bool driver_supports_pixelformat(struct v4l2r_driver *drv,
					uint32_t pixelformat)
{
	for (unsigned int i = 0; i < drv->nb_decoders; i++) {
		for (unsigned int j = 0; j < drv->decoders[i].nb_pixelformats; j++) {
			if (drv->decoders[i].pixelformats[j] == pixelformat)
				return true;
		}
	}

	return false;
}

/* Whether some decoder can decode 10-bit HEVC. */
static bool driver_supports_hevc_10bit(struct v4l2r_driver *drv)
{
	for (unsigned int i = 0; i < drv->nb_decoders; i++) {
		if (drv->decoders[i].hevc_10bit)
			return true;
	}

	return false;
}

/*
 * Whether a decode profile is usable: some decoder must accept the codec's
 * coded format, and for 10-bit profiles the hardware must actually support the
 * higher bit depth (advertising Main10 on an 8-bit-only decoder would make
 * clients pick VA-API and then fail every frame at decode time).
 */
static bool driver_supports_profile(struct v4l2r_driver *drv, VAProfile profile)
{
	const struct v4l2r_codec *codec = v4l2r_codec_for_profile(profile);

	if (!codec || !driver_supports_pixelformat(drv, codec->pixelformat))
		return false;

	if (profile == VAProfileHEVCMain10 && !driver_supports_hevc_10bit(drv))
		return false;

#if VA_CHECK_VERSION(1, 18, 0)
	if (profile == VAProfileH264High10) {
		if (drv->h264_high10 == V4L2R_H264_HIGH10_OFF)
			return false;
		for (unsigned int i = 0; i < drv->nb_decoders; i++)
			if (drv->decoders[i].h264_10bit)
				return true;
		return false;
	}
#endif

	return true;
}

/* --- config --- */

static void add_profile_unique(VAProfile *profiles, int *count,
			       VAProfile profile)
{
	for (int i = 0; i < *count; i++) {
		if (profiles[i] == profile)
			return;
	}
	if (*count < V4L2R_MAX_PROFILES)
		profiles[(*count)++] = profile;
}

VAStatus v4l2r_QueryConfigProfiles(VADriverContextP va_ctx, VAProfile *profiles,
				   int *num_profiles)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	int count = 0;

	if (!profiles || !num_profiles)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	v4l2r_ensure_encoders(drv);

	pthread_mutex_lock(&drv->mutex);

	/* Guarded like v4l2r_codec_for_profile: the table is empty without
	 * codec UAPI, and GCC 9 also warns about subscripts into a
	 * zero-length array. */
#if HAVE_V4L2R_CODECS
	unsigned int nb_codecs;
	const struct v4l2r_codec **list = v4l2r_codec_list(&nb_codecs);

	for (unsigned int i = 0; i < nb_codecs; i++) {
		if (!driver_supports_pixelformat(drv, list[i]->pixelformat))
			continue;

		for (unsigned int j = 0; j < list[i]->nb_profiles; j++) {
			if (!driver_supports_profile(drv, list[i]->profiles[j]))
				continue;
			add_profile_unique(profiles, &count,
					   list[i]->profiles[j]);
		}
	}
#endif

	if (drv->nb_encoders) {
		static const VAProfile enc_profiles[] = {
			VAProfileH264ConstrainedBaseline,
			VAProfileH264Main,
			VAProfileH264High,
			VAProfileHEVCMain,
			VAProfileHEVCMain10,
		};

		for (unsigned int i = 0;
		     i < sizeof(enc_profiles) / sizeof(enc_profiles[0]); i++) {
			if (v4l2r_encoder_supports_profile(drv, enc_profiles[i]))
				add_profile_unique(profiles, &count,
						   enc_profiles[i]);
		}
	}

	/* Video processing. Listed unconditionally so plain decode clients
	 * enumerating profiles never trigger the converter device scan; the
	 * entrypoint query performs the actual probe. */
	add_profile_unique(profiles, &count, VAProfileNone);

	pthread_mutex_unlock(&drv->mutex);

	*num_profiles = count;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_QueryConfigEntrypoints(VADriverContextP va_ctx, VAProfile profile,
				      VAEntrypoint *entrypoints,
				      int *num_entrypoints)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	const struct v4l2r_codec *codec = v4l2r_codec_for_profile(profile);
	int count = 0;

	if (!entrypoints || !num_entrypoints)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (profile == VAProfileNone) {
		if (v4l2r_converter_available(drv))
			entrypoints[count++] = VAEntrypointVideoProc;
	} else {
		if (codec && driver_supports_profile(drv, profile))
			entrypoints[count++] = VAEntrypointVLD;
		if (v4l2r_profile_may_encode(profile)) {
			v4l2r_ensure_encoders(drv);
			if (v4l2r_encoder_supports_profile(drv, profile))
				entrypoints[count++] = VAEntrypointEncSlice;
		}
	}

	*num_entrypoints = count;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_CreateConfig(VADriverContextP va_ctx, VAProfile profile,
			    VAEntrypoint entrypoint, VAConfigAttrib *attrib_list,
			    int num_attribs, VAConfigID *config_id)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	const struct v4l2r_codec *codec = NULL;
	struct v4l2r_config *config;
	uint32_t enc_rc_supported = 0;
	uint32_t enc_rc_mode = 0;
	bool is_encode = false;
	VAConfigID id;

	if (!config_id || num_attribs < 0 || (num_attribs && !attrib_list))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (profile == VAProfileNone) {
		/* Video processing (rotation/mirroring/scaling blits) runs
		 * on the format converter. */
		if (entrypoint != VAEntrypointVideoProc ||
		    !v4l2r_converter_available(drv)) {
			v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_DEBUG,
				   V4L2R_DIAG_UNSUPPORTED, "create-config", 0,
				   "entrypoint %s is not available for %s",
				   vaEntrypointStr(entrypoint),
				   vaProfileStr(profile));
			return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
		}
	} else if (entrypoint == VAEntrypointEncSlice) {
		v4l2r_ensure_encoders(drv);
		if (!v4l2r_encoder_supports_profile(drv, profile)) {
			bool dec_ok = v4l2r_codec_for_profile(profile) &&
				      driver_supports_profile(drv, profile);

			v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_DEBUG,
				   V4L2R_DIAG_UNSUPPORTED, "create-config", 0,
				   "encode %s is not supported by any encoder",
				   vaProfileStr(profile));
			return dec_ok ? VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT :
					VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
		}
		enc_rc_supported = v4l2r_enc_rc_modes(drv, profile);
		is_encode = true;
	} else {
		codec = v4l2r_codec_for_profile(profile);
		if (!codec || !driver_supports_profile(drv, profile)) {
			bool enc_ok = false;

			if (v4l2r_profile_may_encode(profile)) {
				v4l2r_ensure_encoders(drv);
				enc_ok = v4l2r_encoder_supports_profile(drv, profile);
			}
			v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_DEBUG,
				   V4L2R_DIAG_UNSUPPORTED, "create-config", 0,
				   "profile %s is not supported by any decoder",
				   vaProfileStr(profile));
			if (enc_ok)
				return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
			return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
		}

		if (entrypoint != VAEntrypointVLD) {
			v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_DEBUG,
				   V4L2R_DIAG_UNSUPPORTED, "create-config", 0,
				   "entrypoint %s is not available for %s",
				   vaEntrypointStr(entrypoint),
				   vaProfileStr(profile));
			return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
		}
	}

	pthread_mutex_lock(&drv->mutex);
	id = v4l2r_handles_alloc(&drv->configs, sizeof(*config));
	config = V4L2R_CONFIG(drv, id);
	pthread_mutex_unlock(&drv->mutex);
	if (!config)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	config->profile = profile;
	config->entrypoint = entrypoint;
	config->codec = codec;
	config->rt_format = is_encode ?
		(profile == VAProfileHEVCMain10 ?
			VA_RT_FORMAT_YUV420_10 : VA_RT_FORMAT_YUV420) :
		v4l2r_profile_rt_format(profile);

	config->attributes[0].type = VAConfigAttribRTFormat;
	config->attributes[0].value = config->rt_format;
	config->nb_attributes = 1;

	for (int i = 0; i < num_attribs; i++) {
		if (attrib_list[i].type == VAConfigAttribRTFormat) {
			unsigned int rt_format =
				attrib_list[i].value & config->rt_format;

			if (!rt_format) {
				pthread_mutex_lock(&drv->mutex);
				v4l2r_handles_free(&drv->configs, id);
				pthread_mutex_unlock(&drv->mutex);
				v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_DEBUG,
					   V4L2R_DIAG_UNSUPPORTED, "create-config", 0,
					   "RT format 0x%x is not available for %s",
					   attrib_list[i].value,
					   vaProfileStr(profile));
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
			}
			config->rt_format = rt_format;
			config->attributes[0].value = rt_format;
			continue;
		}

		if (is_encode &&
		    attrib_list[i].type == VAConfigAttribRateControl) {
			uint32_t rc = attrib_list[i].value;

			if (!rc || (rc & ~enc_rc_supported)) {
				pthread_mutex_lock(&drv->mutex);
				v4l2r_handles_free(&drv->configs, id);
				pthread_mutex_unlock(&drv->mutex);
				v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_DEBUG,
					   V4L2R_DIAG_UNSUPPORTED, "create-config", 0,
					   "rate control 0x%x is not supported for %s",
					   rc, vaProfileStr(profile));
				return VA_STATUS_ERROR_ATTR_NOT_SUPPORTED;
			}
			enc_rc_mode = rc;
		}

		if (config->nb_attributes < V4L2R_MAX_CONFIG_ATTRIBUTES)
			config->attributes[config->nb_attributes++] =
				attrib_list[i];
	}

	if (is_encode) {
		if (!enc_rc_mode) {
			if (enc_rc_supported & VA_RC_VBR)
				enc_rc_mode = VA_RC_VBR;
			else if (enc_rc_supported & VA_RC_CQP)
				enc_rc_mode = VA_RC_CQP;
			else if (enc_rc_supported & VA_RC_CBR)
				enc_rc_mode = VA_RC_CBR;
			else
				enc_rc_mode = enc_rc_supported;
			if (config->nb_attributes < V4L2R_MAX_CONFIG_ATTRIBUTES) {
				config->attributes[config->nb_attributes].type =
					VAConfigAttribRateControl;
				config->attributes[config->nb_attributes].value =
					enc_rc_mode;
				config->nb_attributes++;
			}
		}
		config->rc_mode = enc_rc_mode;
	}

	*config_id = id;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_DestroyConfig(VADriverContextP va_ctx, VAConfigID config_id)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	VAStatus status = VA_STATUS_SUCCESS;

	pthread_mutex_lock(&drv->mutex);
	if (!V4L2R_CONFIG(drv, config_id))
		status = VA_STATUS_ERROR_INVALID_CONFIG;
	else
		v4l2r_handles_free(&drv->configs, config_id);
	pthread_mutex_unlock(&drv->mutex);

	return status;
}

VAStatus v4l2r_QueryConfigAttributes(VADriverContextP va_ctx,
				     VAConfigID config_id, VAProfile *profile,
				     VAEntrypoint *entrypoint,
				     VAConfigAttrib *attrib_list,
				     int *num_attribs)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_config *config;

	pthread_mutex_lock(&drv->mutex);
	config = V4L2R_CONFIG(drv, config_id);
	if (!config) {
		pthread_mutex_unlock(&drv->mutex);
		return VA_STATUS_ERROR_INVALID_CONFIG;
	}

	if (profile)
		*profile = config->profile;
	if (entrypoint)
		*entrypoint = config->entrypoint;
	if (num_attribs)
		*num_attribs = config->nb_attributes;
	if (attrib_list) {
		for (int i = 0; i < config->nb_attributes; i++)
			attrib_list[i] = config->attributes[i];
	}
	pthread_mutex_unlock(&drv->mutex);

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_GetConfigAttributes(VADriverContextP va_ctx, VAProfile profile,
				   VAEntrypoint entrypoint,
				   VAConfigAttrib *attrib_list, int num_attribs)
{
	if (num_attribs < 0 || (num_attribs && !attrib_list))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (entrypoint == VAEntrypointEncSlice)
		return v4l2r_enc_get_config_attributes(v4l2r_driver(va_ctx),
						       profile, attrib_list,
						       num_attribs);

	for (int i = 0; i < num_attribs; i++) {
		switch (attrib_list[i].type) {
		case VAConfigAttribRTFormat:
			attrib_list[i].value = v4l2r_profile_rt_format(profile);
			break;
		default:
			attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
			break;
		}
	}

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_QueryDisplayAttributes(VADriverContextP va_ctx,
				      VADisplayAttribute *attr_list,
				      int *num_attributes)
{
	(void)va_ctx;
	(void)attr_list;

	if (num_attributes)
		*num_attributes = 0;

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_GetDisplayAttributes(VADriverContextP va_ctx,
				    VADisplayAttribute *attr_list,
				    int num_attributes)
{
	(void)va_ctx;
	(void)attr_list;
	(void)num_attributes;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

VAStatus v4l2r_SetDisplayAttributes(VADriverContextP va_ctx,
				    VADisplayAttribute *attr_list,
				    int num_attributes)
{
	(void)va_ctx;
	(void)attr_list;
	(void)num_attributes;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

/* --- driver init/terminate --- */

VAStatus v4l2r_Terminate(VADriverContextP va_ctx)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	unsigned int iter;
	uint32_t id;

	/* Tear down leftover objects, contexts first so surfaces unbind. */
	iter = 0;
	while (v4l2r_handles_next(&drv->contexts, &iter, &id))
		v4l2r_DestroyContext(va_ctx, id);

	iter = 0;
	while (v4l2r_handles_next(&drv->images, &iter, &id))
		v4l2r_DestroyImage(va_ctx, id);

	iter = 0;
	while (v4l2r_handles_next(&drv->buffers, &iter, &id))
		v4l2r_DestroyBuffer(va_ctx, id);

	iter = 0;
	while (v4l2r_handles_next(&drv->surfaces, &iter, &id))
		v4l2r_DestroySurfaces(va_ctx, &id, 1);

	v4l2r_handles_destroy(&drv->configs);
	v4l2r_handles_destroy(&drv->contexts);
	v4l2r_handles_destroy(&drv->surfaces);
	v4l2r_handles_destroy(&drv->buffers);
	v4l2r_handles_destroy(&drv->images);

	pthread_mutex_destroy(&drv->mutex);
	pthread_mutex_destroy(&drv->api_mutex);
	pthread_cond_destroy(&drv->enc_cond);

	free(drv);
	v4l2r_diag_flush();
	va_ctx->pDriverData = NULL;

	return VA_STATUS_SUCCESS;
}

/* Whether libavcodec is mapped into this process, however it was loaded
 * (also dlopen()ed with RTLD_LOCAL, as browsers do). */
static int find_libavcodec(struct dl_phdr_info *info, size_t size, void *data)
{
	const char *name = info->dlpi_name;
	const char *slash = name ? strrchr(name, '/') : NULL;

	(void)size;
	if (slash)
		name = slash + 1;
	if (name && !strncmp(name, "libavcodec.so", strlen("libavcodec.so"))) {
		*(bool *)data = true;
		return 1;
	}
	return 0;
}

static bool client_has_libavcodec(void)
{
	bool found = false;

	dl_iterate_phdr(find_libavcodec, &found);
	return found;
}

/* libva looks up __vaDriverInit_<major>_<minor> when loading the module. */
#define V4L2R_INIT_NAME2(major, minor) __vaDriverInit_##major##_##minor
#define V4L2R_INIT_NAME1(major, minor) V4L2R_INIT_NAME2(major, minor)
#define V4L2R_DRIVER_INIT V4L2R_INIT_NAME1(VA_MAJOR_VERSION, VA_MINOR_VERSION)

VAStatus __attribute__((visibility("default")))
V4L2R_DRIVER_INIT(VADriverContextP va_ctx);

VAStatus V4L2R_DRIVER_INIT(VADriverContextP va_ctx)
{
	struct VADriverVTable *vtable = va_ctx->vtable;
	struct v4l2r_driver *drv;

	va_ctx->version_major = VA_MAJOR_VERSION;
	va_ctx->version_minor = VA_MINOR_VERSION;
	va_ctx->max_profiles = V4L2R_MAX_PROFILES;
	va_ctx->max_entrypoints = V4L2R_MAX_ENTRYPOINTS;
	va_ctx->max_attributes = V4L2R_MAX_CONFIG_ATTRIBUTES;
	va_ctx->max_image_formats = V4L2R_MAX_IMAGE_FORMATS;
	va_ctx->max_subpic_formats = V4L2R_MAX_SUBPIC_FORMATS;
	va_ctx->max_display_attributes = V4L2R_MAX_DISPLAY_ATTRIBUTES;
	va_ctx->str_vendor = V4L2R_STR_VENDOR;

	vtable->vaTerminate = v4l2r_Terminate;
	vtable->vaQueryConfigProfiles = v4l2r_QueryConfigProfiles;
	vtable->vaQueryConfigEntrypoints = v4l2r_QueryConfigEntrypoints;
	vtable->vaQueryConfigAttributes = v4l2r_QueryConfigAttributes;
	vtable->vaCreateConfig = v4l2r_CreateConfig;
	vtable->vaDestroyConfig = v4l2r_DestroyConfig;
	vtable->vaGetConfigAttributes = v4l2r_GetConfigAttributes;
	vtable->vaCreateSurfaces = v4l2r_CreateSurfaces;
	vtable->vaCreateSurfaces2 = v4l2r_CreateSurfaces2;
	vtable->vaDestroySurfaces = v4l2r_DestroySurfaces;
	vtable->vaExportSurfaceHandle = v4l2r_ExportSurfaceHandle;
	vtable->vaCreateContext = v4l2r_CreateContext;
	vtable->vaDestroyContext = v4l2r_DestroyContext;
	vtable->vaCreateBuffer = v4l2r_CreateBuffer;
	vtable->vaBufferSetNumElements = v4l2r_BufferSetNumElements;
	vtable->vaMapBuffer = v4l2r_MapBuffer;
	vtable->vaUnmapBuffer = v4l2r_UnmapBuffer;
	vtable->vaDestroyBuffer = v4l2r_DestroyBuffer;
	vtable->vaBufferInfo = v4l2r_BufferInfo;
	vtable->vaAcquireBufferHandle = v4l2r_AcquireBufferHandle;
	vtable->vaReleaseBufferHandle = v4l2r_ReleaseBufferHandle;
	vtable->vaBeginPicture = v4l2r_BeginPicture;
	vtable->vaRenderPicture = v4l2r_RenderPicture;
	vtable->vaEndPicture = v4l2r_EndPicture;
	vtable->vaSyncSurface = v4l2r_SyncSurface;
	vtable->vaQuerySurfaceAttributes = v4l2r_QuerySurfaceAttributes;
	vtable->vaQuerySurfaceStatus = v4l2r_QuerySurfaceStatus;
	vtable->vaPutSurface = v4l2r_PutSurface;
	vtable->vaLockSurface = v4l2r_LockSurface;
	vtable->vaUnlockSurface = v4l2r_UnlockSurface;
	vtable->vaQueryImageFormats = v4l2r_QueryImageFormats;
	vtable->vaCreateImage = v4l2r_CreateImage;
	vtable->vaDeriveImage = v4l2r_DeriveImage;
	vtable->vaDestroyImage = v4l2r_DestroyImage;
	vtable->vaSetImagePalette = v4l2r_SetImagePalette;
	vtable->vaGetImage = v4l2r_GetImage;
	vtable->vaPutImage = v4l2r_PutImage;
	vtable->vaQuerySubpictureFormats = v4l2r_QuerySubpictureFormats;
	vtable->vaCreateSubpicture = v4l2r_CreateSubpicture;
	vtable->vaDestroySubpicture = v4l2r_DestroySubpicture;
	vtable->vaSetSubpictureImage = v4l2r_SetSubpictureImage;
	vtable->vaSetSubpictureChromakey = v4l2r_SetSubpictureChromakey;
	vtable->vaSetSubpictureGlobalAlpha = v4l2r_SetSubpictureGlobalAlpha;
	vtable->vaAssociateSubpicture = v4l2r_AssociateSubpicture;
	vtable->vaDeassociateSubpicture = v4l2r_DeassociateSubpicture;
	vtable->vaQueryDisplayAttributes = v4l2r_QueryDisplayAttributes;
	vtable->vaGetDisplayAttributes = v4l2r_GetDisplayAttributes;
	vtable->vaSetDisplayAttributes = v4l2r_SetDisplayAttributes;

	if (va_ctx->vtable_vpp) {
		va_ctx->vtable_vpp->vaQueryVideoProcFilters =
			v4l2r_QueryVideoProcFilters;
		va_ctx->vtable_vpp->vaQueryVideoProcFilterCaps =
			v4l2r_QueryVideoProcFilterCaps;
		va_ctx->vtable_vpp->vaQueryVideoProcPipelineCaps =
			v4l2r_QueryVideoProcPipelineCaps;
	}

	drv = calloc(1, sizeof(*drv));
	if (!drv)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	/* FFmpeg sends its internal QP bit-depth bias in VA parameters
	 * (pic_init_qp_minus26 = init_qp - 26, with init_qp including
	 * 6 * bit_depth_luma_minus8), other clients the PPS syntax values.
	 * Without LIBVA_V4L2_H264_HIGH10 (or with "auto"), High 10 is offered
	 * in FFmpeg's mode to a process that has libavcodec loaded, and not
	 * at all to other clients, whose convention is not known. */
	const char *high10 = getenv("LIBVA_V4L2_H264_HIGH10");
	if (high10 && !strcmp(high10, "native"))
		drv->h264_high10 = V4L2R_H264_HIGH10_NATIVE;
	else if (high10 && !strcmp(high10, "ffmpeg"))
		drv->h264_high10 = V4L2R_H264_HIGH10_FFMPEG;
	else if ((!high10 || !strcmp(high10, "auto")) && client_has_libavcodec())
		drv->h264_high10 = V4L2R_H264_HIGH10_FFMPEG;
	else if (high10 && strcmp(high10, "off") && strcmp(high10, "auto"))
		v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_CLIENT,
			   "driver-init", 0,
			   "unknown LIBVA_V4L2_H264_HIGH10 value; High 10 disabled");

	if (v4l2r_handles_init(&drv->configs, V4L2R_ID_OFFSET_CONFIG) < 0 ||
	    v4l2r_handles_init(&drv->contexts, V4L2R_ID_OFFSET_CONTEXT) < 0 ||
	    v4l2r_handles_init(&drv->surfaces, V4L2R_ID_OFFSET_SURFACE) < 0 ||
	    v4l2r_handles_init(&drv->buffers, V4L2R_ID_OFFSET_BUFFER) < 0 ||
	    v4l2r_handles_init(&drv->images, V4L2R_ID_OFFSET_IMAGE) < 0) {
		v4l2r_handles_destroy(&drv->configs);
		v4l2r_handles_destroy(&drv->contexts);
		v4l2r_handles_destroy(&drv->surfaces);
		v4l2r_handles_destroy(&drv->buffers);
		v4l2r_handles_destroy(&drv->images);
		free(drv);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}

	pthread_mutex_init(&drv->mutex, NULL);
	pthread_mutex_init(&drv->api_mutex, NULL);
	pthread_cond_init(&drv->enc_cond, NULL);
	va_ctx->pDriverData = drv;
	v4l2r_lock_surface_api(vtable);

	enumerate_decoders(drv);
	if (!drv->nb_decoders)
		v4l2r_ensure_encoders(drv);
	if (!drv->nb_decoders && !drv->nb_encoders) {
		v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_UNSUPPORTED,
			   "driver-init", 0,
			   "no V4L2 Request API decoder or stateful encoder found");
		v4l2r_Terminate(va_ctx);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO, "driver-init", 0,
		   "detected %u Request API decoder%s", drv->nb_decoders,
		   drv->nb_decoders == 1 ? "" : "s");
	v4l2r_diag_driver(drv);

	return VA_STATUS_SUCCESS;
}
