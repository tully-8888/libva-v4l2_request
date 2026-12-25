/*
 * Surfaces: creation, synchronization and zero-copy dma-buf export.
 *
 * A surface is a thin handle; the backing CAPTURE buffer is allocated by
 * the context the surface is first decoded with. Export hands out the
 * V4L2 buffer planes as DRM PRIME file descriptors without any copy.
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

#include <linux/videodev2.h>

#include <drm_fourcc.h>
#include <va/va_drmcommon.h>

#include "v4l2_request.h"

bool v4l2r_modifier_is_linear(uint64_t modifier)
{
#ifdef DRM_FORMAT_MOD_INVALID
	return modifier == DRM_FORMAT_MOD_LINEAR ||
	       modifier == DRM_FORMAT_MOD_INVALID;
#else
	return modifier == DRM_FORMAT_MOD_LINEAR;
#endif
}

static uint32_t fourcc_to_v4l2_raw(uint32_t fourcc)
{
	if (fourcc == VA_FOURCC_NV12 || fourcc == DRM_FORMAT_NV12)
		return V4L2_PIX_FMT_NV12;
#if HAVE_V4L2_PIX_FMT_P010
	if (fourcc == VA_FOURCC_P010 || fourcc == DRM_FORMAT_P010)
		return V4L2_PIX_FMT_P010;
#endif
	return 0;
}

static VAStatus surface_import_prime2(struct v4l2r_surface *surface,
				      const VADRMPRIMESurfaceDescriptor *desc,
				      unsigned int width, unsigned int height)
{
	struct v4l2r_surface_backing *backing;
	uint32_t pixelformat = fourcc_to_v4l2_raw(desc->fourcc);
	unsigned int obj0, obj1;
	uint32_t off0, off1, pitch0, pitch1;

	if (!pixelformat)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (desc->num_objects < 1 || desc->num_objects > 2 ||
	    desc->num_objects > VIDEO_MAX_PLANES)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (desc->num_layers == 1) {
		if (desc->layers[0].num_planes != 2)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		obj0 = desc->layers[0].object_index[0];
		off0 = desc->layers[0].offset[0];
		pitch0 = desc->layers[0].pitch[0];
		obj1 = desc->layers[0].object_index[1];
		off1 = desc->layers[0].offset[1];
		pitch1 = desc->layers[0].pitch[1];
	} else if (desc->num_layers == 2) {
		if (desc->layers[0].num_planes != 1 ||
		    desc->layers[1].num_planes != 1)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		obj0 = desc->layers[0].object_index[0];
		off0 = desc->layers[0].offset[0];
		pitch0 = desc->layers[0].pitch[0];
		obj1 = desc->layers[1].object_index[0];
		off1 = desc->layers[1].offset[0];
		pitch1 = desc->layers[1].pitch[0];
	} else {
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	}

	if (obj0 >= desc->num_objects || obj1 >= desc->num_objects ||
	    !pitch0 || !pitch1)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	for (unsigned int k = 0; k < desc->num_objects; k++) {
		if (desc->objects[k].fd < 0 || !desc->objects[k].size ||
		    !v4l2r_modifier_is_linear(desc->objects[k].drm_format_modifier))
			return VA_STATUS_ERROR_INVALID_PARAMETER;
	}
	if (off0 >= desc->objects[obj0].size ||
	    off1 >= desc->objects[obj1].size)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	backing = calloc(1, sizeof(*backing));
	if (!backing)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	for (unsigned int k = 0; k < VIDEO_MAX_PLANES; k++)
		backing->dmabuf_fd[k] = -1;

	for (unsigned int k = 0; k < desc->num_objects; k++) {
		int fd = fcntl(desc->objects[k].fd, F_DUPFD_CLOEXEC, 0);

		if (fd < 0) {
			for (unsigned int j = 0; j < k; j++)
				close(backing->dmabuf_fd[j]);
			free(backing);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
		backing->dmabuf_fd[k] = fd;
		backing->plane_size[k] = desc->objects[k].size;
	}

	backing->imported = true;
	backing->pixelformat = pixelformat;
	backing->width = desc->width ? desc->width : width;
	backing->height = desc->height ? desc->height : height;
	backing->pitch = pitch0;
	backing->plane_pitch[0] = pitch0;
	backing->plane_pitch[1] = pitch1;
	backing->plane_offset[0] = off0;
	backing->plane_offset[1] = off1;
	backing->plane_obj[0] = obj0;
	backing->plane_obj[1] = obj1;
	backing->drm_modifier = desc->objects[obj0].drm_format_modifier;
	backing->nb_planes = desc->num_objects;

	surface->backing = backing;
	surface->fourcc = pixelformat == V4L2_PIX_FMT_NV12 ?
			  VA_FOURCC_NV12 : VA_FOURCC_P010;
	return VA_STATUS_SUCCESS;
}

static VAStatus surface_import_prime(struct v4l2r_surface *surface,
				     const VASurfaceAttribExternalBuffers *ext,
				     unsigned int surf_idx,
				     unsigned int num_surfaces,
				     unsigned int width, unsigned int height)
{
	struct v4l2r_surface_backing *backing;
	uint32_t pixelformat = fourcc_to_v4l2_raw(ext->pixel_format);
	unsigned int nb_objs, obj0, obj1;
	int src_fds[2] = { -1, -1 };

	if (!pixelformat)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (!ext->buffers || !ext->num_buffers || ext->num_planes != 2 ||
	    !ext->pitches[0] || !ext->pitches[1] || !ext->data_size)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (num_surfaces == 1 && ext->num_buffers == 2) {
		nb_objs = 2;
		obj0 = 0;
		obj1 = 1;
		src_fds[0] = (int)ext->buffers[0];
		src_fds[1] = (int)ext->buffers[1];
	} else if (surf_idx < ext->num_buffers) {
		nb_objs = 1;
		obj0 = 0;
		obj1 = 0;
		src_fds[0] = (int)ext->buffers[surf_idx];
	} else {
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	}

	uint32_t obj_size[2] = { 0, 0 };

	for (unsigned int k = 0; k < nb_objs; k++) {
		if (src_fds[k] < 0)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		if (nb_objs == 2) {
			off_t sz = lseek(src_fds[k], 0, SEEK_END);

			if (sz <= 0 || (uint64_t)sz > UINT32_MAX)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			(void)lseek(src_fds[k], 0, SEEK_SET);
			obj_size[k] = (uint32_t)sz;
		} else {
			obj_size[k] = ext->data_size;
		}
	}
	if (ext->offsets[0] >= obj_size[obj0] ||
	    ext->offsets[1] >= obj_size[obj1])
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	backing = calloc(1, sizeof(*backing));
	if (!backing)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	for (unsigned int k = 0; k < VIDEO_MAX_PLANES; k++)
		backing->dmabuf_fd[k] = -1;

	for (unsigned int k = 0; k < nb_objs; k++) {
		int fd = fcntl(src_fds[k], F_DUPFD_CLOEXEC, 0);

		if (fd < 0) {
			for (unsigned int j = 0; j < k; j++)
				close(backing->dmabuf_fd[j]);
			free(backing);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
		backing->dmabuf_fd[k] = fd;
		backing->plane_size[k] = obj_size[k];
	}

	backing->imported = true;
	backing->pixelformat = pixelformat;
	backing->width = ext->width ? ext->width : width;
	backing->height = ext->height ? ext->height : height;
	backing->pitch = ext->pitches[0];
	backing->plane_pitch[0] = ext->pitches[0];
	backing->plane_pitch[1] = ext->pitches[1];
	backing->plane_offset[0] = ext->offsets[0];
	backing->plane_offset[1] = ext->offsets[1];
	backing->plane_obj[0] = obj0;
	backing->plane_obj[1] = obj1;
	backing->drm_modifier = DRM_FORMAT_MOD_LINEAR;
	backing->nb_planes = nb_objs;

	surface->backing = backing;
	surface->fourcc = pixelformat == V4L2_PIX_FMT_NV12 ?
			  VA_FOURCC_NV12 : VA_FOURCC_P010;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_CreateSurfaces2(VADriverContextP va_ctx, unsigned int format,
			       unsigned int width, unsigned int height,
			       VASurfaceID *surfaces, unsigned int num_surfaces,
			       VASurfaceAttrib *attrib_list,
			       unsigned int num_attribs)
{
	V4L2R_OVERLAP_UNLOCKED();
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	uint32_t fourcc = 0;
	uint32_t mem_type = VA_SURFACE_ATTRIB_MEM_TYPE_VA;
	unsigned int usage_hint = 0;
	void *ext_desc = NULL;
	VAStatus status = VA_STATUS_ERROR_ALLOCATION_FAILED;
	unsigned int i;

	if (!width || !height || width > 65536 || height > 65536 ||
	    (num_surfaces && !surfaces) || (num_attribs && !attrib_list))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	for (i = 0; i < num_attribs; i++) {
		if (!(attrib_list[i].flags & VA_SURFACE_ATTRIB_SETTABLE))
			continue;

		switch (attrib_list[i].type) {
		case VASurfaceAttribPixelFormat:
			if (attrib_list[i].value.type != VAGenericValueTypeInteger)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			fourcc = attrib_list[i].value.value.i;
			if (fourcc != VA_FOURCC_NV12 && fourcc != VA_FOURCC_P010)
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
			break;
		case VASurfaceAttribMemoryType:
			if (attrib_list[i].value.type != VAGenericValueTypeInteger)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			mem_type = (uint32_t)attrib_list[i].value.value.i;
			if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_VA &&
			    mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 &&
			    mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME)
				return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;
			break;
		case VASurfaceAttribExternalBufferDescriptor:
			if (attrib_list[i].value.type != VAGenericValueTypePointer)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			ext_desc = attrib_list[i].value.value.p;
			break;
		case VASurfaceAttribUsageHint:
			if (attrib_list[i].value.type != VAGenericValueTypeInteger)
				return VA_STATUS_ERROR_INVALID_PARAMETER;
			usage_hint = (unsigned int)attrib_list[i].value.value.i;
			break;
		default:
			break;
		}
	}

	if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_VA) {
		if (!ext_desc)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		if (mem_type == VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 &&
		    num_surfaces > 1)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
	}

	for (i = 0; i < num_surfaces; i++) {
		struct v4l2r_surface *surface;
		VASurfaceID id;

		pthread_mutex_lock(&drv->mutex);
		id = v4l2r_handles_alloc(&drv->surfaces, sizeof(*surface));
		surface = V4L2R_SURFACE(drv, id);
		if (surface)
			surface->generation = ++drv->generation;
		pthread_mutex_unlock(&drv->mutex);
		if (!surface) {
			status = VA_STATUS_ERROR_ALLOCATION_FAILED;
			goto fail;
		}

		surface->id = id;
		surface->width = width;
		surface->height = height;
		surface->rt_format = format;
		surface->fourcc = fourcc;
		surface->usage_hint = usage_hint;
		surface->capture_index = -1;
		surface->status = VASurfaceReady;

		if (mem_type == VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2) {
			status = surface_import_prime2(surface, ext_desc,
						       width, height);
			if (status != VA_STATUS_SUCCESS) {
				pthread_mutex_lock(&drv->mutex);
				v4l2r_handles_free(&drv->surfaces, id);
				pthread_mutex_unlock(&drv->mutex);
				goto fail;
			}
		} else if (mem_type == VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME) {
			status = surface_import_prime(surface, ext_desc, i,
						      num_surfaces,
						      width, height);
			if (status != VA_STATUS_SUCCESS) {
				pthread_mutex_lock(&drv->mutex);
				v4l2r_handles_free(&drv->surfaces, id);
				pthread_mutex_unlock(&drv->mutex);
				goto fail;
			}
		}

		surfaces[i] = id;
	}

	return VA_STATUS_SUCCESS;

fail:
	while (i--) {
		struct v4l2r_surface *s = V4L2R_SURFACE_GET(drv, surfaces[i]);

		if (s)
			v4l2r_surface_free_backing(s);
		pthread_mutex_lock(&drv->mutex);
		v4l2r_handles_free(&drv->surfaces, surfaces[i]);
		pthread_mutex_unlock(&drv->mutex);
	}
	return status;
}

VAStatus v4l2r_CreateSurfaces(VADriverContextP va_ctx, int width, int height,
			      int format, int num_surfaces,
			      VASurfaceID *surfaces)
{
	if (width <= 0 || height <= 0 || num_surfaces < 0)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	return v4l2r_CreateSurfaces2(va_ctx, format, width, height, surfaces,
				     num_surfaces, NULL, 0);
}

VAStatus v4l2r_DestroySurfaces(VADriverContextP va_ctx, VASurfaceID *surface_list,
			       int num_surfaces)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	if (num_surfaces < 0 || (num_surfaces && !surface_list))
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	/* EndPicture still holds the target pointer even before its first
	 * CAPTURE allocation. Reject the whole list before freeing anything. */
	for (int i = 0; i < num_surfaces; i++) {
		/* Duplicate IDs would pass lookup twice and cause a partial free. */
		for (int j = 0; j < i; j++) {
			if (surface_list[i] == surface_list[j])
				return VA_STATUS_ERROR_INVALID_SURFACE;
		}
		pthread_mutex_lock(&drv->mutex);
		struct v4l2r_surface *surface = V4L2R_SURFACE(drv, surface_list[i]);
		bool image_busy = surface && surface->image_refs;
		/* VPP retains its input between RenderPicture and EndPicture.
		 * That source need not belong to the VPP context itself. */
		bool vpp_busy = false;
		unsigned int iter = 0;
		struct v4l2r_context *ctx;
		while (surface && (ctx = v4l2r_handles_next(&drv->contexts, &iter, NULL))) {
			if (ctx->in_picture &&
			    (ctx->pic.target == surface ||
			     ctx->pic.display_target == surface)) {
				vpp_busy = true;
				break;
			}
			if (ctx->in_picture && ctx->vpp && ctx->vpp->have_params &&
			    ctx->vpp->src_surface == surface) {
				vpp_busy = true;
				break;
			}
			if (ctx->in_picture && ctx->enc &&
			    ctx->enc->src_surface == surface) {
				vpp_busy = true;
				break;
			}
		}
		pthread_mutex_unlock(&drv->mutex);
		if (!surface)
			return VA_STATUS_ERROR_INVALID_SURFACE;
		if (image_busy || vpp_busy)
			return VA_STATUS_ERROR_SURFACE_BUSY;
		if (surface->ctx && surface->ctx->in_picture &&
		    (surface->ctx->pic.target == surface ||
		     surface->ctx->pic.display_target == surface))
			return VA_STATUS_ERROR_SURFACE_BUSY;
	}

	for (int i = 0; i < num_surfaces; i++) {
		struct v4l2r_surface *surface;

		surface = V4L2R_SURFACE_GET(drv, surface_list[i]);
		if (!surface)
			return VA_STATUS_ERROR_INVALID_SURFACE;

		/* Wait for any pending decode (and conversion, which holds a
		 * pointer to the surface); the CAPTURE buffer itself stays
		 * with the context (V4L2 cannot free single buffers) but is
		 * detached from the surface and returned to the free pool
		 * for reuse by later decodes. */
		v4l2r_surface_ready(surface);
		/* That stops at a failed decode, but the converter may still
		 * be writing the frame. */
		if (surface->ctx)
			v4l2r_convert_drain_surface(surface->ctx, surface);
		if (surface->ctx && surface->ctx->fgs)
			v4l2r_fgs_drain_surface(surface->ctx, surface);
		if (surface->ctx && surface->capture_index >= 0)
			v4l2r_context_release_capture(surface->ctx,
						      surface->capture_index);

		v4l2r_surface_free_backing(surface);

		pthread_mutex_lock(&drv->mutex);
		v4l2r_handles_free(&drv->surfaces, surface_list[i]);
		pthread_mutex_unlock(&drv->mutex);
	}

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_SyncSurface(VADriverContextP va_ctx, VASurfaceID render_target)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_surface *surface;

	surface = V4L2R_SURFACE_GET(drv, render_target);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	return v4l2r_surface_ready(surface);
}

VAStatus v4l2r_QuerySurfaceStatus(VADriverContextP va_ctx,
				  VASurfaceID render_target,
				  VASurfaceStatus *status)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_surface *surface;

	if (!status)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	surface = V4L2R_SURFACE_GET(drv, render_target);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	/* A frame held back for reordering reports rendering until submitted. */
	if (surface->ctx && surface->ctx->in_picture &&
	    (surface->ctx->pic.target == surface ||
	     surface->ctx->pic.display_target == surface)) {
		*status = VASurfaceRendering;
		return VA_STATUS_SUCCESS;
	}
	VAStatus flush_status = v4l2r_flush_surface(surface);
	if (flush_status != VA_STATUS_SUCCESS)
		return flush_status;

	if (surface->ctx &&
	    ((surface->capture_index >= 0 && surface->status == VASurfaceRendering) ||
	     surface->fgs_pending))
		v4l2r_reap_capture(surface->ctx);
	if (surface->ctx && surface->fgs_pending)
		v4l2r_fgs_reap(surface->ctx);

	*status = surface->status;

	/* Decoded but not yet run through the format converter or FGS. */
	if (*status == VASurfaceReady &&
	    (surface->convert_pending || surface->fgs_pending))
		*status = VASurfaceRendering;

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_QuerySurfaceAttributes(VADriverContextP va_ctx, VAConfigID config,
				      VASurfaceAttrib *attrib_list,
				      unsigned int *num_attribs)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_config *cfg;
	struct v4l2r_config snapshot;
	unsigned int i = 0;

	if (!num_attribs)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	/* Dimension enumeration performs device I/O. Keep immutable config
	 * values after releasing the handle-table lock, not a borrowed object
	 * that DestroyConfig can free while an ioctl is in progress. */
	pthread_mutex_lock(&drv->mutex);
	cfg = V4L2R_CONFIG(drv, config);
	if (!cfg) {
		pthread_mutex_unlock(&drv->mutex);
		return VA_STATUS_ERROR_INVALID_CONFIG;
	}
	snapshot = *cfg;
	pthread_mutex_unlock(&drv->mutex);
	cfg = &snapshot;

	if (!attrib_list) {
		*num_attribs = 8;
		return VA_STATUS_SUCCESS;
	}

	if (*num_attribs < 8) {
		*num_attribs = 8;
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
	}
	struct v4l2r_dimensions dimensions;
	VAStatus status = v4l2r_config_dimensions(drv, cfg, &dimensions);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (cfg->entrypoint == VAEntrypointEncSlice) {
		attrib_list[i].type = VASurfaceAttribPixelFormat;
		attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE |
				       VA_SURFACE_ATTRIB_SETTABLE;
		attrib_list[i].value.type = VAGenericValueTypeInteger;
		attrib_list[i].value.value.i =
			cfg->profile == VAProfileHEVCMain10 ?
			VA_FOURCC_P010 : VA_FOURCC_NV12;
		i++;

		attrib_list[i].type = VASurfaceAttribMemoryType;
		attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE |
				       VA_SURFACE_ATTRIB_SETTABLE;
		attrib_list[i].value.type = VAGenericValueTypeInteger;
		attrib_list[i].value.value.i =
			VA_SURFACE_ATTRIB_MEM_TYPE_VA |
			VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 |
			VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME;
		i++;
	} else {
		attrib_list[i].type = VASurfaceAttribPixelFormat;
		attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
		attrib_list[i].value.type = VAGenericValueTypeInteger;
		attrib_list[i].value.value.i = VA_FOURCC_NV12;
		i++;

		/*
		 * With a format converter available, 10-bit configs hand out NV12
		 * surfaces (decoders here produce packed NV15, which the converter
		 * turns into NV12 in hardware; nothing can display NV15 directly).
		 * Advertising P010 alongside would make FFmpeg pick it as the exact
		 * match and bypass the converter, landing on the slow CPU readback
		 * path, so it is only offered when no converter exists.
		 */
		if ((cfg->rt_format & VA_RT_FORMAT_YUV420_10) &&
		    !v4l2r_tenbit_via_converter(drv)) {
			attrib_list[i].type = VASurfaceAttribPixelFormat;
			attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
			attrib_list[i].value.type = VAGenericValueTypeInteger;
			attrib_list[i].value.value.i = VA_FOURCC_P010;
			i++;
		}

		attrib_list[i].type = VASurfaceAttribMemoryType;
		attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
		attrib_list[i].value.type = VAGenericValueTypeInteger;
		attrib_list[i].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_VA |
					       VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
		i++;
	}

	attrib_list[i].type = VASurfaceAttribMinWidth;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = dimensions.min_width;
	i++;

	attrib_list[i].type = VASurfaceAttribMinHeight;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = dimensions.min_height;
	i++;

	attrib_list[i].type = VASurfaceAttribMaxWidth;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = dimensions.max_width;
	i++;

	attrib_list[i].type = VASurfaceAttribMaxHeight;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = dimensions.max_height;
	i++;

	if (cfg->entrypoint == VAEntrypointEncSlice) {
		attrib_list[i].type = VASurfaceAttribUsageHint;
		attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE |
				       VA_SURFACE_ATTRIB_SETTABLE;
		attrib_list[i].value.type = VAGenericValueTypeInteger;
		attrib_list[i].value.value.i = VA_SURFACE_ATTRIB_USAGE_HINT_ENCODER;
		i++;
	}

	*num_attribs = i;
	return VA_STATUS_SUCCESS;
}

/*
 * Make a surface's pixels available for reading: submit a decode still held
 * back for reordering, wait for the decode itself, then for any pending
 * format conversion into the backing.
 */
VAStatus v4l2r_surface_ready(struct v4l2r_surface *surface)
{
	VAStatus status;


	/* BeginPicture reserves the target before there is a queued request to
	 * wait on. Reading/exporting it now would expose old or partial pixels. */
	if (surface->ctx && surface->ctx->in_picture &&
	    (surface->ctx->pic.target == surface ||
	     surface->ctx->pic.display_target == surface))
		return VA_STATUS_ERROR_SURFACE_BUSY;

	status = v4l2r_flush_surface(surface);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (surface->fgs_pending) {
		status = v4l2r_fgs_wait(surface);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	if (!surface->ctx || surface->capture_index < 0)
		return surface->decode_status;

	bool trace = v4l2r_trace_enabled();
	uint64_t t0 = trace ? v4l2r_now_ns() : 0;
	status = v4l2r_sync_capture(surface->ctx, surface->capture_index);
	if (trace)
		v4l2r_trace("export sync (surface 0x%08x buf #%d): %.2f ms\n",
			    surface->id, surface->capture_index,
			    (v4l2r_now_ns() - t0) / 1e6);
	if (status != VA_STATUS_SUCCESS)
		return status;
	if (surface->decode_status != VA_STATUS_SUCCESS)
		return surface->decode_status;

	return v4l2r_convert_wait(surface);
}

/* --- standalone surface backing --- */

static void surface_backing_destroy(struct v4l2r_surface_backing *backing)
{
	for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++) {
		if (backing->map[i])
			munmap(backing->map[i], backing->plane_size[i]);
		if (backing->dmabuf_fd[i] >= 0)
			close(backing->dmabuf_fd[i]);
	}
	free(backing);
}

bool v4l2r_surface_client_held(struct v4l2r_driver *drv,
			       struct v4l2r_surface *surface)
{
	bool held;

	if (!surface)
		return false;

	pthread_mutex_lock(&drv->mutex);
	held = surface->capture_exported ||
	       (surface->backing &&
		(surface->backing->imported || surface->backing->exported));
	pthread_mutex_unlock(&drv->mutex);
	return held;
}

void v4l2r_surface_clear_derive_probe(struct v4l2r_driver *drv,
				      struct v4l2r_surface *surface)
{
	pthread_mutex_lock(&drv->mutex);
	if (surface->backing)
		surface->backing->derive_probe = false;
	pthread_mutex_unlock(&drv->mutex);
}

void v4l2r_surface_drop_derive_probe(struct v4l2r_driver *drv,
				     struct v4l2r_surface *surface)
{
	struct v4l2r_surface_backing *backing = NULL;

	pthread_mutex_lock(&drv->mutex);
	if (surface->backing &&
	    surface->backing->derive_probe &&
	    !surface->backing->av1_display &&
	    !surface->backing->imported &&
	    (!surface->ctx || surface->capture_index < 0) &&
	    !surface->image_refs) {
		backing = surface->backing;
		surface->backing = NULL;
	}
	pthread_mutex_unlock(&drv->mutex);
	if (backing)
		surface_backing_destroy(backing);
}

static void backing_destroy(struct v4l2r_surface_backing *backing)
{
	if (!backing)
		return;

	surface_backing_destroy(backing);
}

void v4l2r_surface_free_shadow(struct v4l2r_surface *surface)
{
	/* A CAPTURE buffer still pointing at the shadow holds its own
	 * duplicates of the dma-bufs. */
	backing_destroy(surface->shadow);
	surface->shadow = NULL;
}

void v4l2r_surface_free_backing(struct v4l2r_surface *surface)
{
	v4l2r_surface_free_shadow(surface);
	backing_destroy(surface->backing);
	surface->backing = NULL;
}

/* ioctl() on a probe fd, retried on EINTR. Returns 0 or -errno. */
static int probe_ioctl(int fd, unsigned long request, void *arg)
{
	int ret;

	do
		ret = ioctl(fd, request, arg);
	while (ret < 0 && errno == EINTR);
	return ret < 0 ? -errno : 0;
}

/*
 * Apple AVD sizes the reference data it stores after the picture from the bit
 * depth of the last SPS or AV1 sequence header, not from the CAPTURE pixel
 * format: P010 set before any of them gets 8-bit sized storage, and once a
 * 10-bit stream starts the decode context rejects the exported buffer as too
 * small. Give the probe instance a 10-bit SPS or sequence header of the
 * requested size before sizing a P010 (or its Interchange twin AX03) CAPTURE
 * format.
 * Decoders that do not derive anything from the SPS here are unaffected, and a
 * rejected control (EINVAL, ERANGE, ENOTTY, EACCES) is harmless: the probe
 * goes on as before. Any other failure (EIO, EBUSY, ENOMEM, ...) may leave
 * the decoder sized for 8 bits, so it is returned as -errno and the caller
 * must not trust a size probed after it. EINTR is retried. Returns 0
 * otherwise.
 */
static int probe_set_bit_depth(int fd, uint32_t coded, uint32_t pixelformat,
			       uint32_t width, uint32_t height)
{
#if HAVE_V4L2_PIX_FMT_P010
#if HAVE_V4L2_CTRL_H264
	struct v4l2_ctrl_h264_sps h264 = {0};
#endif
#if HAVE_V4L2_CTRL_HEVC
	struct v4l2_ctrl_hevc_sps hevc = {0};
#endif
#if HAVE_V4L2_CTRL_AV1
	struct v4l2_ctrl_av1_sequence av1 = {0};
#endif
	struct v4l2_ext_control control = {0};
	struct v4l2_ext_controls controls = {
		.which = V4L2_CTRL_WHICH_CUR_VAL,
		.count = 1,
		.controls = &control,
	};

	if (pixelformat != V4L2_PIX_FMT_P010 &&
	    pixelformat != V4L2_PIX_FMT_APPLE_AX03)
		return 0;

	switch (coded) {
#if HAVE_V4L2_CTRL_H264
	case V4L2_PIX_FMT_H264_SLICE:
		h264.profile_idc = 110;		/* High 10 */
		h264.chroma_format_idc = 1;
		h264.bit_depth_luma_minus8 = 2;
		h264.bit_depth_chroma_minus8 = 2;
		h264.pic_width_in_mbs_minus1 = (width + 15) / 16 - 1;
		h264.pic_height_in_map_units_minus1 = (height + 15) / 16 - 1;
		h264.flags = V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY;
		control.id = V4L2_CID_STATELESS_H264_SPS;
		control.ptr = &h264;
		control.size = sizeof(h264);
		break;
#endif
#if HAVE_V4L2_CTRL_HEVC
	case V4L2_PIX_FMT_HEVC_SLICE:
		hevc.pic_width_in_luma_samples = width;
		hevc.pic_height_in_luma_samples = height;
		hevc.chroma_format_idc = 1;
		hevc.bit_depth_luma_minus8 = 2;
		hevc.bit_depth_chroma_minus8 = 2;
		control.id = V4L2_CID_STATELESS_HEVC_SPS;
		control.ptr = &hevc;
		control.size = sizeof(hevc);
		break;
#endif
#if HAVE_V4L2_CTRL_AV1
	case V4L2_PIX_FMT_AV1_FRAME:
		/* Main profile 4:2:0, the only 10-bit AV1 that maps to P010. */
		av1.seq_profile = 0;
		av1.bit_depth = 10;
		av1.flags = V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_X |
			    V4L2_AV1_SEQUENCE_FLAG_SUBSAMPLING_Y;
		av1.max_frame_width_minus_1 = width - 1;
		av1.max_frame_height_minus_1 = height - 1;
		control.id = V4L2_CID_STATELESS_AV1_SEQUENCE;
		control.ptr = &av1;
		control.size = sizeof(av1);
		break;
#endif
	default:
		return 0;
	}

	/* Referenced by the codec cases above; the no-op casts keep them used
	 * when neither codec is compiled in. */
	(void)width;
	(void)height;
	int ret = probe_ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls);

	if (ret == -EINVAL || ret == -ERANGE || ret == -ENOTTY || ret == -EACCES)
		return 0;
	return ret;
#else
	/* Without the P010 UAPI there is nothing to pre-size: the P010 capture
	 * format cannot be requested in the first place. */
	(void)fd;
	(void)coded;
	(void)pixelformat;
	(void)width;
	(void)height;
	return 0;
#endif
}

/*
 * Whether a CAPTURE format is pixelformat and covers width x height. An
 * Interchange layout must also stay on the 32x32 tile grid of the requested
 * size: the AVD driver derives the tile grid from the coded picture and
 * rejects a CAPTURE buffer rounded up across a tile boundary at submit.
 */
static bool capture_fits(const struct v4l2_format *format,
			 uint32_t pixelformat, uint32_t width, uint32_t height,
			 bool same_grid)
{
	uint32_t w = v4l2r_format_width(format);
	uint32_t h = v4l2r_format_height(format);

	if (v4l2r_format_pixelformat(format) != pixelformat ||
	    w < width || h < height)
		return false;
	return !same_grid ||
	       ((w + 31) / 32 == (width + 31) / 32 &&
		(h + 31) / 32 == (height + 31) / 32);
}

/*
 * Set the coded OUTPUT format, then whether CAPTURE produces pixelformat at
 * width x height (see capture_fits()). Returns 1 when it does, 0 when the
 * device does not (EINVAL or another format or size), -errno when an ioctl
 * failed for another reason and the answer is unknown. With result, a
 * return of 1 also gives the CAPTURE format the device settled on.
 */
static int probe_capture(int fd, bool mplane, uint32_t coded,
			 uint32_t pixelformat, uint32_t width, uint32_t height,
			 bool same_grid, struct v4l2_format *result)
{
	struct v4l2_format out = {
		.type = mplane ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
				 V4L2_BUF_TYPE_VIDEO_OUTPUT,
	};
	struct v4l2_format format = {
		.type = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
				 V4L2_BUF_TYPE_VIDEO_CAPTURE,
	};
	int ret;

	if (mplane) {
		out.fmt.pix_mp.width = width;
		out.fmt.pix_mp.height = height;
		out.fmt.pix_mp.pixelformat = coded;
		out.fmt.pix_mp.num_planes = 1;
		format.fmt.pix_mp.width = width;
		format.fmt.pix_mp.height = height;
		format.fmt.pix_mp.pixelformat = pixelformat;
		format.fmt.pix_mp.num_planes = 1;
	} else {
		out.fmt.pix.width = width;
		out.fmt.pix.height = height;
		out.fmt.pix.pixelformat = coded;
		format.fmt.pix.width = width;
		format.fmt.pix.height = height;
		format.fmt.pix.pixelformat = pixelformat;
	}

	ret = probe_ioctl(fd, VIDIOC_S_FMT, &out);
	if (!ret) {
		/* A failed bit-depth probe leaves the answer unknown. */
		ret = probe_set_bit_depth(fd, coded, pixelformat, width, height);
		if (!ret)
			ret = probe_ioctl(fd, VIDIOC_S_FMT, &format);
	}
	if (ret == -EINVAL)
		return 0;
	if (ret < 0)
		return ret;
	if (!capture_fits(&format, pixelformat, width, height, same_grid))
		return 0;
	if (result)
		*result = format;
	return 1;
}

/* Like v4l2r_capture_offers(), with probe_capture() return values. */
static int probe_offers(int fd, bool mplane, uint32_t pixelformat)
{
	struct v4l2_fmtdesc fmtdesc = {
		.type = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
				 V4L2_BUF_TYPE_VIDEO_CAPTURE,
	};

	for (;;) {
		int ret = probe_ioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc);

		if (ret == -EINVAL)	/* end of the list */
			return 0;
		if (ret < 0)
			return ret;
		if (fmtdesc.pixelformat == pixelformat)
			return 1;
		fmtdesc.index++;
	}
}

/*
 * The CAPTURE layout an Interchange backing must have so that a decode
 * context of any eligible codec on any decoder node accepts it at bind
 * (backing_matches_capture() in context.c): one width, height, pitch and
 * plane count for all of them, and per plane the largest sizeimage any of
 * them asks for.
 */
struct interchange_bind {
	bool valid;
	uint32_t width, height, pitch;
	unsigned int nb_planes;
	uint32_t sizeimage[VIDEO_MAX_PLANES];
};

/* Add one probed CAPTURE format. False when its layout differs. */
static bool interchange_bind_add(struct interchange_bind *bind,
				 const struct v4l2_format *format)
{
	bool mplane = V4L2_TYPE_IS_MULTIPLANAR(format->type);
	unsigned int nb_planes = mplane ? format->fmt.pix_mp.num_planes : 1;

	if (!nb_planes || nb_planes > VIDEO_MAX_PLANES)
		return false;
	if (!bind->valid) {
		*bind = (struct interchange_bind) {
			.valid = true,
			.width = v4l2r_format_width(format),
			.height = v4l2r_format_height(format),
			.pitch = v4l2r_format_bytesperline(format),
			.nb_planes = nb_planes,
		};
	} else if (bind->width != v4l2r_format_width(format) ||
		   bind->height != v4l2r_format_height(format) ||
		   bind->pitch != v4l2r_format_bytesperline(format) ||
		   bind->nb_planes != nb_planes) {
		return false;
	}

	for (unsigned int i = 0; i < nb_planes; i++) {
		uint32_t size = mplane ? format->fmt.pix_mp.plane_fmt[i].sizeimage :
					 format->fmt.pix.sizeimage;

		if (size > bind->sizeimage[i])
			bind->sizeimage[i] = size;
	}
	return true;
}

enum interchange_fit {
	INTERCHANGE_NO_CODEC,	/* no coded format produces the linear twin */
	INTERCHANGE_FITS,
	INTERCHANGE_REJECTED,
};

/*
 * An exported surface keeps its layout when a decode context binds it
 * later, and the codec is not known yet. Check one decoder node: every
 * coded format that produces the linear format at this size must also
 * offer and produce its Interchange twin on the same tile grid (the test
 * the decode context makes in select_capture_format()), so a later context
 * for any of them can decode into it. With bind, each of those twin
 * layouts must also match the layout in bind (see interchange_bind_add()),
 * which collects them. Returns an enum interchange_fit, or -errno when a
 * probe failed and the answer is unknown: such a codec is not skipped as
 * ineligible.
 */
static int interchange_check_node(int fd, bool mplane,
				  const struct v4l2r_decoder *decoder,
				  uint32_t linear, uint32_t twin,
				  uint32_t width, uint32_t height,
				  struct interchange_bind *bind)
{
	unsigned int eligible = 0;

	for (unsigned int c = 0; c < decoder->nb_pixelformats; c++) {
		uint32_t coded = decoder->pixelformats[c];
		struct v4l2_format format = {0};
		int ret = probe_capture(fd, mplane, coded, linear,
					width, height, false, NULL);

		if (ret < 0)
			return ret;
		if (!ret)
			continue;
		eligible++;
		ret = probe_offers(fd, mplane, twin);
		if (ret > 0)
			ret = probe_capture(fd, mplane, coded, twin,
					    width, height, true, &format);
		if (ret < 0)
			return ret;
		if (!ret || (bind && !interchange_bind_add(bind, &format)))
			return INTERCHANGE_REJECTED;
	}

	return eligible ? INTERCHANGE_FITS : INTERCHANGE_NO_CODEC;
}

/*
 * Context creation may later pick any enumerated decoder node that takes
 * the codec, and a node that only produces the linear format would then
 * reject the Interchange backing. Use the twin only when every node that
 * produces the linear format at this size passes interchange_check_node(),
 * all with one bind layout, collected in bind.
 * Returns 1 when it does (and at least one node produces it), 0 when not,
 * -errno when a node could not be probed and the answer is unknown.
 */
static int interchange_fits_every_decoder(struct v4l2r_driver *drv,
					  uint32_t linear, uint32_t twin,
					  uint32_t width, uint32_t height,
					  struct interchange_bind *bind)
{
	bool fits = false;

	for (unsigned int n = 0; n < drv->nb_decoders; n++) {
		struct v4l2_capability capability = {0};
		unsigned int capabilities;
		int fd, ret;

		fd = open(drv->decoders[n].video_path, O_RDWR | O_CLOEXEC);
		if (fd < 0) {
			ret = -errno;
			/* Gone or not ours: no decode context can pick it. */
			if (ret == -ENOENT || ret == -ENODEV || ret == -ENXIO ||
			    ret == -EACCES || ret == -EPERM)
				continue;
			return ret;
		}

		ret = probe_ioctl(fd, VIDIOC_QUERYCAP, &capability);
		if (!ret) {
			capabilities = (capability.capabilities &
					V4L2_CAP_DEVICE_CAPS) ?
				       capability.device_caps :
				       capability.capabilities;
			ret = interchange_check_node(fd,
					capabilities & V4L2_CAP_VIDEO_M2M_MPLANE,
					&drv->decoders[n], linear, twin,
					width, height, bind);
		} else if (ret == -ENOTTY || ret == -ENODEV) {
			ret = INTERCHANGE_NO_CODEC;
		}
		close(fd);

		if (ret < 0)
			return ret;
		if (ret == INTERCHANGE_REJECTED)
			return 0;
		if (ret == INTERCHANGE_FITS)
			fits = true;
	}

	return fits;
}

/*
 * Create one MMAP CAPTURE buffer of allocation on the throwaway fd and
 * export its planes into backing (plane count and sizes, dma-buf fds).
 * Returns 0, or -1 with *saw_enomem set when CREATE_BUFS ran out of memory.
 */
static int backing_export(int fd, const struct v4l2_format *allocation,
			  struct v4l2r_surface_backing *backing,
			  bool *saw_enomem)
{
	bool mplane = V4L2_TYPE_IS_MULTIPLANAR(allocation->type);
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer = {0};
	struct v4l2_create_buffers buffers = {
		.count = 1,
		.memory = V4L2_MEMORY_MMAP,
		.format = *allocation,
	};

	/* Keep coherent MMAP. This backing is exported and the
	 * allocating queue is closed; the live decoder imports the
	 * dma-buf. Cache hints on this throwaway fd do not establish
	 * a CPU/importer sync contract (docs/EARLY_EXPORT_COHERENCE.md).
	 * Snapshot errno before close so CMA exhaustion stays
	 * ALLOCATION_FAILED. */
	if (ioctl(fd, VIDIOC_CREATE_BUFS, &buffers) < 0) {
		if (errno == ENOMEM)
			*saw_enomem = true;
		return -1;
	}

	buffer.type = allocation->type;
	buffer.index = buffers.index;
	if (mplane) {
		buffer.length = VIDEO_MAX_PLANES;
		buffer.m.planes = planes;
	}
	if (ioctl(fd, VIDIOC_QUERYBUF, &buffer) < 0)
		return -1;

	if (mplane) {
		backing->nb_planes = buffer.length;
		for (unsigned int i = 0; i < buffer.length; i++)
			backing->plane_size[i] = buffer.m.planes[i].length;
	} else {
		backing->nb_planes = 1;
		backing->plane_size[0] = buffer.length;
	}

	for (unsigned int i = 0; i < backing->nb_planes; i++) {
		struct v4l2_exportbuffer exportbuffer = {
			.type = allocation->type,
			.index = buffer.index,
			.plane = i,
			.flags = O_RDWR | O_CLOEXEC,
		};

		if (ioctl(fd, VIDIOC_EXPBUF, &exportbuffer) < 0) {
			for (unsigned int j = 0; j < i; j++) {
				close(backing->dmabuf_fd[j]);
				backing->dmabuf_fd[j] = -1;
			}
			return -1;
		}

		backing->dmabuf_fd[i] = exportbuffer.fd;
	}

	return 0;
}

/*
 * Does a decoder take P010 as its CAPTURE format for a 10-bit stream? Asked
 * once, on a throwaway instance of each decoder, the way backing_alloc()
 * sizes P010 storage: a coded OUTPUT format, a 10-bit SPS, then S_FMT(P010).
 */
static bool decoder_writes_p010(struct v4l2r_driver *drv)
{
#if HAVE_V4L2_PIX_FMT_P010
	for (unsigned int n = 0; n < drv->nb_decoders; n++) {
		struct v4l2_capability capability = {0};
		struct v4l2_format out = {0}, format = {0};
		uint32_t coded = drv->decoders[n].nb_pixelformats ?
				 drv->decoders[n].pixelformats[0] : 0;
		unsigned int capabilities;
		bool mplane, native = false;
		int fd;

		fd = open(drv->decoders[n].video_path, O_RDWR | O_CLOEXEC);
		if (fd < 0)
			continue;
		if (ioctl(fd, VIDIOC_QUERYCAP, &capability) < 0)
			goto next;
		capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
			       capability.device_caps : capability.capabilities;
		mplane = capabilities & V4L2_CAP_VIDEO_M2M_MPLANE;

		/* Every coded format the decoder has: 10-bit may exist for some. */
		for (unsigned int c = 0; c < drv->decoders[n].nb_pixelformats && !native; c++) {
			coded = drv->decoders[n].pixelformats[c];
			out.type = mplane ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
					    V4L2_BUF_TYPE_VIDEO_OUTPUT;
			format.type = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
					       V4L2_BUF_TYPE_VIDEO_CAPTURE;
			if (mplane) {
				out.fmt.pix_mp.width = format.fmt.pix_mp.width = 1920;
				out.fmt.pix_mp.height = format.fmt.pix_mp.height = 1080;
				out.fmt.pix_mp.pixelformat = coded;
				out.fmt.pix_mp.num_planes = format.fmt.pix_mp.num_planes = 1;
				format.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_P010;
			} else {
				out.fmt.pix.width = format.fmt.pix.width = 1920;
				out.fmt.pix.height = format.fmt.pix.height = 1080;
				out.fmt.pix.pixelformat = coded;
				format.fmt.pix.pixelformat = V4L2_PIX_FMT_P010;
			}
			if (ioctl(fd, VIDIOC_S_FMT, &out) < 0)
				continue;
			probe_set_bit_depth(fd, coded, V4L2_PIX_FMT_P010, 1920, 1080);
			if (ioctl(fd, VIDIOC_S_FMT, &format) < 0)
				continue;
			native = v4l2r_format_pixelformat(&format) == V4L2_PIX_FMT_P010;
		}
next:
		close(fd);
		if (native)
			return true;
	}
#else
	(void)drv;
#endif
	return false;
}

/*
 * 10-bit content goes through the format converter (NV12 surfaces) only for
 * decoders that cannot write a format clients consume, such as packed NV15.
 * A decoder that writes P010 itself (Apple AVD) decodes into P010 surfaces;
 * handing out NV12 surfaces there broke every 10-bit decode once a
 * converter existed: ffmpeg's image-derivation probe gave the surface an
 * NV12 backing before its first decode, and the P010 CAPTURE format could
 * never match it ("cannot decode into the already-exported surface layout").
 */
bool v4l2r_tenbit_via_converter(struct v4l2r_driver *drv)
{
	bool native;

	if (!v4l2r_converter_available(drv))
		return false;

	pthread_mutex_lock(&drv->mutex);
	if (!drv->p010_probed) {
		drv->p010_native = decoder_writes_p010(drv);
		drv->p010_probed = true;
	}
	native = drv->p010_native;
	pthread_mutex_unlock(&drv->mutex);

	return !native;
}

static bool backing_alloc_decoders(struct v4l2r_driver *drv,
				   struct v4l2r_surface_backing *backing,
				   uint32_t width, uint32_t height,
				   uint32_t pixelformat, uint32_t linear,
				   const struct interchange_bind *bind,
				   bool *saw_enomem)
{
	/* Try each enumerated decoder until one produces the layout. */
	for (unsigned int n = 0; n < drv->nb_decoders; n++) {
		struct v4l2_capability capability = {0};
		struct v4l2_format format = {0};
		unsigned int capabilities;
		bool mplane;
		int fd;

		fd = open(drv->decoders[n].video_path, O_RDWR | O_CLOEXEC);
		if (fd < 0)
			continue;

		if (ioctl(fd, VIDIOC_QUERYCAP, &capability) < 0)
			goto next;

		capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
			       capability.device_caps : capability.capabilities;
		mplane = capabilities & V4L2_CAP_VIDEO_M2M_MPLANE;

		/*
		 * Stateless decoders derive the CAPTURE geometry from the
		 * coded OUTPUT format and ignore the dimensions passed to
		 * S_FMT(CAPTURE) (e.g. cedrus clamps CAPTURE to the OUTPUT
		 * size, 16x16 on a freshly opened fd). Set a coded OUTPUT
		 * format at the wanted size first so the CAPTURE queue reports
		 * the resolution we actually asked for.
		 */
		struct v4l2_format out = {
			.type = mplane ?
				V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
				V4L2_BUF_TYPE_VIDEO_OUTPUT,
		};
		uint32_t coded;
		/* Linear layouts are sized from the first coded format. An
		 * Interchange layout is sized from the first coded format that
		 * produces it at the requested size, on nodes where every
		 * eligible codec was checked. */
		unsigned int nb_coded = 1;

		if (linear) {
			if (interchange_check_node(fd, mplane, &drv->decoders[n],
						   linear, pixelformat,
						   width, height, NULL) !=
			    INTERCHANGE_FITS)
				goto next;
			nb_coded = drv->decoders[n].nb_pixelformats;
		}

		for (unsigned int first = 0;; first++) {
			coded = drv->decoders[n].nb_pixelformats ?
				drv->decoders[n].pixelformats[first] : 0;

			if (mplane) {
				out.fmt.pix_mp.width = width;
				out.fmt.pix_mp.height = height;
				out.fmt.pix_mp.pixelformat = coded;
				out.fmt.pix_mp.num_planes = 1;
			} else {
				out.fmt.pix.width = width;
				out.fmt.pix.height = height;
				out.fmt.pix.pixelformat = coded;
			}

			memset(&format, 0, sizeof(format));
			format.type = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
					       V4L2_BUF_TYPE_VIDEO_CAPTURE;
			if (mplane) {
				format.fmt.pix_mp.width = width;
				format.fmt.pix_mp.height = height;
				format.fmt.pix_mp.pixelformat = pixelformat;
				format.fmt.pix_mp.num_planes = 1;
			} else {
				format.fmt.pix.width = width;
				format.fmt.pix.height = height;
				format.fmt.pix.pixelformat = pixelformat;
			}

			bool ok = !coded || ioctl(fd, VIDIOC_S_FMT, &out) == 0;

			if (ok) {
				/* A failed bit-depth probe leaves the size
				 * unknown (8-bit storage): give up this node. */
				int depth = probe_set_bit_depth(fd, coded,
								pixelformat,
								width, height);

				if (depth < 0) {
					if (depth == -ENOMEM)
						*saw_enomem = true;
					goto next;
				}
				/* A codec that clamps the size (say 8K to
				 * 4096) does not end the search. */
				ok = ioctl(fd, VIDIOC_S_FMT, &format) == 0 &&
				     capture_fits(&format, pixelformat,
						  width, height, linear != 0);
			}
			if (ok)
				break;
			if (first + 1 >= nb_coded)
				goto next;
		}

		/* The device must produce exactly the requested layout. */
		if (mplane) {
			if (format.fmt.pix_mp.pixelformat != pixelformat ||
			    format.fmt.pix_mp.width < width ||
			    format.fmt.pix_mp.height < height)
				goto next;
			backing->width = format.fmt.pix_mp.width;
			backing->height = format.fmt.pix_mp.height;
			backing->pitch = format.fmt.pix_mp.plane_fmt[0].bytesperline;
			backing->nb_planes = format.fmt.pix_mp.num_planes;
		} else {
			if (format.fmt.pix.pixelformat != pixelformat ||
			    format.fmt.pix.width < width ||
			    format.fmt.pix.height < height)
				goto next;
			backing->width = format.fmt.pix.width;
			backing->height = format.fmt.pix.height;
			backing->pitch = format.fmt.pix.bytesperline;
			backing->nb_planes = 1;
		}

		/* An Interchange backing must bind on every eligible codec of
		 * every node: same layout, the largest sizeimage of them all. */
		if (linear &&
		    (backing->width != bind->width ||
		     backing->height != bind->height ||
		     backing->pitch != bind->pitch ||
		     backing->nb_planes != bind->nb_planes))
			goto next;

		/* Export may precede context creation, so the codec is unknown.
		 * Reserve enough tail storage for every codec with this layout;
		 * AVD keeps codec-specific reference data after the visible image. */
		struct v4l2_format allocation = format;
		for (unsigned int c = 1; c < drv->decoders[n].nb_pixelformats; c++) {
			struct v4l2_format candidate = format;
			if (mplane)
				out.fmt.pix_mp.pixelformat = drv->decoders[n].pixelformats[c];
			else
				out.fmt.pix.pixelformat = drv->decoders[n].pixelformats[c];
			if (ioctl(fd, VIDIOC_S_FMT, &out) < 0)
				continue;
			/* Same here: an unknown size cannot be the maximum. */
			int depth = probe_set_bit_depth(fd,
							drv->decoders[n].pixelformats[c],
							pixelformat, width, height);

			if (depth < 0) {
				if (depth == -ENOMEM)
					*saw_enomem = true;
				goto next;
			}
			if (ioctl(fd, VIDIOC_S_FMT, &candidate) < 0)
				continue;
			if (v4l2r_format_pixelformat(&candidate) != pixelformat ||
			    v4l2r_format_width(&candidate) != backing->width ||
			    v4l2r_format_height(&candidate) != backing->height ||
			    v4l2r_format_bytesperline(&candidate) != backing->pitch)
				continue;
			if (mplane) {
				if (candidate.fmt.pix_mp.num_planes != backing->nb_planes)
					continue;
				for (unsigned int i = 0; i < backing->nb_planes; i++)
					if (candidate.fmt.pix_mp.plane_fmt[i].sizeimage >
					    allocation.fmt.pix_mp.plane_fmt[i].sizeimage)
						allocation.fmt.pix_mp.plane_fmt[i].sizeimage =
							candidate.fmt.pix_mp.plane_fmt[i].sizeimage;
			} else if (candidate.fmt.pix.sizeimage > allocation.fmt.pix.sizeimage) {
				allocation.fmt.pix.sizeimage = candidate.fmt.pix.sizeimage;
			}
		}
		if (mplane)
			out.fmt.pix_mp.pixelformat = coded;
		else
			out.fmt.pix.pixelformat = coded;
		if (ioctl(fd, VIDIOC_S_FMT, &out) < 0)
			goto next;
		probe_set_bit_depth(fd, coded, pixelformat, width, height);
		if (ioctl(fd, VIDIOC_S_FMT, &format) < 0)
			goto next;
		/* Interchange: also the largest sizeimage any eligible codec on
		 * any node asks for (interchange_fits_every_decoder()), so the
		 * backing binds whichever of them a context picks. */
		for (unsigned int i = 0; linear && i < bind->nb_planes; i++) {
			if (!mplane) {
				if (bind->sizeimage[i] > allocation.fmt.pix.sizeimage)
					allocation.fmt.pix.sizeimage = bind->sizeimage[i];
			} else if (bind->sizeimage[i] >
				   allocation.fmt.pix_mp.plane_fmt[i].sizeimage) {
				allocation.fmt.pix_mp.plane_fmt[i].sizeimage =
					bind->sizeimage[i];
			}
		}

		if (backing_export(fd, &allocation, backing, saw_enomem) < 0)
			goto next;

		backing->pixelformat = pixelformat;
		close(fd);
		return true;

next:
		close(fd);
	}

	return false;
}

static bool backing_alloc_encoders(struct v4l2r_driver *drv,
				   struct v4l2r_surface_backing *backing,
				   uint32_t width, uint32_t height,
				   uint32_t pixelformat, bool *saw_enomem)
{
	/* Allocate standalone raw backing from an encoder OUTPUT queue. */
	for (unsigned int n = 0; n < drv->nb_encoders; n++) {
		const struct v4l2r_encoder *enc = &drv->encoders[n];
		struct v4l2_requestbuffers req = {0};
		struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
		struct v4l2_buffer buffer = {0};
		struct v4l2_format cap_fmt = {0}, out_fmt = {0};
		uint32_t coded = 0;
		bool mplane = enc->mplane;
		int fd;

#if HAVE_V4L2_PIX_FMT_P010 && defined(V4L2_PIX_FMT_HEVC)
		if (pixelformat == V4L2_PIX_FMT_P010) {
			if (!enc->hevc || !enc->hevc_10bit)
				continue;
			coded = V4L2_PIX_FMT_HEVC;
		} else
#endif
		if (enc->h264) {
			coded = V4L2_PIX_FMT_H264;
#ifdef V4L2_PIX_FMT_HEVC
		} else if (enc->hevc) {
			coded = V4L2_PIX_FMT_HEVC;
#endif
		} else {
			continue;
		}

		fd = open(enc->video_path, O_RDWR | O_CLOEXEC);
		if (fd < 0)
			continue;

		cap_fmt.type = mplane ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
					V4L2_BUF_TYPE_VIDEO_CAPTURE;
		out_fmt.type = mplane ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
					V4L2_BUF_TYPE_VIDEO_OUTPUT;
		if (mplane) {
			cap_fmt.fmt.pix_mp.width = width;
			cap_fmt.fmt.pix_mp.height = height;
			cap_fmt.fmt.pix_mp.pixelformat = coded;
			cap_fmt.fmt.pix_mp.num_planes = 1;
			out_fmt.fmt.pix_mp.width = width;
			out_fmt.fmt.pix_mp.height = height;
			out_fmt.fmt.pix_mp.pixelformat = pixelformat;
			out_fmt.fmt.pix_mp.num_planes = 1;
		} else {
			cap_fmt.fmt.pix.width = width;
			cap_fmt.fmt.pix.height = height;
			cap_fmt.fmt.pix.pixelformat = coded;
			out_fmt.fmt.pix.width = width;
			out_fmt.fmt.pix.height = height;
			out_fmt.fmt.pix.pixelformat = pixelformat;
		}

		if (ioctl(fd, VIDIOC_S_FMT, &cap_fmt) < 0 ||
		    ioctl(fd, VIDIOC_S_FMT, &out_fmt) < 0)
			goto enc_next;

		if (v4l2r_format_pixelformat(&out_fmt) != pixelformat ||
		    v4l2r_format_width(&out_fmt) < width ||
		    v4l2r_format_height(&out_fmt) < height)
			goto enc_next;

		backing->width = v4l2r_format_width(&out_fmt);
		backing->height = v4l2r_format_height(&out_fmt);
		backing->pitch = v4l2r_format_bytesperline(&out_fmt);

		req.count = 1;
		req.type = out_fmt.type;
		req.memory = V4L2_MEMORY_MMAP;
		if (ioctl(fd, VIDIOC_REQBUFS, &req) < 0 || !req.count) {
			if (errno == ENOMEM)
				*saw_enomem = true;
			goto enc_next;
		}

		buffer.type = out_fmt.type;
		buffer.memory = V4L2_MEMORY_MMAP;
		buffer.index = 0;
		if (mplane) {
			buffer.length = VIDEO_MAX_PLANES;
			buffer.m.planes = planes;
		}
		if (ioctl(fd, VIDIOC_QUERYBUF, &buffer) < 0)
			goto enc_next;

		if (mplane) {
			backing->nb_planes = buffer.length;
			for (unsigned int i = 0; i < buffer.length; i++)
				backing->plane_size[i] = buffer.m.planes[i].length;
		} else {
			backing->nb_planes = 1;
			backing->plane_size[0] = buffer.length;
		}

		for (unsigned int i = 0; i < backing->nb_planes; i++) {
			struct v4l2_exportbuffer exportbuffer = {
				.type = out_fmt.type,
				.index = 0,
				.plane = i,
				.flags = O_RDWR | O_CLOEXEC,
			};

			if (ioctl(fd, VIDIOC_EXPBUF, &exportbuffer) < 0) {
				for (unsigned int j = 0; j < i; j++) {
					close(backing->dmabuf_fd[j]);
					backing->dmabuf_fd[j] = -1;
				}
				goto enc_next;
			}
			backing->dmabuf_fd[i] = exportbuffer.fd;
		}

		backing->pixelformat = pixelformat;
		close(fd);
		return true;

enc_next:
		close(fd);
	}

	return false;
}

/*
 * Allocate dma-buf backing for a surface that is not bound to a decode
 * context, using the CAPTURE queue of one of the enumerated decoders (or an
 * encoder OUTPUT queue when hinted for encode-only use or when no decoder
 * handles the layout) on a throwaway file descriptor. Each open of a mem2mem
 * device is its own instance, and the exported dma-bufs keep the memory alive
 * after close.
 */
static VAStatus backing_alloc(struct v4l2r_driver *drv,
			      struct v4l2r_surface *surface,
			      uint32_t width, uint32_t height,
			      uint32_t pixelformat, uint32_t linear)
{
	struct v4l2r_surface_backing *backing;
	struct interchange_bind bind = {0};
	bool prefer_encoder =
		!linear &&
		(surface->usage_hint & VA_SURFACE_ATTRIB_USAGE_HINT_ENCODER) &&
		!(surface->usage_hint & VA_SURFACE_ATTRIB_USAGE_HINT_DECODER);
	bool saw_enomem = false;

	if (linear) {
		int fits = interchange_fits_every_decoder(drv, linear,
							  pixelformat,
							  width, height, &bind);

		if (fits < 0)
			v4l2r_trace("Interchange %.4s %ux%u: probe failed (%s), "
				    "keeping linear\n",
				    (const char *)&pixelformat, width, height,
				    strerror(-fits));
		if (fits <= 0)
			return fits == -ENOMEM ?
			       VA_STATUS_ERROR_ALLOCATION_FAILED :
			       VA_STATUS_ERROR_OPERATION_FAILED;
	}

	backing = calloc(1, sizeof(*backing));
	if (!backing)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
		backing->dmabuf_fd[i] = -1;

	if (prefer_encoder) {
		v4l2r_ensure_encoders(drv);
		if (backing_alloc_encoders(drv, backing, width, height,
					   pixelformat, &saw_enomem)) {
			surface->backing = backing;
			return VA_STATUS_SUCCESS;
		}
	}

	if (backing_alloc_decoders(drv, backing, width, height,
				   pixelformat, linear, &bind, &saw_enomem)) {
		surface->backing = backing;
		return VA_STATUS_SUCCESS;
	}

	if (!linear && !prefer_encoder) {
		v4l2r_ensure_encoders(drv);
		if (backing_alloc_encoders(drv, backing, width, height,
					   pixelformat, &saw_enomem)) {
			surface->backing = backing;
			return VA_STATUS_SUCCESS;
		}
	}

	free(backing);
	return saw_enomem ? VA_STATUS_ERROR_ALLOCATION_FAILED :
			    VA_STATUS_ERROR_OPERATION_FAILED;
}

/* The client can export a common pool for clean AV1 references and
 * display targets before the first picture signals grain. The scaler
 * writes linear NV12/P010 only. Decide before exporting any descriptor;
 * never replace an imported or previously exported allocation. */
bool v4l2r_av1_linear_export(struct v4l2r_driver *drv,
			     const struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx;
	unsigned int it = 0;
	bool match = false;

	if (surface->ctx || surface->backing ||
	    !(surface->usage_hint & VA_SURFACE_ATTRIB_USAGE_HINT_DECODER))
		return false;

	pthread_mutex_lock(&drv->mutex);
	while ((ctx = v4l2r_handles_next(&drv->contexts, &it, NULL))) {
		if (ctx->profile == VAProfileAV1Profile0 && ctx->is_avd &&
		    ctx->picture_width == surface->width &&
		    ctx->picture_height == surface->height) {
			match = true;
			break;
		}
	}
	pthread_mutex_unlock(&drv->mutex);
	return match && v4l2r_converter_has_av1_fgs(drv) &&
	       v4l2r_av1_keeps_linear(surface->width, surface->height);
}

static VAStatus surface_linear_pixelformat(struct v4l2r_driver *drv,
					   const struct v4l2r_surface *surface,
					   uint32_t *pixelformat_out)
{
	uint32_t pixelformat = V4L2_PIX_FMT_NV12;

	/* When 10-bit goes through a converter, 10-bit configs hand out NV12
	 * surfaces; P010 otherwise (decoders that produce it natively). */
	if (surface->fourcc == VA_FOURCC_P010 ||
	    (!surface->fourcc &&
	     (surface->rt_format & VA_RT_FORMAT_YUV420_10) &&
	     !v4l2r_tenbit_via_converter(drv))) {
#if HAVE_V4L2_PIX_FMT_P010
		pixelformat = V4L2_PIX_FMT_P010;
#else
		/* No P010 capture format in the installed UAPI (first in Linux
		 * 6.0): refuse rather than allocate NV12 storage that would
		 * reinterpret 10-bit data as 8-bit. */
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
#endif
	}

	*pixelformat_out = pixelformat;
	return VA_STATUS_SUCCESS;
}

/* Linear-only standalone backing for CPU image access, writable exports,
 * and stateful encode, bypassing Apple Interchange even when
 * LIBVA_V4L2_APPLE_INTERCHANGE=1. */
VAStatus v4l2r_surface_alloc_linear_backing(struct v4l2r_driver *drv,
					    struct v4l2r_surface *surface)
{
	uint32_t pixelformat;
	VAStatus status = surface_linear_pixelformat(drv, surface, &pixelformat);

	if (status != VA_STATUS_SUCCESS)
		return status;

	return backing_alloc(drv, surface, surface->width, surface->height,
			     pixelformat, 0);
}

/* Backing for a bare (unbound) surface, sized like the surface itself. */
VAStatus v4l2r_surface_alloc_backing(struct v4l2r_driver *drv,
				     struct v4l2r_surface *surface)
{
	uint32_t pixelformat;
	VAStatus status = surface_linear_pixelformat(drv, surface, &pixelformat);

	if (status != VA_STATUS_SUCCESS)
		return status;

	/* Opt-in Apple Interchange: export the compressed twin when every
	 * decoder that could decode into it produces it, the linear format
	 * otherwise. Interchange is 4:2:0 decode only, not monochrome or
	 * encoder-only surfaces. */
	bool prefer_encoder =
		(surface->usage_hint & VA_SURFACE_ATTRIB_USAGE_HINT_ENCODER) &&
		!(surface->usage_hint & VA_SURFACE_ATTRIB_USAGE_HINT_DECODER);
	uint32_t twin = prefer_encoder ? 0 : v4l2r_interchange_twin(pixelformat);
	bool display = twin && v4l2r_av1_linear_export(drv, surface);
	if (twin && !display &&
	    surface->rt_format != VA_RT_FORMAT_YUV400 &&
	    backing_alloc(drv, surface, surface->width, surface->height,
				  twin, pixelformat) == VA_STATUS_SUCCESS)
		return VA_STATUS_SUCCESS;

	status = backing_alloc(drv, surface, surface->width, surface->height,
			       pixelformat, 0);
	if (status == VA_STATUS_SUCCESS)
		surface->backing->av1_display = display;
	return status;
}

/*
 * Backing for a surface first bound to a decode context whose CAPTURE queue
 * already decodes into client dma-bufs: the exact negotiated CAPTURE format
 * of the context, allocated on a throwaway instance of the context's own
 * decoder node. The early export selection is not run again: it could pick
 * another layout than the queue has (say AX03 after a transient probe left
 * the first surface and the queue on P010), which the bind then refuses.
 * Like an early backing, it reserves per plane the largest sizeimage any
 * codec of that node asks for with this layout, so the surface still binds
 * a later context of another codec. A surface larger than the queue's
 * pictures, or whose format (explicit, or implied by its RT format as in
 * v4l2r_surface_alloc_backing()) the queue does not produce, is refused with
 * VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT, as a bare backing of its own would
 * not match the queue either.
 */
static VAStatus capture_backing_new(struct v4l2r_context *ctx,
				    const struct v4l2r_surface *surface,
				    struct v4l2r_surface_backing **result)
{
	const struct v4l2_format *capture = &ctx->capture_format;
	bool mplane = V4L2_TYPE_IS_MULTIPLANAR(capture->type);
	unsigned int nb_planes = mplane ? capture->fmt.pix_mp.num_planes : 1;
	uint32_t pixelformat = v4l2r_format_pixelformat(capture);
	uint32_t coded = v4l2r_format_pixelformat(&ctx->output_format);
	struct v4l2r_surface_backing *backing;
	struct v4l2_format out = ctx->output_format;
	struct v4l2_format format = { .type = capture->type };
	struct v4l2_format allocation;
	uint32_t reserve[VIDEO_MAX_PLANES] = {0};
	bool saw_enomem = false;
	int fd = -1;

	if (!ctx->decoder || !nb_planes || nb_planes > VIDEO_MAX_PLANES)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	/* Keep the format the surface stands for, chosen as for a bare
	 * backing: P010 when asked for, or for a 10-bit RT format without a
	 * converter; NV12 otherwise. An Interchange queue holds the twin of
	 * its linear format (AX12 of NV12, AX03 of P010). */
	bool want_p010 = surface->fourcc == VA_FOURCC_P010 ||
		(!surface->fourcc &&
		 (surface->rt_format & VA_RT_FORMAT_YUV420_10) &&
		 !v4l2r_tenbit_via_converter(ctx->drv));
	if (want_p010 ?
#if HAVE_V4L2_PIX_FMT_P010
	    pixelformat != V4L2_PIX_FMT_P010 &&
#endif
	    pixelformat != V4L2_PIX_FMT_APPLE_AX03 :
	    pixelformat != V4L2_PIX_FMT_NV12 &&
	    pixelformat != V4L2_PIX_FMT_APPLE_AX12)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (surface->width > v4l2r_format_width(capture) ||
	    surface->height > v4l2r_format_height(capture))
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	if (mplane) {
		format.fmt.pix_mp.width = capture->fmt.pix_mp.width;
		format.fmt.pix_mp.height = capture->fmt.pix_mp.height;
		format.fmt.pix_mp.pixelformat = pixelformat;
		format.fmt.pix_mp.num_planes = nb_planes;
	} else {
		format.fmt.pix.width = capture->fmt.pix.width;
		format.fmt.pix.height = capture->fmt.pix.height;
		format.fmt.pix.pixelformat = pixelformat;
	}

	backing = calloc(1, sizeof(*backing));
	if (!backing)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
		backing->dmabuf_fd[i] = -1;

	fd = open(ctx->decoder->video_path, O_RDWR | O_CLOEXEC);
	if (fd < 0)
		goto fail;

	/* Every other codec of the node that produces this exact layout at
	 * the context's size: the largest sizeimage per plane, as for an
	 * early backing. A codec that rejects the format (EINVAL) is skipped;
	 * any other probe failure, a failed bit-depth probe included (8-bit
	 * storage), leaves that size unknown, so the allocation is refused. */
	for (unsigned int c = 0; c < ctx->decoder->nb_pixelformats; c++) {
		uint32_t other = ctx->decoder->pixelformats[c];
		struct v4l2_format other_out = ctx->output_format;
		struct v4l2_format candidate = format;
		int ret;

		if (other == coded)
			continue;
		if (mplane)
			other_out.fmt.pix_mp.pixelformat = other;
		else
			other_out.fmt.pix.pixelformat = other;
		ret = probe_ioctl(fd, VIDIOC_S_FMT, &other_out);
		if (!ret)
			ret = probe_set_bit_depth(fd, other, pixelformat,
						  v4l2r_format_width(&ctx->output_format),
						  v4l2r_format_height(&ctx->output_format));
		if (!ret)
			ret = probe_ioctl(fd, VIDIOC_S_FMT, &candidate);
		if (ret == -EINVAL)
			continue;
		if (ret < 0) {
			if (ret == -ENOMEM)
				saw_enomem = true;
			goto fail;
		}
		if (v4l2r_format_pixelformat(&candidate) != pixelformat ||
		    v4l2r_format_width(&candidate) != v4l2r_format_width(capture) ||
		    v4l2r_format_height(&candidate) != v4l2r_format_height(capture) ||
		    v4l2r_format_bytesperline(&candidate) !=
			    v4l2r_format_bytesperline(capture) ||
		    (mplane && candidate.fmt.pix_mp.num_planes != nb_planes))
			continue;
		for (unsigned int i = 0; i < nb_planes; i++) {
			uint32_t size = mplane ?
				candidate.fmt.pix_mp.plane_fmt[i].sizeimage :
				candidate.fmt.pix.sizeimage;

			if (size > reserve[i])
				reserve[i] = size;
		}
	}

	/* The coded format and size of the context, the bit depth the CAPTURE
	 * format implies, then the CAPTURE format itself; the device must
	 * report exactly the layout of the context. The sizes below are at
	 * least those of the context, so a failed bit-depth probe only
	 * leaves the device's own minimum smaller. */
	if (probe_ioctl(fd, VIDIOC_S_FMT, &out) < 0)
		goto fail;
	probe_set_bit_depth(fd, coded, pixelformat,
			    v4l2r_format_width(&ctx->output_format),
			    v4l2r_format_height(&ctx->output_format));
	if (probe_ioctl(fd, VIDIOC_S_FMT, &format) < 0)
		goto fail;
	if (v4l2r_format_pixelformat(&format) != pixelformat ||
	    v4l2r_format_width(&format) != v4l2r_format_width(capture) ||
	    v4l2r_format_height(&format) != v4l2r_format_height(capture) ||
	    v4l2r_format_bytesperline(&format) != v4l2r_format_bytesperline(capture) ||
	    (mplane && format.fmt.pix_mp.num_planes != nb_planes))
		goto fail;

	/* At least what the context's queue requires of every buffer, and
	 * what the other codecs above reserve. */
	allocation = format;
	for (unsigned int i = 0; i < nb_planes; i++) {
		if (mplane) {
			if (capture->fmt.pix_mp.plane_fmt[i].sizeimage > reserve[i])
				reserve[i] = capture->fmt.pix_mp.plane_fmt[i].sizeimage;
			if (reserve[i] > allocation.fmt.pix_mp.plane_fmt[i].sizeimage)
				allocation.fmt.pix_mp.plane_fmt[i].sizeimage = reserve[i];
		} else {
			if (capture->fmt.pix.sizeimage > reserve[i])
				reserve[i] = capture->fmt.pix.sizeimage;
			if (reserve[i] > allocation.fmt.pix.sizeimage)
				allocation.fmt.pix.sizeimage = reserve[i];
		}
	}

	backing->width = v4l2r_format_width(capture);
	backing->height = v4l2r_format_height(capture);
	backing->pitch = v4l2r_format_bytesperline(capture);
	backing->nb_planes = nb_planes;
	if (backing_export(fd, &allocation, backing, &saw_enomem) < 0)
		goto fail;

	backing->pixelformat = pixelformat;
	close(fd);
	*result = backing;
	return VA_STATUS_SUCCESS;

fail:
	if (fd >= 0)
		close(fd);
	free(backing);
	return saw_enomem ? VA_STATUS_ERROR_ALLOCATION_FAILED :
			    VA_STATUS_ERROR_OPERATION_FAILED;
}

VAStatus v4l2r_surface_alloc_capture_backing(struct v4l2r_context *ctx,
					     struct v4l2r_surface *surface)
{
	return capture_backing_new(ctx, surface, &surface->backing);
}

VAStatus v4l2r_surface_alloc_capture_shadow(struct v4l2r_context *ctx,
					    struct v4l2r_surface *surface)
{
	struct v4l2r_surface_backing *shadow = NULL;
	VAStatus status = capture_backing_new(ctx, surface, &shadow);

	if (status != VA_STATUS_SUCCESS)
		return status;
	backing_destroy(surface->shadow);
	surface->shadow = shadow;
	return VA_STATUS_SUCCESS;
}

/*
 * Backing used as the destination of the format converter: NV12 with the
 * exact layout of the converter's CAPTURE format. Kept (not replaced by
 * the decode CAPTURE buffer) for the whole life of the bound surface.
 */
VAStatus v4l2r_surface_convert_backing(struct v4l2r_driver *drv,
				       struct v4l2r_surface *surface)
{
	struct v4l2r_convert *conv = surface->ctx ? surface->ctx->conv : NULL;
	const struct v4l2_pix_format_mplane *pix_mp;
	VAStatus status;

	if (!conv)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	pix_mp = &conv->capture_format.fmt.pix_mp;

	/* Never free or replace an existing (client-owned or exported)
	 * backing: the client holds those dma-bufs and would never see frames
	 * written into a replacement. */
	if (surface->backing) {
		if (v4l2r_backing_matches_format(surface->ctx,
						 &conv->capture_format,
						 surface->backing))
			return VA_STATUS_SUCCESS;

		v4l2r_diag(surface->ctx, V4L2R_DIAG_LEVEL_ERROR,
			   V4L2R_DIAG_CLIENT, "converter-backing", -EINVAL,
			   "existing surface backing is incompatible with converter layout");
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	status = backing_alloc(drv, surface, pix_mp->width, pix_mp->height,
			       V4L2_PIX_FMT_NV12, 0);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (!v4l2r_backing_matches_format(surface->ctx, &conv->capture_format,
					  surface->backing)) {
		v4l2r_diag(surface->ctx, V4L2R_DIAG_LEVEL_ERROR,
			   V4L2R_DIAG_UNSUPPORTED, "converter-backing", 0,
			   "conversion backing layout mismatch (pitch %u vs %u)",
			   surface->backing->pitch,
			   pix_mp->plane_fmt[0].bytesperline);
		v4l2r_surface_free_backing(surface);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	return VA_STATUS_SUCCESS;
}

static bool interchange_backing_fits(const struct v4l2r_surface_backing *b,
				     uint32_t width, uint32_t height);

VAStatus v4l2r_surface_alloc_scaler_backing(struct v4l2r_driver *drv,
					    struct v4l2r_surface *surface,
					    uint32_t pixelformat,
					    uint32_t width, uint32_t height,
					    uint32_t min_pitch,
					    uint32_t min_size)
{
	struct v4l2r_surface_backing *backing;
	struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	struct v4l2_requestbuffers reqbufs = {
		.count = 1,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_MMAP,
	};
	struct v4l2_exportbuffer expbuf = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.index = 0,
		.plane = 0,
		.flags = O_RDWR | O_CLOEXEC,
	};
	int fd;

	if (surface->backing) {
		struct v4l2r_surface_backing *b = surface->backing;
		bool layout_ok = true;
		const struct v4l2r_format_info *info =
			v4l2r_format_by_pixelformat(pixelformat);

		if (info && info->interchange) {
			/* An Interchange backing (decoder pool, client import
			 * or earlier export) takes the scaler output in place
			 * when its tile grid matches: AVD rounds heights to 16,
			 * which never changes the 32x32 tile grid. Its pitch is
			 * the DRM width, not the scaler's tile-row stride. */
			if (b->pixelformat == pixelformat && b->nb_planes == 1 &&
			    interchange_backing_fits(b, width, height) &&
			    b->plane_size[0] >= min_size) {
				pthread_mutex_lock(&drv->mutex);
				if (!b->imported && !b->exported &&
				    !b->av1_display && !surface->image_refs &&
				    surface->capture_index < 0) {
					b->derive_probe = false;
					b->fgs_backing = true;
				}
				pthread_mutex_unlock(&drv->mutex);
				return VA_STATUS_SUCCESS;
			}
			if (b->imported || b->exported || b->av1_display)
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
			v4l2r_surface_free_backing(surface);
			goto allocate;
		}

		if (b->imported) {
			uint64_t expected_uv_off = (uint64_t)b->pitch * height;

			layout_ok = v4l2r_modifier_is_linear(b->drm_modifier) &&
				    (b->plane_obj[0] == 0 && b->plane_obj[1] == 0) &&
				    (b->plane_offset[0] == 0) &&
				    (b->plane_pitch[0] == b->pitch) &&
				    (b->plane_pitch[1] == b->pitch) &&
				    (b->plane_offset[1] == expected_uv_off);
		}

		/* An imported buffer may state the picture height below
		 * the job's padded one; its chroma offset above shows it
		 * holds the padded rows. */
		if (layout_ok &&
		    b->pixelformat == pixelformat &&
		    b->width >= width &&
		    (b->height >= height || b->imported) &&
		    b->nb_planes == 1 &&
		    (!min_pitch || b->pitch == min_pitch) &&
		    b->plane_size[0] >= min_size) {
			pthread_mutex_lock(&drv->mutex);
			if (!b->imported && !b->exported &&
			    !b->av1_display && !surface->image_refs &&
			    surface->capture_index < 0) {
				b->derive_probe = false;
				b->fgs_backing = true;
			}
			pthread_mutex_unlock(&drv->mutex);
			return VA_STATUS_SUCCESS;
		}

		if (b->imported || b->exported || b->av1_display)
			return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

		v4l2r_surface_free_backing(surface);
	}

allocate:
	if (!v4l2r_converter_available(drv))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	fd = open(drv->converter.video_path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (fd < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	fmt.fmt.pix_mp.pixelformat = pixelformat;
	fmt.fmt.pix_mp.width = width;
	fmt.fmt.pix_mp.height = height;
	fmt.fmt.pix_mp.num_planes = 1;
	if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0 ||
	    fmt.fmt.pix_mp.pixelformat != pixelformat ||
	    fmt.fmt.pix_mp.width != width ||
	    fmt.fmt.pix_mp.height != height ||
	    fmt.fmt.pix_mp.num_planes != 1 ||
	    (min_pitch && fmt.fmt.pix_mp.plane_fmt[0].bytesperline != min_pitch) ||
	    fmt.fmt.pix_mp.plane_fmt[0].sizeimage < min_size) {
		close(fd);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	if (ioctl(fd, VIDIOC_REQBUFS, &reqbufs) < 0 || reqbufs.count < 1 ||
	    ioctl(fd, VIDIOC_EXPBUF, &expbuf) < 0) {
		close(fd);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	close(fd);

	backing = calloc(1, sizeof(*backing));
	if (!backing) {
		close(expbuf.fd);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}
	for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
		backing->dmabuf_fd[i] = -1;

	backing->pixelformat = pixelformat;
	backing->width = width;
	backing->height = height;
	backing->pitch = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
	backing->nb_planes = 1;
	backing->plane_size[0] = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
	backing->dmabuf_fd[0] = expbuf.fd;
	backing->imported = false;
	backing->fgs_backing = true;

	surface->backing = backing;
	return VA_STATUS_SUCCESS;
}

/* --- unified surface memory view --- */

int v4l2r_export_capture_dmabufs(struct v4l2r_context *ctx,
				 struct v4l2r_capture_buffer *capture,
				 int capture_index)
{
	for (unsigned int i = 0; i < capture->nb_planes; i++) {
		struct v4l2_exportbuffer exportbuffer = {
			.type = ctx->capture_format.type,
			.index = capture_index,
			.plane = i,
			.flags = O_RDWR | O_CLOEXEC,
		};

		if (capture->dmabuf_fd[i] >= 0)
			continue;

		if (ctx->video_fd < 0)
			return -EBADF;
		if (ioctl(ctx->video_fd, VIDIOC_EXPBUF, &exportbuffer) < 0) {
			int ret = -errno;

			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   v4l2r_diag_errno_category(ret), "capture-export",
				   ret, "failed to export CAPTURE buffer %d plane %u: %s",
				   capture_index, i, strerror(-ret));
			return ret;
		}

		capture->dmabuf_fd[i] = exportbuffer.fd;
	}

	return 0;
}

VAStatus v4l2r_surface_capture_view(struct v4l2r_surface *surface,
				    bool need_maps,
				    struct v4l2r_frame_view *view)
{
	struct v4l2r_context *ctx = surface->ctx;
	struct v4l2r_capture_buffer *capture;
	const struct v4l2_format *format;

	memset(view, 0, sizeof(*view));

	if (!ctx || surface->capture_index < 0)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	capture = &ctx->captures[surface->capture_index];
	format = &ctx->capture_format;

	view->info = v4l2r_capture_format_info(ctx);
	if (!view->info)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	view->pixelformat = view->info->pixelformat;
	view->width = v4l2r_format_width(format);
	view->height = v4l2r_format_height(format);
	view->pitch = v4l2r_format_bytesperline(format);
	view->drm_modifier = view->info->drm_modifier;
	view->nb_planes = capture->nb_planes;

	if (v4l2r_export_capture_dmabufs(ctx, capture,
					 surface->capture_index) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	for (unsigned int i = 0; i < capture->nb_planes; i++) {
		view->plane_size[i] = capture->plane_size[i];
		view->dmabuf_fd[i] = capture->dmabuf_fd[i];
	}

	if (need_maps) {
		struct v4l2r_surface_backing *mem = surface->shadow ?
						    surface->shadow :
						    surface->backing;

		if (ctx->capture_memory == V4L2_MEMORY_DMABUF && mem) {
			for (unsigned int i = 0;
			     i < capture->nb_planes && i < mem->nb_planes;
			     i++) {
				if (!mem->map[i]) {
					void *addr = mmap(NULL,
						mem->plane_size[i],
						PROT_READ | PROT_WRITE,
						MAP_SHARED,
						mem->dmabuf_fd[i], 0);
					if (addr == MAP_FAILED)
						return VA_STATUS_ERROR_OPERATION_FAILED;
					mem->map[i] = addr;
				}
				view->map[i] = mem->map[i];
			}
		} else {
			for (unsigned int i = 0; i < capture->nb_planes; i++) {
				if (!capture->map[i]) {
					void *addr;

					/* DMABUF-mode buffers have no mmap offset on
					 * the video node; map the dma-buf itself. */
					if (ctx->capture_memory == V4L2_MEMORY_DMABUF ||
					    ctx->video_fd < 0)
						addr = mmap(NULL, capture->plane_size[i],
							    PROT_READ | PROT_WRITE,
							    MAP_SHARED,
							    capture->dmabuf_fd[i], 0);
					else
						addr = mmap(NULL, capture->plane_size[i],
							    PROT_READ | PROT_WRITE,
							    MAP_SHARED, ctx->video_fd,
							    capture->plane_mem_offset[i]);
					if (addr == MAP_FAILED)
						return VA_STATUS_ERROR_OPERATION_FAILED;
					capture->map[i] = addr;
				}
				view->map[i] = capture->map[i];
			}
		}
	}

	return VA_STATUS_SUCCESS;
}

/* The view of a backing itself (not of a CAPTURE buffer bound to it). */
static VAStatus backing_view(struct v4l2r_surface_backing *backing,
			     bool need_maps, struct v4l2r_frame_view *view)
{
	memset(view, 0, sizeof(*view));

	view->info = v4l2r_format_by_pixelformat(backing->pixelformat);
	if (!view->info)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	view->pixelformat = backing->pixelformat;
	view->width = backing->width;
	view->height = backing->height;
	view->pitch = backing->pitch;
	view->drm_modifier = backing->imported ? backing->drm_modifier :
			     view->info->drm_modifier;
	if (backing->imported) {
		view->has_layout = true;
		for (unsigned int i = 0; i < 2; i++) {
			view->plane_pitch[i] = backing->plane_pitch[i];
			view->plane_offset[i] = backing->plane_offset[i];
			view->plane_obj[i] = backing->plane_obj[i];
		}
	}
	view->nb_planes = backing->nb_planes;

	for (unsigned int i = 0; i < backing->nb_planes; i++) {
		view->plane_size[i] = backing->plane_size[i];
		view->dmabuf_fd[i] = backing->dmabuf_fd[i];
	}

	if (need_maps) {
		for (unsigned int i = 0; i < backing->nb_planes; i++) {
			if (!backing->map[i]) {
				void *addr = mmap(NULL, backing->plane_size[i],
						  PROT_READ | PROT_WRITE,
						  MAP_SHARED,
						  backing->dmabuf_fd[i], 0);
				if (addr == MAP_FAILED)
					return VA_STATUS_ERROR_OPERATION_FAILED;
				backing->map[i] = addr;
			}
			view->map[i] = backing->map[i];
		}
	}

	return VA_STATUS_SUCCESS;
}

/* Copy the top-left width x height picture between two linear 4:2:0
 * views of one pixelformat, each with its own pitches and plane offsets. */
static VAStatus linear_copy(const struct v4l2r_frame_view *src,
			    const struct v4l2r_frame_view *dst,
			    uint32_t width, uint32_t height)
{
	const struct v4l2r_frame_view *views[2] = { src, dst };
	unsigned int bytes = src->info->bit_depth > 8 ? 2 : 1;
	size_t rows[2] = { height, (height + 1u) / 2 };
	size_t row_bytes[2] = { (size_t)width * bytes,
				((size_t)width + 1) / 2 * 2 * bytes };
	uint8_t *base[2][2];
	size_t pitch[2][2];

	if (!src->info->linear || src->pixelformat != dst->pixelformat ||
	    !width || !height)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	for (unsigned int v = 0; v < 2; v++) {
		const struct v4l2r_frame_view *f = views[v];

		for (unsigned int p = 0; p < 2; p++) {
			unsigned int obj = f->has_layout ? f->plane_obj[p] :
					   (f->nb_planes == 2 ? p : 0);
			uint64_t off = f->has_layout ? f->plane_offset[p] :
				       (p && f->nb_planes == 1 ?
					(uint64_t)f->pitch * f->height : 0);
			size_t pt = f->has_layout ? f->plane_pitch[p] : f->pitch;

			if (obj >= f->nb_planes || !f->map[obj] ||
			    row_bytes[p] > pt ||
			    off + (uint64_t)(rows[p] - 1) * pt + row_bytes[p] >
			    f->plane_size[obj])
				return VA_STATUS_ERROR_OPERATION_FAILED;
			base[v][p] = (uint8_t *)f->map[obj] + off;
			pitch[v][p] = pt;
		}
	}

	for (unsigned int p = 0; p < 2; p++) {
		for (size_t y = 0; y < rows[p]; y++)
			memcpy(base[1][p] + y * pitch[1][p],
			       base[0][p] + y * pitch[0][p], row_bytes[p]);
	}
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_surface_copy_shadow(struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx = surface->ctx;
	struct v4l2r_readback rb = V4L2R_READBACK_INIT;
	struct v4l2r_frame_view src, dst;
	VAStatus status;

	if (!ctx || surface->capture_index < 0 || !surface->shadow ||
	    !surface->backing)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	/* The client reads its own memory without syncing (implicit fences
	 * cover only the decoder's dma-buf), so the copy is done before the
	 * submission returns. */
	status = v4l2r_sync_capture(ctx, surface->capture_index);
	if (status != VA_STATUS_SUCCESS)
		return status;
	if (surface->decode_status != VA_STATUS_SUCCESS)
		return surface->decode_status;

	status = v4l2r_surface_capture_view(surface, true, &src);
	if (status == VA_STATUS_SUCCESS && src.info->interchange) {
		struct v4l2r_frame_view compressed = src;

		status = v4l2r_converter_readback(ctx->drv, &compressed, &src,
						  &rb);
	}
	if (status == VA_STATUS_SUCCESS)
		status = backing_view(surface->backing, true, &dst);
	/* As before a decode into a client buffer (capture_wait_readers()):
	 * the GPU may still be reading the frame this surface last showed. */
	for (unsigned int i = 0;
	     status == VA_STATUS_SUCCESS && i < dst.nb_planes; i++) {
		if (dst.dmabuf_fd[i] >= 0 &&
		    v4l2r_poll_one(dst.dmabuf_fd[i], POLLOUT,
				   V4L2R_POLL_TIMEOUT_MS) < 0)
			status = VA_STATUS_ERROR_OPERATION_FAILED;
	}
	if (status == VA_STATUS_SUCCESS) {
		uint32_t width = dst.width < src.width ? dst.width : src.width;
		uint32_t height = dst.height < src.height ? dst.height :
							    src.height;

		status = linear_copy(&src, &dst, width, height);
	}
	v4l2r_converter_readback_release(&rb);
	if (status != VA_STATUS_SUCCESS) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_UNSUPPORTED,
			   "shadow-copy", 0,
			   "failed to copy the frame into the imported layout of surface 0x%08x",
			   surface->id);
		surface->decode_status = VA_STATUS_ERROR_OPERATION_FAILED;
	}
	return status;
}

/*
 * Resolve the memory behind a surface: the CAPTURE buffer of the decode
 * context when bound, standalone backing (allocated on demand) otherwise.
 */
VAStatus v4l2r_surface_view(struct v4l2r_driver *drv,
			    struct v4l2r_surface *surface, bool need_maps,
			    struct v4l2r_frame_view *view)
{
	memset(view, 0, sizeof(*view));

	/* With a conversion chain the decode CAPTURE buffer holds the raw
	 * decoder format; what clients see is the converted NV12 backing. */
	if (surface->ctx && surface->ctx->conv) {
		if (!surface->backing &&
		    v4l2r_surface_convert_backing(drv, surface) !=
		    VA_STATUS_SUCCESS)
			return VA_STATUS_ERROR_OPERATION_FAILED;
	} else if (surface->ctx && surface->capture_index >= 0 &&
		   !v4l2r_av1_split_surface(surface->ctx, surface)) {
		return v4l2r_surface_capture_view(surface, need_maps, view);
	}

	/* Unbound surface: use (or create) standalone backing. */
	if (!surface->backing) {
		VAStatus status = v4l2r_surface_alloc_backing(drv, surface);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	return backing_view(surface->backing, need_maps, view);
}

/*
 * Apple Interchange layout of a 4:2:0 AVD capture buffer, as the AVD driver
 * programs it (avd_interchange_layout(), aurora-silicon/linux #709) and as
 * the hardware writes it (byte-verified on J714s): per component, raster
 * tiles of tile_bytes each, then a Morton-ordered metadata grid of
 * pow2(cols) x pow2(rows) entries; each region aligned to 128 bytes. Luma
 * tiles are 32x32 samples with 32 bytes of metadata, chroma tiles 16x16
 * CbCr pairs with 8 bytes. 10-bit samples are dense (1280 / 640 bytes per
 * tile), 8-bit ones 1024 / 512.
 *
 * The exported pitches are the nominal minimum linear pitches of the DRM
 * format (kernel/libva contract): P030 packs 3 pixels in 4 bytes, so both
 * planes get DIV_ROUND_UP(width, 3) * 4 (the CbCr plane at least its own
 * DRM minimum, which is larger for widths of 6k + 3); NV12 gets width and
 * the width rounded up to even. They pass the DRM core framebuffer_check() and match
 * the modifier-aware apple_fb_create(), which derives the tile layout from
 * the format, the size and offsets[1].
 */
struct interchange_layout {
	uint32_t offset[2];
	uint32_t pitch[2];
	uint64_t size;
};

static uint32_t pow2_ceil(uint32_t value)
{
	uint32_t pow2 = 1;

	while (pow2 < value)
		pow2 <<= 1;
	return pow2;
}

static uint64_t align128(uint64_t value)
{
	return (value + 127) & ~UINT64_C(127);
}

/* Data and metadata bytes of one component. */
static uint64_t interchange_plane(uint32_t width, uint32_t height,
				  uint32_t bits, uint32_t tile,
				  uint32_t meta_bytes, uint64_t *data)
{
	uint32_t cols = (width + tile - 1) / tile;
	uint32_t rows = (height + tile - 1) / tile;
	uint32_t tile_bytes = tile * tile * bits / 8;

	*data = align128((uint64_t)cols * rows * tile_bytes);
	return *data + align128((uint64_t)pow2_ceil(cols) * pow2_ceil(rows) *
				meta_bytes);
}

static int interchange_layout(uint32_t width, uint32_t height,
			      unsigned int bit_depth,
			      struct interchange_layout *layout)
{
	uint64_t y_data, y_size, uv_data, uv_size, pitch[2];
	uint32_t plane_height[2] = { height, (height + 1) / 2 };

	if (!width || !height || width > 65536 || height > 65536 ||
	    (bit_depth != 8 && bit_depth != 10))
		return -EINVAL;

	y_size = interchange_plane(width, height, bit_depth, 32, 32, &y_data);
	uv_size = interchange_plane((width + 1) / 2, (height + 1) / 2,
				    2 * bit_depth, 16, 8, &uv_data);

	if (bit_depth == 10) {
		/* For widths of 6k + 3 the CbCr minimum of the DRM core,
		 * DIV_ROUND_UP(DIV_ROUND_UP(width, 2) * 8, 3), is 2 bytes
		 * above the luma pitch; use it there. */
		uint64_t uv_min = (((uint64_t)width + 1) / 2 * 8 + 2) / 3;

		pitch[0] = ((uint64_t)width + 2) / 3 * 4;
		pitch[1] = pitch[0] > uv_min ? pitch[0] : uv_min;
	} else {
		pitch[0] = width;
		pitch[1] = ((uint64_t)width + 1) & ~UINT64_C(1);
	}

	layout->offset[0] = 0;
	layout->size = y_size + uv_size;
	if (y_size > UINT32_MAX)
		return -EINVAL;
	layout->offset[1] = (uint32_t)y_size;

	/* Same bound as framebuffer_check(): per plane, offset plus plane
	 * height times pitch must fit in 32 bits. */
	for (unsigned int i = 0; i < 2; i++) {
		if (layout->offset[i] + plane_height[i] * pitch[i] > UINT32_MAX)
			return -EINVAL;
		layout->pitch[i] = (uint32_t)pitch[i];
	}
	return 0;
}

/* Whether an Interchange backing holds the layout of a width x height
 * picture: same tile grid, metadata and chroma offsets, and enough bytes.
 * Imported buffers must also carry the Interchange modifier and keep both
 * planes in the first object at the computed chroma offset. */
static bool interchange_backing_fits(const struct v4l2r_surface_backing *b,
				     uint32_t width, uint32_t height)
{
	const struct v4l2r_format_info *info =
		v4l2r_format_by_pixelformat(b->pixelformat);
	struct interchange_layout want, have;

	if (!info || !info->interchange ||
	    interchange_layout(width, height, info->bit_depth, &want) < 0 ||
	    interchange_layout(b->width, b->height, info->bit_depth, &have) < 0)
		return false;

	if (want.offset[1] != have.offset[1] || want.size != have.size ||
	    b->plane_size[0] < want.size)
		return false;

	if (b->imported &&
	    (b->drm_modifier != info->drm_modifier ||
	     b->plane_obj[0] != 0 || b->plane_obj[1] != 0 ||
	     b->plane_offset[0] != 0 ||
	     b->plane_offset[1] != want.offset[1]))
		return false;

	return true;
}

/* An Interchange view whose single object holds the layout at offset 0. */
static bool interchange_view_plain(const struct v4l2r_frame_view *v,
				   const struct interchange_layout *l)
{
	if (v->nb_planes != 1 || v->plane_size[0] < l->size)
		return false;
	if (v->has_layout &&
	    (v->drm_modifier != v->info->drm_modifier ||
	     v->plane_obj[0] != 0 || v->plane_obj[1] != 0 ||
	     v->plane_offset[0] != 0 || v->plane_offset[1] != l->offset[1]))
		return false;
	return true;
}

/* Whether two Interchange views hold the same compressed layout: format,
 * tile grid and chroma offset, each in one object at offset 0. The tile
 * grid, not the nominal height, decides (AVD rounds heights to 16). On
 * success *size is the number of bytes the layout spans. */
bool v4l2r_interchange_views_match(const struct v4l2r_frame_view *a,
				   const struct v4l2r_frame_view *b,
				   uint64_t *size)
{
	struct interchange_layout la, lb;

	if (!a->info || !a->info->interchange || !b->info ||
	    a->pixelformat != b->pixelformat ||
	    interchange_layout(a->width, a->height, a->info->bit_depth, &la) < 0 ||
	    interchange_layout(b->width, b->height, b->info->bit_depth, &lb) < 0 ||
	    la.offset[1] != lb.offset[1] || la.size != lb.size ||
	    !interchange_view_plain(a, &la) || !interchange_view_plain(b, &lb))
		return false;

	*size = la.size;
	return true;
}

/*
 * Describe the surface memory layout for DRM consumers, following the
 * layout rules of the FFmpeg v4l2-request hwcontext.
 */
static VAStatus fill_prime_descriptor(const struct v4l2r_frame_view *view,
				      uint32_t flags,
				      VADRMPRIMESurfaceDescriptor *desc)
{
	const struct v4l2r_format_info *info = view->info;
	uint32_t width = view->width;
	uint32_t height = view->height;
	uint32_t pitch = view->pitch;
	uint32_t pixelformat __attribute__((unused)) = view->pixelformat;
	uint64_t modifier;
	uint32_t offset0 = 0, offset1, pitch1;
	unsigned int obj0 = 0, obj1 = view->nb_planes > 1 ? 1 : 0;
	bool two_planes;

	modifier = view->has_layout ? view->drm_modifier : info->drm_modifier;

	/* The Interchange layout must fit the exported buffer. */
	struct interchange_layout ix = {0};
	if (info->interchange) {
		if (view->nb_planes != 1 ||
		    interchange_layout(width, height, info->bit_depth, &ix) < 0 ||
		    ix.size > view->plane_size[0])
			return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	memset(desc, 0, sizeof(*desc));
	/* The top-level fourcc is the VA surface format; the DRM format goes
	 * in the layer. Interchange surfaces are P010 or NV12 surfaces. */
	desc->fourcc = info->drm_format;
	if (info->interchange)
		desc->fourcc = info->bit_depth == 10 ? VA_FOURCC_P010 :
						       VA_FOURCC_NV12;
	desc->width = width;
	desc->height = height;
	desc->num_objects = view->nb_planes;

	for (unsigned int i = 0; i < view->nb_planes; i++) {
		int fd = dup(view->dmabuf_fd[i]);
		if (fd < 0) {
			for (unsigned int j = 0; j < i; j++)
				close(desc->objects[j].fd);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
		desc->objects[i].fd = fd;
		desc->objects[i].size = view->plane_size[i];
		desc->objects[i].drm_format_modifier = modifier;
	}

	/* AFBC formats expose a single plane, everything else has separate
	 * luma and chroma planes. */
	two_planes = (modifier >> 56) != DRM_FORMAT_MOD_VENDOR_ARM;

	if (view->has_layout) {
		obj0 = view->plane_obj[0];
		offset0 = view->plane_offset[0];
		pitch = view->plane_pitch[0];
		obj1 = view->plane_obj[1];
		offset1 = view->plane_offset[1];
		pitch1 = view->plane_pitch[1];
	} else {
		uint64_t uv_off = (uint64_t)pitch * height;

		if (uv_off > UINT32_MAX) {
			for (unsigned int i = 0; i < desc->num_objects; i++)
				close(desc->objects[i].fd);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
		offset1 = (uint32_t)uv_off;
		pitch1 = pitch;
	}

#if defined(V4L2_PIX_FMT_NV12MT_COL128) && defined(V4L2_PIX_FMT_NV12MT_10_COL128)
	if (pixelformat == V4L2_PIX_FMT_NV12MT_COL128 ||
	    pixelformat == V4L2_PIX_FMT_NV12MT_10_COL128) {
		/* Raspberry Pi SAND tiling: pitch carries the column height. */
		pitch = height;
		pitch1 = pitch / 2;
		offset1 = 0;
	}
#endif
#if defined(V4L2_PIX_FMT_NV12_COL128) && defined(V4L2_PIX_FMT_NV12_10_COL128)
	if (pixelformat == V4L2_PIX_FMT_NV12_COL128 ||
	    pixelformat == V4L2_PIX_FMT_NV12_10_COL128) {
		uint64_t sand_modifier =
			DRM_FORMAT_MOD_BROADCOM_SAND128_COL_HEIGHT(pitch);
		for (unsigned int i = 0; i < desc->num_objects; i++)
			desc->objects[i].drm_format_modifier = sand_modifier;
		offset1 = 128 * height;
		pitch = width;
		if (pixelformat == V4L2_PIX_FMT_NV12_10_COL128)
			pitch *= 2;
		pitch1 = pitch;
	}
#endif

	/*
	 * SEPARATE_LAYERS (Chrome's VA-API export): one plane per layer, with
	 * the per-plane formats of the linear P010/NV12 split below. The
	 * Interchange modifier on each object still describes the packed
	 * layout of that plane, and the pitches stay the Interchange nominal
	 * ones (below a linear R16/GR1616 minimum), so only an importer that
	 * knows the modifier can use these layers.
	 */
	if (info->interchange && (flags & VA_EXPORT_SURFACE_SEPARATE_LAYERS)) {
		bool ten = info->bit_depth == 10;

		desc->num_layers = 2;
		desc->layers[0].drm_format = ten ? DRM_FORMAT_R16 : DRM_FORMAT_R8;
		desc->layers[1].drm_format = ten ? DRM_FORMAT_GR1616 : DRM_FORMAT_GR88;
		for (unsigned int i = 0; i < 2; i++) {
			desc->layers[i].num_planes = 1;
			desc->layers[i].object_index[0] = 0;
			desc->layers[i].offset[0] = ix.offset[i];
			desc->layers[i].pitch[0] = ix.pitch[i];
		}

		return VA_STATUS_SUCCESS;
	}

	if (info->interchange) {
		desc->num_layers = 1;
		desc->layers[0].drm_format = info->drm_format;
		desc->layers[0].num_planes = 2;
		for (unsigned int i = 0; i < 2; i++) {
			desc->layers[0].object_index[i] = 0;
			desc->layers[0].offset[i] = ix.offset[i];
			desc->layers[0].pitch[i] = ix.pitch[i];
		}

		return VA_STATUS_SUCCESS;
	}

	if ((flags & VA_EXPORT_SURFACE_SEPARATE_LAYERS) && two_planes &&
	    view->nb_planes == 1 &&
	    (info->drm_format == DRM_FORMAT_NV12 ||
	     info->drm_format == DRM_FORMAT_P010) &&
	    modifier == DRM_FORMAT_MOD_LINEAR) {
		bool p010 = info->drm_format == DRM_FORMAT_P010;

		desc->num_layers = 2;
		desc->layers[0].drm_format = p010 ? DRM_FORMAT_R16 : DRM_FORMAT_R8;
		desc->layers[0].num_planes = 1;
		desc->layers[0].object_index[0] = obj0;
		desc->layers[0].offset[0] = offset0;
		desc->layers[0].pitch[0] = pitch;
		desc->layers[1].drm_format = p010 ? DRM_FORMAT_GR1616 : DRM_FORMAT_GR88;
		desc->layers[1].num_planes = 1;
		desc->layers[1].object_index[0] = obj1;
		desc->layers[1].offset[0] = offset1;
		desc->layers[1].pitch[0] = pitch1;

		return VA_STATUS_SUCCESS;
	}

	desc->num_layers = 1;
	desc->layers[0].drm_format = info->drm_format;
	desc->layers[0].num_planes = two_planes ? 2 : 1;
	desc->layers[0].object_index[0] = obj0;
	desc->layers[0].offset[0] = offset0;
	desc->layers[0].pitch[0] = pitch;
	if (two_planes) {
		desc->layers[0].object_index[1] = obj1;
		desc->layers[0].offset[1] = view->has_layout ? offset1 :
					    (view->nb_planes > 1 ? 0 : offset1);
		desc->layers[0].pitch[1] = pitch1;
	}

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_ExportSurfaceHandle(VADriverContextP va_ctx, VASurfaceID surface_id,
				   uint32_t mem_type, uint32_t flags,
				   void *descriptor)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_surface *surface;
	struct v4l2r_frame_view view;
	VAStatus status;

	if (!descriptor)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
		return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;

	surface = V4L2R_SURFACE_GET(drv, surface_id);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	/* vaExportSurfaceHandle() does no synchronization, and the exported
	 * dma-buf carries no fence. Wait for the decode (and any format
	 * conversion) to finish so a consumer that does not vaSyncSurface()
	 * itself (e.g. --vo=dmabuf-wayland) cannot read a partially decoded
	 * frame. No-op for unbound or already-idle surfaces. */
	status = v4l2r_surface_ready(surface);
	if (status != VA_STATUS_SUCCESS)
		return status;

	v4l2r_surface_drop_derive_probe(drv, surface);

	/* Writable exports (e.g. GPU-to-VAAPI encode rendering into unbound
	 * NV12/P010 surfaces) require a linear layout: Apple Interchange is
	 * a read-only decoder format that neither GPU render targets nor
	 * V4L2 encoders can write or consume. */
	if ((flags & VA_EXPORT_SURFACE_WRITE_ONLY) &&
	    !surface->backing && (!surface->ctx || surface->capture_index < 0)) {
		status = v4l2r_surface_alloc_linear_backing(drv, surface);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	status = v4l2r_surface_view(drv, surface, false, &view);
	if (status != VA_STATUS_SUCCESS)
		return status;

	status = fill_prime_descriptor(&view, flags, descriptor);
	if (status == VA_STATUS_SUCCESS) {
		pthread_mutex_lock(&drv->mutex);
		if (surface->backing)
			surface->backing->exported = true;
		else
			surface->capture_exported = true;
		pthread_mutex_unlock(&drv->mutex);
	}
	return status;
}

/* --- unsupported display path --- */

VAStatus v4l2r_PutSurface(VADriverContextP va_ctx, VASurfaceID surface,
			  void *draw, short srcx, short srcy,
			  unsigned short srcw, unsigned short srch,
			  short destx, short desty,
			  unsigned short destw, unsigned short desth,
			  VARectangle *cliprects, unsigned int number_cliprects,
			  unsigned int flags)
{
	(void)va_ctx; (void)surface; (void)draw; (void)srcx; (void)srcy;
	(void)srcw; (void)srch; (void)destx; (void)desty; (void)destw;
	(void)desth; (void)cliprects; (void)number_cliprects; (void)flags;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

VAStatus v4l2r_LockSurface(VADriverContextP va_ctx, VASurfaceID surface,
			   unsigned int *fourcc, unsigned int *luma_stride,
			   unsigned int *chroma_u_stride,
			   unsigned int *chroma_v_stride,
			   unsigned int *luma_offset,
			   unsigned int *chroma_u_offset,
			   unsigned int *chroma_v_offset,
			   unsigned int *buffer_name, void **buffer)
{
	(void)va_ctx; (void)surface; (void)fourcc; (void)luma_stride;
	(void)chroma_u_stride; (void)chroma_v_stride; (void)luma_offset;
	(void)chroma_u_offset; (void)chroma_v_offset; (void)buffer_name;
	(void)buffer;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

VAStatus v4l2r_UnlockSurface(VADriverContextP va_ctx, VASurfaceID surface)
{
	(void)va_ctx; (void)surface;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}
