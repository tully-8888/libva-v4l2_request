/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A decode context and its surfaces have independent VA lifetimes. FFmpeg
 * destroys a context on its decoder thread while its filter thread downloads
 * the last frames. Keep teardown from invalidating another entrypoint's view.
 * Internal calls use the unlocked implementations, so the lock is not recursive.
 *
 * The LOCKED wrappers below also feed the in-driver concurrency
 * instrumentation (see v4l2_request.h): the interval between
 * v4l2r_overlap_locked_enter() and v4l2r_overlap_locked_exit() is
 * exactly the time this entrypoint spends executing driver code under
 * api_mutex — what an unlocked entrypoint can genuinely overlap with.
 */
#include <va/va_drmcommon.h>

#include "v4l2_request.h"

#define LOCKED_CALL(name, params, pre, call) \
static VAStatus locked_##name params \
{ \
	struct v4l2r_driver *drv = v4l2r_driver(va); \
	bool overlap = atomic_load_explicit(&v4l2r_overlap_enabled, \
					    memory_order_relaxed); \
	VAStatus result; \
	pthread_mutex_lock(&drv->api_mutex); \
	if (overlap) \
		v4l2r_overlap_locked_enter(); \
	result = (pre); \
	if (result == VA_STATUS_SUCCESS) \
		result = (call); \
	if (overlap) \
		v4l2r_overlap_locked_exit(); \
	pthread_mutex_unlock(&drv->api_mutex); \
	return result; \
}

#define LOCKED_PRE(name, params, args, pre) \
	LOCKED_CALL(name, params, pre, v4l2r_##name args)

#define LOCKED(name, params, args) \
	LOCKED_PRE(name, params, args, VA_STATUS_SUCCESS)

/* Both waits can drop api_mutex. An ID may have been reused when we get
 * it back. Never wait on or return a frame of the replacement surface. */
static VAStatus wait_surface(struct v4l2r_driver *drv, VASurfaceID id,
			     bool decode, bool report_encode)
{
	const struct v4l2r_surface *surface = V4L2R_SURFACE_GET(drv, id);
	VAStatus status;

	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	uint64_t generation = surface->generation;
	if (decode) {
		status = v4l2r_wait_decode(drv, id);
		surface = V4L2R_SURFACE_GET(drv, id);
		if (!surface || surface->generation != generation)
			return VA_STATUS_ERROR_INVALID_SURFACE;
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	status = v4l2r_enc_sync_surfaces(drv, &id, 1);
	surface = V4L2R_SURFACE_GET(drv, id);
	if (!surface || surface->generation != generation)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	/* Only SyncSurface reports a failed encode to the caller. */
	return report_encode ? status : VA_STATUS_SUCCESS;
}

/* Refuse what the entrypoint would refuse without looking at the frame first: a
 * call that fails must not submit a frame the codec holds back, or wait. */
static VAStatus exportable(struct v4l2r_driver *drv, VASurfaceID surface,
			   uint32_t type, const void *desc)
{
	if (!desc)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
		return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;
	return wait_surface(drv, surface, true, false);
}

static VAStatus derivable(struct v4l2r_driver *drv, VASurfaceID surface,
			  const VAImage *image)
{
	if (!image)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	return wait_surface(drv, surface, true, false);
}

/* DestroyImage runs independently of api_mutex. Allow it during waits,
 * then check and pin the original image under the same lock for the copy. */
static VAStatus transfer_image(VADriverContextP va, VASurfaceID surface_id,
			       VAImageID image_id, unsigned int width,
			       unsigned int height, bool upload, bool valid_region)
{
	struct v4l2r_driver *drv = v4l2r_driver(va);
	const struct v4l2r_surface *surface;
	struct v4l2r_image *image;
	VAStatus status = VA_STATUS_SUCCESS;
	uint64_t generation = 0;

	pthread_mutex_lock(&drv->mutex);
	surface = V4L2R_SURFACE(drv, surface_id);
	image = V4L2R_IMAGE(drv, image_id);
	if (!surface)
		status = VA_STATUS_ERROR_INVALID_SURFACE;
	else if (!image)
		status = VA_STATUS_ERROR_INVALID_IMAGE;
	else if (image->source == surface)
		status = VA_STATUS_ERROR_SURFACE_BUSY;
	else if (!valid_region || width > image->image.width || height > image->image.height)
		status = VA_STATUS_ERROR_OPERATION_FAILED;
	else if (!width || !height)
		status = VA_STATUS_ERROR_INVALID_PARAMETER;
	else
		generation = image->generation;
	pthread_mutex_unlock(&drv->mutex);
	if (status != VA_STATUS_SUCCESS)
		return status;

	status = wait_surface(drv, surface_id, !upload, false);
	if (status != VA_STATUS_SUCCESS)
		return status;

	pthread_mutex_lock(&drv->mutex);
	image = V4L2R_IMAGE(drv, image_id);
	if (!image || image->generation != generation) {
		pthread_mutex_unlock(&drv->mutex);
		return VA_STATUS_ERROR_INVALID_IMAGE;
	}
	image->in_use = true;
	pthread_mutex_unlock(&drv->mutex);

	if (upload)
		status = v4l2r_PutImage(va, surface_id, image_id, 0, 0, width, height,
					 0, 0, width, height);
	else
		status = v4l2r_GetImage(va, surface_id, 0, 0, width, height, image_id);

	pthread_mutex_lock(&drv->mutex);
	image->in_use = false;
	pthread_mutex_unlock(&drv->mutex);
	return status;
}

LOCKED(CreateContext, (VADriverContextP va, VAConfigID config, int w, int h,
    int flags, VASurfaceID *targets, int n, VAContextID *id),
    (va, config, w, h, flags, targets, n, id))
LOCKED(DestroyContext, (VADriverContextP va, VAContextID id), (va, id))
LOCKED_PRE(DestroySurfaces, (VADriverContextP va, VASurfaceID *ids, int n), (va, ids, n),
    ((void)v4l2r_enc_sync_surfaces(drv, ids, n), VA_STATUS_SUCCESS))
LOCKED_PRE(BeginPicture, (VADriverContextP va, VAContextID id, VASurfaceID surface), (va, id, surface),
    (v4l2r_enc_sync_begin(drv, id, surface), VA_STATUS_SUCCESS))
LOCKED(RenderPicture, (VADriverContextP va, VAContextID id, VABufferID *buffers, int n),
    (va, id, buffers, n))
LOCKED(EndPicture, (VADriverContextP va, VAContextID id), (va, id))
LOCKED_PRE(SyncSurface, (VADriverContextP va, VASurfaceID id), (va, id),
    wait_surface(drv, id, true, true))
LOCKED_PRE(QuerySurfaceStatus, (VADriverContextP va, VASurfaceID id, VASurfaceStatus *status),
    (va, id, status),
    status ? wait_surface(drv, id, false, false) : VA_STATUS_ERROR_INVALID_PARAMETER)
LOCKED_PRE(ExportSurfaceHandle, (VADriverContextP va, VASurfaceID id, uint32_t type,
    uint32_t flags, void *desc), (va, id, type, flags, desc),
    exportable(drv, id, type, desc))
LOCKED_PRE(DeriveImage, (VADriverContextP va, VASurfaceID id, VAImage *image), (va, id, image),
    derivable(drv, id, image))
LOCKED_CALL(GetImage, (VADriverContextP va, VASurfaceID id, int x, int y,
    unsigned int w, unsigned int h, VAImageID image), VA_STATUS_SUCCESS,
    transfer_image(va, id, image, w, h, false, !x && !y))
LOCKED_CALL(PutImage, (VADriverContextP va, VASurfaceID id, VAImageID image,
    int sx, int sy, unsigned int sw, unsigned int sh,
    int dx, int dy, unsigned int dw, unsigned int dh), VA_STATUS_SUCCESS,
    transfer_image(va, id, image, sw, sh, true,
                   !sx && !sy && !dx && !dy && sw == dw && sh == dh))

void v4l2r_lock_surface_api(struct VADriverVTable *vtable)
{
#define WRAP(name) vtable->va##name = locked_##name
    WRAP(CreateContext);
    WRAP(DestroyContext);
    WRAP(DestroySurfaces);
    WRAP(BeginPicture);
    WRAP(RenderPicture);
    WRAP(EndPicture);
    WRAP(SyncSurface);
    WRAP(QuerySurfaceStatus);
    WRAP(ExportSurfaceHandle);
    WRAP(DeriveImage);
    WRAP(GetImage);
    WRAP(PutImage);
#undef WRAP
}

/* --- in-driver concurrency instrumentation (test hook; v4l2_request.h) ---
 *
 * Only the LOCKED wrappers above and the unlocked entrypoints'
 * V4L2R_OVERLAP_UNLOCKED() brackets touch these counters. Every counter
 * is a plain atomic: the locked entrypoints hold api_mutex while
 * counted and the unlocked ones run without it, so the counters
 * themselves must be lock-free. */

_Atomic bool v4l2r_overlap_enabled;

static _Atomic unsigned overlap_locked_active;
static _Atomic unsigned overlap_max_locked;
static _Atomic unsigned overlap_unlocked_active;
static _Atomic unsigned overlap_max_unlocked_during_locked;
static _Atomic unsigned long overlap_locked_sections;
static _Atomic unsigned long overlap_unlocked_calls;
static _Atomic unsigned long overlap_unlocked_over_locked;
static _Thread_local unsigned overlap_unlocked_depth;
static _Thread_local unsigned overlap_locked_depth;
static _Thread_local unsigned long overlap_thread_events;

static void overlap_max(_Atomic unsigned *counter, unsigned value)
{
	unsigned prev = atomic_load(counter);

	while (prev < value &&
	       !atomic_compare_exchange_weak(counter, &prev, value))
		;
}

void v4l2r_overlap_locked_enter(void)
{
	overlap_locked_depth++;
	unsigned active = atomic_fetch_add(&overlap_locked_active, 1) + 1;

	overlap_max(&overlap_max_locked, active);
	atomic_fetch_add(&overlap_locked_sections, 1);
}

void v4l2r_overlap_locked_exit(void)
{
	atomic_fetch_sub(&overlap_locked_active, 1);
	overlap_locked_depth--;
}

void v4l2r_overlap_unlocked_enter(void)
{
	/* Create/DestroyImage call instrumented buffer helpers internally.
	 * Count only the outer unlocked call, never nesting as another caller. */
	if (overlap_unlocked_depth++ || overlap_locked_depth)
		return;
	unsigned active = atomic_fetch_add(&overlap_unlocked_active, 1) + 1;

	atomic_fetch_add(&overlap_unlocked_calls, 1);
	if (atomic_load(&overlap_locked_active)) {
		overlap_thread_events++;
		atomic_fetch_add(&overlap_unlocked_over_locked, 1);
		overlap_max(&overlap_max_unlocked_during_locked, active);
	}
}

void v4l2r_overlap_unlocked_exit(void)
{
	if (--overlap_unlocked_depth || overlap_locked_depth)
		return;
	atomic_fetch_sub(&overlap_unlocked_active, 1);
}

unsigned long v4l2r_overlap_thread_events(void)
{
	return overlap_thread_events;
}

void v4l2r_overlap_configure(bool enable)
{
	atomic_store(&overlap_locked_active, 0);
	atomic_store(&overlap_max_locked, 0);
	atomic_store(&overlap_unlocked_active, 0);
	atomic_store(&overlap_max_unlocked_during_locked, 0);
	atomic_store(&overlap_locked_sections, 0);
	atomic_store(&overlap_unlocked_calls, 0);
	atomic_store(&overlap_unlocked_over_locked, 0);
	atomic_store(&v4l2r_overlap_enabled, enable);
}

struct v4l2r_overlap_stats v4l2r_overlap_snapshot(void)
{
	return (struct v4l2r_overlap_stats) {
		.locked_sections = atomic_load(&overlap_locked_sections),
		.unlocked_calls = atomic_load(&overlap_unlocked_calls),
		.unlocked_over_locked = atomic_load(&overlap_unlocked_over_locked),
		.max_locked_active = atomic_load(&overlap_max_locked),
		.max_unlocked_during_locked =
			atomic_load(&overlap_max_unlocked_during_locked),
	};
}

unsigned v4l2r_overlap_locked_active(void)
{
	return atomic_load(&overlap_locked_active);
}

bool v4l2r_api_unlock_blocking(struct v4l2r_driver *drv)
{
	bool overlap = overlap_locked_depth > 0;

	if (overlap)
		v4l2r_overlap_locked_exit();
	pthread_mutex_unlock(&drv->api_mutex);
	return overlap;
}

void v4l2r_api_relock_blocking(struct v4l2r_driver *drv, bool overlap)
{
	pthread_mutex_lock(&drv->api_mutex);
	if (overlap)
		v4l2r_overlap_locked_enter();
}

void v4l2r_api_cond_wait(struct v4l2r_driver *drv, pthread_cond_t *cond)
{
	bool overlap = overlap_locked_depth > 0;

	if (overlap)
		v4l2r_overlap_locked_exit();
	pthread_cond_wait(cond, &drv->api_mutex);
	if (overlap)
		v4l2r_overlap_locked_enter();
}
