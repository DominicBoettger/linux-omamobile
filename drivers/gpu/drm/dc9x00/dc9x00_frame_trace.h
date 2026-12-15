/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef DC9X00_FRAME_TRACE_H
#define DC9X00_FRAME_TRACE_H

#include <linux/jump_label.h>
#include <linux/types.h>

struct dma_fence;
struct drm_atomic_commit;
struct drm_crtc;
struct drm_device;
struct drm_pending_vblank_event;

enum dc9x00_trace_phase {
	DC9X00_TRACE_WORKER = 1,
	DC9X00_TRACE_FENCE_IN,
	DC9X00_TRACE_FENCE_OUT,
	DC9X00_TRACE_FENCE_NONE,
	DC9X00_TRACE_WAIT_END,
	DC9X00_TRACE_DEP_END,
	DC9X00_TRACE_ARM,
	DC9X00_TRACE_TE,
	DC9X00_TRACE_FRM_START,
	DC9X00_TRACE_REPLAY_START,
	DC9X00_TRACE_COMPLETE,
	DC9X00_TRACE_EVENT,
	DC9X00_TRACE_PREPARED,
	DC9X00_TRACE_SELECTED,
	DC9X00_TRACE_SELECTED_NONE,
	DC9X00_TRACE_QUEUED,
	DC9X00_TRACE_PRE_WAIT_END,
	DC9X00_TRACE_OUTPUT_START,
	DC9X00_TRACE_FIRST_FRAME,
	DC9X00_TRACE_TE_FALL,
};

#if IS_BUILTIN(CONFIG_DRM_DC9X00)
DECLARE_STATIC_KEY_FALSE(dc9x00_frame_trace_key);

static inline bool dc9x00_frame_trace_enabled(void)
{
	return static_branch_unlikely(&dc9x00_frame_trace_key);
}

void dc9x00_trace_prepare(struct drm_atomic_commit *state, bool nonblock);
void dc9x00_trace_worker(struct drm_atomic_commit *state,
			 enum dc9x00_trace_phase phase, int status, u32 flags);
void dc9x00_trace_fence(struct drm_atomic_commit *state, struct drm_crtc *crtc,
			u32 plane, struct dma_fence *fence,
			enum dc9x00_trace_phase phase, int status, bool pre_swap);
void dc9x00_trace_emit(struct drm_device *dev,
		       const struct drm_pending_vblank_event *event,
		       enum dc9x00_trace_phase phase, u32 crtc, u64 time,
		       s32 status, u32 info, u32 flags, u64 a, u64 b, u64 c);
#endif
#endif
