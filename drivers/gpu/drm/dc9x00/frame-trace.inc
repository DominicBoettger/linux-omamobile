/* SPDX-License-Identifier: GPL-2.0-only */
/* Included only by the built-in dc9x00 diagnostic object. */
#include <linux/random.h>
#include <linux/siphash.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#define DC9X00_TRACE_CAPACITY 32768

struct dc9x00_trace_record {
	u64 ns;
	u64 tag;
	u64 a, b, c;
	u32 type, crtc, info, flags;
	s32 status;
	u32 reserved;
};

static_assert(sizeof(struct dc9x00_trace_record) == 64);

struct dc9x00_trace_dump {
	u32 version, record_size, count, capacity;
	u64 dropped, start_ns, stop_ns;
	struct dc9x00_trace_record rows[];
};

static_assert(offsetof(struct dc9x00_trace_dump, rows) == 40);

static const struct drm_driver dc9x00_drm_driver;
DEFINE_STATIC_KEY_FALSE(dc9x00_frame_trace_key);

static DEFINE_SPINLOCK(frame_trace_lock);
static DEFINE_MUTEX(frame_trace_control_lock);
static struct dc9x00_trace_record *frame_trace_rows;
static unsigned int frame_trace_count;
static u64 frame_trace_dropped, frame_trace_start, frame_trace_stop;
static bool frame_trace_active;
static siphash_key_t frame_trace_salt;

void dc9x00_trace_emit(struct drm_device *dev,
		       const struct drm_pending_vblank_event *event,
		       enum dc9x00_trace_phase phase, u32 crtc, u64 time,
		       s32 status, u32 info, u32 meta, u64 a, u64 b, u64 c)
{
	struct dc9x00_trace_record *row;
	unsigned long flags;

	if (dev->driver != &dc9x00_drm_driver)
		return;
	spin_lock_irqsave(&frame_trace_lock, flags);
	if (!frame_trace_active || time < frame_trace_start)
		goto out;
	if (frame_trace_count == DC9X00_TRACE_CAPACITY) {
		frame_trace_dropped++;
		goto out;
	}
	row = &frame_trace_rows[frame_trace_count++];
	*row = (struct dc9x00_trace_record) {
		.ns = time, .type = phase, .crtc = crtc, .info = info, .status = status,
		.tag = event ? siphash_1u64((uintptr_t)event, &frame_trace_salt) : 0,
		.a = a, .b = b, .c = c, .flags = meta,
	};
out:
	spin_unlock_irqrestore(&frame_trace_lock, flags);
}

void dc9x00_trace_worker(struct drm_atomic_commit *state,
			 enum dc9x00_trace_phase phase, int status, u32 flags)
{
	struct drm_crtc_state *cstate;
	struct drm_crtc *crtc;
	unsigned int i;
	u64 now;

	if (state->dev->driver != &dc9x00_drm_driver)
		return;
	now = ktime_get_ns();
	for_each_new_crtc_in_state(state, crtc, cstate, i)
		dc9x00_trace_emit(state->dev, cstate->event, phase, crtc->base.id, now,
				  status, 0, flags, 0, 0, 0);
}

void dc9x00_trace_fence(struct drm_atomic_commit *state, struct drm_crtc *crtc,
			u32 plane, struct dma_fence *fence,
			enum dc9x00_trace_phase phase, int status, bool pre_swap)
{
	struct drm_crtc_state *cstate;
	u64 now, signal = 0;
	u32 flags = pre_swap ? BIT(2) : 0;
	u64 context = 0, seqno = 0;

	if (!crtc || state->dev->driver != &dc9x00_drm_driver)
		return;
	cstate = drm_atomic_get_new_crtc_state(state, crtc);
	now = ktime_get_ns();
	if (fence) {
		context = fence->context;
		seqno = fence->seqno;
		/* Observe the flag. dma_fence_is_signaled() can poll the driver
		 * and complete a fence, so do not use it as an instrumentation hook.
		 */
		if (test_bit(DMA_FENCE_FLAG_SIGNALED_BIT, &fence->flags)) {
			flags |= BIT(0);
			if (READ_ONCE(fence->error))
				flags |= BIT(3);
			if (phase == DC9X00_TRACE_FENCE_OUT &&
			    test_bit(DMA_FENCE_FLAG_TIMESTAMP_BIT, &fence->flags)) {
				flags |= BIT(1);
				signal = ktime_to_ns(dma_fence_timestamp(fence));
			}
		}
	}
	dc9x00_trace_emit(state->dev, cstate ? cstate->event : NULL, phase,
			  crtc->base.id, now, status, plane, flags, context, seqno, signal);
}

void dc9x00_trace_prepare(struct drm_atomic_commit *state, bool nonblock)
{
	struct drm_plane_state *pstate;
	struct drm_plane *plane;
	unsigned int i;

	if (state->dev->driver != &dc9x00_drm_driver)
		return;
	dc9x00_trace_worker(state, DC9X00_TRACE_PREPARED, 0, nonblock);
	for_each_new_plane_in_state(state, plane, pstate, i) {
		struct dma_fence *fence = pstate->fence;

		dc9x00_trace_fence(state, pstate->crtc, plane->base.id, fence,
				  fence ? DC9X00_TRACE_SELECTED : DC9X00_TRACE_SELECTED_NONE, 0, false);
	}
}

static void dc9x00_trace_stop_locked(void)
{
	unsigned long flags;

	if (!frame_trace_active)
		return;
	spin_lock_irqsave(&frame_trace_lock, flags);
	frame_trace_active = false;
	frame_trace_stop = ktime_get_ns();
	spin_unlock_irqrestore(&frame_trace_lock, flags);
	static_branch_disable(&dc9x00_frame_trace_key);
}

static ssize_t dc9x00_trace_control_write(struct file *file,
					  const char __user *data,
					  size_t count, loff_t *offset)
{
	char cmd[16];
	unsigned long flags;
	int ret = 0;

	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, data, count))
		return -EFAULT;
	cmd[count] = 0;
	
	mutex_lock(&frame_trace_control_lock);
	if (!strcmp(strim(cmd), "start")) {
		if (frame_trace_active) {
			ret = -EBUSY;
			goto out;
		}
		if (!frame_trace_rows) {
			frame_trace_rows = kvcalloc(DC9X00_TRACE_CAPACITY,
						    sizeof(*frame_trace_rows), GFP_KERNEL);
			if (!frame_trace_rows) {
				ret = -ENOMEM;
				goto out;
			}
		}
		get_random_bytes(&frame_trace_salt, sizeof(frame_trace_salt));
		spin_lock_irqsave(&frame_trace_lock, flags);
		frame_trace_count = 0;
		frame_trace_dropped = 0;
		frame_trace_start = ktime_get_ns();
		frame_trace_stop = 0;
		frame_trace_active = true;
		spin_unlock_irqrestore(&frame_trace_lock, flags);
		static_branch_enable(&dc9x00_frame_trace_key);
	} else if (!strcmp(strim(cmd), "stop")) {
		dc9x00_trace_stop_locked();
	} else {
		ret = -EINVAL;
	}
out:
	mutex_unlock(&frame_trace_control_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations dc9x00_trace_control_fops = {
	.owner = THIS_MODULE,
	.write = dc9x00_trace_control_write,
};

static int dc9x00_trace_snapshot_open(struct inode *inode, struct file *file)
{
	struct dc9x00_trace_dump *dump;
	int ret = 0;

	mutex_lock(&frame_trace_control_lock);
	if (frame_trace_active) {
		ret = -EBUSY;
		goto out;
	}
	dump = kvmalloc(struct_size(dump, rows, frame_trace_count), GFP_KERNEL);
	if (!dump) {
		ret = -ENOMEM;
		goto out;
	}
	dump->version = 1;
	dump->record_size = sizeof(*dump->rows);
	dump->count = frame_trace_count;
	dump->capacity = DC9X00_TRACE_CAPACITY;
	dump->dropped = frame_trace_dropped;
	dump->start_ns = frame_trace_start;
	dump->stop_ns = frame_trace_stop;
	if (dump->count)
		memcpy(dump->rows, frame_trace_rows, flex_array_size(dump, rows, dump->count));
	file->private_data = dump;
out:
	mutex_unlock(&frame_trace_control_lock);
	return ret;
}

static ssize_t dc9x00_trace_snapshot_read(struct file *file, char __user *data,
					  size_t count, loff_t *offset)
{
	struct dc9x00_trace_dump *dump = file->private_data;

	return simple_read_from_buffer(data, count, offset, dump,
				       struct_size(dump, rows, dump->count));
}

static int dc9x00_trace_snapshot_release(struct inode *inode, struct file *file)
{
	kvfree(file->private_data);
	return 0;
}

static const struct file_operations dc9x00_trace_snapshot_fops = {
	.owner = THIS_MODULE,
	.open = dc9x00_trace_snapshot_open,
	.read = dc9x00_trace_snapshot_read,
	.release = dc9x00_trace_snapshot_release,
	.llseek = default_llseek,
};
