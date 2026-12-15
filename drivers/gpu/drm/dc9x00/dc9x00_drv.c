// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room DRM/KMS driver for VeriSilicon DC9x00 on Tensor G5 Laguna.
 */

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_of.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <linux/dma-fence.h>
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#include "dc9x00_internal.h"
#include "dc9x00_regs.h"
#include "dc9x00_frame_trace.h"
#include "frame-trace.inc"

static int te_sel;
module_param(te_sel, int, 0644);
MODULE_PARM_DESC(te_sel, "DC9x00 OUTPUT0_TE_SEL value (default: 0 matching stock vs_drm)");

/* TEST ONLY, see dc9x00_first_modes[]. Read when an output is enabled. */
static unsigned int first_start_mode;

static int cmd_opt;
module_param(cmd_opt, int, 0644);
MODULE_PARM_DESC(cmd_opt, "DC9x00 OUTPUT0_CMD_OPT value (default: 0 trigger mode)");

#define DC9X00_MAX_PIPES	2
#define DC9X00_RECOVERY_LIMIT	2

struct dc9x00_drm;

struct dc9x00_refresh_counts {
	u64 live_to_60;
	u64 live_to_120;
	u64 full_to_60;
	u64 full_to_120;
};

/* Read bandwidth in decimal MB/s. */
struct dc9x00_bw {
	u32 avg;
	u32 peak;
	u32 rt;
};

struct dc9x00_pipe {
	struct dc9x00_drm *priv;
	u8 id;
	struct drm_plane primary;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector *connector;
	struct drm_bridge *bridge;

	/* Published with the hardware trigger under priv->intr_lock. */
	struct drm_pending_vblank_event *pending_event;
	struct timer_list commit_watchdog;
	/* Keep the last pair of submitted scanout buffers until the next
	 * accepted flip, or a full reset if their latch timed out.
	 */
	struct drm_framebuffer *previous_fb, *submitted_fb;
	bool needs_reset;
	/* Consecutive automatic replays since a confirmed flip or fresh enable. */
	unsigned int recovery_attempts;
	atomic64_t irq_frm_start;
	atomic64_t irq_frm_done;
	atomic64_t irq_underrun;
	struct dc9x00_refresh_counts refresh_counts; /* protected by hw_lock */
	atomic64_t irq_te;
	atomic64_t last_te_ns;
	s64 previous_te_ns; /* Protected by intr_lock. */
	/* When the output was started without a frame, 0 after its first frame.
	 * Only this CRTC's commits use it.
	 */
	s64 armed_ns;
	/* TEST ONLY: how this enable hands over its first frame. */
	u8 first_mode;
	bool first_pending;
	s64 te_fall_ns;		/* Protected by intr_lock. */
	s64 te_ref_ns;		/* A rising edge to predict TE from, or 0. */
	s64 programmed_ns;
	atomic64_t watchdog_fires;
	atomic64_t watchdog_latched_starts;
	atomic64_t failed_flip_events;
	atomic64_t first_frame_misses;
	/* Requirements of the current mode, valid while active. */
	struct dc9x00_bw bw;
	unsigned long core_min_hz;
	/* Started by a commit that has not triggered it yet (hw_lock). */
	bool boost;
	bool active;
	bool frame_pending;
	bool underrun_enabled;
};

/**
 * struct dc9x00_variant - integration parameters of one DC9x00 variant
 * @customer: value of the customer ID register
 * @bw_peak_pct: margin of the peak read bandwidth over the frame rate
 * @bw_rt_pct: margin of the real-time read bandwidth over the frame rate
 * @bw_rt_min_mbps: lowest real-time read bandwidth an output votes
 * @fe_qos_threshold_mbps: real-time bandwidth above which the fetch
 *	engines raise their QoS level, 0 if they never do
 * @sys_counter_pct: share of a line period the command mode system
 *	counter covers
 * @sys_delay_us: command mode system delay
 */
struct dc9x00_variant {
	u32 customer;
	u8 bw_peak_pct;
	u8 bw_rt_pct;
	u16 bw_rt_min_mbps;
	u16 fe_qos_threshold_mbps;
	u8 sys_counter_pct;
	u16 sys_delay_us;
};

#define DC9X00_LAGUNA_CHIP_ID		0x9400
#define DC9X00_LAGUNA_PRODUCT_ID	0x02094000

/* The revision does not select the integration parameters. */
static const struct dc9x00_variant dc9x00_variants[] = {
	{
		.customer = 0x316,
		.fe_qos_threshold_mbps = 5401,
		.sys_counter_pct = 90,
		.sys_delay_us = 200,
	}, {
		.customer = 0x32a,
		.bw_peak_pct = 22,
		.fe_qos_threshold_mbps = 5401,
		.sys_counter_pct = 90,
		.sys_delay_us = 200,
	}, {
		.customer = 0x20000005,
		.bw_peak_pct = 22,
		.bw_rt_pct = 15,
		.bw_rt_min_mbps = 4263,
		.sys_counter_pct = 80,
		.sys_delay_us = 0,
	},
};

struct dc9x00_drm {
	struct drm_device drm;
	struct device *dev;
	void __iomem *base;
	void __iomem *gpcsr;
	struct dev_pm_domain_list *pd_list;
	/* NULL if the controller is not a known variant. */
	const struct dc9x00_variant *variant;
	struct dc9x00_pipe pipes[DC9X00_MAX_PIPES];
	unsigned int num_pipes;
	struct dentry *debug_dir;

	/* Serializes pipeline enable/disable and HW reset across pipes */
	struct mutex hw_lock;
	struct work_struct recovery_work;
	/* Bandwidth and core clock votes, protected by hw_lock */
	struct icc_path *icc_read;
	struct icc_path *icc_read_rt;
	struct clk *core_clk;
	struct dc9x00_bw bw_voted;
	/* bw_voted matches the provider only after a fully successful vote. */
	bool bw_valid;
	/* The device tree describes the interconnects and clocks to vote on. */
	bool votes;
	struct device *fabrt_dev;
	struct dev_pm_qos_request fabrt_req;
	bool fabrt_boosted;
	/* Protects BE_INTR_ENABLE, POST_PROCESS_OUT, CLK_ISO, and pipe flags */
	spinlock_t intr_lock;
	u32 active_mask;
};

/* While an output starts, the real-time fabric and the core run boosted. */
#define DC9X00_BOOST_FABRT_KHZ		533000
#define DC9X00_BOOST_CORE_HZ		(666 * HZ_PER_MHZ)

/*
 * Without per-plane bandwidth hints an output needs its frame at 120 Hz in
 * 32 bits per pixel, plus margins for the peak and the real-time share.
 * The core clock must cover the pixel rate at 60 Hz with 15% headroom
 * and the peak read bandwidth.
 */
static void dc9x00_pipe_requirements(struct dc9x00_pipe *pipe,
				     const struct drm_display_mode *mode)
{
	const struct dc9x00_variant *v = pipe->priv->variant;
	u64 pixels = (u64)mode->hdisplay * mode->vdisplay;
	u32 frame, margin;

	frame = DIV_ROUND_UP_ULL(pixels * 120 * 4, 1000000);
	margin = frame * 110 / 100;

	pipe->bw.avg = frame;
	pipe->bw.peak = margin * (100 + v->bw_peak_pct) / 100;
	pipe->bw.rt = max_t(u32, v->bw_rt_min_mbps,
			    margin * (100 + v->bw_rt_pct) / 100);
	pipe->core_min_hz = max_t(u64, div_u64(pixels * 60 * 115, 100),
				  (u64)(100 * pipe->bw.peak / 2240) * HZ_PER_MHZ);
}

static int dc9x00_vote_bw(struct dc9x00_drm *priv, const struct dc9x00_bw *bw)
{
	int ret;

	if (!priv->bw_valid || bw->avg != priv->bw_voted.avg ||
	    bw->peak != priv->bw_voted.peak) {
		ret = icc_set_bw(priv->icc_read, MBps_to_icc(bw->avg),
				 MBps_to_icc(bw->peak));
		if (ret)
			return ret;
		priv->bw_voted.avg = bw->avg;
		priv->bw_voted.peak = bw->peak;
	}

	if (!priv->bw_valid || bw->rt != priv->bw_voted.rt) {
		ret = icc_set_bw(priv->icc_read_rt, 0, MBps_to_icc(bw->rt));
		if (ret)
			return ret;
		priv->bw_voted.rt = bw->rt;
	}

	return 0;
}

/*
 * Above a variant-specific real-time bandwidth the fetch engines raise
 * their QoS level. The registers lose their value when the controller
 * powers down and are only written while an output keeps it powered.
 */
static void dc9x00_set_fe_qos(struct dc9x00_drm *priv, u32 val)
{
	unsigned int i;

	if (!READ_ONCE(priv->active_mask))
		return;
	for (i = 0; i < priv->num_pipes; i++)
		writel(val, priv->base + DC9X00_FE_QOS(i));
}

/*
 * Vote the summed bandwidth and the highest core clock of the active
 * outputs. Every share that grows is raised first; shares only shrink
 * once all raises have succeeded.
 */
static void dc9x00_update_votes(struct dc9x00_drm *priv)
{
	const struct dc9x00_variant *v = priv->variant;
	struct dc9x00_bw want = { }, step;
	unsigned long core_hz = 0;
	bool fe_raised, boost = false;
	unsigned int i;
	int ret;

	lockdep_assert_held(&priv->hw_lock);
	if (!v || !priv->votes)
		return;

	for (i = 0; i < priv->num_pipes; i++) {
		const struct dc9x00_pipe *pipe = &priv->pipes[i];

		if (!READ_ONCE(pipe->active))
			continue;
		want.avg += pipe->bw.avg;
		want.peak += pipe->bw.peak;
		want.rt += pipe->bw.rt;
		core_hz = max(core_hz, pipe->core_min_hz);
		boost |= pipe->boost;
	}

	if (boost != priv->fabrt_boosted) {
		ret = dev_pm_qos_update_request(&priv->fabrt_req,
						boost ? DC9X00_BOOST_FABRT_KHZ :
							PM_QOS_MIN_FREQUENCY_DEFAULT_VALUE);
		if (ret < 0)
			dev_warn_ratelimited(priv->dev,
					     "fabric boost vote failed: %d\n", ret);
		else
			priv->fabrt_boosted = boost;
	}

	fe_raised = v->fe_qos_threshold_mbps && want.rt > v->fe_qos_threshold_mbps;
	if (fe_raised)
		dc9x00_set_fe_qos(priv, DC9X00_FE_QOS_RAISED);

	step.avg = max(want.avg, priv->bw_voted.avg);
	step.peak = max(want.peak, priv->bw_voted.peak);
	step.rt = max(want.rt, priv->bw_voted.rt);

	ret = dc9x00_vote_bw(priv, &step);
	if (!ret)
		ret = dc9x00_vote_bw(priv, &want);
	/* After a failure, apply both paths again on the next update. */
	priv->bw_valid = !ret;
	if (ret)
		dev_warn_ratelimited(priv->dev, "bandwidth vote failed: %d\n", ret);
	else if (v->fe_qos_threshold_mbps && !fe_raised)
		dc9x00_set_fe_qos(priv, 0);

	if (boost)
		core_hz = max(core_hz, DC9X00_BOOST_CORE_HZ);
	/* The clock framework does not report a failed rate change. */
	clk_set_rate(priv->core_clk, core_hz);
	if (clk_get_rate(priv->core_clk) < core_hz)
		dev_warn_ratelimited(priv->dev, "core clock below %lu Hz\n",
				     core_hz);
}

static inline struct dc9x00_drm *to_dc9x00(struct drm_device *drm)
{
	return container_of(drm, struct dc9x00_drm, drm);
}

static inline struct dc9x00_pipe *pipe_from_plane(struct drm_plane *plane)
{
	return container_of(plane, struct dc9x00_pipe, primary);
}

static inline struct dc9x00_pipe *pipe_from_crtc(struct drm_crtc *crtc)
{
	return container_of(crtc, struct dc9x00_pipe, crtc);
}

static void dc9x00_set_underrun_irq_locked(struct dc9x00_pipe *pipe, bool enable)
{
	struct dc9x00_drm *priv = pipe->priv;
	u32 bit = DC9X00_BE_OUTPATH_UNDERRUN(pipe->id);
	u32 intr_en;

	lockdep_assert_held(&priv->intr_lock);
	if (!pipe->active) {
		pipe->underrun_enabled = false;
		return;
	}

	writel(bit, priv->base + DC9X00_BE_INTR_STATUS);
	writel(bit, priv->base + DC9X00_BE_INTR_OVERFLOW);

	intr_en = readl(priv->base + DC9X00_BE_INTR_ENABLE);
	if (enable)
		intr_en |= bit;
	else
		intr_en &= ~bit;
	writel(intr_en, priv->base + DC9X00_BE_INTR_ENABLE);
	pipe->underrun_enabled = enable;
}

static void dc9x00_complete_pending_event_locked(struct dc9x00_pipe *pipe, int error)
{
	struct dc9x00_drm *priv = pipe->priv;
	struct drm_pending_vblank_event *ev;

	lockdep_assert_held(&priv->intr_lock);
	ev = pipe->pending_event;
	pipe->pending_event = NULL;
	if (ev) {
		spin_lock(&priv->drm.event_lock);
		if (error) {
			/* DRM sends the page-flip event even on error. With no
			 * out-fence, userspace sees an ordinary vblank sequence.
			 */
			if (ev->base.file_priv)
				atomic64_inc(&pipe->failed_flip_events);
			if (ev->base.fence)
				dma_fence_set_error(ev->base.fence, error);
		}
		if (dc9x00_frame_trace_enabled())
			dc9x00_trace_emit(&priv->drm, ev, DC9X00_TRACE_COMPLETE,
					  pipe->crtc.base.id, ktime_get_ns(), error,
					  0, !!ev->base.file_priv, 0, 0, pipe->id);
		drm_crtc_send_vblank_event(&pipe->crtc, ev);
		spin_unlock(&priv->drm.event_lock);
	}
}

static void dc9x00_handle_pipe_irq(struct dc9x00_pipe *pipe, u32 st0)
{
	u32 underrun = DC9X00_BE_OUTPATH_UNDERRUN(pipe->id);
	u32 frm_start = DC9X00_BE_OUTPATH_FRM_START(pipe->id);
	u32 frm_done = DC9X00_BE_OUTPATH_FRM_DONE(pipe->id);
	u32 te_rising = DC9X00_BE_OUTPATH_TE_RISING(pipe->id);

	if (!READ_ONCE(pipe->active))
		return;

	if ((st0 & underrun) &&
	    READ_ONCE(pipe->underrun_enabled) &&
	    READ_ONCE(pipe->frame_pending)) {
		atomic64_inc(&pipe->irq_underrun);
		/* Report at most one underrun IRQ per frame; FRM_START re-arms. */
		dc9x00_set_underrun_irq_locked(pipe, false);
		dev_warn_ratelimited(pipe->priv->dev,
				     "DC9x00 Outpath%u underrun (st0=%#x)\n",
				     pipe->id, st0);
	}

	if (st0 & frm_done) {
		atomic64_inc(&pipe->irq_frm_done);
		dc9x00_set_underrun_irq_locked(pipe, false);
		WRITE_ONCE(pipe->frame_pending, false);
	}

	if (st0 & te_rising) {
		bool tracing = dc9x00_frame_trace_enabled();
		u64 before = tracing ? drm_crtc_vblank_count(&pipe->crtc) : 0;

		atomic64_inc(&pipe->irq_te);
		drm_crtc_handle_vblank(&pipe->crtc);
		if (tracing)
			dc9x00_trace_emit(&pipe->priv->drm, NULL, DC9X00_TRACE_TE,
					  pipe->crtc.base.id, atomic64_read(&pipe->last_te_ns),
					  0, st0, 0, before,
					  drm_crtc_vblank_count(&pipe->crtc), pipe->id);
	}

	/* TE supplies the vblank clock. In command mode the flip latches
	 * when the DPU starts transferring the programmed frame.
	 */
	if (st0 & frm_start) {
		atomic64_inc(&pipe->irq_frm_start);
		if (!(st0 & frm_done)) {
			WRITE_ONCE(pipe->frame_pending, true);
			dc9x00_set_underrun_irq_locked(pipe, true);
		}
		timer_delete(&pipe->commit_watchdog);
		if (pipe->pending_event)
			pipe->recovery_attempts = 0;
		dc9x00_complete_pending_event_locked(pipe, 0);
	}
}

static void dc9x00_request_recovery_locked(struct dc9x00_pipe *pipe)
{
	lockdep_assert_held(&pipe->priv->intr_lock);
	if (pipe->recovery_attempts < DC9X00_RECOVERY_LIMIT)
		queue_work(system_long_wq, &pipe->priv->recovery_work);
}

static void dc9x00_commit_watchdog_fn(struct timer_list *t)
{
	struct dc9x00_pipe *pipe = timer_container_of(pipe, t, commit_watchdog);
	struct dc9x00_drm *priv = pipe->priv;
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&priv->intr_lock, flags);
	if (!pipe->pending_event)
		goto unlock;

	/* The frame may have latched before its IRQ was serviced. Consume
	 * just this pipe's frame status. Leave TE to the vblank IRQ path.
	 */
	if (pipe->active) {
		status = readl(priv->base + DC9X00_BE_INTR_STATUS);
		if (status & DC9X00_BE_OUTPATH_FRM_START(pipe->id)) {
			status &= DC9X00_BE_OUTPATH_FRM_START(pipe->id) |
				  DC9X00_BE_OUTPATH_FRM_DONE(pipe->id);
			writel(status, priv->base + DC9X00_BE_INTR_STATUS);
			readl(priv->base + DC9X00_BE_INTR_STATUS);
			atomic64_inc(&pipe->watchdog_latched_starts);
			if (dc9x00_frame_trace_enabled())
				dc9x00_trace_emit(&priv->drm, pipe->pending_event,
						  DC9X00_TRACE_REPLAY_START, pipe->crtc.base.id,
						  ktime_get_ns(), 0, status, 0, 0, 0, pipe->id);
			dc9x00_handle_pipe_irq(pipe, status);
			goto unlock;
		}
	}

	dc9x00_set_underrun_irq_locked(pipe, false);
	WRITE_ONCE(pipe->frame_pending, false);

	atomic64_inc(&pipe->watchdog_fires);
	if (pipe->active) {
		u32 coord = readl(priv->base +
				  DC9X00_SH_OUTPUT_CURRENT_COORD(pipe->id));

		dev_warn_ratelimited(priv->dev,
				     "DC9x00 pipe%u watchdog (id=%#x fe0=%#x be0=%#x be1=%#x coord=%#x req=%#x rev=%#x te=%lld)\n",
				     pipe->id,
				     readl(priv->base + DC9X00_CHIP_ID),
				     readl(priv->base + DC9X00_FE0_INTR_STATUS),
				     readl(priv->base + DC9X00_BE_INTR_STATUS),
				     readl(priv->base + DC9X00_BE_INTR_STATUS1),
				     coord,
				     readl(priv->base + DC9X00_BE_DEBUG_REQ_BURST_CNT),
				     readl(priv->base + DC9X00_BE_DEBUG_REV_BURST_CNT),
				     atomic64_read(&pipe->irq_te));
	}
	WRITE_ONCE(pipe->needs_reset, true);
	dc9x00_request_recovery_locked(pipe);
	dc9x00_complete_pending_event_locked(pipe, -ETIMEDOUT);
unlock:
	spin_unlock_irqrestore(&priv->intr_lock, flags);
}

static irqreturn_t dc9x00_be_irq(int irq, void *data)
{
	struct dc9x00_drm *priv = data;
	unsigned int i;
	unsigned long flags;
	u32 st0, ov0, st1, ov1;

	/* All eight interrupt lines share these W1C registers. Claim a
	 * snapshot once, even when two lines reach different CPUs together.
	 */
	spin_lock_irqsave(&priv->intr_lock, flags);
	if (!priv->active_mask) {
		spin_unlock_irqrestore(&priv->intr_lock, flags);
		return IRQ_NONE;
	}

	st0 = readl(priv->base + DC9X00_BE_INTR_STATUS);
	if (st0)
		writel(st0, priv->base + DC9X00_BE_INTR_STATUS);

	ov0 = readl(priv->base + DC9X00_BE_INTR_OVERFLOW);
	if (ov0)
		writel(ov0, priv->base + DC9X00_BE_INTR_OVERFLOW);

	st1 = readl(priv->base + DC9X00_BE_INTR_STATUS1);
	if (st1)
		writel(st1, priv->base + DC9X00_BE_INTR_STATUS1);

	ov1 = readl(priv->base + DC9X00_BE_INTR_OVERFLOW1);
	if (ov1)
		writel(ov1, priv->base + DC9X00_BE_INTR_OVERFLOW1);

	if (st0 || ov0 || st1 || ov1) {
		s64 now = ktime_get_ns();

		readl(priv->base + DC9X00_BE_INTR_STATUS);
		for (i = 0; i < priv->num_pipes; i++) {
			struct dc9x00_pipe *pipe = &priv->pipes[i];

			if (dc9x00_frame_trace_enabled() && READ_ONCE(pipe->active)) {
				if (st0 & DC9X00_BE_OUTPATH_FRM_START(i))
					dc9x00_trace_emit(&priv->drm, pipe->pending_event,
							  DC9X00_TRACE_FRM_START, pipe->crtc.base.id,
							  now, 0, st0, 0, 0, ov0, pipe->id);
			}
			if (st0 & DC9X00_BE_OUTPATH_TE_FALLING(i)) {
				pipe->te_fall_ns = now;
				if (dc9x00_frame_trace_enabled())
					dc9x00_trace_emit(&priv->drm, NULL, DC9X00_TRACE_TE_FALL,
							  pipe->crtc.base.id, now, 0, st0, 0,
							  0, 0, pipe->id);
				wake_up_all(drm_crtc_vblank_waitqueue(&pipe->crtc));
			}
			if (!(st0 & DC9X00_BE_OUTPATH_TE_RISING(i)))
				continue;
			pipe->previous_te_ns = atomic64_read(&pipe->last_te_ns);
			atomic64_set(&pipe->last_te_ns, now);
		}
	}
	if (st0) {
		for (i = 0; i < priv->num_pipes; i++)
			dc9x00_handle_pipe_irq(&priv->pipes[i], st0);
	}
	spin_unlock_irqrestore(&priv->intr_lock, flags);

	return st0 || ov0 || st1 || ov1 ? IRQ_HANDLED : IRQ_NONE;
}

/**
 * dc9x00_force_be_csr_read() - Flush BE CSR clock domain before clearing isolation.
 * @priv: DC9x00 device context.
 *
 * Performing 30 dummy reads of POST_PROCESS_OUT prior to clearing
 * CLOCK_DOMAIN_ISOLATION ensures the back-end CSR interface latches reliably.
 */
static void dc9x00_force_be_csr_read(struct dc9x00_drm *priv)
{
	unsigned int i;

	for (i = 0; i < 30; i++)
		readl(priv->base + DC9X00_POST_PROCESS_OUT);
}

static bool dc9x00_sw_reset(struct dc9x00_drm *priv)
{
	bool completed = true;
	u32 sts;

	writel(DC9X00_FE0_INTR_SW_RST_DONE, priv->base + DC9X00_FE0_INTR_STATUS);
	writel(DC9X00_FE0_INTR_SW_RST_DONE, priv->base + DC9X00_FE0_INTR_ENABLE);
	writel(DC9X00_FE0_SW_RESET_RESET, priv->base + DC9X00_FE0_SW_RESET);
	if (readl_poll_timeout(priv->base + DC9X00_FE0_INTR_STATUS, sts,
			       sts & DC9X00_FE0_INTR_SW_RST_DONE, 100, 20000)) {
		dev_warn(priv->dev, "FE0 SW reset poll timeout\n");
		completed = false;
	}
	writel(DC9X00_FE0_INTR_SW_RST_DONE, priv->base + DC9X00_FE0_INTR_STATUS);
	writel(0, priv->base + DC9X00_FE0_INTR_ENABLE);

	writel(DC9X00_BE_INTR1_SW_RST_DONE, priv->base + DC9X00_BE_INTR_STATUS1);
	writel(DC9X00_BE_INTR1_SW_RST_DONE, priv->base + DC9X00_BE_INTR_ENABLE1);
	writel(DC9X00_BE_SW_RESET_RESET, priv->base + DC9X00_BE_SW_RESET);
	if (readl_poll_timeout(priv->base + DC9X00_BE_INTR_STATUS1, sts,
			       sts & DC9X00_BE_INTR1_SW_RST_DONE, 100, 20000)) {
		dev_warn(priv->dev, "BE SW reset poll timeout\n");
		completed = false;
	}
	writel(DC9X00_BE_INTR1_SW_RST_DONE, priv->base + DC9X00_BE_INTR_STATUS1);
	writel(0, priv->base + DC9X00_BE_INTR_ENABLE1);

	return completed;
}

static void dc9x00_put_scanout_buffers(struct dc9x00_pipe *pipe)
{
	drm_framebuffer_assign(&pipe->previous_fb, NULL);
	drm_framebuffer_assign(&pipe->submitted_fb, NULL);
}

static void dc9x00_reset_outputs(struct dc9x00_drm *priv)
{
	bool reset_done;
	unsigned int i;

	lockdep_assert_held(&priv->hw_lock);
	reset_done = dc9x00_sw_reset(priv);

	dc9x00_force_be_csr_read(priv);
	writel(readl(priv->base + DC9X00_BE_INTR_STATUS),
	       priv->base + DC9X00_BE_INTR_STATUS);
	writel(readl(priv->base + DC9X00_BE_INTR_STATUS1),
	       priv->base + DC9X00_BE_INTR_STATUS1);
	writel(readl(priv->base + DC9X00_BE_INTR_OVERFLOW),
	       priv->base + DC9X00_BE_INTR_OVERFLOW);
	writel(0, priv->base + DC9X00_BE_INTR_ENABLE);
	/* All outputs are disabled here. Both fresh reset acknowledgements
	 * and the W1C drain delimit the next frame-start epoch.
	 */
	readl(priv->base + DC9X00_BE_INTR_STATUS);
	for (i = 0; i < priv->num_pipes; i++) {
		if (reset_done)
			dc9x00_put_scanout_buffers(&priv->pipes[i]);
		WRITE_ONCE(priv->pipes[i].needs_reset, !reset_done);
	}
}

/* devres detaches the DPU power domains before dropping the final pins,
 * including when removal follows a failed reset.
 */
static void dc9x00_release_scanout_buffers(void *data)
{
	struct dc9x00_drm *priv = data;
	unsigned int i;

	for (i = 0; i < priv->num_pipes; i++)
		dc9x00_put_scanout_buffers(&priv->pipes[i]);
}

/* Both CRTCs share the FE/BE reset. Replay the current active outputs as
 * one blocking modeset, including commits swapped before the timeout.
 */
static int dc9x00_replay_active_outputs(struct dc9x00_drm *priv,
				       struct drm_modeset_acquire_ctx *ctx)
{
	struct drm_atomic_commit *state;
	bool requested = false;
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	spin_lock_irqsave(&priv->intr_lock, flags);
	for (i = 0; i < priv->num_pipes; i++) {
		struct dc9x00_pipe *pipe = &priv->pipes[i];

		if (pipe->crtc.state->active && pipe->needs_reset &&
		    pipe->recovery_attempts < DC9X00_RECOVERY_LIMIT) {
			pipe->recovery_attempts++;
			requested = true;
		}
	}
	spin_unlock_irqrestore(&priv->intr_lock, flags);
	if (!requested)
		return 0;

	state = drm_atomic_commit_alloc(&priv->drm);
	if (!state)
		return -ENOMEM;
	state->acquire_ctx = ctx;
	for (i = 0; i < priv->num_pipes; i++) {
		struct drm_crtc *crtc = &priv->pipes[i].crtc;
		struct drm_crtc_state *cstate;

		if (!crtc->state->active)
			continue;
		cstate = drm_atomic_get_crtc_state(state, crtc);
		if (IS_ERR(cstate)) {
			ret = PTR_ERR(cstate);
			goto out;
		}
		cstate->connectors_changed = true;
	}
	ret = drm_atomic_commit(state);
out:
	drm_atomic_commit_put(state);
	return ret;
}

static void dc9x00_recover_outputs(struct work_struct *work)
{
	struct dc9x00_drm *priv = container_of(work, struct dc9x00_drm, recovery_work);
	struct drm_device *dev = &priv->drm;
	struct drm_modeset_acquire_ctx ctx;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, 0, ret);
	ret = dc9x00_replay_active_outputs(priv, &ctx);
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);
	if (ret)
		drm_err(&priv->drm, "Frame timeout recovery failed: %d\n", ret);
}

static int dc9x00_plane_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(new_plane_state->state, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	return drm_atomic_helper_check_plane_state(new_plane_state, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, true);
}

static void dc9x00_plane_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct dc9x00_pipe *pipe = pipe_from_plane(plane);
	struct dc9x00_drm *priv = pipe->priv;
	struct drm_plane_state *pstate = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = pstate->fb;
	struct drm_gem_dma_object *dma_obj;
	dma_addr_t paddr;
	u8 id = pipe->id;
	u32 fmt, cfg, w, h, roi_orig;

	if (READ_ONCE(pipe->needs_reset))
		return;

	if (!pipe->active || !fb || !pstate->visible) {
		if (pipe->active) {
			writel(0, priv->base + DC9X00_SH_LAYER_CONFIG(id));
			writel(DC9X00_LAYER0_REG_SWITCH, priv->base + DC9X00_LAYER_CONFIG(id));
		}
		return;
	}

	dma_obj = drm_fb_dma_get_gem_obj(fb, 0);
	paddr = dma_obj->dma_addr + fb->offsets[0] +
		(dma_addr_t)(pstate->src.y1 >> 16) * fb->pitches[0] +
		(dma_addr_t)(pstate->src.x1 >> 16) * fb->format->cpp[0];
	w = drm_rect_width(&pstate->dst);
	h = drm_rect_height(&pstate->dst);
	roi_orig = (pstate->dst.x1 & 0xffff) | ((pstate->dst.y1 & 0xffff) << 16);

	switch (fb->format->format) {
	case DRM_FORMAT_ARGB8888:
		fmt = DC9X00_LAYER_CFG_FMT_A8R8G8B8;
		break;
	case DRM_FORMAT_XRGB8888:
	default:
		fmt = DC9X00_LAYER_CFG_FMT_X8R8G8B8;
		break;
	}

	writel(id, priv->base + DC9X00_LAYER_OUTPUT_PATH_ID(id));
	writel(0, priv->base + DC9X00_SH_LAYER_BLEND_STACK_ID(id));
	writel(0, priv->base + DC9X00_SH_LAYER_ALPHA_BLEND_CFG(id));

	writel(lower_32_bits(paddr), priv->base + DC9X00_SH_LAYER_ADDR(id));
	writel(upper_32_bits(paddr) & DC9X00_SH_LAYER0_HIGH_ADDR_MASK,
	       priv->base + DC9X00_SH_LAYER_HIGH_ADDR(id));
	writel(fb->pitches[0], priv->base + DC9X00_SH_LAYER_STRIDE(id));
	writel((w & 0xffff) | ((h & 0xffff) << 16), priv->base + DC9X00_SH_LAYER_SIZE(id));
	writel(DC9X00_LAYER_DMA_MODE_NORMAL, priv->base + DC9X00_SH_LAYER_DMA_MODE(id));
	writel(roi_orig, priv->base + DC9X00_SH_LAYER_OUT_ROI_ORIGIN(id));
	writel((w & 0xffff) | ((h & 0xffff) << 16), priv->base + DC9X00_SH_LAYER_OUT_ROI_SIZE(id));

	cfg = DC9X00_LAYER_CFG_ENABLE |
	      DC9X00_LAYER_CFG_BYPASS_HDR |
	      FIELD_PREP(DC9X00_LAYER_CFG_SWIZZLE_MASK, DC9X00_LAYER_CFG_SWIZZLE_ARGB) |
	      FIELD_PREP(DC9X00_LAYER_CFG_TILE_MASK, DC9X00_LAYER_CFG_TILE_LINEAR) |
	      FIELD_PREP(DC9X00_LAYER_CFG_FORMAT_MASK, fmt);
	writel(cfg, priv->base + DC9X00_SH_LAYER_CONFIG(id));
}

static void dc9x00_plane_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct dc9x00_pipe *pipe = pipe_from_plane(plane);
	struct dc9x00_drm *priv = pipe->priv;
	u8 id = pipe->id;

	if (!pipe->active || READ_ONCE(pipe->needs_reset))
		return;

	writel(0, priv->base + DC9X00_SH_LAYER_CONFIG(id));
	writel(DC9X00_LAYER0_REG_SWITCH, priv->base + DC9X00_LAYER_CONFIG(id));
}

static const struct drm_plane_helper_funcs dc9x00_plane_helper_funcs = {
	.atomic_check = dc9x00_plane_atomic_check,
	.atomic_update = dc9x00_plane_atomic_update,
	.atomic_disable = dc9x00_plane_atomic_disable,
};

static const struct drm_plane_funcs dc9x00_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static void dc9x00_program_te_counters(struct dc9x00_pipe *pipe,
				       const struct drm_display_mode *mode)
{
	struct dc9x00_drm *priv = pipe->priv;
	u32 te_fps, te_usec, sys_us, active_us, line_cycles, sys_cycles;
	u32 sys_pct = priv->variant ? priv->variant->sys_counter_pct : 90;
	u32 sys_delay_us = priv->variant ? priv->variant->sys_delay_us : 200;
	u32 h = mode->vdisplay;
	u8 id = pipe->id;

	laguna_panel_get_te_info(mode, &te_fps, &te_usec);
	sys_us = USEC_PER_SEC / max_t(u32, 1, te_fps);
	active_us = sys_us > te_usec ? sys_us - te_usec : sys_us;
	line_cycles = mult_frac(active_us, 100 * 99, 100 * max_t(u32, 1, h));
	writel((line_cycles & 0xffff) | ((h & 0xffff) << 16),
	       priv->base + DC9X00_SH_OUTPUT_SCANOUT_COUNTER(id));
	writel(0, priv->base + DC9X00_OUTPUT_SCANOUT_DELAY_COUNTER(id));

	sys_cycles = mult_frac(sys_us, 100 * sys_pct, 100 * max_t(u32, 1, h));
	writel((sys_cycles & 0xffff) | ((h & 0xffff) << 16),
	       priv->base + DC9X00_SH_OUTPUT_SYSTEM_COUNTER(id));
	writel(sys_delay_us * 100, priv->base + DC9X00_OUTPUT_SYS_DELAY_COUNTER(id));
}

/* Both before panel prepare and after a BE reset, release isolation
 * before accessing the output clock CSR. The readbacks flush posted writes.
 */
static void dc9x00_enable_output_clock(struct dc9x00_drm *priv, u8 id)
{
	u32 iso;

	lockdep_assert_held(&priv->hw_lock);
	lockdep_assert_held(&priv->intr_lock);
	iso = readl(priv->base + DC9X00_CLOCK_DOMAIN_ISOLATION);
	writel(iso & ~DC9X00_CLK_DOMAIN_ISO_DSI(id),
	       priv->base + DC9X00_CLOCK_DOMAIN_ISOLATION);
	readl(priv->base + DC9X00_CLOCK_DOMAIN_ISOLATION);
	writel(1, priv->base + DC9X00_SH_OUTPUT_CLK_EN(id));
	readl(priv->base + DC9X00_SH_OUTPUT_CLK_EN(id));
}

/*
 * TEST ONLY: start the command engine without a frame, as modes r and s do.
 * SW_CONFIG hands it a frame. See dc9x00_first_modes[].
 */
static void dc9x00_arm_output(struct dc9x00_pipe *pipe)
{
	struct dc9x00_drm *priv = pipe->priv;
	unsigned long flags;
	u32 pending;

	spin_lock_irqsave(&priv->intr_lock, flags);
	writel(1, priv->base + DC9X00_OUTPUT_START(pipe->id));
	readl(priv->base + DC9X00_OUTPUT_START(pipe->id));
	/* Drop a TE edge that is already pending, but record it. */
	pending = readl(priv->base + DC9X00_BE_INTR_STATUS);
	writel(DC9X00_BE_OUTPATH_TE_RISING(pipe->id), priv->base + DC9X00_BE_INTR_STATUS);
	pipe->armed_ns = ktime_get_ns();
	if (dc9x00_frame_trace_enabled())
		dc9x00_trace_emit(&priv->drm, NULL, DC9X00_TRACE_OUTPUT_START,
				  pipe->crtc.base.id, pipe->armed_ns, 0, pending, 0, 0, 0,
				  pipe->id);
	spin_unlock_irqrestore(&priv->intr_lock, flags);
}

/* The part of a TE period, from its rising edge, that the first frame may use. */
struct dc9x00_te_window {
	s64 begin_ns;
	s64 end_ns;
	unsigned int period_us;
};

#define DC9X00_TE_LOW_BEGIN_MARGIN_US	500
#define DC9X00_TE_LOW_END_MARGIN_US	1000
#define DC9X00_FIRST_FRAME_TRIES	3

static struct dc9x00_te_window dc9x00_te_low_window(const struct drm_display_mode *mode)
{
	struct dc9x00_te_window win;
	u32 te_fps, te_usec;

	laguna_panel_get_te_info(mode, &te_fps, &te_usec);
	win.period_us = USEC_PER_SEC / max_t(u32, 1, te_fps);
	win.begin_ns = (s64)(te_usec + DC9X00_TE_LOW_BEGIN_MARGIN_US) * NSEC_PER_USEC;
	win.end_ns = ((s64)win.period_us - DC9X00_TE_LOW_END_MARGIN_US) * NSEC_PER_USEC;
	return win;
}

/*
 * A START while TE is high can raise a TE interrupt of its own within 25 us.
 * Accept one from a millisecond after START.
 */
static bool dc9x00_te_edge_valid(struct dc9x00_pipe *pipe, s64 edge)
{
	return edge >= pipe->armed_ns + NSEC_PER_MSEC;
}

/*
 * TEST ONLY: ways to hand over the first frame after an enable. "With" means
 * in one go under intr_lock. TE low is predicted from one edge.
 */
enum {
	DC9X00_FIRST_C,
	DC9X00_FIRST_P,
	DC9X00_FIRST_R,
	DC9X00_FIRST_F,
	DC9X00_FIRST_S,
};

static const char * const dc9x00_first_modes[] = {
	[DC9X00_FIRST_C] = "c",	/* START, then the frame, with it, at once */
	[DC9X00_FIRST_P] = "p",	/* look for TE without START; then as c, in TE low */
	[DC9X00_FIRST_R] = "r",	/* empty START, one edge, reset; then as c, in TE low */
	[DC9X00_FIRST_F] = "f",	/* the frame, then START, with it, at once */
	[DC9X00_FIRST_S] = "s",	/* REG_SWITCH, empty START; the frame in TE low */
};

static bool dc9x00_first_waits_for_low(const struct dc9x00_pipe *pipe)
{
	return pipe->first_mode == DC9X00_FIRST_P || pipe->first_mode == DC9X00_FIRST_R ||
	       pipe->first_mode == DC9X00_FIRST_S;
}

/* What dc9x00_lock_first_frame() saw; recorded with the first frame. */
#define DC9X00_FIRST_SAW_RISING		BIT(8)
#define DC9X00_FIRST_SAW_FALLING	BIT(9)
#define DC9X00_FIRST_LEARNED		BIT(10)

/* TEST ONLY: a frame handed over with START needs this time before the next TE. */
#define DC9X00_FIRST_END_MARGIN_US	3000

static bool dc9x00_in_te_low(struct dc9x00_pipe *pipe, const struct dc9x00_te_window *win, s64 *now)
{
	struct dc9x00_drm *priv = pipe->priv;
	s64 phase;
	u32 pending;

	lockdep_assert_held(&priv->intr_lock);
	/* The handler needs intr_lock: look for an edge it has not seen yet. */
	pending = readl(priv->base + DC9X00_BE_INTR_STATUS) &
		  DC9X00_BE_OUTPATH_TE_RISING(pipe->id);
	*now = ktime_get_ns();
	if (pending || !pipe->te_ref_ns || *now < pipe->te_ref_ns)
		return false;
	div64_s64_rem(*now - pipe->te_ref_ns, (s64)win->period_us * NSEC_PER_USEC, &phase);
	return phase >= win->begin_ns && phase < win->end_ns;
}

/*
 * TEST ONLY: take intr_lock for the first frame after an enable. Modes c and
 * f take it at once. The others wait for TE low and return -ETIMEDOUT
 * without an edge to predict it from, -EAGAIN when every slot was missed. The
 * frame is sent in each case, but such a wake belongs to no mode.
 */
static int dc9x00_lock_first_frame(struct dc9x00_pipe *pipe, struct dc9x00_te_window *win,
				   unsigned int *tries, u32 *info, unsigned long *flags)
	__acquires(&pipe->priv->intr_lock)
{
	struct dc9x00_drm *priv = pipe->priv;
	s64 period = (s64)win->period_us * NSEC_PER_USEC;
	s64 high = win->begin_ns - DC9X00_TE_LOW_BEGIN_MARGIN_US * NSEC_PER_USEC;
	s64 from = pipe->armed_ns ? pipe->armed_ns + NSEC_PER_MSEC : pipe->programmed_ns;
	bool falling = pipe->first_mode == DC9X00_FIRST_P;
	s64 phase, now;

	win->end_ns = period - DC9X00_FIRST_END_MARGIN_US * NSEC_PER_USEC;
	*info = pipe->first_mode;
	if (pipe->te_ref_ns)
		*info |= DC9X00_FIRST_LEARNED;
	if (pipe->first_mode == DC9X00_FIRST_P || pipe->first_mode == DC9X00_FIRST_S)
		wait_event_timeout(*drm_crtc_vblank_waitqueue(&pipe->crtc),
				   atomic64_read(&pipe->last_te_ns) >= from ||
				   (falling && READ_ONCE(pipe->te_fall_ns) >= from),
				   msecs_to_jiffies(40));

	for (*tries = 1; ; ++*tries) {
		spin_lock_irqsave(&priv->intr_lock, *flags);
		if (pipe->first_mode == DC9X00_FIRST_R && !(*info & DC9X00_FIRST_LEARNED))
			return -ETIMEDOUT;
		if (pipe->te_fall_ns >= from) {
			*info |= DC9X00_FIRST_SAW_FALLING;
			if (falling)
				pipe->te_ref_ns = pipe->te_fall_ns - high;
		}
		if (atomic64_read(&pipe->last_te_ns) >= from) {
			*info |= DC9X00_FIRST_SAW_RISING;
			pipe->te_ref_ns = atomic64_read(&pipe->last_te_ns);
		}
		if (!dc9x00_first_waits_for_low(pipe))
			return 0;
		if (!pipe->te_ref_ns)
			return -ETIMEDOUT;
		if (dc9x00_in_te_low(pipe, win, &now))
			return 0;
		if (pipe->needs_reset || *tries == DC9X00_FIRST_FRAME_TRIES + 1)
			return -EAGAIN;
		spin_unlock_irqrestore(&priv->intr_lock, *flags);

		div64_s64_rem(ktime_get_ns() - pipe->te_ref_ns, period, &phase);
		phase = win->begin_ns - phase;
		if (phase <= 0)
			phase += period;
		fsleep(div_s64(phase, NSEC_PER_USEC) + 1);
	}
}

/* TEST ONLY: everything an enable writes before the output may start. */
static void dc9x00_program_output(struct dc9x00_pipe *pipe,
				  const struct drm_display_mode *mode)
{
	struct dc9x00_drm *priv = pipe->priv;
	const struct drm_dsc_config *dsc_cfg;
	struct dc9x00_dsc_usage dsc_usage = {
		.enable = true,
		.video_mode = false,
		.slices_per_line = 2,
		.ss_num = 1,
		.split_panel_enable = true,
		.multiplex_mode_enable = true,
		.de_raster_enable = true,
	};
	u8 id = pipe->id;
	u32 w = mode->hdisplay;
	u32 h = mode->vdisplay;
	u32 hfp = mode->hsync_start - mode->hdisplay;
	u32 hsa = mode->hsync_end - mode->hsync_start;
	u32 hbp = mode->htotal - mode->hsync_end;
	u32 vfp = mode->vsync_start - mode->vdisplay;
	u32 vsa = mode->vsync_end - mode->vsync_start;
	u32 vbp = mode->vtotal - mode->vsync_end;
	u32 urgent;
	u32 intr_bits, intr_en;
	unsigned long flags;

	intr_bits = DC9X00_BE_OUTPATH_FRM_START(id) |
		    DC9X00_BE_OUTPATH_FRM_DONE(id) |
		    DC9X00_BE_OUTPATH_TE_FALLING(id) |
		    DC9X00_BE_OUTPATH_TE_RISING(id);

	spin_lock_irqsave(&priv->intr_lock, flags);
	dc9x00_enable_output_clock(priv, id);

	writel(intr_bits | DC9X00_BE_OUTPATH_UNDERRUN(id),
	       priv->base + DC9X00_BE_INTR_STATUS);
	writel(intr_bits | DC9X00_BE_OUTPATH_UNDERRUN(id),
	       priv->base + DC9X00_BE_INTR_OVERFLOW);

	pipe->underrun_enabled = false;
	pipe->frame_pending = false;
	intr_en = readl(priv->base + DC9X00_BE_INTR_ENABLE);
	intr_en = (intr_en & ~DC9X00_BE_OUTPATH_UNDERRUN(id)) | intr_bits;
	writel(intr_en, priv->base + DC9X00_BE_INTR_ENABLE);
	spin_unlock_irqrestore(&priv->intr_lock, flags);

	writel(DC9X00_SH_PANEL0_OUTPUT_PATH, priv->base + DC9X00_SH_PANEL_CONFIG(id));
	writel(DC9X00_SH_PANEL0_FMT_RGB888, priv->base + DC9X00_SH_PANEL_FORMAT(id));
	writel(0, priv->base + DC9X00_SH_PANEL_BG_ALPHA(id));
	writel(0, priv->base + DC9X00_SH_PANEL_BG_RED(id));
	writel(0, priv->base + DC9X00_SH_PANEL_BG_GREEN(id));
	writel(0, priv->base + DC9X00_SH_PANEL_BG_BLUE(id));
	writel(w, priv->base + DC9X00_SH_PANEL_IMAGE_WIDTH(id));
	writel(h, priv->base + DC9X00_SH_PANEL_IMAGE_HEIGHT(id));
	writel(w, priv->base + DC9X00_SH_PANEL_DITHER_WIDTH(id));
	writel(h, priv->base + DC9X00_SH_PANEL_DITHER_HEIGHT(id));
	writel(w, priv->base + DC9X00_SH_PANEL_WIDTH(id));
	writel(h, priv->base + DC9X00_SH_PANEL_HEIGHT(id));

	dsc_cfg = laguna_panel_get_dsc_by_mode(w, h);
	if (!dsc_cfg)
		dsc_usage.enable = false;
	dc9x00_dsc_configure(priv->base, id, &dsc_usage, dsc_cfg);

	writel(DC9X00_OUTPUT0_WORK_MODE_CMD, priv->base + DC9X00_OUTPUT_CTRL(id));
	writel(cmd_opt & 0x3, priv->base + DC9X00_OUTPUT_CMD_OPT(id));
	writel(0, priv->base + DC9X00_OUTPUT_DE_SYNC_MODE(id));
	writel(te_sel & 0x1, priv->base + DC9X00_OUTPUT_TE_SEL(id));
	writel(0, priv->base + DC9X00_OUTPUT_TE_POLARITY(id));

	writel((mode->flags & DRM_MODE_FLAG_NHSYNC) ? 1 : 0,
	       priv->base + DC9X00_OUTPUT_TIMING_HSYNC(id));
	writel(hfp, priv->base + DC9X00_SH_OUTPUT_TIMING_HFP(id));
	writel(w, priv->base + DC9X00_SH_OUTPUT_TIMING_HA(id));
	writel(hbp, priv->base + DC9X00_SH_OUTPUT_TIMING_HBP(id));
	writel(hsa, priv->base + DC9X00_SH_OUTPUT_TIMING_HS(id));
	writel((mode->flags & DRM_MODE_FLAG_NVSYNC) ? 1 : 0,
	       priv->base + DC9X00_OUTPUT_TIMING_VSYNC(id));
	writel(vfp, priv->base + DC9X00_SH_OUTPUT_TIMING_VFP(id));
	writel(h, priv->base + DC9X00_SH_OUTPUT_TIMING_VA(id));
	writel(vbp, priv->base + DC9X00_SH_OUTPUT_TIMING_VBP(id));
	writel(vsa, priv->base + DC9X00_SH_OUTPUT_TIMING_VS(id));

	writel(dsc_usage.enable ? DC9X00_IPI_FMT_COMPRESSED : DC9X00_IPI_FMT_RGB,
	       priv->base + DC9X00_SH_OUTPUT_IPI_FORMAT(id));
	writel(DC9X00_IPI_DEPTH_BITS8, priv->base + DC9X00_SH_OUTPUT_IPI_DEPTH(id));

	dc9x00_program_te_counters(pipe, mode);

	/* Command mode sets only the urgent level; the enable bit belongs to
	 * the video mode path and keeps its current value.
	 */
	urgent = readl(priv->base + DC9X00_SH_OUTPUT_URGENT_VALUE(id));
	urgent = (urgent & ~DC9X00_URGENT_VALUE_MASK) |
		 FIELD_PREP(DC9X00_URGENT_VALUE_MASK, 3);
	writel(urgent, priv->base + DC9X00_SH_OUTPUT_URGENT_VALUE(id));
	pipe->programmed_ns = ktime_get_ns();
}

/*
 * TEST ONLY: start without a frame to see one TE edge, then reset the DPU and
 * program it again. Only while no other output runs: the reset is shared.
 */
static void dc9x00_learn_te(struct dc9x00_pipe *pipe, const struct drm_display_mode *mode)
{
	struct dc9x00_drm *priv = pipe->priv;
	unsigned long flags;
	s64 edge = 0;

	/* After a failed reset the next one must not hide it. */
	if (pipe->needs_reset || priv->active_mask != BIT(pipe->id))
		return;
	dc9x00_arm_output(pipe);
	if (wait_event_timeout(*drm_crtc_vblank_waitqueue(&pipe->crtc),
			       (edge = atomic64_read(&pipe->last_te_ns),
				dc9x00_te_edge_valid(pipe, edge)),
			       msecs_to_jiffies(40)))
		pipe->te_ref_ns = edge;

	spin_lock_irqsave(&priv->intr_lock, flags);
	writel(0, priv->base + DC9X00_OUTPUT_START(pipe->id));
	readl(priv->base + DC9X00_OUTPUT_START(pipe->id));
	pipe->armed_ns = 0;
	/* The interrupt handler ignores the reset: nothing may stay pending. */
	writel(0, priv->base + DC9X00_BE_INTR_ENABLE);
	writel(readl(priv->base + DC9X00_BE_INTR_STATUS), priv->base + DC9X00_BE_INTR_STATUS);
	readl(priv->base + DC9X00_BE_INTR_STATUS);
	WRITE_ONCE(pipe->active, false);
	WRITE_ONCE(priv->active_mask, 0);
	spin_unlock_irqrestore(&priv->intr_lock, flags);

	dc9x00_reset_outputs(priv);
	dc9x00_program_output(pipe, mode);
	spin_lock_irqsave(&priv->intr_lock, flags);
	WRITE_ONCE(pipe->active, true);
	WRITE_ONCE(priv->active_mask, BIT(pipe->id));
	spin_unlock_irqrestore(&priv->intr_lock, flags);
}

static void dc9x00_crtc_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	const struct drm_vblank_crtc_config vblank_config = { .offdelay_ms = 0 };
	struct dc9x00_pipe *pipe = pipe_from_crtc(crtc);
	struct dc9x00_drm *priv = pipe->priv;
	struct drm_crtc_state *cstate = drm_atomic_get_new_crtc_state(state, crtc);
	const struct drm_display_mode *mode = &cstate->adjusted_mode;
	unsigned long flags;
	u8 id = pipe->id;

	lockdep_assert_held(&priv->hw_lock);
	/* Keep one reference per running pipe after the commit reference drops. */
	pm_runtime_get_noresume(priv->dev);

	dev_dbg(priv->dev, "pipe%u enable %ux%u\n", id, mode->hdisplay, mode->vdisplay);

	if (!priv->active_mask)
		dc9x00_reset_outputs(priv);

	if (!drm_atomic_get_old_crtc_state(state, crtc)->active) {
		spin_lock_irqsave(&priv->intr_lock, flags);
		pipe->recovery_attempts = 0;
		spin_unlock_irqrestore(&priv->intr_lock, flags);
	}
	/* A replay after a frame that never started takes the known way. */
	pipe->first_mode = pipe->recovery_attempts ? DC9X00_FIRST_C : READ_ONCE(first_start_mode);
	pipe->first_pending = true;
	pipe->te_ref_ns = 0;
	dc9x00_program_output(pipe, mode);

	if (priv->variant)
		dc9x00_pipe_requirements(pipe, mode);
	WRITE_ONCE(pipe->active, true);
	WRITE_ONCE(priv->active_mask, priv->active_mask | BIT(id));

	/* An output that starts runs boosted until its commit triggers it. */
	if (!drm_atomic_get_old_crtc_state(state, crtc)->active)
		pipe->boost = true;
	/* Votes must hold before the output starts fetching. */
	dc9x00_update_votes(priv);

	/* The command engine keeps TE interrupts on while this pipe is active. */
	drm_crtc_vblank_on_config(crtc, &vblank_config);
	if (pipe->first_mode == DC9X00_FIRST_R) {
		dc9x00_learn_te(pipe, mode);
	} else if (pipe->first_mode == DC9X00_FIRST_S) {
		spin_lock_irqsave(&priv->intr_lock, flags);
		writel(DC9X00_PANEL0_REG_SWITCH, priv->base + DC9X00_PANEL_CONFIG(id));
		writel(DC9X00_OUTPUT0_REG_SWITCH, priv->base + DC9X00_OUTPUT_CONFIG(id));
		spin_unlock_irqrestore(&priv->intr_lock, flags);
		dc9x00_arm_output(pipe);
	}
}

static void dc9x00_send_crtc_vblank_event(struct drm_crtc *crtc,
					  struct drm_crtc_state *cstate)
{
	unsigned long flags;

	if (!cstate || !cstate->event)
		return;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	drm_crtc_send_vblank_event(crtc, cstate->event);
	cstate->event = NULL;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void dc9x00_crtc_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct dc9x00_pipe *pipe = pipe_from_crtc(crtc);
	struct dc9x00_drm *priv = pipe->priv;
	struct drm_crtc_state *cstate = drm_atomic_get_new_crtc_state(state, crtc);
	u8 id = pipe->id;
	u32 intr_bits, intr_en, iso;
	unsigned long flags;

	timer_delete_sync(&pipe->commit_watchdog);
	spin_lock_irqsave(&priv->intr_lock, flags);
	dc9x00_complete_pending_event_locked(pipe, -ECANCELED);
	spin_unlock_irqrestore(&priv->intr_lock, flags);
	drm_crtc_vblank_off(crtc);

	lockdep_assert_held(&priv->hw_lock);
	if (!pipe->active) {
		if (!cstate->active)
			dc9x00_send_crtc_vblank_event(crtc, cstate);
		return;
	}

	intr_bits = DC9X00_BE_OUTPATH_FRM_START(id) |
		    DC9X00_BE_OUTPATH_FRM_DONE(id) |
		    DC9X00_BE_OUTPATH_UNDERRUN(id) |
		    DC9X00_BE_OUTPATH_TE_FALLING(id) |
		    DC9X00_BE_OUTPATH_TE_RISING(id);

	spin_lock_irqsave(&priv->intr_lock, flags);
	WRITE_ONCE(pipe->active, false);
	pipe->armed_ns = 0;
	pipe->first_pending = false;
	WRITE_ONCE(pipe->frame_pending, false);
	pipe->underrun_enabled = false;
	intr_en = readl(priv->base + DC9X00_BE_INTR_ENABLE);
	intr_en &= ~intr_bits;
	writel(intr_en, priv->base + DC9X00_BE_INTR_ENABLE);
	writel(intr_bits, priv->base + DC9X00_BE_INTR_STATUS);
	writel(intr_bits, priv->base + DC9X00_BE_INTR_OVERFLOW);

	writel(0, priv->base + DC9X00_SH_LAYER_CONFIG(id));
	writel(DC9X00_LAYER0_REG_SWITCH, priv->base + DC9X00_LAYER_CONFIG(id));
	writel(0, priv->base + DC9X00_OUTPUT_SW_CONFIG(id));
	writel(0, priv->base + DC9X00_OUTPUT_START(id));

	WRITE_ONCE(priv->active_mask, priv->active_mask & ~BIT(id));
	pipe->boost = false;
	/*
	 * Bridge post_disable has already powered this pipe's DSI2H host and
	 * D-PHY down. Stop its output clock and isolate its DSI clock domain
	 * also while another pipe keeps the DPU running, so that its next link
	 * start begins from the same state as after the last disable. A pipe
	 * left un-isolated with its output clock running cannot start its link
	 * again while the other pipe runs: the DSI2H CRI never goes idle and
	 * every link start fails until the DPU power-cycles.
	 * dc9x00_prepare_active_pipe_clocks() releases the domain before the
	 * next bridge pre_enable.
	 */
	iso = readl(priv->base + DC9X00_CLOCK_DOMAIN_ISOLATION);
	if (priv->active_mask) {
		writel(0, priv->base + DC9X00_SH_OUTPUT_CLK_EN(id));
		iso |= DC9X00_CLK_DOMAIN_ISO_DSI(id);
	} else {
		unsigned int i;

		for (i = 0; i < priv->num_pipes; i++) {
			writel(0, priv->base + DC9X00_SH_OUTPUT_CLK_EN(i));
			iso |= DC9X00_CLK_DOMAIN_ISO_DSI(i);
		}
	}
	writel(iso, priv->base + DC9X00_CLOCK_DOMAIN_ISOLATION);
	spin_unlock_irqrestore(&priv->intr_lock, flags);

	if (!READ_ONCE(pipe->needs_reset))
		dc9x00_put_scanout_buffers(pipe);
	pm_runtime_put_sync(priv->dev);

	dc9x00_update_votes(priv);

	/* An active-to-active modeset presents its event on the new frame. */
	if (!cstate->active)
		dc9x00_send_crtc_vblank_event(crtc, cstate);
}

static void dc9x00_crtc_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct dc9x00_pipe *pipe = pipe_from_crtc(crtc);
	struct dc9x00_drm *priv = pipe->priv;
	struct drm_crtc_state *cstate = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_framebuffer *retired_fb = NULL;
	struct drm_plane_state *pstate;
	struct dc9x00_te_window win = {};
	unsigned int tries = 0;
	u32 info = 0;
	s64 now = 0;
	int miss = 0;
	bool first;
	u8 id = pipe->id;
	u32 mux;
	unsigned long flags;

	if (!pipe->active) {
		dc9x00_send_crtc_vblank_event(crtc, cstate);
		return;
	}

	first = pipe->first_pending && !READ_ONCE(pipe->needs_reset);
	if (first)
		win = dc9x00_te_low_window(&cstate->adjusted_mode);

	/* Join the old callback before arming another flip on this pipe. */
	if (cstate->event)
		timer_delete_sync(&pipe->commit_watchdog);

	if (first)
		miss = dc9x00_lock_first_frame(pipe, &win, &tries, &info, &flags);
	else
		spin_lock_irqsave(&priv->intr_lock, flags);

	if (pipe->needs_reset) {
		dc9x00_request_recovery_locked(pipe);
		pipe->pending_event = cstate->event;
		cstate->event = NULL;
		dc9x00_complete_pending_event_locked(pipe, -EIO);
		spin_unlock_irqrestore(&priv->intr_lock, flags);
		return;
	}

	pstate = drm_atomic_get_new_plane_state(state, &pipe->primary);
	if (pstate) {
		struct drm_framebuffer *fb = pstate->visible ? pstate->fb : NULL;

		if (fb)
			drm_framebuffer_get(fb);
		retired_fb = pipe->previous_fb;
		pipe->previous_fb = pipe->submitted_fb;
		pipe->submitted_fb = fb;
	}

	writel(DC9X00_LAYER0_REG_SWITCH, priv->base + DC9X00_LAYER_CONFIG(id));
	writel(DC9X00_PANEL0_REG_SWITCH, priv->base + DC9X00_PANEL_CONFIG(id));
	writel(DC9X00_OUTPUT0_REG_SWITCH, priv->base + DC9X00_OUTPUT_CONFIG(id));

	mux = readl(priv->base + DC9X00_POST_PROCESS_OUT);
	mux = (mux & ~DC9X00_POST_MUX_OUT_MASK(id)) | DC9X00_POST_MUX_OUT_VAL(id);
	writel(mux, priv->base + DC9X00_POST_PROCESS_OUT);

	WRITE_ONCE(pipe->frame_pending, true);
	writel(DC9X00_BE_OUTPATH_FRM_START(id) | DC9X00_BE_OUTPATH_UNDERRUN(id),
	       priv->base + DC9X00_BE_INTR_STATUS);

	if (first && pipe->first_mode == DC9X00_FIRST_F) {
		writel(0x1, priv->base + DC9X00_OUTPUT_SW_CONFIG(id));
		readl(priv->base + DC9X00_OUTPUT_SW_CONFIG(id));
		writel(0x1, priv->base + DC9X00_OUTPUT_START(id));
	} else {
		writel(0x1, priv->base + DC9X00_OUTPUT_START(id));
		writel(0x1, priv->base + DC9X00_OUTPUT_SW_CONFIG(id));
	}

	if (first) {
		/* The hand-over must also have ended in TE low. */
		readl(priv->base + DC9X00_OUTPUT_SW_CONFIG(id));
		if (!dc9x00_in_te_low(pipe, &win, &now) && !miss &&
		    dc9x00_first_waits_for_low(pipe))
			miss = -EAGAIN;
		if (miss)
			atomic64_inc(&pipe->first_frame_misses);
		pipe->armed_ns = 0;
		pipe->first_pending = false;
		if (dc9x00_frame_trace_enabled())
			dc9x00_trace_emit(&priv->drm, NULL, DC9X00_TRACE_FIRST_FRAME,
					  crtc->base.id, now, miss, tries, info,
					  pipe->te_ref_ns, win.begin_ns, id);
	}
	if (dc9x00_frame_trace_enabled())
		dc9x00_trace_emit(&priv->drm, cstate->event, DC9X00_TRACE_ARM,
				  crtc->base.id, ktime_get_ns(), 0, 0, 0,
				  drm_crtc_vblank_count(crtc), 0, id);
	if (cstate->event) {
		WARN_ON(pipe->pending_event);
		pipe->pending_event = cstate->event;
		cstate->event = NULL;
		mod_timer(&pipe->commit_watchdog, jiffies + msecs_to_jiffies(50));
	}
	spin_unlock_irqrestore(&priv->intr_lock, flags);

	if (miss)
		dev_warn(priv->dev, "pipe%u: first frame outside its mode: mode %s, try %u%s\n",
			 id, dc9x00_first_modes[pipe->first_mode], tries,
			 miss == -ETIMEDOUT ? ", no TE" : "");
	if (retired_fb)
		drm_framebuffer_put(retired_fb);
}

static const struct drm_crtc_helper_funcs dc9x00_crtc_helper_funcs = {
	.atomic_enable = dc9x00_crtc_atomic_enable,
	.atomic_disable = dc9x00_crtc_atomic_disable,
	.atomic_flush = dc9x00_crtc_atomic_flush,
};

static int dc9x00_enable_vblank(struct drm_crtc *crtc)
{
	/* atomic_enable already armed the TE IRQ for frame pacing. */
	return READ_ONCE(pipe_from_crtc(crtc)->active) ? 0 : -EINVAL;
}

static const struct drm_crtc_funcs dc9x00_crtc_funcs = {
	.enable_vblank = dc9x00_enable_vblank,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_encoder_funcs dc9x00_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int dc9x00_dumb_create(struct drm_file *file_priv, struct drm_device *dev,
			      struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(dev, args, 128, 0);
	if (ret)
		return ret;

	return drm_gem_dma_dumb_create_internal(file_priv, dev, args);
}

struct dc9x00_modeset_pipes {
	u32 enabling;
	bool changed;
};

static struct dc9x00_modeset_pipes dc9x00_modeset_pipes(struct drm_atomic_commit *state)
{
	struct dc9x00_modeset_pipes masks = {};
	struct drm_crtc *crtc;
	struct drm_crtc_state *cstate;
	int i;

	for_each_new_crtc_in_state(state, crtc, cstate, i) {
		if (!drm_atomic_crtc_needs_modeset(cstate))
			continue;

		masks.changed = true;
		if (cstate->active)
			masks.enabling |= BIT(pipe_from_crtc(crtc)->id);
	}
	return masks;
}

static void dc9x00_end_boost(struct dc9x00_drm *priv, u32 pipes)
{
	bool changed = false;
	unsigned int i;

	mutex_lock(&priv->hw_lock);
	for (i = 0; i < priv->num_pipes; i++) {
		if ((pipes & BIT(i)) && priv->pipes[i].boost) {
			priv->pipes[i].boost = false;
			changed = true;
		}
	}
	if (changed)
		dc9x00_update_votes(priv);
	mutex_unlock(&priv->hw_lock);
}

static void dc9x00_prepare_active_pipe_clocks(struct dc9x00_drm *priv, u32 enabling)
{
	unsigned long flags;
	unsigned int i;

	lockdep_assert_held(&priv->hw_lock);
	if (!priv->active_mask)
		dc9x00_force_be_csr_read(priv);

	spin_lock_irqsave(&priv->intr_lock, flags);
	for (i = 0; i < priv->num_pipes; i++) {
		if (!(enabling & BIT(i)))
			continue;
		drm_dbg_kms(&priv->drm, "pipe%u link start: iso=%#x clk_en=%u active_mask=%#x\n", i,
			    readl(priv->base + DC9X00_CLOCK_DOMAIN_ISOLATION),
			    readl(priv->base + DC9X00_SH_OUTPUT_CLK_EN(i)),
			    priv->active_mask);
		dc9x00_enable_output_clock(priv, i);
	}
	spin_unlock_irqrestore(&priv->intr_lock, flags);
}

/* Observe fresh TE edges. In particular, a second switch must not use a
 * timestamp or pulse width left over from the previous refresh rate.
 * Allow four periods per cadence check (about 100 ms combined for 60/120,
 * plus jiffy rounding). A fallback then incurs the usual full modeset.
 */
static s64 dc9x00_wait_te_period(struct dc9x00_pipe *pipe, u32 hz)
{
	s64 seen = atomic64_read(&pipe->last_te_ns);
	s64 period = div_u64(NSEC_PER_SEC, hz);
	unsigned long timeout = usecs_to_jiffies(4 * USEC_PER_SEC / hz) + 1;
	unsigned long flags;
	int matched = 0;
	int i;

	for (i = 0; i < 6; i++) {
		s64 edge, prev;

		timeout = wait_event_timeout(*drm_crtc_vblank_waitqueue(&pipe->crtc),
					     atomic64_read(&pipe->last_te_ns) != seen, timeout);
		if (!timeout)
			break;
		spin_lock_irqsave(&pipe->priv->intr_lock, flags);
		edge = atomic64_read(&pipe->last_te_ns);
		prev = pipe->previous_te_ns;
		spin_unlock_irqrestore(&pipe->priv->intr_lock, flags);

		/* A descheduled reader can miss edges. Measure consecutive IRQs,
		 * otherwise two 120 Hz periods could look like one at 60 Hz.
		 */
		if (prev != seen || abs(edge - prev - period) >= period / 10)
			matched = 0;
		else if (++matched == 2)
			return edge;
		seen = edge;
	}
	return 0;
}

static bool dc9x00_try_refresh_switch(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old, *new, *before = NULL, *after = NULL;
	struct dc9x00_pipe *pipe = NULL;
	struct drm_crtc *crtc;
	s64 edge, period, deadline, delay, age;
	const char *reason;
	u32 hz, te_us;
	int i, ret;

	for_each_oldnew_crtc_in_state(state, crtc, old, new, i) {
		if (!drm_atomic_crtc_needs_modeset(new))
			continue;
		if (pipe || !old->active || !new->active || !new->enable || !new->mode_changed ||
		    new->active_changed || new->connectors_changed || new->color_mgmt_changed ||
		    new->self_refresh_active || old->self_refresh_active ||
		    new->connector_mask != old->connector_mask ||
		    new->encoder_mask != old->encoder_mask)
			return false;
		pipe = pipe_from_crtc(crtc);
		if (new->connector_mask != drm_connector_mask(pipe->connector) ||
		    new->encoder_mask != drm_encoder_mask(&pipe->encoder))
			return false;
		before = old;
		after = new;
	}

	if (!pipe || READ_ONCE(pipe->needs_reset) || !READ_ONCE(pipe->active) ||
	    !dw_dsi2h_can_switch_rate(pipe->bridge, &before->adjusted_mode, &after->adjusted_mode))
		return false;

	laguna_panel_get_te_info(&before->adjusted_mode, &hz, &te_us);
	edge = dc9x00_wait_te_period(pipe, hz);
	if (!edge || READ_ONCE(pipe->frame_pending)) {
		reason = "old cadence or pending frame";
		goto fallback;
	}

	/* Google's gs_panel_wait_for_cmd_tx_window uses TE-low, leaving
	 * one millisecond before the next rising edge. The IRQ timestamp
	 * bounds the reader's wake latency; the physical IRQ latency is unknown.
	 */
	period = div_u64(NSEC_PER_SEC, hz);
	deadline = edge + period - NSEC_PER_MSEC;
	age = ktime_us_delta(ktime_get(), edge);
	if (age < 0 || age > div_s64(period, 4 * NSEC_PER_USEC)) {
		reason = "late TE wake";
		goto fallback;
	}
	delay = DIV_ROUND_UP(te_us * 105, 100) - age;
	if (delay > 0)
		usleep_range(delay, delay + 100);
	/* Reserve two milliseconds for the whole LP command sequence. Each
	 * packet still checks the deadline if transmission takes longer.
	 */
	if (ktime_get() > deadline - 2 * NSEC_PER_MSEC ||
	    atomic64_read(&pipe->last_te_ns) != edge) {
		reason = "missed TE window";
		goto fallback;
	}

	ret = dw_dsi2h_switch_rate(pipe->bridge, &after->adjusted_mode, deadline);
	if (ret || ktime_get_ns() >= deadline) {
		reason = "DCS sequence failed or late";
		goto fallback;
	}
	if (!dc9x00_wait_te_period(pipe, drm_mode_vrefresh(&after->adjusted_mode))) {
		reason = "target TE cadence";
		goto fallback;
	}

	lockdep_assert_held(&pipe->priv->hw_lock);
	dc9x00_program_te_counters(pipe, &after->adjusted_mode);
	drm_dbg_kms(state->dev, "pipe%u live refresh %u -> %u Hz\n", pipe->id, hz,
		    drm_mode_vrefresh(&after->adjusted_mode));
	return true;

fallback:
	dev_warn_ratelimited(pipe->priv->dev, "pipe%u live refresh fallback (%s)\n",
			     pipe->id, reason);
	return false;
}

/* Count the path actually taken for an in-place 60/120 request, including
 * requests that could not enter the fast path. Fold, DPMS and recovery at
 * the same rate are separate operations. TE counts confirm physical cadence.
 */
static void dc9x00_count_refresh_switch(struct drm_atomic_commit *state, bool live)
{
	struct drm_crtc_state *old, *new;
	struct drm_crtc *crtc;
	int i;

	for_each_oldnew_crtc_in_state(state, crtc, old, new, i) {
		struct dc9x00_pipe *pipe = pipe_from_crtc(crtc);
		struct dc9x00_refresh_counts *counts = &pipe->refresh_counts;
		int before, after;

		lockdep_assert_held(&pipe->priv->hw_lock);
		if (!old->active || !new->active || !new->mode_changed ||
		    !old->connector_mask || old->connector_mask != new->connector_mask ||
		    old->mode.hdisplay != new->mode.hdisplay ||
		    old->mode.vdisplay != new->mode.vdisplay)
			continue;

		before = drm_mode_vrefresh(&old->mode);
		after = drm_mode_vrefresh(&new->mode);
		if (before == 60 && after == 120) {
			if (live)
				counts->live_to_120++;
			else
				counts->full_to_120++;
		} else if (before == 120 && after == 60) {
			if (live)
				counts->live_to_60++;
			else
				counts->full_to_60++;
		}
	}
}

static void dc9x00_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;
	struct dc9x00_drm *priv = to_dc9x00(dev);
	struct dc9x00_modeset_pipes masks = dc9x00_modeset_pipes(state);
	bool live;

	/* Disjoint CRTCs can have concurrent commit workers. A last-disable
	 * on the other pipe must not gate clocks during bridge pre_enable.
	 * A live rate switch also holds the lock during its bounded TE waits.
	 */
	if (masks.changed)
		mutex_lock(&priv->hw_lock);

	live = masks.enabling && dc9x00_try_refresh_switch(state);
	if (live) {
		drm_atomic_helper_update_legacy_modeset_state(dev, state);
		drm_atomic_helper_calc_timestamping_constants(state);
		drm_atomic_helper_commit_crtc_set_mode(dev, state);
	} else {
		drm_atomic_helper_commit_modeset_disables(dev, state);

		/*
		 * Ensure enabling pipes have their DPU-to-DSI clock domain un-isolated
		 * and output CSR clock active before DSI2H/panel pre_enable runs.
		 */
		if (masks.enabling)
			dc9x00_prepare_active_pipe_clocks(priv, masks.enabling);

		/*
		 * Enable the DSI2H/CDPHY/panel chain before resetting BE and bringing
		 * up DC9x00 Output, then commit planes after pipe->active is true.
		 */
		drm_atomic_helper_commit_encoder_bridge_pre_enable(dev, state);
		drm_atomic_helper_commit_encoder_bridge_enable(dev, state);
		drm_atomic_helper_commit_crtc_enable(dev, state);
	}

	if (masks.enabling)
		dc9x00_count_refresh_switch(state, live);
	if (masks.changed)
		mutex_unlock(&priv->hw_lock);
	if (masks.enabling)
		pm_runtime_put(priv->dev);

	drm_atomic_helper_commit_planes(dev, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);

	/* This commit's started outputs have been triggered: end their boost. */
	if (masks.enabling)
		dc9x00_end_boost(priv, masks.enabling);

	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(dev, state);
	drm_atomic_helper_cleanup_planes(dev, state);
}

static const struct drm_mode_config_helper_funcs dc9x00_mode_config_helper_funcs = {
	.atomic_commit_tail = dc9x00_atomic_commit_tail,
};

static int dc9x00_atomic_commit(struct drm_device *dev, struct drm_atomic_commit *state,
				bool nonblock)
{
	struct dc9x00_drm *priv = to_dc9x00(dev);
	int ret;

	if (state->async_update || !dc9x00_modeset_pipes(state).enabling)
		return drm_atomic_helper_commit(dev, state, nonblock);

	/* Resume before swap_state so a power failure is returned to the
	 * caller. On success the blocking or queued tail drops this reference.
	 */
	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0)
		return ret;

	ret = drm_atomic_helper_commit(dev, state, nonblock);
	if (ret)
		pm_runtime_put(priv->dev);
	return ret;
}

static const struct drm_mode_config_funcs dc9x00_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = dc9x00_atomic_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(dc9x00_fops);

static const struct drm_driver dc9x00_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &dc9x00_fops,
	.name = "dc9x00",
	.desc = "VeriSilicon DC9x00 Display Controller (Laguna)",
	.major = 1,
	.minor = 0,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(dc9x00_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int dc9x00_setup_irqs(struct platform_device *pdev, struct dc9x00_drm *priv)
{
	static const char * const irq_names[] = {
		"outpath0_frm_start",
		"outpath0_frm_done",
		"outpath0_underrun",
		"output0_te_rising_edge",
		"outpath1_frm_start",
		"outpath1_frm_done",
		"outpath1_underrun",
		"output1_te_rising_edge",
	};
	unsigned int i;
	int irq, ret;

	for (i = 0; i < ARRAY_SIZE(irq_names); i++) {
		irq = platform_get_irq_byname_optional(pdev, irq_names[i]);
		if (irq < 0)
			continue;

		ret = devm_request_irq(priv->dev, irq, dc9x00_be_irq,
				       IRQF_SHARED, irq_names[i], priv);
		if (ret)
			return ret;
	}

	return 0;
}

#define DC9X00_DPU_SMMU_BASE	0x0ed80000
#define DC9X00_DSI2H0_BASE	0x0efd8000
#define DC9X00_DSI2H1_BASE	0x0eff8000

struct dc9x00_reg_dump_entry {
	const char *name;
	u32 off;
};

static void dc9x00_dump_reg_table(struct seq_file *m, void __iomem *base,
				  const struct dc9x00_reg_dump_entry *regs,
				  size_t count)
{
	size_t i;

	for (i = 0; i < count; i++)
		seq_printf(m, "%-19s = %#010x\n", regs[i].name,
			   readl(base + regs[i].off));
}

static int dc9x00_display_regs_show(struct seq_file *m, void *data)
{
	static const struct dc9x00_reg_dump_entry dc_regs[] = {
		{ "FE0_INTR_STATUS", DC9X00_FE0_INTR_STATUS },
		{ "SH_LAYER0_ADDR", DC9X00_SH_LAYER0_ADDR },
		{ "SH_LAYER0_HIGH", DC9X00_SH_LAYER0_HIGH_ADDR },
		{ "SH_LAYER0_STRIDE", DC9X00_SH_LAYER0_STRIDE },
		{ "SH_LAYER0_SIZE", DC9X00_SH_LAYER0_SIZE },
		{ "SH_LAYER0_CONFIG", DC9X00_SH_LAYER0_CONFIG },
		{ "SH_LAYER0_DMA_MODE", DC9X00_SH_LAYER0_DMA_MODE },
		{ "BE_REG_READ_SRC", DC9X00_BE_REG_READ_SRC },
		{ "BE_INTR_ENABLE", DC9X00_BE_INTR_ENABLE },
		{ "BE_INTR_STATUS", DC9X00_BE_INTR_STATUS },
		{ "BE_INTR_OVERFLOW", DC9X00_BE_INTR_OVERFLOW },
		{ "BE_INTR_STATUS1", DC9X00_BE_INTR_STATUS1 },
		{ "BE_REQ_BURST_CNT", DC9X00_BE_DEBUG_REQ_BURST_CNT },
		{ "BE_REV_BURST_CNT", DC9X00_BE_DEBUG_REV_BURST_CNT },
		{ "CLK_DOMAIN_ISO", DC9X00_CLOCK_DOMAIN_ISOLATION },
		{ "SH_PANEL0_CONFIG", DC9X00_SH_PANEL0_CONFIG },
		{ "SH_PANEL0_SPLIT", DC9X00_SH_PANEL0_SPLIT_CONFIG },
		{ "SH_PANEL0_WIDTH", DC9X00_SH_PANEL0_WIDTH },
		{ "SH_PANEL0_HEIGHT", DC9X00_SH_PANEL0_HEIGHT },
		{ "DSC_ENC_MAIN_CONF", DC9X00_PANEL0_DSC_BASE },
		{ "DSC_HS0_DF_CTRL", DC9X00_PANEL0_DSC_BASE + 0x100 },
		{ "DSC_HS0_GEN_STATUS", DC9X00_PANEL0_DSC_BASE + 0x104 },
		{ "OUTPUT0_START", DC9X00_OUTPUT0_START },
		{ "OUTPUT0_SW_CONFIG", DC9X00_OUTPUT0_SW_CONFIG },
		{ "OUTPUT0_CTRL", DC9X00_OUTPUT0_CTRL },
		{ "OUTPUT0_CMD_OPT", DC9X00_OUTPUT0_CMD_OPT },
		{ "OUTPUT0_DE_SYNC", DC9X00_OUTPUT0_DE_SYNC_MODE },
		{ "OUTPUT0_TE_SEL", DC9X00_OUTPUT0_TE_SEL },
		{ "SH_OUTPUT0_IPI_FMT", DC9X00_SH_OUTPUT0_IPI_FORMAT },
		{ "SH_OUTPUT0_IPI_DEP", DC9X00_SH_OUTPUT0_IPI_DEPTH },
		{ "SH_OUTPUT0_COORD", DC9X00_SH_OUTPUT0_CURRENT_COORD },
		{ "OUTPUT0_CONFIG", DC9X00_OUTPUT0_CONFIG },
		{ "SH_OUTPUT0_SYS_CNT", DC9X00_SH_OUTPUT0_SYSTEM_COUNTER },
		{ "SH_OUTPUT0_SCN_CNT", DC9X00_SH_OUTPUT0_SCANOUT_COUNTER },
		{ "SH_OUTPUT0_SCN_DLY", DC9X00_OUTPUT0_SCANOUT_DELAY_COUNTER },
		{ "OUTPUT0_SYS_DLY", DC9X00_OUTPUT0_SYS_DELAY_COUNTER },
		{ "SH_OUTPUT0_URGENT", DC9X00_SH_OUTPUT0_URGENT_VALUE },
		{ "SH_OUTPUT0_CLK_EN", DC9X00_SH_OUTPUT0_CLK_EN },
		{ "POST_PROCESS_OUT", DC9X00_POST_PROCESS_OUT },
	};
	static const struct dc9x00_reg_dump_entry pipe1_regs[] = {
		{ "SH_LAYER1_ADDR", DC9X00_SH_LAYER_ADDR(1) },
		{ "SH_LAYER1_SIZE", DC9X00_SH_LAYER_SIZE(1) },
		{ "SH_LAYER1_CONFIG", DC9X00_SH_LAYER_CONFIG(1) },
		{ "SH_PANEL1_CONFIG", DC9X00_SH_PANEL_CONFIG(1) },
		{ "SH_PANEL1_DSC_CFG", DC9X00_SH_PANEL1_DSC_CONFIG },
		{ "SH_PANEL1_WIDTH", DC9X00_SH_PANEL_WIDTH(1) },
		{ "SH_PANEL1_HEIGHT", DC9X00_SH_PANEL_HEIGHT(1) },
		{ "DSC1_ENC_MAIN", DC9X00_PANEL1_DSC_BASE },
		{ "DSC1_HS0_DF_CTRL", DC9X00_PANEL1_DSC_BASE + 0x100 },
		{ "OUTPUT1_START", DC9X00_OUTPUT_START(1) },
		{ "OUTPUT1_SW_CONFIG", DC9X00_OUTPUT_SW_CONFIG(1) },
		{ "OUTPUT1_CTRL", DC9X00_OUTPUT_CTRL(1) },
		{ "SH_OUTPUT1_IPI_FMT", DC9X00_SH_OUTPUT_IPI_FORMAT(1) },
		{ "SH_OUTPUT1_COORD", DC9X00_SH_OUTPUT_CURRENT_COORD(1) },
		{ "SH_OUTPUT1_SYS_CNT", DC9X00_SH_OUTPUT_SYSTEM_COUNTER(1) },
		{ "SH_OUTPUT1_SCN_CNT", DC9X00_SH_OUTPUT_SCANOUT_COUNTER(1) },
		{ "SH_OUTPUT1_URGENT", DC9X00_SH_OUTPUT_URGENT_VALUE(1) },
		{ "SH_OUTPUT1_CLK_EN", DC9X00_SH_OUTPUT_CLK_EN(1) },
	};
	static const struct dc9x00_reg_dump_entry smmu_table[] = {
		{ "DPU_SMMU_IDR0", 0x00 },
		{ "DPU_SMMU_IDR1", 0x04 },
		{ "DPU_SMMU_CR0", 0x20 },
		{ "DPU_SMMU_CR0ACK", 0x24 },
		{ "DPU_SMMU_GBPA", 0x44 },
		{ "DPU_SMMU_GERROR", 0x60 },
	};
	static const struct dc9x00_reg_dump_entry dsi2h_table[] = {
		{ "DSI2H_PWR_UP", DSI2H_PWR_UP },
		{ "DSI2H_MODE_CTRL", DSI2H_MODE_CTRL },
		{ "DSI2H_MODE_STATUS", DSI2H_MODE_STATUS },
		{ "DSI2H_CORE_STATUS", DSI2H_CORE_STATUS },
		{ "DSI2H_PHY_STATUS", 0x108 },
		{ "DSI2H_IPI_COLOR", 0x300 },
		{ "DSI2H_IPI_PIX_PKT", 0x344 },
		{ "DSI2H_INT_ST_PHY", 0x400 },
		{ "DSI2H_INT_ST_TO", 0x410 },
		{ "DSI2H_INT_ST_IPI", 0x430 },
	};
	struct dc9x00_drm *priv = m->private;
	void __iomem *smmu_regs;
	void __iomem *dsi2h_regs;
	unsigned int i;
	int ret;

	seq_printf(m, "active_mask=%#x num_pipes=%u te_sel=%d cmd_opt=%d\n",
		   READ_ONCE(priv->active_mask), priv->num_pipes,
		   te_sel, cmd_opt);
	for (i = 0; i < priv->num_pipes; i++) {
		struct dc9x00_pipe *pipe = &priv->pipes[i];

		seq_printf(m,
			   "pipe%u active=%d irqs: frm_start=%lld frm_done=%lld underrun=%lld te=%lld watchdog=%lld watchdog_latched_start=%lld needs_reset=%d\n",
			   pipe->id, READ_ONCE(pipe->active),
			   atomic64_read(&pipe->irq_frm_start),
			   atomic64_read(&pipe->irq_frm_done),
			   atomic64_read(&pipe->irq_underrun),
			   atomic64_read(&pipe->irq_te),
			   atomic64_read(&pipe->watchdog_fires),
			   atomic64_read(&pipe->watchdog_latched_starts),
			   READ_ONCE(pipe->needs_reset));
	}

	ret = pm_runtime_get_if_active(priv->dev);
	if (ret <= 0) {
		seq_puts(m, "power=suspended\n");
		return 0;
	}

	dc9x00_dump_reg_table(m, priv->base, dc_regs, ARRAY_SIZE(dc_regs));
	if (priv->num_pipes > 1)
		dc9x00_dump_reg_table(m, priv->base, pipe1_regs, ARRAY_SIZE(pipe1_regs));

	smmu_regs = ioremap(DC9X00_DPU_SMMU_BASE, 0x100);
	if (smmu_regs) {
		dc9x00_dump_reg_table(m, smmu_regs, smmu_table,
				      ARRAY_SIZE(smmu_table));
		iounmap(smmu_regs);
	}

	dsi2h_regs = ioremap(DC9X00_DSI2H0_BASE, 0x500);
	if (dsi2h_regs) {
		seq_puts(m, "-- dsi2h0 --\n");
		dc9x00_dump_reg_table(m, dsi2h_regs, dsi2h_table,
				      ARRAY_SIZE(dsi2h_table));
		iounmap(dsi2h_regs);
	}

	if (priv->num_pipes > 1) {
		dsi2h_regs = ioremap(DC9X00_DSI2H1_BASE, 0x500);
		if (dsi2h_regs) {
			seq_puts(m, "-- dsi2h1 --\n");
			dc9x00_dump_reg_table(m, dsi2h_regs, dsi2h_table,
					      ARRAY_SIZE(dsi2h_table));
			iounmap(dsi2h_regs);
		}
	}

	pm_runtime_put(priv->dev);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dc9x00_display_regs);

static int dc9x00_init_pipe(struct dc9x00_drm *priv, unsigned int idx)
{
	static const u32 formats[] = { DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888 };
	struct dc9x00_pipe *pipe = &priv->pipes[idx];
	struct drm_device *drm = &priv->drm;
	int ret;

	pipe->priv = priv;
	pipe->id = idx;
	timer_setup(&pipe->commit_watchdog, dc9x00_commit_watchdog_fn, 0);

	ret = drm_universal_plane_init(drm, &pipe->primary, BIT(idx),
				       &dc9x00_plane_funcs, formats,
				       ARRAY_SIZE(formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY,
				       "dc9x00-layer%u", idx);
	if (ret)
		return ret;
	drm_plane_helper_add(&pipe->primary, &dc9x00_plane_helper_funcs);

	ret = drm_plane_create_blend_mode_property(&pipe->primary,
						   BIT(DRM_MODE_BLEND_PIXEL_NONE));
	if (ret)
		return ret;

	ret = drm_crtc_init_with_planes(drm, &pipe->crtc, &pipe->primary, NULL,
					&dc9x00_crtc_funcs, "dc9x00-crtc%u", idx);
	if (ret)
		return ret;
	drm_crtc_helper_add(&pipe->crtc, &dc9x00_crtc_helper_funcs);

	pipe->encoder.possible_crtcs = drm_crtc_mask(&pipe->crtc);
	ret = drm_encoder_init(drm, &pipe->encoder, &dc9x00_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, "dc9x00-dsi%u", idx);
	if (ret)
		return ret;

	ret = drm_bridge_attach(&pipe->encoder, pipe->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	pipe->connector = drm_bridge_connector_init(drm, &pipe->encoder);
	if (IS_ERR(pipe->connector))
		return PTR_ERR(pipe->connector);

	drm_connector_attach_encoder(pipe->connector, &pipe->encoder);
	return 0;
}

/*
 * The integration parameters of a DC9x00 depend on the variant, which the
 * chip, product and customer ID registers identify. Read them once while
 * the controller is powered.
 */
static int dc9x00_identify(struct dc9x00_drm *priv)
{
	u32 chip, rev, product, customer;
	unsigned int i;
	int ret;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0)
		return ret;

	chip = readl(priv->base + DC9X00_CHIP_ID);
	rev = readl(priv->base + DC9X00_CHIP_REV);
	product = readl(priv->base + DC9X00_PRODUCT_ID);
	customer = readl(priv->base + DC9X00_CHIP_CUSTOMER);
	pm_runtime_put(priv->dev);

	if (chip == DC9X00_LAGUNA_CHIP_ID && product == DC9X00_LAGUNA_PRODUCT_ID) {
		for (i = 0; i < ARRAY_SIZE(dc9x00_variants); i++) {
			if (dc9x00_variants[i].customer == customer) {
				priv->variant = &dc9x00_variants[i];
				break;
			}
		}
	}

	if (priv->variant)
		dev_info(priv->dev,
			 "DC9x00 ID %#x rev %#x product %#x customer %#x\n",
			 chip, rev, product, customer);
	else
		dev_err(priv->dev,
			"unknown DC9x00 ID %#x rev %#x product %#x customer %#x, bandwidth and clock votes disabled\n",
			chip, rev, product, customer);
	return 0;
}

static void dc9x00_put_fabrt(void *data)
{
	struct dc9x00_drm *priv = data;

	if (dev_pm_qos_request_active(&priv->fabrt_req))
		dev_pm_qos_remove_request(&priv->fabrt_req);
	put_device(priv->fabrt_dev);
}

static int dc9x00_get_votes(struct dc9x00_drm *priv)
{
	struct device *dev = priv->dev;
	struct platform_device *fabrt;
	struct device_node *np;
	unsigned int present;
	int ret;

	priv->icc_read = devm_of_icc_get(dev, "read");
	if (IS_ERR(priv->icc_read))
		return dev_err_probe(dev, PTR_ERR(priv->icc_read),
				     "failed to get read interconnect\n");
	priv->icc_read_rt = devm_of_icc_get(dev, "read-rt");
	if (IS_ERR(priv->icc_read_rt))
		return dev_err_probe(dev, PTR_ERR(priv->icc_read_rt),
				     "failed to get real-time read interconnect\n");
	priv->core_clk = devm_clk_get_optional(dev, "core");
	if (IS_ERR(priv->core_clk))
		return dev_err_probe(dev, PTR_ERR(priv->core_clk),
				     "failed to get core clock\n");
	np = of_parse_phandle(dev->of_node, "google,fabrt-freq", 0);

	/*
	 * Older device trees describe none of these. The display then runs
	 * without votes; a partial description is an error.
	 */
	present = !!priv->icc_read + !!priv->icc_read_rt + !!priv->core_clk + !!np;
	if (!present) {
		dev_warn(dev, "no interconnects, core clock or real-time fabric described, bandwidth votes disabled\n");
		return 0;
	}
	if (present != 4) {
		of_node_put(np);
		return dev_err_probe(dev, -EINVAL,
				     "incomplete interconnect, core clock or fabric description\n");
	}

	fabrt = of_find_device_by_node(np);
	of_node_put(np);
	if (!fabrt)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the real-time fabric\n");
	priv->fabrt_dev = &fabrt->dev;
	ret = devm_add_action_or_reset(dev, dc9x00_put_fabrt, priv);
	if (ret)
		return ret;

	ret = dev_pm_qos_add_request(priv->fabrt_dev, &priv->fabrt_req,
				     DEV_PM_QOS_MIN_FREQUENCY,
				     PM_QOS_MIN_FREQUENCY_DEFAULT_VALUE);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to add fabric request\n");

	priv->votes = true;
	return 0;
}

static int dc9x00_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const char * const pd_names_single[] = { "dpu_dsi0_pd", "dpu_fe0_pd" };
	static const char * const pd_names_dual[] = {
		"dpu_dsi0_pd", "dpu_dsi1_pd", "dpu_fe0_pd", "dpu_fe1_pd"
	};
	struct dev_pm_domain_attach_data pd_cfg = {
		.pd_flags = PD_FLAG_DEV_LINK_ON,
	};
	struct drm_bridge *bridge0, *bridge1;
	struct dc9x00_drm *priv;
	struct drm_device *drm;
	unsigned int i;
	int ret;

	bridge0 = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(bridge0))
		return dev_err_probe(dev, PTR_ERR(bridge0), "waiting for DSI2H0 bridge\n");

	bridge1 = devm_drm_of_get_bridge(dev, dev->of_node, 0, 1);
	if (IS_ERR(bridge1)) {
		if (PTR_ERR(bridge1) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(bridge1),
					     "waiting for DSI2H1 bridge\n");
		bridge1 = NULL;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;

	priv = devm_drm_dev_alloc(dev, &dc9x00_drm_driver, struct dc9x00_drm, drm);
	if (IS_ERR(priv))
		return PTR_ERR(priv);

	drm = &priv->drm;
	priv->dev = dev;
	INIT_WORK(&priv->recovery_work, dc9x00_recover_outputs);
	mutex_init(&priv->hw_lock);
	spin_lock_init(&priv->intr_lock);
	priv->pipes[0].bridge = bridge0;
	priv->num_pipes = 1;
	if (bridge1) {
		priv->pipes[1].bridge = bridge1;
		priv->num_pipes = 2;
	}

	priv->base = devm_platform_ioremap_resource_byname(pdev, "dpu-fe-be");
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->gpcsr = devm_platform_ioremap_resource_byname(pdev, "dpu-gpcsr");
	if (IS_ERR(priv->gpcsr))
		priv->gpcsr = NULL;

	if (of_property_match_string(dev->of_node, "power-domain-names", "dpu_dsi1_pd") >= 0) {
		pd_cfg.pd_names = pd_names_dual;
		pd_cfg.num_pd_names = ARRAY_SIZE(pd_names_dual);
	} else {
		pd_cfg.pd_names = pd_names_single;
		pd_cfg.num_pd_names = ARRAY_SIZE(pd_names_single);
	}

	ret = devm_add_action_or_reset(dev, dc9x00_release_scanout_buffers, priv);
	if (ret)
		return ret;

	ret = devm_pm_domain_attach_list(dev, &pd_cfg, &priv->pd_list);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to attach DPU power domains\n");

	pm_runtime_enable(dev);

	ret = dc9x00_identify(priv);
	if (ret)
		goto err_pm;

	ret = dc9x00_get_votes(priv);
	if (ret)
		goto err_pm;

	ret = dc9x00_setup_irqs(pdev, priv);
	if (ret)
		goto err_pm;

	ret = drmm_mode_config_init(drm);
	if (ret)
		goto err_pm;

	drm->mode_config.min_width = 16;
	drm->mode_config.max_width = 4096;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_height = 4096;
	drm->mode_config.funcs = &dc9x00_mode_config_funcs;
	drm->mode_config.helper_private = &dc9x00_mode_config_helper_funcs;

	for (i = 0; i < priv->num_pipes; i++) {
		ret = dc9x00_init_pipe(priv, i);
		if (ret)
			goto err_pm;
	}

	ret = drm_vblank_init(drm, priv->num_pipes);
	if (ret)
		goto err_pm;

	drm_mode_config_reset(drm);

	platform_set_drvdata(pdev, priv);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_pm;

	drm_client_setup(drm, NULL);

	priv->debug_dir = debugfs_create_dir("dc9x00", NULL);
	debugfs_create_file("display_regs", 0444, priv->debug_dir, priv,
			    &dc9x00_display_regs_fops);
	dc9x00_gpu_probe_debugfs_init(priv->debug_dir);
	debugfs_create_file("frame_trace_control", 0200, priv->debug_dir, NULL,
			    &dc9x00_trace_control_fops);
	debugfs_create_file("frame_trace", 0400, priv->debug_dir, NULL,
			    &dc9x00_trace_snapshot_fops);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	return ret;
}

static void dc9x00_remove(struct platform_device *pdev)
{
	struct dc9x00_drm *priv = platform_get_drvdata(pdev);
	unsigned int i;

	dc9x00_gpu_probe_debugfs_cleanup();
	debugfs_remove_recursive(priv->debug_dir);
	mutex_lock(&frame_trace_control_lock);
	dc9x00_trace_stop_locked();
	kvfree(frame_trace_rows);
	frame_trace_rows = NULL;
	frame_trace_count = 0;
	mutex_unlock(&frame_trace_control_lock);
	disable_work_sync(&priv->recovery_work);
	drm_dev_unplug(&priv->drm);
	drm_atomic_helper_shutdown(&priv->drm);
	for (i = 0; i < priv->num_pipes; i++)
		timer_delete_sync(&priv->pipes[i].commit_watchdog);
	pm_runtime_disable(&pdev->dev);
}

static void dc9x00_shutdown(struct platform_device *pdev)
{
	struct dc9x00_drm *priv = platform_get_drvdata(pdev);

	if (priv) {
		disable_work_sync(&priv->recovery_work);
		drm_atomic_helper_shutdown(&priv->drm);
	}
}

static int dc9x00_suspend(struct device *dev)
{
	struct dc9x00_drm *priv = dev_get_drvdata(dev);
	int ret;

	disable_work_sync(&priv->recovery_work);
	ret = drm_mode_config_helper_suspend(&priv->drm);
	if (ret)
		enable_and_queue_work(system_long_wq, &priv->recovery_work);
	return ret;
}

static int dc9x00_resume(struct device *dev)
{
	struct dc9x00_drm *priv = dev_get_drvdata(dev);
	int ret;

	ret = drm_mode_config_helper_resume(&priv->drm);
	enable_and_queue_work(system_long_wq, &priv->recovery_work);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dc9x00_pm_ops, dc9x00_suspend, dc9x00_resume);

static const struct of_device_id dc9x00_of_match[] = {
	{ .compatible = "verisilicon,dc9x00" },
	{}
};
MODULE_DEVICE_TABLE(of, dc9x00_of_match);

/* Sample acknowledged TE edges without accessing registers on an idle pipe. */
static ssize_t te_counts_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct dc9x00_drm *priv = dev_get_drvdata(dev);
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < priv->num_pipes; i++)
		len += sysfs_emit_at(buf, len, "%s%lld", i ? " " : "",
				     atomic64_read(&priv->pipes[i].irq_te));

	return len + sysfs_emit_at(buf, len, "\n");
}
static DEVICE_ATTR_RO(te_counts);

/* Failed page-flip notifications queued to userspace, in pipe order. */
static ssize_t flip_error_counts_show(struct device *dev, struct device_attribute *attr,
				      char *buf)
{
	struct dc9x00_drm *priv = dev_get_drvdata(dev);
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < priv->num_pipes; i++)
		len += sysfs_emit_at(buf, len, "%s%lld", i ? " " : "",
				     atomic64_read(&priv->pipes[i].failed_flip_events));

	return len + sysfs_emit_at(buf, len, "\n");
}
static DEVICE_ATTR_RO(flip_error_counts);

/* First frames after an enable that were not sent in TE low, in pipe order. */
static ssize_t first_frame_miss_counts_show(struct device *dev, struct device_attribute *attr,
					    char *buf)
{
	struct dc9x00_drm *priv = dev_get_drvdata(dev);
	ssize_t len = 0;
	unsigned int i;

	for (i = 0; i < priv->num_pipes; i++)
		len += sysfs_emit_at(buf, len, "%s%lld", i ? " " : "",
				     atomic64_read(&priv->pipes[i].first_frame_misses));

	return len + sysfs_emit_at(buf, len, "\n");
}
static DEVICE_ATTR_RO(first_frame_miss_counts);

/* One row per pipe: id live_to_60 live_to_120 full_to_60 full_to_120.
 * Full modesets are counted even if panel prepare failed.
 */
static ssize_t refresh_switch_counts_show(struct device *dev, struct device_attribute *attr,
					  char *buf)
{
	struct dc9x00_drm *priv = dev_get_drvdata(dev);
	ssize_t len = 0;
	unsigned int i;

	mutex_lock(&priv->hw_lock);
	for (i = 0; i < priv->num_pipes; i++) {
		const struct dc9x00_refresh_counts *c = &priv->pipes[i].refresh_counts;

		len += sysfs_emit_at(buf, len, "%u %llu %llu %llu %llu\n", i,
				     c->live_to_60, c->live_to_120, c->full_to_60, c->full_to_120);
	}
	mutex_unlock(&priv->hw_lock);
	return len;
}
static DEVICE_ATTR_RO(refresh_switch_counts);

/* TEST ONLY */
static ssize_t first_start_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", dc9x00_first_modes[READ_ONCE(first_start_mode)]);
}

static ssize_t first_start_mode_store(struct device *dev, struct device_attribute *attr,
				      const char *buf, size_t count)
{
	int mode = sysfs_match_string(dc9x00_first_modes, buf);

	if (mode < 0)
		return mode;
	WRITE_ONCE(first_start_mode, mode);
	return count;
}
static DEVICE_ATTR_RW(first_start_mode);

static struct attribute *dc9x00_attrs[] = {
	&dev_attr_first_start_mode.attr,
	&dev_attr_te_counts.attr,
	&dev_attr_flip_error_counts.attr,
	&dev_attr_first_frame_miss_counts.attr,
	&dev_attr_refresh_switch_counts.attr,
	NULL,
};
ATTRIBUTE_GROUPS(dc9x00);

static struct platform_driver dc9x00_platform_driver = {
	.probe = dc9x00_probe,
	.remove = dc9x00_remove,
	.shutdown = dc9x00_shutdown,
	.driver = {
		.name = "dc9x00",
		.of_match_table = dc9x00_of_match,
		.pm = pm_sleep_ptr(&dc9x00_pm_ops),
		.dev_groups = dc9x00_groups,
	},
};

static int __init dc9x00_module_init(void)
{
	int ret;

	ret = platform_driver_register(&dw_cdphy_g301_driver);
	if (ret)
		return ret;

	ret = mipi_dsi_driver_register(&laguna_panel_driver);
	if (ret)
		goto err_panel;

	ret = platform_driver_register(&dw_dsi2h_driver);
	if (ret)
		goto err_dsi2h;

	ret = platform_driver_register(&dc9x00_gpu_probe_driver);
	if (ret)
		goto err_gpu;

	ret = platform_driver_register(&dc9x00_platform_driver);
	if (ret)
		goto err_dc;

	return 0;

err_dc:
	platform_driver_unregister(&dc9x00_gpu_probe_driver);
err_gpu:
	platform_driver_unregister(&dw_dsi2h_driver);
err_dsi2h:
	mipi_dsi_driver_unregister(&laguna_panel_driver);
err_panel:
	platform_driver_unregister(&dw_cdphy_g301_driver);
	return ret;
}

static void __exit dc9x00_module_exit(void)
{
	platform_driver_unregister(&dc9x00_platform_driver);
	platform_driver_unregister(&dc9x00_gpu_probe_driver);
	platform_driver_unregister(&dw_dsi2h_driver);
	mipi_dsi_driver_unregister(&laguna_panel_driver);
	platform_driver_unregister(&dw_cdphy_g301_driver);
}

module_init(dc9x00_module_init);
module_exit(dc9x00_module_exit);

MODULE_DESCRIPTION("Clean-room VeriSilicon DC9x00 / DW-DSI2H / G301 DRM Driver for Laguna");
MODULE_LICENSE("GPL");
