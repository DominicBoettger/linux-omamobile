// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include "pvr_vm_diag.h"

#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_job.h"
#include "pvr_rogue_heap_config.h"
#include "pvr_vm.h"

#include <drm/drm_print.h>
#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/device.h>
#include <linux/sched.h>
#include <linux/sort.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#define VMTRACE_RING 1024
#define VMTRACE_EDIT_DUMP 24
#define VMTRACE_KICK_DUMP 16
#define VMTRACE_FLUSH_DUMP 24
#define VMTRACE_DUMP (VMTRACE_EDIT_DUMP + VMTRACE_KICK_DUMP + VMTRACE_FLUSH_DUMP)
#define VMTRACE_PAGE_MASK (~0xfffULL)

static bool laguna_vmtrace;
module_param(laguna_vmtrace, bool, 0400);
MODULE_PARM_DESC(laguna_vmtrace, "Capture bounded selected client VM metadata on the first Laguna General-heap MMU fault");

static char *laguna_vmtrace_comm = "quickshell";
module_param(laguna_vmtrace_comm, charp, 0400);
MODULE_PARM_DESC(laguna_vmtrace_comm, "Exact creator thread or group-leader comm, or both for Hyprland and quickshell");

static bool laguna_vmtrace_all_vms;
module_param(laguna_vmtrace_all_vms, bool, 0400);
MODULE_PARM_DESC(laguna_vmtrace_all_vms, "Collect metadata for all client VMs; freeze only for a selected context");

static unsigned long long laguna_vmtrace_va;
module_param(laguna_vmtrace_va, ullong, 0400);
MODULE_PARM_DESC(laguna_vmtrace_va, "Optional fault page filter for laguna_vmtrace (zero selects any General page)");

struct vmtrace_event {
	const struct pvr_device *dev;
	u64 seq, ns, vm;
	u64 a, b, c;
	u32 ctx, job, actor;
	int result;
	enum pvr_vm_diag_kind kind;
};

static const char * const vmtrace_names[] = {
	[PVR_VM_DIAG_VM] = "vm",
	[PVR_VM_DIAG_MAP] = "map",
	[PVR_VM_DIAG_UNMAP] = "unmap",
	[PVR_VM_DIAG_CONTEXT] = "context",
	[PVR_VM_DIAG_KICK_TRY] = "kick_try",
	[PVR_VM_DIAG_KICK] = "kick",
	[PVR_VM_DIAG_FLUSH_BEGIN] = "flush_begin",
	[PVR_VM_DIAG_FLUSH_END] = "flush_end",
};

static DEFINE_SPINLOCK(vmtrace_lock);
static atomic64_t vmtrace_cookie = ATOMIC64_INIT(0);
struct vmtrace_history {
	struct vmtrace_event records[VMTRACE_RING];
	u64 head;
};

/* A burst of jobs or invalidations must not evict prior VM edits. */
static struct vmtrace_history vmtrace_edits, vmtrace_activity;
static struct vmtrace_event vmtrace_dump[VMTRACE_DUMP];
static u64 vmtrace_head;
static bool vmtrace_frozen;
static struct vmtrace_fault {
	u64 cookie, va, oldest, newest, ns;
	u64 edit_oldest, activity_oldest;
	u32 tgid, ctx, job, matches, dropped;
	int mapped, pte;
} vmtrace_fault;

static bool vmtrace_general(u64 va)
{
	return va >= ROGUE_GENERAL_HEAP_BASE &&
	       va - ROGUE_GENERAL_HEAP_BASE < ROGUE_GENERAL_HEAP_SIZE;
}

static bool vmtrace_is_edit(enum pvr_vm_diag_kind kind)
{
	return kind <= PVR_VM_DIAG_CONTEXT;
}

static u64 vmtrace_record(struct vmtrace_event event)
{
	struct vmtrace_history *history = vmtrace_is_edit(event.kind) ?
		&vmtrace_edits : &vmtrace_activity;
	unsigned long flags;

	spin_lock_irqsave(&vmtrace_lock, flags);
	if (!vmtrace_frozen) {
		event.ns = ktime_get_ns();
		event.seq = ++vmtrace_head;
		history->records[history->head++ % VMTRACE_RING] = event;
	}
	spin_unlock_irqrestore(&vmtrace_lock, flags);
	return event.seq;
}

static bool vmtrace_comm_matches(const char *comm)
{
	if (!strcmp(laguna_vmtrace_comm, "both"))
		return !strcmp(comm, "Hyprland") || !strcmp(comm, "quickshell");

	return !strcmp(comm, laguna_vmtrace_comm);
}

bool pvr_vm_diag_enabled(const struct pvr_device *dev)
{
	return laguna_vmtrace && dev->laguna;
}

bool pvr_vm_diag_select_task(struct pvr_device *dev)
{
	char comm[TASK_COMM_LEN];

	if (!pvr_vm_diag_enabled(dev))
		return false;

	get_task_comm(comm, current);
	if (vmtrace_comm_matches(comm))
		return true;

	get_task_comm(comm, current->group_leader);
	return vmtrace_comm_matches(comm);
}

void pvr_vm_diag_start(struct pvr_vm_context *vm, struct pvr_device *dev)
{
	u64 cookie;
	u32 tgid;

	if (!laguna_vmtrace || !dev->laguna || READ_ONCE(vmtrace_frozen))
		return;
	if (!laguna_vmtrace_all_vms && !pvr_vm_diag_select_task(dev))
		return;

	cookie = atomic64_inc_return(&vmtrace_cookie);
	tgid = task_tgid_nr(current);
	pvr_vm_diag_set_owner(vm, cookie, tgid);
	vmtrace_record((struct vmtrace_event) {
		.dev = dev, .vm = cookie, .kind = PVR_VM_DIAG_VM, .a = tgid,
		.b = pvr_vm_get_page_table_root_addr(vm),
	});
}

void pvr_vm_diag_edit(struct pvr_vm_context *vm, enum pvr_vm_diag_kind kind,
		     u64 va, u64 size, u64 offset, int result)
{
	u64 cookie = pvr_vm_diag_cookie(vm);

	if (!cookie || READ_ONCE(vmtrace_frozen) || !vmtrace_general(va))
		return;

	vmtrace_record((struct vmtrace_event) {
		.vm = cookie, .kind = kind, .a = va, .b = size, .c = offset,
		.result = result, .actor = task_tgid_nr(current),
	});
}

void pvr_vm_diag_context(const struct pvr_context *ctx, u32 handle, u32 vm_handle)
{
	u64 cookie = pvr_vm_diag_cookie(ctx->vm_ctx);
	char thread[TASK_COMM_LEN], leader[TASK_COMM_LEN];

	if (ctx->diag_selected) {
		get_task_comm(thread, current);
		get_task_comm(leader, current->group_leader);
		dev_info_ratelimited(from_pvr_device(ctx->pvr_dev)->dev,
			"Laguna vmdiag context ctx=%u vm=%llu root=%#llx vm_tgid=%u ctx_tgid=%u tid=%u thread=%s leader=%s\n",
			ctx->ctx_id, cookie, (u64)pvr_vm_get_page_table_root_addr(ctx->vm_ctx),
			pvr_vm_diag_owner(ctx->vm_ctx), task_tgid_nr(current),
			task_pid_nr(current), thread, leader);
	}

	if (!cookie || READ_ONCE(vmtrace_frozen))
		return;

	vmtrace_record((struct vmtrace_event) {
		.vm = cookie, .kind = PVR_VM_DIAG_CONTEXT, .ctx = ctx->ctx_id,
		.a = handle, .b = vm_handle, .c = ctx->type,
	});
}

void pvr_vm_diag_kick(const struct pvr_job *job, bool published)
{
	u64 cookie = pvr_vm_diag_cookie(job->ctx->vm_ctx);

	if (!cookie || READ_ONCE(vmtrace_frozen))
		return;

	vmtrace_record((struct vmtrace_event) {
		.vm = cookie, .kind = published ? PVR_VM_DIAG_KICK : PVR_VM_DIAG_KICK_TRY,
		.ctx = job->ctx->ctx_id, .job = job->id, .a = job->done_fence->seqno,
		.b = job->fw_ccb_cmd_type, .c = job->kick_epoch,
	});
}

u64 pvr_vm_diag_flush_begin(struct pvr_device *dev)
{
	if (!laguna_vmtrace || READ_ONCE(vmtrace_frozen) ||
	    !atomic64_read(&vmtrace_cookie))
		return 0;

	return vmtrace_record((struct vmtrace_event) {
		.dev = dev, .kind = PVR_VM_DIAG_FLUSH_BEGIN,
	});
}

void pvr_vm_diag_flush_end(struct pvr_device *dev, u64 begin, u32 ticket, u32 flags, int result)
{
	if (!begin || READ_ONCE(vmtrace_frozen))
		return;

	vmtrace_record((struct vmtrace_event) {
		.dev = dev, .kind = PVR_VM_DIAG_FLUSH_END, .a = begin,
		.b = ticket, .c = flags, .result = result,
	});
}

static bool vmtrace_matches(const struct vmtrace_event *e, struct pvr_device *dev,
			    u64 cookie, u64 va, u32 ctx, u32 job)
{
	if (e->kind == PVR_VM_DIAG_FLUSH_BEGIN || e->kind == PVR_VM_DIAG_FLUSH_END)
		return e->dev == dev;
	if (e->vm != cookie)
		return false;
	if (e->kind == PVR_VM_DIAG_MAP || e->kind == PVR_VM_DIAG_UNMAP)
		return va >= e->a && va - e->a < e->b;
	if (e->kind == PVR_VM_DIAG_KICK || e->kind == PVR_VM_DIAG_KICK_TRY)
		return e->ctx == ctx && e->job == job;
	if (e->kind == PVR_VM_DIAG_CONTEXT)
		return e->ctx == ctx;
	return true;
}

struct vmtrace_selection {
	struct vmtrace_event *records;
	unsigned int capacity;
	unsigned int found;
};

static void vmtrace_pick(const struct vmtrace_history *history, struct pvr_device *dev,
			 u64 cookie, u64 va, u32 ctx, u32 job,
			 struct vmtrace_selection *edits, struct vmtrace_selection *kicks,
			 struct vmtrace_selection *flushes)
{
	u64 first = history->head - min_t(u64, history->head, VMTRACE_RING);

	for (u64 pos = first; pos < history->head; pos++) {
		const struct vmtrace_event *event = &history->records[pos % VMTRACE_RING];
		struct vmtrace_selection *dest;

		if (!vmtrace_matches(event, dev, cookie, va, ctx, job))
			continue;

		if (vmtrace_is_edit(event->kind))
			dest = edits;
		else if (event->kind == PVR_VM_DIAG_KICK || event->kind == PVR_VM_DIAG_KICK_TRY)
			dest = kicks;
		else
			dest = flushes;
		dest->records[dest->found++ % dest->capacity] = *event;
	}
}

static unsigned int vmtrace_pack(struct vmtrace_selection *selection, unsigned int pos)
{
	unsigned int count = min(selection->found, selection->capacity);

	memmove(&vmtrace_dump[pos], selection->records, count * sizeof(*vmtrace_dump));
	return count;
}

static u64 vmtrace_oldest(const struct vmtrace_history *history)
{
	u64 first = history->head - min_t(u64, history->head, VMTRACE_RING);

	return history->head ? history->records[first % VMTRACE_RING].seq : 0;
}

static int vmtrace_compare(const void *left, const void *right)
{
	const struct vmtrace_event *a = left, *b = right;

	return (a->seq > b->seq) - (a->seq < b->seq);
}

bool pvr_vm_diag_fault(struct pvr_vm_context *vm, struct pvr_device *dev,
		       u64 va, u32 ctx, u32 job, bool selected, int mapped, int pte)
{
	unsigned long flags;
	u64 cookie = pvr_vm_diag_cookie(vm);
	struct vmtrace_selection edits = { vmtrace_dump, VMTRACE_EDIT_DUMP };
	struct vmtrace_selection kicks = { vmtrace_dump + VMTRACE_EDIT_DUMP, VMTRACE_KICK_DUMP };
	struct vmtrace_selection flushes = {
		vmtrace_dump + VMTRACE_EDIT_DUMP + VMTRACE_KICK_DUMP, VMTRACE_FLUSH_DUMP,
	};
	unsigned int count;
	u64 edit_oldest, activity_oldest, oldest;

	if (!laguna_vmtrace || !vmtrace_general(va) ||
	    (laguna_vmtrace_va && ((va ^ laguna_vmtrace_va) & VMTRACE_PAGE_MASK)))
		return false;
	if (laguna_vmtrace_all_vms && !selected)
		return false;
	if (!cookie && selected)
		dev_info_ratelimited(from_pvr_device(dev)->dev,
			"Laguna vmdiag no-history ctx=%u job=%u va=%#llx selected=%d frozen=%d\n",
			ctx, job, va, selected, READ_ONCE(vmtrace_frozen));
	if (!cookie)
		return false;

	spin_lock_irqsave(&vmtrace_lock, flags);
	if (vmtrace_frozen) {
		spin_unlock_irqrestore(&vmtrace_lock, flags);
		return false;
	}
	WRITE_ONCE(vmtrace_frozen, true);
	vmtrace_pick(&vmtrace_edits, dev, cookie, va, ctx, job, &edits, &kicks, &flushes);
	vmtrace_pick(&vmtrace_activity, dev, cookie, va, ctx, job, &edits, &kicks, &flushes);
	count = vmtrace_pack(&edits, 0);
	count += vmtrace_pack(&kicks, count);
	count += vmtrace_pack(&flushes, count);
	edit_oldest = vmtrace_oldest(&vmtrace_edits);
	activity_oldest = vmtrace_oldest(&vmtrace_activity);
	oldest = edit_oldest && activity_oldest ? min(edit_oldest, activity_oldest) :
		max(edit_oldest, activity_oldest);
	vmtrace_fault = (struct vmtrace_fault) {
		.cookie = cookie, .va = va,
		.oldest = oldest ?: 1, .newest = vmtrace_head,
		.edit_oldest = edit_oldest, .activity_oldest = activity_oldest,
		.tgid = pvr_vm_diag_owner(vm), .ctx = ctx, .job = job, .matches = count,
		.dropped = edits.found + kicks.found + flushes.found - count,
		.mapped = mapped, .pte = pte, .ns = ktime_get_ns(),
	};
	spin_unlock_irqrestore(&vmtrace_lock, flags);
	return true;
}

void pvr_vm_diag_print(struct pvr_device *dev)
{
	const struct vmtrace_fault *f = &vmtrace_fault;
	unsigned int i;

	/* The successful freezer is the only printer. Producers are stopped. */
	sort(vmtrace_dump, f->matches, sizeof(*vmtrace_dump), vmtrace_compare, NULL);

	drm_info(from_pvr_device(dev),
		 "vmtrace fault vm=%llu tgid=%u ctx=%u job=%u va=%#llx mapped=%d pte=%d oldest=%llu newest=%llu dropped=%u ns=%llu edit_oldest=%llu activity_oldest=%llu\n",
		 f->cookie, f->tgid, f->ctx, f->job, f->va, f->mapped, f->pte,
		 f->oldest, f->newest, f->dropped, f->ns, f->edit_oldest, f->activity_oldest);
	for (i = 0; i < f->matches; i++) {
		const struct vmtrace_event *e = &vmtrace_dump[i];

		drm_info(from_pvr_device(dev),
			 "vmtrace event seq=%llu ns=%llu vm=%llu kind=%s ctx=%u job=%u a=%#llx b=%#llx c=%#llx ret=%d actor=%u\n",
			 e->seq, e->ns, e->vm, vmtrace_names[e->kind], e->ctx,
			 e->job, e->a, e->b, e->c, e->result, e->actor);
	}
	drm_info(from_pvr_device(dev), "vmtrace end vm=%llu\n", f->cookie);
}
