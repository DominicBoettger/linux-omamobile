/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef PVR_VM_DIAG_H
#define PVR_VM_DIAG_H

#include <linux/types.h>

struct pvr_context;
struct pvr_device;
struct pvr_job;
struct pvr_vm_context;

enum pvr_vm_diag_kind {
	PVR_VM_DIAG_VM,
	PVR_VM_DIAG_MAP,
	PVR_VM_DIAG_UNMAP,
	PVR_VM_DIAG_CONTEXT,
	PVR_VM_DIAG_KICK_TRY,
	PVR_VM_DIAG_KICK,
	PVR_VM_DIAG_FLUSH_BEGIN,
	PVR_VM_DIAG_FLUSH_END,
};

bool pvr_vm_diag_enabled(const struct pvr_device *dev);
bool pvr_vm_diag_select_task(struct pvr_device *dev);
void pvr_vm_diag_start(struct pvr_vm_context *vm, struct pvr_device *dev);
void pvr_vm_diag_edit(struct pvr_vm_context *vm, enum pvr_vm_diag_kind kind,
		     u64 va, u64 size, u64 offset, int result);
void pvr_vm_diag_context(const struct pvr_context *ctx, u32 handle, u32 vm_handle);
void pvr_vm_diag_kick(const struct pvr_job *job, bool published);
u64 pvr_vm_diag_flush_begin(struct pvr_device *dev);
void pvr_vm_diag_flush_end(struct pvr_device *dev, u64 begin, u32 ticket, u32 flags, int result);
bool pvr_vm_diag_fault(struct pvr_vm_context *vm, struct pvr_device *dev,
		       u64 va, u32 ctx, u32 job, bool selected,
		       int mapped, int pte);
void pvr_vm_diag_print(struct pvr_device *dev);
u64 pvr_vm_diag_cookie(const struct pvr_vm_context *vm);
void pvr_vm_diag_set_owner(struct pvr_vm_context *vm, u64 cookie, u32 tgid);
u32 pvr_vm_diag_owner(const struct pvr_vm_context *vm);

#endif
