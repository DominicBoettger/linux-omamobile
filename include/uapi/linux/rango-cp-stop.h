/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_RANGO_CP_STOP_H
#define _UAPI_LINUX_RANGO_CP_STOP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define RANGO_CP_STOP_ABI 1

enum rango_cp_stop_phase {
	RANGO_CP_UNTOUCHED,
	RANGO_CP_PROBED,
	RANGO_CP_STOPPING,
	RANGO_CP_SEALED,
	RANGO_CP_ARMED,
	RANGO_CP_FAILED,
	RANGO_CP_COMMITTED,
	RANGO_CP_MEASURED,
};

enum rango_cp_stop_origin {
	RANGO_CP_STOP_NONE,
	RANGO_CP_STOP_ONLINE,
	RANGO_CP_STOP_CRASH_EXIT,
};

struct rango_cp_stop_status {
	__u32 abi;
	__u32 phase;
	__u32 origin;
	__s32 error;
	__aligned_u64 generation;
	__aligned_u64 begun_boottime_ns;
	__aligned_u64 sealed_boottime_ns;
	__aligned_u64 expires_boottime_ns;
};

#define RANGO_CP_STOP_GET _IOR('R', 0x70, struct rango_cp_stop_status)
#define RANGO_CP_STOP_ARM _IOW('R', 0x71, __u64)

#endif
