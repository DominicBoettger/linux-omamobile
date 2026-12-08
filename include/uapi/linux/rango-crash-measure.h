/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_RANGO_CRASH_MEASURE_H
#define _UAPI_LINUX_RANGO_CRASH_MEASURE_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define RANGO_CRASH_MEASURE_ABI 1
#define RANGO_CRASH_MEASURE_COOKIE 16

enum rango_crash_measure_policy {
	RANGO_CRASH_IO_STRICT,
	RANGO_CRASH_IO_ACCOUNTED,
};

enum rango_crash_measure_outcome {
	RANGO_CRASH_IO_FAILED,
	RANGO_CRASH_IO_OFF_PENDING,
	RANGO_CRASH_IO_OFF,
	RANGO_CRASH_IO_RELEASED,
	RANGO_CRASH_IO_FINISHED,
	RANGO_CRASH_IO_RFS_SIGNALLED,
};

/* Historical runner completion. A failed receipt can still carry this flag. */
#define RANGO_CRASH_IO_PHYSICAL_OFF 1U

struct rango_crash_measure_info {
	__u32 abi;
	__u32 policy;
	__u8 session[RANGO_CRASH_MEASURE_COOKIE];
	__u32 reserved[2];
};

struct rango_crash_measure_io {
	__u8 session[RANGO_CRASH_MEASURE_COOKIE];
	__u8 request[RANGO_CRASH_MEASURE_COOKIE];
	__aligned_u64 generation;
	__aligned_u64 deadline_ns;
	__aligned_u64 begun_ns;
	__aligned_u64 held_ns;
	__aligned_u64 off_ns;
	__aligned_u64 closed_ns;
	__aligned_u64 released_ns;
	__s32 pidfd;
	__u32 executable_fd;
	__u32 rfs_fd;
	__s32 rc;
	__u32 outcome;
	__u32 stage;
	__u32 flags;
	__u32 reserved;
};

/* MEASURE returns a typed result. Read operations and FINISH return errno. */
#define RANGO_CRASH_MEASURE_INFO _IOWR('R', 0x72, struct rango_crash_measure_info)
#define RANGO_CRASH_MEASURE_ONCE _IOWR('R', 0x73, struct rango_crash_measure_io)
#define RANGO_CRASH_MEASURE_READ_OFF _IOWR('R', 0x74, struct rango_crash_measure_io)
#define RANGO_CRASH_MEASURE_QUERY _IOWR('R', 0x75, struct rango_crash_measure_io)
#define RANGO_CRASH_MEASURE_FINISH _IOWR('R', 0x76, struct rango_crash_measure_io)
#define RANGO_CRASH_MEASURE_SIGNAL_RFS _IOWR('R', 0x77, struct rango_crash_measure_io)

#endif
