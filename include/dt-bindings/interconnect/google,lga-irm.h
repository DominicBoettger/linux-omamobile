/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Google Tensor G5 (Laguna) IRM bandwidth voting interconnect.
 */

#ifndef __DT_BINDINGS_INTERCONNECT_GOOGLE_LGA_IRM_H
#define __DT_BINDINGS_INTERCONNECT_GOOGLE_LGA_IRM_H

#define LGA_IRM_MASTER_READ	0
#define LGA_IRM_MASTER_WRITE	1
#define LGA_IRM_SLAVE_MEMORY	2

/* Path tags: a real-time path carries the guaranteed bandwidth. */
#define LGA_IRM_TAG_DEFAULT	0
#define LGA_IRM_TAG_REAL_TIME	1

#endif
