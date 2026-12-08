/* SPDX-License-Identifier: GPL-2.0 */
#ifndef RANGO_CP4A_BL2_H
#define RANGO_CP4A_BL2_H

#include <linux/types.h>

struct device;
struct mem_link_device;
struct modem_ctl;
struct pci_dev;
struct rango_pcie_rpm_topology;
struct task_struct;

#define RANGO_CP4A_SR_HEADER 20

enum rango_cp4a_bl2_phase {
	RANGO_BL2_IDLE,
	RANGO_BL2_CLEAR1,
	RANGO_BL2_INITIAL_DOWN,
	RANGO_BL2_WARM_RESET,
	RANGO_BL2_ROM_READY,
	RANGO_BL2_LOAD1,
	RANGO_BL2_DONE1,
	RANGO_BL2_LOAD2,
	RANGO_BL2_DONE2,
	RANGO_BL2_CLEAR2,
	RANGO_BL2_WAKE,
	RANGO_BL2_RELINKED,
	RANGO_BL2_VERIFIED,
	RANGO_BL2_FAILED,
};

/* Private to one controller holding the CPIF device lock, endpoint and
 * provider binding, and exclusive preparation writes. Notes belong at the
 * actual reset/load/stage/relink returns, never at a userspace assertion.
 */
struct rango_cp4a_bl2_proof {
	struct mem_link_device *mld;
	struct modem_ctl *mc;
	struct pci_dev *ep;
	struct task_struct *owner;
	u64 deadline_ns;
	u64 relinked_ns;
	enum rango_cp4a_bl2_phase phase;
	bool cp_wrst_low_seen;
	u8 before[RANGO_CP4A_SR_HEADER];
	u8 verified[RANGO_CP4A_SR_HEADER];
};

struct rango_cp4a_boot_images {
	const void *bl1;
	const void *bl2;
	size_t bl1_size;
	size_t bl2_size;
};

int rango_cp4a_bl2_check_images(const struct rango_cp4a_boot_images *images);
int rango_cp4a_bl2_begin(struct rango_cp4a_bl2_proof *proof, struct mem_link_device *mld,
			struct pci_dev *ep, u64 deadline_ns);
/* Pass the actual accepted stage readback, or NULL for relink. */
int rango_cp4a_bl2_note(struct rango_cp4a_bl2_proof *proof, enum rango_cp4a_bl2_phase phase,
			 const u32 *sampled_stage);
/* The owner supplies immutable, kernel-resident bytes, never a user pointer. */
int rango_cp4a_bl2_submit_image(struct rango_cp4a_bl2_proof *proof, const void *image,
			    size_t size, bool *changed);
int rango_cp4a_bl2_check_msi(const struct rango_cp4a_bl2_proof *proof,
			    const struct mem_link_device *mld,
			    enum rango_cp4a_bl2_phase expected);
int rango_cp4a_bl2_check_poll(const struct rango_cp4a_bl2_proof *proof,
			     const struct mem_link_device *mld, bool check_bl1);
/* Private preparation operation. The caller must own the existing binding
 * and pass a preparation deadline that excludes the shared stop reserve.
 */
int s5100_rango_kick_dump_image(struct rango_cp4a_bl2_proof *proof, bool bl1,
			       u32 offset, u32 size);
int s5100_rango_check_dump_stage(struct rango_cp4a_bl2_proof *proof, bool check_bl1);
int s5100_rango_clear_first_stage(struct rango_cp4a_bl2_proof *proof, bool *changed);
int s5100_rango_warm_dump_reset(struct rango_cp4a_bl2_proof *proof, struct device *provider,
			       struct rango_pcie_rpm_topology *topology, bool *changed);
int s5100_rango_clear_dump_stage(struct rango_cp4a_bl2_proof *proof, bool *changed);
int s5100_rango_drop_dump_link(struct rango_cp4a_bl2_proof *proof, struct device *provider,
			      struct rango_pcie_rpm_topology *topology, bool *changed);
int s5100_rango_restore_dump_link(struct rango_cp4a_bl2_proof *proof, struct device *provider,
				 struct rango_pcie_rpm_topology *topology, bool *changed);
int rango_cp4a_bl2_wait_wakeup(struct rango_cp4a_bl2_proof *proof, struct device *provider,
			      struct rango_pcie_rpm_topology *topology);
int rango_cp4a_bl2_settle(struct rango_cp4a_bl2_proof *proof);
int rango_cp4a_bl2_validate(const struct rango_cp4a_bl2_proof *proof);

#endif
