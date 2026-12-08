/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINK_DEVICE_H__
#define __LINK_DEVICE_H__

#include <linux/types.h>

#include "link_device_memory.h"
#include "modem_toe_device.h"

static inline bool ipc_active(struct mem_link_device *mld)
{
	struct link_device *ld = &mld->link_dev;
	struct modem_ctl *mc = ld->mc;

	if (unlikely(!cp_online(mc))) {
		mif_err("%s<->%s: %s.state %s != ONLINE <%ps>\n",
			ld->name, mc->name, mc->name, mc_state(mc), CALLER);
		return false;
	}

	if (mld->dpram_magic) {
		unsigned int magic = ioread32(mld->legacy_link_dev.magic);
		unsigned int mem_access = ioread32(mld->legacy_link_dev.mem_access);

		if (magic != ld->magic_ipc || mem_access != 1) {
			mif_err("%s<->%s: ERR! magic:0x%X access:%d <%ps>\n",
				ld->name, mc->name, magic, mem_access, CALLER);
			return false;
		}
	}

	if (atomic_read(&mld->forced_cp_crash)) {
		mif_err("%s<->%s: ERR! forced_cp_crash:%d <%ps>\n",
			ld->name, mc->name, atomic_read(&mld->forced_cp_crash),
			CALLER);
		return false;
	}

	return true;
}

bool check_mem_link_tx_pending(struct mem_link_device *mld);
int rango_link_prepare_dump(struct mem_link_device *mld, struct io_device *iod, u64 deadline_ns);
void cpif_bootlog_snapshot(struct mem_link_device *mld, enum cpif_bootlog_point point);
void cpif_bootlog_expose(struct device *dev, struct link_device *ld);
void cpif_trace_init_end(struct mem_link_device *mld, enum cpif_init_end_event event, u32 detail);
void cpif_trace_doorbell(struct modem_ctl *mc, enum cpif_init_end_event event, u32 detail);

/* Two bits per control line: 0, 1, or 2 when the line was not read. */
#define CPIF_LINE(v, n)	((u32)((v) < 0 ? 2 : !!(v)) << ((n) * 2))

void cpif_trace_msi_arm(struct mem_link_device *mld, struct pci_dev *pdev, unsigned int nvec);
void cpif_trace_msi_disarm(struct mem_link_device *mld);
void cpif_trace_msi_residual(struct mem_link_device *mld, enum cpif_msi_point point);
void cpif_trace_pcie_power(struct modem_ctl *mc);
void cpif_trace_lines(struct modem_ctl *mc, u32 lines);
irqreturn_t shmem_tx_state_handler(int irq, void *data);
irqreturn_t shmem_irq_handler(int irq, void *data);

#if IS_ENABLED(CONFIG_CP_PKTPROC_CLAT)
bool shmem_ap2cp_write_clatinfo(struct mem_link_device *mld, struct clat_info *clat);
#endif

#endif /* end of __LINK_DEVICE_H__ */

