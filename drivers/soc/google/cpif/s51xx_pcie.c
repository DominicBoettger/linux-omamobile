// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe modem control driver for S51xx series
 *
 * Copyright (C) 2019 Samsung Electronics.
 *
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/platform_device.h>
#include <linux/if_arp.h>
#include <linux/version.h>

#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/ktime.h>
#include <linux/irq.h>
#include <linux/gpio.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/seq_file.h>
#include <linux/pm_runtime.h>
#include <linux/rango-reboot.h>
#include <linux/dma-map-ops.h>
#include <linux/exynos-pci-ctrl.h>

#include "modem_prj.h"
#include "modem_utils.h"
#include "modem_ctrl.h"
#include "link_device_memory.h"
#include "link_device.h"
#include "s51xx_pcie.h"

#define PCIE_ACK_F_ASPM_CONTROL		0x70C
#define PCIE_L1_ENTRANCE_LATENCY	(0x7 << 27)
#define PCIE_L1_ENTRANCE_LATENCY_64us	(0x7 << 27)

static bool cpif_google_pcie;

void cpif_pcie_set_google(bool google)
{
	cpif_google_pcie = google;
}

bool cpif_pcie_is_google(void)
{
	return cpif_google_pcie;
}

static void s51xx_pcie_chk_ep_conf(struct pci_dev *pdev)
{
	int i;
	u32 val1, val2, val3, val4;

	/* EP config. full dump: */
	for (i = 0x0; i < 0x50; i += 0x10) {
		pci_read_config_dword(pdev, i, &val1);
		pci_read_config_dword(pdev, i + 0x4, &val2);
		pci_read_config_dword(pdev, i + 0x8, &val3);
		pci_read_config_dword(pdev, i + 0xC, &val4);
		dev_dbg(&pdev->dev, "0x%02x:  %08x  %08x  %08x  %08x\n",
				i, val1, val2, val3, val4);
	}
}

inline int s51xx_pcie_send_doorbell_int(struct pci_dev *pdev, int int_num)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	u32 reg, count = 0;
	int cnt = 0;
	u16 cmd;

	if (s51xx_pcie->link_status == 0) {
		cpif_trace_doorbell(mc, CPIF_TRACE_DB_DISABLED, 0);
		mif_err_limited("Can't send Interrupt(not enabled)!!!\n");
		return -EAGAIN;
	}

	if (pcie_get_cpl_timeout_state(s51xx_pcie->pcie_channel_num)) {
		cpif_trace_doorbell(mc, CPIF_TRACE_DB_CTO, mc->pcie_cto_retry_cnt);
		mif_err_limited("Can't send Interrupt(cto_retry_cnt: %d)!!!\n",
				mc->pcie_cto_retry_cnt);
		return 0;
	}

	if (s51xx_check_pcie_link_status(s51xx_pcie->pcie_channel_num) == 0) {
		cpif_trace_doorbell(mc, CPIF_TRACE_DB_LINK_DOWN, 0);
		mif_err_limited("Can't send Interrupt(not linked)!!!\n");
		goto check_cpl_timeout;
	}

	pci_read_config_word(pdev, PCI_COMMAND, &cmd);
	if ((((cmd & PCI_COMMAND_MEMORY) == 0) ||
			(cmd & PCI_COMMAND_MASTER) == 0) || (cmd == 0xffff)) {
		mif_err_limited("Can't send Interrupt(not setted bme_en, 0x%04x)!!!\n", cmd);

		do {
			cnt++;

			/* set bme bit */
			pci_set_master(pdev);

			pci_read_config_word(pdev, PCI_COMMAND, &cmd);
			mif_info("cmd reg = 0x%04x\n", cmd);

			/* set mse bit */
			cmd |= PCI_COMMAND_MEMORY;
			pci_write_config_word(pdev, PCI_COMMAND, cmd);

			pci_read_config_word(pdev, PCI_COMMAND, &cmd);
			mif_info("cmd reg = 0x%04x\n", cmd);

			if ((cmd & PCI_COMMAND_MEMORY) &&
					(cmd & PCI_COMMAND_MASTER) && (cmd != 0xffff))
				break;
		} while (cnt < 10);

		if (cnt >= 10) {
			cpif_trace_doorbell(mc, CPIF_TRACE_DB_CMD_ERROR, cmd);
			mif_err_limited("BME is not set(cnt=%d)\n", cnt);
			pcie_register_dump(s51xx_pcie->pcie_channel_num);
			goto check_cpl_timeout;
		}
	}

send_doorbell_again:
	if (mc->variant != MODEM_SEC_5400) {
		/*
		 * For gs201, go through the link driver under the lock its
		 * link-down takes, so power-off cannot take the link down
		 * between the check above and the doorbell MMIO access.
		 */
		if (cpif_gs201_pcie_doorbell(s51xx_pcie->pcie_channel_num,
					     s51xx_pcie->doorbell_addr, int_num, &reg)) {
			mif_info_limited("Reserve doorbell interrupt: link went down\n");
			mc->reserve_doorbell_int = true;
			return 0;
		}
	} else {
		iowrite32(int_num, s51xx_pcie->doorbell_addr);
		reg = ioread32(s51xx_pcie->doorbell_addr);
	}

	/* debugging:
	 * mif_info("s51xx_pcie.doorbell_addr = 0x%p -
	 * written(int_num=0x%x) read(reg=0x%x)\n", \
	 *	s51xx_pcie->doorbell_addr, int_num, reg);
	 */

	if (reg == 0xffffffff) {
		count++;
		if (count == 1)
			cpif_trace_doorbell(mc, CPIF_TRACE_DB_READBACK_ERROR, reg);
		if (count < 100) {
			if (!in_interrupt())
				udelay(1000); /* 1ms */
			else {
				mif_err_limited("Can't send doorbell in interrupt mode (0x%08X)\n",
						reg);
				return 0;
			}

			goto send_doorbell_again;
		}
		cpif_trace_doorbell(mc, CPIF_TRACE_DB_RETRIES_EXHAUSTED, count);
		mif_err("[Need to CHECK] Can't send doorbell int (0x%x)\n", reg);
		pci_read_config_dword(pdev, PCI_BASE_ADDRESS_0, &reg);
		mif_err("Check BAR0 register : %#x\n", reg);
		pcie_register_dump(s51xx_pcie->pcie_channel_num);

		goto check_cpl_timeout;
	}

	cpif_trace_doorbell(mc, CPIF_TRACE_DB_READBACK, reg);
	return 0;

check_cpl_timeout:
	if (pcie_get_cpl_timeout_state(s51xx_pcie->pcie_channel_num) ||
			pcie_get_sudden_linkdown_state(s51xx_pcie->pcie_channel_num))
		mif_err_limited("Can't send Interrupt(link_down_retry_cnt: %d, cto_retry_cnt: %d)!!!\n",
				mc->pcie_linkdown_retry_cnt, mc->pcie_cto_retry_cnt);
	else
		pcie_force_linkdown_work(s51xx_pcie->pcie_channel_num);

	return 0;
}

void first_save_s51xx_status(struct pci_dev *pdev)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);

	if (s51xx_check_pcie_link_status(s51xx_pcie->pcie_channel_num) == 0) {
		mif_err("It's not Linked - Ignore saving the s5100\n");
		return;
	}

	pci_save_state(pdev);
	s51xx_pcie->first_pci_saved_configs = pci_store_saved_state(pdev);
	if (!s51xx_pcie->first_pci_saved_configs)
		mif_err("MSI-DBG: s51xx pcie.first_pci_saved_configs is NULL(s51xx config NOT saved)\n");
	else
		mif_info("first s51xx config status save: done\n");
}

void s51xx_pcie_save_state(struct pci_dev *pdev)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);

	dev_dbg(&pdev->dev, "[%s]\n", __func__);

	if (s51xx_check_pcie_link_status(s51xx_pcie->pcie_channel_num) == 0) {
		mif_err("It's not Linked - Ignore save state!!!\n");
		return;
	}

	/* Disable L1.2 before PCIe power off */
	s51xx_pcie_l1ss_ctrl(0, s51xx_pcie);

	pci_clear_master(pdev);

	if (s51xx_pcie->pci_saved_configs)
		kfree(s51xx_pcie->pci_saved_configs);

	pci_save_state(pdev);

	s51xx_pcie->pci_saved_configs = pci_store_saved_state(pdev);

	s51xx_pcie_chk_ep_conf(pdev);

	disable_msi_int(pdev);

	pci_disable_device(pdev);

	pci_wake_from_d3(pdev, false);
	if (pci_set_power_state(pdev, PCI_D3hot))
		mif_err("Can't set D3 state!!!!\n");
}

/*
 * BARs 2-5 on BAR0's bus address, as stock's probe leaves them on gs201.
 */
static void s51xx_pcie_fold_bars(struct pci_dev *pdev, u32 base)
{
	int i;
	u32 val;

	for (i = 2; i <= 5; i++) {
		pci_read_config_dword(pdev, PCI_BASE_ADDRESS_0 + i * 4, &val);
		if ((val & PCI_BASE_ADDRESS_MEM_MASK) != base)
			pci_write_config_dword(pdev, PCI_BASE_ADDRESS_0 + i * 4, base);
	}
}

static void s51xx_pcie_release_bars(struct pci_dev *pdev)
{
	int i;

	for (i = 2; i <= 5; i++) {
		struct resource *res = &pdev->resource[i];

		if (!(res->flags & IORESOURCE_MEM))
			continue;
		if (res->parent)
			pci_release_resource(pdev, i);
		res->start = 0;
		res->end = 0;
		res->flags = 0;
	}
}

static int s51xx_pcie_restore_state_scoped(struct pci_dev *pdev, bool boot_on,
					  enum modem_variant variant, u64 deadline_ns)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	struct pci_saved_state *saved;
	int ret, link;
	u32 val;
	u16 command;

	dev_dbg(&pdev->dev, "[%s]\n", __func__);

	if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	link = s51xx_check_pcie_link_status(s51xx_pcie->pcie_channel_num);
	if (deadline_ns ? link != 1 : !link) {
		mif_err("It's not Linked - Ignore restore state!!!\n");
		return -ENOLINK;
	}

	ret = pci_set_power_state(pdev, PCI_D0);
	if (ret) {
		mif_err("Can't set D0 state!!!!\n");
		if (deadline_ns)
			return ret < 0 ? ret : -EIO;
	}

	if (!s51xx_pcie->pci_saved_configs &&
	    !s51xx_pcie->first_pci_saved_configs)
		dev_err(&pdev->dev, "[%s] s51xx pcie saved configs is NULL\n", __func__);

	saved = boot_on || !s51xx_pcie->pci_saved_configs ?
		s51xx_pcie->first_pci_saved_configs : s51xx_pcie->pci_saved_configs;
	if (deadline_ns && !saved)
		return -ENODATA;
	ret = pci_load_saved_state(pdev, saved);
	if (deadline_ns && ret)
		return ret;
	if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	pci_restore_state(pdev);

	pci_enable_wake(pdev, PCI_D0, 0);

	ret = deadline_ns && pci_is_enabled(pdev) ? 0 : pci_enable_device(pdev);
	if (ret) {
		mif_err("Can't enable PCIe Device after linkup!\n");
		if (deadline_ns)
			return ret;
	}

	dev_dbg(&pdev->dev, "[%s] PCIe RC bme bit setting\n", __func__);
	pci_set_master(pdev);

	if (!deadline_ns) {
		s51xx_pcie_chk_ep_conf(pdev);
	} else {
		if (pci_read_config_dword(pdev, PCI_VENDOR_ID, &val) ||
		    val != (pdev->vendor | (u32)pdev->device << 16) ||
		    pci_read_config_word(pdev, PCI_COMMAND, &command) ||
		    command == U16_MAX ||
		    (command & (PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)) !=
				(PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER))
			return -EIO;
		if (ktime_get_boottime_ns() >= deadline_ns)
			return -ETIMEDOUT;
	}

	if (variant != MODEM_SEC_5400) {
		pci_read_config_dword(pdev, PCI_BASE_ADDRESS_0, &val);
		dev_dbg(&pdev->dev, "restored:PCI_BASE_ADDRESS_0 = %#x\n", val);
		if ((val & PCI_BASE_ADDRESS_MEM_MASK) != s51xx_pcie->dbaddr_changed_base) {
			pci_write_config_dword(pdev, PCI_BASE_ADDRESS_0,
						s51xx_pcie->dbaddr_changed_base);
			pci_write_config_dword(pdev, PCI_BASE_ADDRESS_1, 0x0);
			mif_info("write BAR0 value: %#x\n", s51xx_pcie->dbaddr_changed_base);
			s51xx_pcie_chk_ep_conf(pdev);
		}
		s51xx_pcie_fold_bars(pdev, s51xx_pcie->dbaddr_changed_base);
	}

	if ((variant == MODEM_SEC_5400) ? mc->l1ss_disable : boot_on)
		s51xx_pcie_l1ss_ctrl(0, s51xx_pcie);
	else
		s51xx_pcie_l1ss_ctrl(1, s51xx_pcie);

	if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	s51xx_pcie->link_status = 1;
	return 0;
}

void s51xx_pcie_restore_state(struct pci_dev *pdev, bool boot_on, enum modem_variant variant)
{
	s51xx_pcie_restore_state_scoped(pdev, boot_on, variant, 0);
}

#ifdef PIXEL_IOMMU
int s51xx_rango_restore_relink(struct pci_dev *pdev, bool boot_on, u64 deadline_ns)
{
	if (!deadline_ns || !pdev || !pdev->driver || !pci_get_drvdata(pdev))
		return -EINVAL;
	return s51xx_pcie_restore_state_scoped(pdev, boot_on, MODEM_SEC_5400, deadline_ns);
}
#endif

int s51xx_check_pcie_link_status(int ch_num)
{
	return pcie_check_link_status(ch_num);
}

void s51xx_pcie_l1ss_ctrl(int enable, struct s51xx_pcie *s51xx_pcie)
{
	int aspm_state = 0;
	u32 val;

	if (!cpif_pcie_is_google()) {
		cpif_gs201_pcie_l1ss_ctrl(enable, PCIE_L1SS_CTRL_MODEM_IF,
					  s51xx_pcie->pcie_channel_num);
		return;
	}

	if (enable) {
		if (s51xx_pcie->l1ss_force) {
			aspm_state = PCIE_LINK_STATE_L1;
			if (s51xx_pcie->l11_enable)
				aspm_state |= PCIE_LINK_STATE_L1_1;
			if (s51xx_pcie->l12_enable)
				aspm_state |= PCIE_LINK_STATE_L1_2;
			dev_dbg(&s51xx_pcie->s51xx_pdev->dev,
				"force l1ss_enable=%#x\n", aspm_state);
		} else {
			aspm_state = PCIE_LINK_STATE_L1 | PCIE_LINK_STATE_CLKPM |
				     PCIE_LINK_STATE_L1_2;
		}
		pci_read_config_dword(s51xx_pcie->s51xx_pdev,
				      PCIE_ACK_F_ASPM_CONTROL, &val);
		val &= ~PCIE_L1_ENTRANCE_LATENCY;
		val |= PCIE_L1_ENTRANCE_LATENCY_64us;
		pci_write_config_dword(s51xx_pcie->s51xx_pdev,
				       PCIE_ACK_F_ASPM_CONTROL, val);
	}

	cpif_google_pcie_l1ss_ctrl(aspm_state, s51xx_pcie->pcie_channel_num);
}

void disable_msi_int(struct pci_dev *pdev)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);

	dev_dbg(&pdev->dev, "[%s]\n", __func__);

	s51xx_pcie->link_status = 0;
	/* It's not needed now...
	 * pci_disable_msi(s51xx_pcie.s51xx_pdev);
	 * pci_config_pm_runtime_put(&s51xx_pcie.s51xx_pdev->dev);
	 */
}

int s51xx_pcie_request_msi_int(struct pci_dev *pdev, int int_num,
				bool use_exclusive_irq)
{
	int err = -EFAULT;
	struct irq_affinity irq_affinity = {
		.pre_vectors = 2,
		.post_vectors = 0,
	};
	struct irq_affinity *irq_affinity_ptr = NULL;
	unsigned int flags = PCI_IRQ_MSI;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
	if (use_exclusive_irq && cpif_pcie_is_google()) {
		irq_affinity_ptr = &irq_affinity;
		flags |= PCI_IRQ_AFFINITY;
	}
#endif

	if (int_num > MAX_MSI_NUM) {
		mif_err("Too many MSI interrupts are requested(<=16)!!!\n");
		return -EFAULT;
	}

	err = pci_alloc_irq_vectors_affinity(pdev, int_num, int_num,
					     flags, irq_affinity_ptr);
	if (err < int_num) {
		mif_err("Can't get msi IRQ!!!!! err %d\n", err);
		return -EFAULT;
	}

	return pdev->irq;
}

#ifdef PIXEL_IOMMU
static bool rango_iommu_ownership;
module_param(rango_iommu_ownership, bool, 0444);
MODULE_PARM_DESC(rango_iommu_ownership, "Track exact Rango CPIF mapping ownership for stop diagnosis");

#define RANGO_CP_IOMMU_MAPS	(BIT(SHMEM_IPC) | BIT(SHMEM_MSI) | BIT(SHMEM_PKTPROC) | 				 BIT(SHMEM_PKTPROC_UL) | BIT(SHMEM_GNSS_FW))
#define RANGO_CP_IOMMU_BYTES_MAX	SZ_64M

static int rango_iommu_walk(struct iommu_domain *domain, unsigned long iova,
			   size_t size, bool expect_empty, u64 deadline_ns)
{
	size_t offset;

	for (offset = 0; offset < size; offset += SZ_4K) {
		/* Offset 1 distinguishes an unmapped page from a mapping to PA 0. */
		unsigned long addr = iova + offset + 1;
		phys_addr_t phys;

		if (!(offset & (SZ_1M - 1))) {
			cond_resched();
			if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns)
				return -ETIMEDOUT;
		}
		phys = iommu_iova_to_phys(domain, addr);
		if (expect_empty ? phys != 0 : phys != addr)
			return expect_empty ? -EEXIST : -EUCLEAN;
	}
	return 0;
}

static int rango_iommu_record_map(struct rango_iommu_ledger *ledger,
				 struct iommu_domain *domain, unsigned int id,
				 unsigned long iova, size_t size, int prot, u64 deadline_ns)
{
	struct rango_iommu_range *range;
	size_t total = size;
	unsigned int i;
	int ret = -EINVAL;

	if (ledger->fault)
		return -EUCLEAN;

	if (!domain || !(domain->type & __IOMMU_DOMAIN_PAGING) ||
	    !domain->ops || !domain->ops->iova_to_phys ||
	    !domain->pgsize_bitmap || __ffs(domain->pgsize_bitmap) != ilog2(SZ_4K) ||
	    id >= MAX_CP_SHMEM || !(RANGO_CP_IOMMU_MAPS & BIT(id)) ||
	    !iova || !size || size > RANGO_CP_IOMMU_BYTES_MAX ||
	    !IS_ALIGNED(iova | size, SZ_4K) || iova > ULONG_MAX - size)
		goto fault;
	if (ledger->domain && ledger->domain != domain) {
		ret = -ESTALE;
		goto fault;
	}
	ledger->domain = domain;

	range = &ledger->ranges[id];
	if (ledger->ever & BIT(id)) {
		if (range->iova != iova || range->size != size) {
			ret = -ESTALE;
			goto fault;
		}
		if (ledger->active & BIT(id)) {
			ret = rango_iommu_walk(domain, iova, size, false, deadline_ns);
			if (ret)
				goto fault;
			return 0;
		}
	}

	for_each_set_bit(i, &ledger->ever, MAX_CP_SHMEM) {
		const struct rango_iommu_range *other = &ledger->ranges[i];

		if (i == id)
			continue;
		if (iova < other->iova + other->size && other->iova < iova + size) {
			ret = -EEXIST;
			goto fault;
		}
		total += other->size;
	}
	if (total > RANGO_CP_IOMMU_BYTES_MAX) {
		ret = -E2BIG;
		goto fault;
	}
	ret = rango_iommu_walk(domain, iova, size, true, deadline_ns);
	if (ret)
		goto fault;
	if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	ret = iommu_map(domain, iova, iova, size, prot, GFP_KERNEL);
	if (ret)
		goto fault;

	*range = (struct rango_iommu_range) { .iova = iova, .size = size };
	ledger->ever |= BIT(id);
	ledger->active |= BIT(id);
	return deadline_ns && ktime_get_boottime_ns() >= deadline_ns ? -ETIMEDOUT : 0;

fault:
	if (ret != -ETIMEDOUT || !deadline_ns)
		ledger->fault = true;
	return ret;
}

static int rango_iommu_drop_maps(struct rango_iommu_ledger *ledger,
				struct iommu_domain *domain, u64 deadline_ns)
{
	unsigned int i;
	int ret = ledger->fault ? -EUCLEAN : 0;

	if (!ledger->domain)
		return ret;
	if (!domain || ledger->domain != domain) {
		ledger->fault = true;
		return -ESTALE;
	}
	for_each_set_bit(i, &ledger->active, MAX_CP_SHMEM) {
		const struct rango_iommu_range *range = &ledger->ranges[i];

		int walk;

		/* A short earlier unmap never grants another attempt. */
		if (ledger->failed_unmap & BIT(i))
			continue;
		/* A missing or replaced page makes this entire unmap unsafe. */
		walk = rango_iommu_walk(domain, range->iova, range->size, false, deadline_ns);
		if (walk == -ETIMEDOUT || (deadline_ns && ktime_get_boottime_ns() >= deadline_ns))
			return -ETIMEDOUT;
		if (walk) {
			ledger->fault = true;
			if (!ret)
				ret = -EUCLEAN;
			continue;
		}
		if (iommu_unmap(domain, range->iova, range->size) != range->size) {
			ledger->failed_unmap |= BIT(i);
			ledger->fault = true;
			ret = -EIO;
			continue;
		}
		ledger->active &= ~BIT(i);
		if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns)
			return -ETIMEDOUT;
	}
	return ret;
}

static int rango_iommu_verify_empty(struct rango_iommu_ledger *ledger,
				   struct iommu_domain *domain, u64 deadline_ns)
{
	unsigned int i;
	int ret;

	if (!deadline_ns || ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	if (!domain || ledger->domain != domain)
		return -ESTALE;
	if (ledger->fault)
		return -EUCLEAN;
	if (ledger->ever != RANGO_CP_IOMMU_MAPS || ledger->active)
		return -ENODATA;

	for_each_set_bit(i, &ledger->ever, MAX_CP_SHMEM) {
		const struct rango_iommu_range *range = &ledger->ranges[i];

		ret = rango_iommu_walk(domain, range->iova, range->size, true, deadline_ns);
		if (ret == -EEXIST)
			ledger->fault = true;
		if (ret)
			return ret;
	}
	return ktime_get_boottime_ns() < deadline_ns ? 0 : -ETIMEDOUT;
}

static int setup_iommu_mapping_scoped(struct modem_ctl *mc, bool boot_on, u64 deadline_ns)
{
	struct iommu_domain *domain;
	struct s51xx_pcie *ep;
	int rc = 0, prot;
	u32 size, id, aoc_addr;
	unsigned long long phys_addr;
	int atu_entry = 0;
	bool aoc_mapped = false;

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct pktproc_adaptor *ppa = &mld->pktproc;
#endif

	if (!mc->s51xx_pdev || mc->variant != MODEM_SEC_5400)
		return deadline_ns ? -ENODEV : 0;

	ep = pci_get_drvdata(mc->s51xx_pdev);
	if (deadline_ns && (!ep || !ep->track_iommu))
		return -EOPNOTSUPP;
	domain = iommu_get_domain_for_dev(&mc->s51xx_pdev->dev);
	if (!domain) {
		if (deadline_ns)
			return -ENODEV;
		if (ep->track_iommu) {
			mutex_lock(&ep->iommu_ledger.lock);
			ep->iommu_ledger.fault = true;
			WRITE_ONCE(mc->rango_iommu_fault, true);
			mutex_unlock(&ep->iommu_ledger.lock);
		}
		mif_err("no IOMMU domain for s51xx_pdev\n");
		return -ENODEV;
	}

	if (deadline_ns) {
		if (!mutex_trylock(&ep->iommu_ledger.lock))
			return -EAGAIN;
		rc = rango_iommu_verify_empty(&ep->iommu_ledger, domain, deadline_ns);
		if (rc)
			goto finish;
	} else if (ep->track_iommu) {
		mutex_lock(&ep->iommu_ledger.lock);
	}
	for (id = 0; id < MAX_CP_SHMEM; id++) {
		if (deadline_ns && ktime_get_boottime_ns() >= deadline_ns) {
			rc = -ETIMEDOUT;
			break;
		}
		phys_addr = cp_shmem_get_base(mc->mdm_data->cp_num, id);
		size = cp_shmem_get_size(mc->mdm_data->cp_num, id);
		if (!phys_addr)
			continue;

		/* Skip MSI region after BL2 stage to receive interrupts */
		if (!boot_on && (id == SHMEM_MSI))
			continue;

		/*
		 * Skip GNSS_FW ATU mapping during boot, since we only have
		 * limited ATU entries. GNSS is loaded after modem boot.
		 */
		if (boot_on && (id == SHMEM_GNSS_FW))
			continue;

		/* AOC SRAM is not mapped through IOMMU, we just need an ATU entry */
		if (id == SHMEM_VSS) {
			int atu_ret;

			if (of_property_read_u32(mc->dev->of_node, "pci_aoc_addr", &aoc_addr)) {
				mif_err("CP AoC base address is not defined in dts!\n");
				if (deadline_ns) {
					rc = -ENODATA;
					break;
				}
				continue;
			}
			atu_ret = google_pcie_inbound_atu_cfg(mc->pcie_ch_num, aoc_addr,
							      phys_addr, size, atu_entry++);
			if (atu_ret) {
				mif_err("RC ATU mapping failed for %#x -> %#llx (rc: %d)\n",
					aoc_addr, phys_addr, atu_ret);
				if (deadline_ns) {
					rc = atu_ret;
					break;
				}
			} else {
				aoc_mapped = true;
			}
			continue;
		}

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
		if (pcie_is_sysmmu_enabled(mc->pcie_ch_num) && (id == SHMEM_PKTPROC))
			size = ppa->buff_rgn_offset;
#endif
		if (!ep->track_iommu && iommu_iova_to_phys(domain, phys_addr)) {
			mif_info("Region %#llx (sz: %#x) already mapped!\n", phys_addr, size);
			continue;
		}

		if (dev_is_dma_coherent(&mc->s51xx_pdev->dev))
			prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
		else
			prot = IOMMU_READ | IOMMU_WRITE;

		if (ep->track_iommu)
			rc = rango_iommu_record_map(&ep->iommu_ledger, domain, id, phys_addr, size, prot,
						    deadline_ns);
		else
			rc = iommu_map(domain, phys_addr, phys_addr, size, prot, GFP_KERNEL);
		if (rc) {
			mif_err("iommu_map failed for %#llx (sz: %#x, rc: %d)\n",
				phys_addr, size, rc);
			break;
		}
	}

	if (deadline_ns && !rc) {
		unsigned long expected = RANGO_CP_IOMMU_MAPS &
			~BIT(boot_on ? SHMEM_GNSS_FW : SHMEM_MSI);
		struct rango_iommu_ledger *ledger = &ep->iommu_ledger;

		if (!aoc_mapped || ledger->active != expected) {
			rc = -ENODATA;
			goto finish;
		}
		for_each_set_bit(id, &expected, MAX_CP_SHMEM) {
			const struct rango_iommu_range *range = &ledger->ranges[id];

			rc = rango_iommu_walk(domain, range->iova, range->size, false, deadline_ns);
			if (rc) {
				if (rc != -ETIMEDOUT)
					ledger->fault = true;
				break;
			}
		}
		if (!rc && ktime_get_boottime_ns() >= deadline_ns)
			rc = -ETIMEDOUT;
	}

finish:
	if (ep->track_iommu) {
		if (deadline_ns ? ep->iommu_ledger.fault : rc != 0)
			WRITE_ONCE(mc->rango_iommu_fault, true);
		mutex_unlock(&ep->iommu_ledger.lock);
	}
	return rc;
}

int setup_iommu_mapping(struct modem_ctl *mc, bool boot_on)
{
	return setup_iommu_mapping_scoped(mc, boot_on, 0);
}

int s51xx_rango_iommu_restore_relink(struct modem_ctl *mc, bool boot_on, u64 deadline_ns)
{
	if (!deadline_ns)
		return -EINVAL;
	return setup_iommu_mapping_scoped(mc, boot_on, deadline_ns);
}

int reset_iommu_mapping(struct modem_ctl *mc)
{
	struct iommu_domain *domain;
	struct s51xx_pcie *ep;
	u32 size, id;
	unsigned long long phys_addr;
	size_t rc;

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct pktproc_adaptor *ppa = &mld->pktproc;
#endif

	if (!mc->s51xx_pdev || mc->variant != MODEM_SEC_5400)
		return 0;

	ep = pci_get_drvdata(mc->s51xx_pdev);
	domain = iommu_get_domain_for_dev(&mc->s51xx_pdev->dev);
	if (ep->track_iommu) {
		int ret;

		mutex_lock(&ep->iommu_ledger.lock);
		ret = rango_iommu_drop_maps(&ep->iommu_ledger, domain, 0);
		if (ret)
			WRITE_ONCE(mc->rango_iommu_fault, true);
		mutex_unlock(&ep->iommu_ledger.lock);
		if (ret)
			mif_err("Rango owned IOVA teardown failed: %d\n", ret);
		return ret;
	}
	if (!domain)
		return 0;

	for (id = 0; id < MAX_CP_SHMEM; id++) {
		phys_addr = cp_shmem_get_base(mc->mdm_data->cp_num, id);
		size = cp_shmem_get_size(mc->mdm_data->cp_num, id);

		if (!phys_addr || id == SHMEM_VSS)
			continue;

		if (!iommu_iova_to_phys(domain, phys_addr))
			continue;

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
		if (pcie_is_sysmmu_enabled(mc->pcie_ch_num) && (id == SHMEM_PKTPROC))
			size = ppa->buff_rgn_offset;
#endif
		rc = iommu_unmap(domain, phys_addr, size);
		if (rc != size) {
			mif_err("iommu_unmap failed: %#llx, sz:%#x, rc:%#zx\n",
				phys_addr, size, rc);
		}
	}

	return 0;
}
/*
 * Preflight only. The caller pins the endpoint and domain throughout
 * the stop. This checks history; the later teardown checks the pages.
 */
int s51xx_rango_iommu_started(struct modem_ctl *mc, struct pci_dev *pdev)
{
	struct s51xx_pcie *ep;
	struct rango_iommu_ledger *ledger;
	int ret = 0;

	if (!pdev || pdev != READ_ONCE(mc->s51xx_pdev))
		return -ENODEV;
	ep = pci_get_drvdata(pdev);
	if (!ep || !ep->track_iommu)
		return -EOPNOTSUPP;
	ledger = &ep->iommu_ledger;
	if (!mutex_trylock(&ledger->lock))
		return -EAGAIN;
	if (ledger->fault)
		ret = -EUCLEAN;
	else if (ledger->ever != RANGO_CP_IOMMU_MAPS || !ledger->domain)
		ret = -ENODATA;
	else if (ledger->domain != iommu_get_domain_for_dev(&pdev->dev))
		ret = -ESTALE;
	mutex_unlock(&ledger->lock);
	return ret;
}

/*
 * Standalone proof component. Caller pins the bound endpoint and serializes
 * CPIF, provider/binding and other DMA producers through the whole stop.
 * This walks the IOMMU software page table and never accesses PCIe.
 */
int s51xx_rango_iommu_empty(struct modem_ctl *mc, struct pci_dev *pdev, u64 deadline_ns)
{
	struct s51xx_pcie *ep;
	struct iommu_domain *domain;
	int ret;

	if (!pdev || pdev != READ_ONCE(mc->s51xx_pdev) || READ_ONCE(mc->pcie_powered_on))
		return -ENODEV;

	ep = pci_get_drvdata(pdev);
	if (!ep || !ep->track_iommu)
		return -EOPNOTSUPP;
	if (!mutex_trylock(&ep->iommu_ledger.lock))
		return -EAGAIN;
	domain = iommu_get_domain_for_dev(&pdev->dev);
	ret = rango_iommu_verify_empty(&ep->iommu_ledger, domain, deadline_ns);
	if (ep->iommu_ledger.fault)
		WRITE_ONCE(mc->rango_iommu_fault, true);
	mutex_unlock(&ep->iommu_ledger.lock);
	return ret;
}
int s51xx_rango_iommu_drop_for_relink(struct modem_ctl *mc, struct pci_dev *pdev, u64 deadline_ns)
{
	struct s51xx_pcie *ep;
	struct iommu_domain *domain;
	int ret;

	if (!pdev || pdev != READ_ONCE(mc->s51xx_pdev) || READ_ONCE(mc->pcie_powered_on))
		return -ENODEV;

	ep = pci_get_drvdata(pdev);
	if (!ep || !ep->track_iommu)
		return -EOPNOTSUPP;
	if (!mutex_trylock(&ep->iommu_ledger.lock))
		return -EAGAIN;
	domain = iommu_get_domain_for_dev(&pdev->dev);
	ret = rango_iommu_drop_maps(&ep->iommu_ledger, domain, deadline_ns);
	if (!ret)
		ret = rango_iommu_verify_empty(&ep->iommu_ledger, domain, deadline_ns);
	if (ep->iommu_ledger.fault)
		WRITE_ONCE(mc->rango_iommu_fault, true);
	mutex_unlock(&ep->iommu_ledger.lock);
	return ret;
}
#endif

static void s51xx_pcie_event_cb(pcie_notify_t *noti)
{
	struct pci_dev *pdev = noti->user;
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = driver ? container_of(driver, struct modem_ctl, pci_driver) : NULL;
	enum pcie_event event = noti->event;

	CLASS(rango_user, irq_scope)(mc ? &mc->rx_gate : NULL);

	if (!irq_scope)
		return;

	mif_err("0x%X pcie event received!\n", event);

	if (event & PCIE_EVENT_LINKDOWN) {
		if (!mc->pcie_powered_on) {
			mif_info("skip cp crash during dislink sequence\n");
			pcie_set_perst_gpio(mc->pcie_ch_num, 0);
			return;
		}

		mif_err("s51xx LINK_DOWN notification callback function!!!\n");
		mif_err("LINK_DOWN: a=%d c=%d\n", mc->pcie_linkdown_retry_cnt_all++,
				mc->pcie_linkdown_retry_cnt);

		if (mc->pcie_linkdown_retry_cnt++ < 10) {
			mif_err("[%d] retry pcie poweron !!!\n", mc->pcie_linkdown_retry_cnt);
			queue_work_on(2, mc->wakeup_wq, &mc->wakeup_work);
		} else {
			mif_err("[%d] force crash !!!\n", mc->pcie_linkdown_retry_cnt);
			pcie_dump_all_status(mc->pcie_ch_num);
			s5100_force_crash_exit_ext(CRASH_REASON_PCIE_LINKDOWN_ERROR);
		}
	} else if (event & PCIE_EVENT_CPL_TIMEOUT) {
		mif_err("s51xx CPL_TIMEOUT notification callback function!!!\n");
		mif_err("CPL: a=%d c=%d\n", mc->pcie_cto_retry_cnt_all++, mc->pcie_cto_retry_cnt);

		if (mc->pcie_cto_retry_cnt++ < 10) {
			mif_err("[%d] retry pcie poweron !!!\n", mc->pcie_cto_retry_cnt);
			queue_work_on(2, mc->wakeup_wq, &mc->wakeup_work);
		} else {
			mif_err("[%d] force crash !!!\n", mc->pcie_cto_retry_cnt);
			pcie_dump_all_status(mc->pcie_ch_num);
			s5100_force_crash_exit_ext(CRASH_REASON_PCIE_CPL_TIMEOUT_ERROR);
		}
	} else if (event & PCIE_EVENT_LINKDOWN_RECOVERY_FAIL) {
		mif_err("Link Down recovery fail force crash !!!\n");
		s5100_force_crash_exit_ext(CRASH_REASON_PCIE_LINKDOWN_RECOVERY_FAILURE);
	}
}

static ssize_t l1ss_force_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct s51xx_pcie *s51xx_pcie = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", s51xx_pcie->l1ss_force);
}

static ssize_t l1ss_force_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct s51xx_pcie *s51xx_pcie = dev_get_drvdata(dev);
	int ret;

	if (!buf)
		return -EINVAL;

	ret = kstrtobool(buf, &s51xx_pcie->l1ss_force);
	if (ret < 0)
		return ret;

	return count;
}

static DEVICE_ATTR_RW(l1ss_force);

static ssize_t l11_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct s51xx_pcie *s51xx_pcie = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", s51xx_pcie->l11_enable);
}

static ssize_t l11_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct s51xx_pcie *s51xx_pcie = dev_get_drvdata(dev);
	int ret;

	if (!buf)
		return -EINVAL;

	ret = kstrtobool(buf, &s51xx_pcie->l11_enable);
	if (ret < 0)
		return ret;

	return count;
}

static DEVICE_ATTR_RW(l11_enable);

static ssize_t l12_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct s51xx_pcie *s51xx_pcie = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", s51xx_pcie->l12_enable);
}

static ssize_t l12_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct s51xx_pcie *s51xx_pcie = dev_get_drvdata(dev);
	int ret;

	if (!buf)
		return -EINVAL;

	ret = kstrtobool(buf, &s51xx_pcie->l12_enable);
	if (ret < 0)
		return ret;

	return count;
}

static DEVICE_ATTR_RW(l12_enable);

static struct attribute *l1ss_attrs[] = {
	&dev_attr_l1ss_force.attr,
	&dev_attr_l11_enable.attr,
	&dev_attr_l12_enable.attr,
	NULL,
};

static const struct attribute_group l1ss_group = {
	.attrs = l1ss_attrs,
	.name = "l1ss",
};

static int s51xx_pcie_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	int ret;
	struct s51xx_pcie *s51xx_pcie;
	struct device *dev = &pdev->dev;
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	struct device *mc_dev = mc->dev;
	struct resource *bar0;
	struct pci_bus_region bar0_bus;
	u32 val, db_addr = 0;

	if (pci_is_bridge(pdev))
		return -ENODEV;

	dev_info(dev, "%s EP driver Probe(%s), chNum: %d\n",
			driver->name, __func__, mc->pcie_ch_num);

	s51xx_pcie = devm_kzalloc(dev, sizeof(*s51xx_pcie), GFP_KERNEL);
	if (!s51xx_pcie)
		return -ENOMEM;
	s51xx_pcie->s51xx_pdev = pdev;
	s51xx_pcie->irq_num_base = pdev->irq;
	s51xx_pcie->link_status = 1;
	s51xx_pcie->pcie_channel_num = mc->pcie_ch_num;
#ifdef PIXEL_IOMMU
	s51xx_pcie->track_iommu = rango_iommu_ownership &&
		mc->variant == MODEM_SEC_5400 && mc->pcie_ch_num == 0 &&
		!IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU) &&
		of_machine_is_compatible("google,lga-rango");
	mutex_init(&s51xx_pcie->iommu_ledger.lock);
#endif
	pci_set_drvdata(pdev, s51xx_pcie);

	ret = sysfs_create_group(&pdev->dev.kobj, &l1ss_group);
	if (ret) {
		dev_err(dev, "couldn't create sysfs group for l1ss(%d)\n", ret);
		return ret;
	}

	cpif_pcie_set_google(mc->variant == MODEM_SEC_5400);
	mc->s51xx_pdev = pdev;

	if (mc->variant == MODEM_SEC_5400) {
		ret = setup_iommu_mapping(mc, true);
		if (ret) {
			dev_err(dev, "setup_iommu_mapping failed: %d\n", ret);
#ifdef PIXEL_IOMMU
			if (s51xx_pcie->track_iommu)
				goto err_reset_iommu;
#endif
			goto err_rm_sysfs;
		}
	}

	bar0 = &pdev->resource[0];
	if (resource_type(bar0) != IORESOURCE_MEM || !resource_assigned(bar0)) {
		dev_err(dev, "BAR0 %pR not assigned: no doorbell\n", bar0);
		ret = -ENODEV;
		goto err_reset_iommu;
	}

	if (of_property_read_u32(mc_dev->of_node, "pci_db_addr", &db_addr))
		dev_info(dev, "EP DB base address is not defined!\n");

	if (mc->variant != MODEM_SEC_5400) {
		if (!db_addr) {
			dev_err(dev, "Failed to parse the EP DB base address\n");
			ret = -EINVAL;
			goto err_reset_iommu;
		}
		s51xx_pcie->dbaddr_offset = db_addr & (resource_size(bar0) - 1);
		if (s51xx_pcie->dbaddr_offset + SZ_4 > resource_size(bar0)) {
			dev_err(dev, "doorbell %#x outside BAR0 %pR\n", db_addr, bar0);
			ret = -ENODEV;
			goto err_reset_iommu;
		}
		pcibios_resource_to_bus(pdev->bus, &bar0_bus, bar0);
		s51xx_pcie->dbaddr_base = bar0->start;
		s51xx_pcie->dbaddr_changed_base = lower_32_bits(bar0_bus.start);
		pci_read_config_dword(pdev, PCI_BASE_ADDRESS_0, &val);
		dev_info(dev, "doorbell: BAR0 %pR (bus %#llx, reads %#x) + %#x; pci_db_addr %#x\n",
			 bar0, (unsigned long long)bar0_bus.start, val,
			 s51xx_pcie->dbaddr_offset, db_addr);

		s51xx_pcie_release_bars(pdev);
		s51xx_pcie_fold_bars(pdev, s51xx_pcie->dbaddr_changed_base);
		dev_info(dev, "BARs 2-5 on BAR0's bus address %#x, as stock\n",
			 s51xx_pcie->dbaddr_changed_base);

		mif_info("Set Doorbell register address.\n");
		s51xx_pcie->doorbell_addr = devm_ioremap(&pdev->dev,
				s51xx_pcie->dbaddr_base + s51xx_pcie->dbaddr_offset, SZ_4);
		mif_info("s51xx_pcie.doorbell_addr = %p  (start 0x%lx offset : %lx)\n",
			s51xx_pcie->doorbell_addr, (unsigned long)s51xx_pcie->dbaddr_base,
						(unsigned long)s51xx_pcie->dbaddr_offset);
	} else {
		resource_size_t db_len = min_t(resource_size_t, resource_size(bar0), SZ_64K);

		s51xx_pcie->dbaddr_base = bar0->start;
		s51xx_pcie->doorbell_addr = devm_ioremap(&pdev->dev,
				s51xx_pcie->dbaddr_base, db_len);
		dev_info(dev, "s51xx_pcie.doorbell_addr = %p (phys %#llx, size %#llx)\n",
			 s51xx_pcie->doorbell_addr,
			 (unsigned long long)s51xx_pcie->dbaddr_base,
			 (unsigned long long)db_len);
	}

	if (!s51xx_pcie->doorbell_addr) {
		mif_err("Can't ioremap doorbell address!!!\n");
		ret = -ENOMEM;
		goto err_reset_iommu;
	}

	mif_info("Register PCIE notification LINKDOWN, CPL_TIMEOUT and LINKDOWN_RECOVERY_FAIL events...\n");
	s51xx_pcie->pcie_event.events =
		PCIE_EVENT_LINKDOWN | PCIE_EVENT_CPL_TIMEOUT | PCIE_EVENT_LINKDOWN_RECOVERY_FAIL;
	s51xx_pcie->pcie_event.user = pdev;
	s51xx_pcie->pcie_event.mode = PCIE_TRIGGER_CALLBACK;
	s51xx_pcie->pcie_event.callback = s51xx_pcie_event_cb;
	pcie_register_event(&s51xx_pcie->pcie_event);

	mif_info("Enable PCI device...\n");
	ret = pci_enable_device(pdev);
	if (ret < 0) {
		mif_err("pci_enable_device() failed, rc:%d\n", ret);
		pcie_deregister_event(&s51xx_pcie->pcie_event);
		goto err_reset_iommu;
	}

	pci_set_master(pdev);
	if (mc->variant == MODEM_SEC_5400)
		rango_rpm_pci_probe(dev, RANGO_PCI_REF_RETAINED);

	return 0;

err_reset_iommu:
	if (mc->variant == MODEM_SEC_5400)
		reset_iommu_mapping(mc);
	mc->s51xx_pdev = NULL;
err_rm_sysfs:
	sysfs_remove_group(&pdev->dev.kobj, &l1ss_group);
	return ret;
}

void print_msi_register(struct pci_dev *pdev)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);
	u32 msi_val;

	pci_read_config_dword(pdev, 0x50, &msi_val);
	mif_debug("MSI Control Reg(0x50) : 0x%x\n", msi_val);
	pci_read_config_dword(pdev, 0x54, &msi_val);
	mif_debug("MSI Message Reg(0x54) : 0x%x\n", msi_val);
	pci_read_config_dword(pdev, 0x58, &msi_val);
	mif_debug("MSI MsgData Reg(0x58) : 0x%x\n", msi_val);

	if (msi_val == 0x0) {
		mif_debug("MSI Message Reg == 0x0 - set MSI again!!!\n");

		if (s51xx_pcie->pci_saved_configs != NULL) {
			mif_debug("msi restore\n");
			pci_restore_msi_state(pdev);
		} else {
			mif_debug("[skip] msi restore: saved configs is NULL\n");
		}

		mif_debug("exynos_pcie_msi_init_ext is not implemented\n");
		/* exynos_pcie_msi_init_ext(s51xx_pcie.pcie_channel_num); */

		pci_read_config_dword(pdev, 0x50, &msi_val);
		mif_debug("Recheck - MSI Control Reg : 0x%x (0x50)\n", msi_val);
		pci_read_config_dword(pdev, 0x54, &msi_val);
		mif_debug("Recheck - MSI Message Reg : 0x%x (0x54)\n", msi_val);
		pci_read_config_dword(pdev, 0x58, &msi_val);
		mif_debug("Recheck - MSI MsgData Reg : 0x%x (0x58)\n", msi_val);
	}
}

static void s51xx_pcie_remove(struct pci_dev *pdev)
{
	struct s51xx_pcie *s51xx_pcie = pci_get_drvdata(pdev);
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);

	mif_err("s51xx PCIe Remove!!!\n");

	/*
	 * The MSI vectors are the endpoint's: its per-device MSI domain goes
	 * when the driver core releases the device's resources, right after
	 * this, and must be empty by then. Free the handlers on them, then the
	 * vectors. With the link down the PCI core's config writes and the
	 * controller's DBI writes are dropped by the host driver.
	 */
	pcie_deregister_event(&s51xx_pcie->pcie_event);
	s5100_free_pcie_int(mc);
	pci_free_irq_vectors(pdev);

	/* the pci_dev goes with the bus: nothing may use it after this */
	mc->s51xx_pdev = NULL;

	kfree(s51xx_pcie->first_pci_saved_configs);
	kfree(s51xx_pcie->pci_saved_configs);
	sysfs_remove_group(&pdev->dev.kobj, &l1ss_group);
}

/*
 * Match Samsung modem endpoints across gs201 (0xa5a5) and Laguna S5400i;
 * s51xx_pcie_probe() rejects PCIe Root Port bridges (such as 144d:ecec).
 */
static struct pci_device_id s51xx_pci_id_tbl[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_SAMSUNG, PCI_ANY_ID) },
	{ }
};

MODULE_DEVICE_TABLE(pci, s51xx_pci_id_tbl);

static struct pci_driver s51xx_driver = {
	.name = "s51xx",
	.id_table = s51xx_pci_id_tbl,
	.probe = s51xx_pcie_probe,
	.remove = s51xx_pcie_remove,
};

/*
 * Initialize PCIe s51xx EP driver.
 */
int s51xx_pcie_init(struct modem_ctl *mc)
{
	int ret;
	int ch_num = mc->pcie_ch_num;

	mif_info("Register PCIE drvier for s51xx.(chNum: %d, mc: 0x%p)\n", ch_num, mc);

	mc->pci_driver = s51xx_driver;

	ret = pci_register_driver(&mc->pci_driver);
	if (ret < 0) {
		mif_err("pci_register_driver() failed, rc:%d\n", ret);
		return ret;
	}

	/*
	 * The endpoint probes from pci_register_driver(). If it did not bind
	 * (no endpoint, or the probe failed), take the driver away again:
	 * register_pcie() calls this on every power-on until the endpoint
	 * has bound, and a second registration of the same driver fails
	 * with -EBUSY and never probes.
	 */
	if (!mc->s51xx_pdev) {
		mif_err("no s51xx endpoint bound; driver unregistered\n");
		pci_unregister_driver(&mc->pci_driver);
		return -ENODEV;
	}

	return 0;
}
