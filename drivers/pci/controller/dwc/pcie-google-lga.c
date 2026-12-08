// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe host controller driver for Google Laguna (Tensor G5) SoCs.
 *
 * Clean-room DesignWare PCIe Root Complex glue managing CPM clocks/resets,
 * HSIO power domains, PHY SRAM initialization handshake, endpoint pwrctrl,
 * on-demand endpoint link lifecycle, inbound ATU windows, and LTSSM bring-up.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_pci.h>
#include <linux/pci.h>
#include <linux/pci-pwrctrl.h>
#include <linux/pci_regs.h>
#define __PCIE_GOOGLE_LGA_IMPL
#include <linux/pcie_google_if.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/rango-reboot.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <soc/google/clk-cpm.h>

#include "../../pci.h"
#include "../../pcie/portdrv.h"
#include "pcie-designware.h"

#define LGA_PCIE_S5400_ROM_DEVICE_ID	0xa5a5U
#define LGA_PCIE_S5400_ROM_MSI_CTRL	(0x50 + PCI_MSI_FLAGS)

#define LGA_PCIE_SII_RST_STS		0x1c
#define LGA_PCIE_SII_SMLH_REQ_RST_NOT	BIT(1)
#define LGA_PCIE_SII_PM_MSG		0x24
#define LGA_PCIE_SII_PME_TURNOFF	BIT(0)
#define LGA_PCIE_SII_PME_TO_ACK		BIT(7)
#define LGA_PCIE_SII_PM_STATE		0x28
#define LGA_PCIE_SII_LTSSM_MASK		GENMASK(8, 3)
#define LGA_PCIE_SII_IN_L2		BIT(14)
#define LGA_PCIE_SII_PWR_CTRL		0x2c
#define LGA_PCIE_SII_L1_PWRGATE		BIT(11)

#define LGA_PCIE_TOP_CTRL		0x00
#define LGA_PCIE_TOP_PHY_RST_DONE	BIT(0)
#define LGA_PCIE_TOP_EXT_LD_DONE	BIT(23)

#define LGA_PCIE_TOP_STATUS		0x10
#define LGA_PCIE_TOP_PHY_INIT_DONE	BIT(2)

#define LGA_PCIE_TOP_LTSSM_CTRL		0x14
#define LGA_PCIE_TOP_LTSSM_EN		BIT(0)

#define LGA_PCIE_TOP_LINK_STS		0x18
#define LGA_PCIE_TOP_LINK_UP_MASK	GENMASK(7, 6)

#define LGA_PCIE_TOP_AXI_CTRL		0x24
#define LGA_PCIE_TOP_AXI_MASK		GENMASK(5, 0)
#define LGA_PCIE_TOP_AXI_VAL		0x9

#define LGA_PCIE_TOP_RESET_STATUS	0x38
#define LGA_PCIE_TOP_APP_INIT_RST	BIT(27)

#define LGA_PCIE_DBI_RX_Q_CTRL		0x748
#define LGA_PCIE_DBI_RX_Q_CREDITS	GENMASK(11, 0)
#define LGA_PCIE_DBI_LINK_TIMEOUT	0x8d4

#define LGA_PCIE_L1SS_MASK		0xff0400ffU
#define LGA_PCIE_L1SS_VAL		0x00513c00U

#define LGA_PCIE_PHY_INIT_POLL_US	100
#define LGA_PCIE_PHY_INIT_TIMEOUT_US	USEC_PER_SEC
#define LGA_PCIE_DEFAULT_PERST_US	20000
#define LGA_PCIE_LINK_RETRIES		10
#define LGA_PCIE_LINK_WAIT_RETRIES	4800
#define LGA_PCIE_LINK_WAIT_US		10
#define LGA_PCIE_RETRAIN_TIMEOUT_US	USEC_PER_SEC
#define LGA_PCIE_SPEED_WAIT_US		10
#define LGA_PCIE_SPEED_WAIT_RETRIES	10000
#define LGA_PCIE_L2_ACK_POLL_US		10
#define LGA_PCIE_L2_ACK_TIMEOUT_US	20000
#define LGA_PCIE_L2_STATE_POLL_US	10
#define LGA_PCIE_L2_STATE_TIMEOUT_US	USEC_PER_SEC
#define LGA_PCIE_L0_STATE_TIMEOUT_US	100000

enum lga_pcie_link_state {
	LGA_LINK_L0 = 0,
	LGA_LINK_RECOVERY = 1,
	LGA_LINK_L0S = 2,
	LGA_LINK_L1 = 3,
	LGA_LINK_L11 = 4,
	LGA_LINK_L12 = 5,
	LGA_LINK_L2 = 6,
	LGA_LINK_UNKNOWN = 7,
};

enum lga_pcie_recovery_flags {
	LGA_REC_CPL_TIMEOUT = 0,
	LGA_REC_LINK_DOWN,
};

struct google_lga_pcie {
	struct dw_pcie pci;
	struct list_head node;
	void __iomem *sii;
	void __iomem *top;
	struct clk *phy_fw_clk;
	struct clk *aux_clk;
	struct reset_control *rst_init;
	struct reset_control *rst_perst;
	struct reset_control *rst_app_hold;
	struct reset_control *rst_power_up;
	struct gpio_desc *perstn_gpio;
	struct mutex link_lock; /* serializes RC poweron/poweroff/speed transitions */
	spinlock_t state_lock; /* guards powered_on, is_link_up, recovery_flags */
	raw_spinlock_t cfg_lock; /* serializes on-demand config access with powerdown */
	struct pci_ops *orig_root_ops;
	struct pci_ops *orig_child_ops;
	struct pci_saved_state *saved_state;
	google_pcie_callback_func cb_func;
	void *cb_priv;
	int domain;
	u8 max_link_speed;
	u8 max_link_width;
	u8 target_link_speed;
	u8 current_link_speed;
	u8 current_link_width;
	u32 perst_delay_us;
	u32 posted_rx_q_credits;
	u32 link_timeout_ms;
	bool has_link_timeout;
	bool has_phy_sram;
	bool skip_link_eq;
	bool l1_pwrgate_disable;
	bool allow_suspend_in_linkup;
	bool on_demand;
	bool s5400_rom_msi_quirk;
	bool poweron_active;
	bool enumeration_done;
	bool auto_gate_enabled;
	bool clocks_enabled;
	bool powered_on;
	bool cfg_powered;
	bool is_link_up;
	bool msi_irqs_enabled;
	bool cpl_irq_enabled;
	bool link_down_irq_enabled;
	bool pwrctrl_created;
	bool checked_poweroff;
	bool checked_perst;
	bool resident_stop_frozen;
	bool stop_msi_verified;
	int poweroff_hw_ret;
	int poweroff_pm_ret;
	unsigned long recovery_flags;
	int cpl_timeout_irq;
	int link_down_irq;
	atomic_t cpl_timeout_cnt;
	atomic_t link_down_cnt;
};

#define to_google_lga_pcie(x) container_of((x), struct google_lga_pcie, pci)

static struct platform_driver google_lga_pcie_driver;

static LIST_HEAD(google_lga_pcie_list);
static DEFINE_SPINLOCK(google_lga_pcie_list_lock);

static struct google_lga_pcie *google_lga_pcie_find(int domain)
{
	struct google_lga_pcie *lga;
	unsigned long flags;

	spin_lock_irqsave(&google_lga_pcie_list_lock, flags);
	list_for_each_entry(lga, &google_lga_pcie_list, node) {
		if (lga->domain == domain) {
			spin_unlock_irqrestore(&google_lga_pcie_list_lock, flags);
			return lga;
		}
	}
	spin_unlock_irqrestore(&google_lga_pcie_list_lock, flags);

	return NULL;
}

static bool google_lga_pcie_in_recovery(const struct google_lga_pcie *lga)
{
	return test_bit(LGA_REC_CPL_TIMEOUT, &lga->recovery_flags) ||
	       test_bit(LGA_REC_LINK_DOWN, &lga->recovery_flags);
}

static u32 google_lga_pcie_read_dbi(struct dw_pcie *pci, void __iomem *base,
				    u32 reg, size_t size)
{
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	unsigned long flags;
	u32 val = ~0U;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (lga->powered_on)
		dw_pcie_read(base + reg, size, &val);
	spin_unlock_irqrestore(&lga->state_lock, flags);

	return val;
}

static void google_lga_pcie_write_dbi(struct dw_pcie *pci, void __iomem *base,
				      u32 reg, size_t size, u32 val)
{
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	unsigned long flags;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (lga->powered_on)
		dw_pcie_write(base + reg, size, val);
	spin_unlock_irqrestore(&lga->state_lock, flags);
}

static enum lga_pcie_link_state
google_lga_pcie_get_link_state(struct google_lga_pcie *lga)
{
	unsigned long flags;
	u32 pm_state;
	u32 ltssm;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->powered_on) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return LGA_LINK_L2;
	}
	pm_state = readl(lga->sii + LGA_PCIE_SII_PM_STATE);
	spin_unlock_irqrestore(&lga->state_lock, flags);

	if (pm_state & LGA_PCIE_SII_IN_L2)
		return LGA_LINK_L2;

	ltssm = FIELD_GET(LGA_PCIE_SII_LTSSM_MASK, pm_state);
	if (ltssm == DW_PCIE_LTSSM_L0)
		return LGA_LINK_L0;
	if (ltssm >= DW_PCIE_LTSSM_CFG_LINKWD_START &&
	    ltssm <= DW_PCIE_LTSSM_CFG_IDLE)
		return LGA_LINK_RECOVERY;
	if (ltssm >= DW_PCIE_LTSSM_RCVRY_LOCK &&
	    ltssm <= DW_PCIE_LTSSM_RCVRY_EQ3)
		return LGA_LINK_RECOVERY;
	if (ltssm == DW_PCIE_LTSSM_L0S)
		return LGA_LINK_L0S;
	if (ltssm == DW_PCIE_LTSSM_L1_IDLE ||
	    ltssm == DW_PCIE_LTSSM_L123_SEND_EIDLE)
		return LGA_LINK_L1;
	if (ltssm == DW_PCIE_LTSSM_L2_IDLE || ltssm == DW_PCIE_LTSSM_L2_WAKE)
		return LGA_LINK_L2;

	return LGA_LINK_UNKNOWN;
}

static enum dw_pcie_ltssm google_lga_pcie_get_ltssm(struct dw_pcie *pci)
{
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	unsigned long flags;
	u32 pm_state;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->powered_on) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return DW_PCIE_LTSSM_DETECT_QUIET;
	}
	pm_state = readl(lga->sii + LGA_PCIE_SII_PM_STATE);
	spin_unlock_irqrestore(&lga->state_lock, flags);

	return FIELD_GET(LGA_PCIE_SII_LTSSM_MASK, pm_state);
}

static int google_lga_pcie_set_auto_gate(struct google_lga_pcie *lga, bool enable)
{
	int ret;

	if (!IS_ENABLED(CONFIG_GOOGLE_CPM_CLK) || !lga->phy_fw_clk)
		return 0;
	if (lga->auto_gate_enabled == enable)
		return 0;

	ret = goog_cpm_clk_toggle_auto_gate(lga->phy_fw_clk, enable);
	if (ret) {
		dev_warn(lga->pci.dev, "CPM auto-gate(%d) failed: %d\n",
			 enable, ret);
		return ret;
	}

	lga->auto_gate_enabled = enable;
	return 0;
}

static void google_lga_pcie_set_msi_irqs(struct google_lga_pcie *lga, bool enable)
{
	struct dw_pcie_rp *pp = &lga->pci.pp;
	unsigned int num_ctrls;
	unsigned int i;

	if (!lga->on_demand || lga->msi_irqs_enabled == enable)
		return;

	num_ctrls = pp->num_vectors / MAX_MSI_IRQS_PER_CTRL;
	for (i = 0; i < num_ctrls && i < MAX_MSI_CTRLS; i++) {
		if (pp->msi_irq[i] <= 0)
			continue;
		if (enable)
			enable_irq(pp->msi_irq[i]);
		else
			disable_irq(pp->msi_irq[i]);
	}
	lga->msi_irqs_enabled = enable;
}

static void google_lga_pcie_set_err_irqs(struct google_lga_pcie *lga, bool enable)
{
	if (enable) {
		if (lga->cpl_timeout_irq > 0 && !lga->cpl_irq_enabled) {
			irq_set_irqchip_state(lga->cpl_timeout_irq,
					      IRQCHIP_STATE_PENDING, false);
			enable_irq(lga->cpl_timeout_irq);
			lga->cpl_irq_enabled = true;
		}
		if (lga->link_down_irq > 0 && !lga->link_down_irq_enabled) {
			irq_set_irqchip_state(lga->link_down_irq,
					      IRQCHIP_STATE_PENDING, false);
			enable_irq(lga->link_down_irq);
			lga->link_down_irq_enabled = true;
		}
		return;
	}

	if (lga->cpl_timeout_irq > 0 && lga->cpl_irq_enabled) {
		disable_irq(lga->cpl_timeout_irq);
		lga->cpl_irq_enabled = false;
	}
	if (lga->link_down_irq > 0 && lga->link_down_irq_enabled) {
		disable_irq(lga->link_down_irq);
		lga->link_down_irq_enabled = false;
	}
}

static int google_lga_pcie_assert_resets(struct google_lga_pcie *lga)
{
	int ret, perst_ret, power_ret, init_ret;

	ret = reset_control_assert(lga->rst_app_hold);
	perst_ret = reset_control_assert(lga->rst_perst);
	power_ret = reset_control_assert(lga->rst_power_up);
	init_ret = reset_control_assert(lga->rst_init);
	return ret ?: perst_ret ?: power_ret ?: init_ret;
}

static void google_lga_pcie_disable_clocks(struct google_lga_pcie *lga)
{
	if (!lga->clocks_enabled)
		return;

	clk_disable_unprepare(lga->phy_fw_clk);
	clk_disable_unprepare(lga->aux_clk);
	lga->clocks_enabled = false;
}

static void google_lga_pcie_configure_dbi(struct google_lga_pcie *lga)
{
	struct dw_pcie *pci = &lga->pci;
	u16 l1ss;
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);

	if (lga->has_link_timeout)
		dw_pcie_writel_dbi(pci, LGA_PCIE_DBI_LINK_TIMEOUT,
				   lga->link_timeout_ms);

	l1ss = dw_pcie_find_ext_capability(pci, PCI_EXT_CAP_ID_L1SS);
	if (l1ss) {
		val = dw_pcie_readl_dbi(pci, l1ss + PCI_L1SS_CTL1);
		val = (val & LGA_PCIE_L1SS_MASK) | LGA_PCIE_L1SS_VAL;
		dw_pcie_writel_dbi(pci, l1ss + PCI_L1SS_CTL1, val);
	}

	if (lga->skip_link_eq) {
		val = dw_pcie_readl_dbi(pci, GEN3_RELATED_OFF);
		val |= GEN3_RELATED_OFF_GEN3_EQ_DISABLE;
		dw_pcie_writel_dbi(pci, GEN3_RELATED_OFF, val);
	}

	if (lga->posted_rx_q_credits) {
		val = dw_pcie_readl_dbi(pci, LGA_PCIE_DBI_RX_Q_CTRL);
		val &= ~LGA_PCIE_DBI_RX_Q_CREDITS;
		val |= FIELD_PREP(LGA_PCIE_DBI_RX_Q_CREDITS,
				  lga->posted_rx_q_credits);
		dw_pcie_writel_dbi(pci, LGA_PCIE_DBI_RX_Q_CTRL, val);
	}

	dw_pcie_dbi_ro_wr_dis(pci);
}

/* A zero deadline keeps the existing normal provider call behavior. */
static bool google_lga_pcie_has_time(u64 deadline_ns, u64 duration_ns)
{
	u64 now;

	if (!deadline_ns)
		return true;
	now = ktime_get_boottime_ns();
	return deadline_ns > now && deadline_ns - now > duration_ns;
}

static int google_lga_pcie_power_up_hw_scoped(struct google_lga_pcie *lga, u64 deadline_ns)
{
	struct device *dev = lga->pci.dev;
	unsigned long flags;
	u32 val;
	int ret;

	if (READ_ONCE(lga->resident_stop_frozen))
		return -ESHUTDOWN;
	lga->checked_poweroff = false;
	lga->checked_perst = false;

	ret = clk_prepare_enable(lga->aux_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(lga->phy_fw_clk);
	if (ret) {
		clk_disable_unprepare(lga->aux_clk);
		return ret;
	}
	lga->clocks_enabled = true;

	ret = pinctrl_pm_select_default_state(dev);
	if (ret)
		goto err_disable_clks;

	google_lga_pcie_assert_resets(lga);

	ret = reset_control_deassert(lga->rst_init);
	if (ret)
		goto err_assert_resets;

	ret = reset_control_deassert(lga->rst_power_up);
	if (ret)
		goto err_assert_resets;

	ret = reset_control_deassert(lga->rst_perst);
	if (ret)
		goto err_assert_resets;

	if (lga->has_phy_sram) {
		unsigned int timeout_us = LGA_PCIE_PHY_INIT_TIMEOUT_US;

		if (deadline_ns) {
			u64 now = ktime_get_boottime_ns();

			if (deadline_ns <= now || deadline_ns - now < NSEC_PER_USEC) {
				ret = -ETIMEDOUT;
				goto err_assert_resets;
			}
			timeout_us = min_t(u64, timeout_us, (deadline_ns - now) / NSEC_PER_USEC);
		}
		ret = readl_poll_timeout(lga->top + LGA_PCIE_TOP_STATUS, val,
					 (val & LGA_PCIE_TOP_PHY_INIT_DONE) &&
					 (!deadline_ns || val != U32_MAX),
					 LGA_PCIE_PHY_INIT_POLL_US,
					 timeout_us);
		if (ret) {
			dev_err(dev, "PHY SRAM init timeout (status=%#x)\n", val);
			goto err_assert_resets;
		}

		val = readl(lga->top + LGA_PCIE_TOP_CTRL);
		val |= LGA_PCIE_TOP_EXT_LD_DONE;
		writel(val, lga->top + LGA_PCIE_TOP_CTRL);
	}

	if (!google_lga_pcie_has_time(deadline_ns, 0)) {
		ret = -ETIMEDOUT;
		goto err_assert_resets;
	}

	val = readl(lga->top + LGA_PCIE_TOP_CTRL);
	val |= LGA_PCIE_TOP_PHY_RST_DONE;
	writel(val, lga->top + LGA_PCIE_TOP_CTRL);

	ret = reset_control_deassert(lga->rst_app_hold);
	if (ret)
		goto err_assert_resets;

	val = readl(lga->top + LGA_PCIE_TOP_AXI_CTRL);
	val = (val & ~LGA_PCIE_TOP_AXI_MASK) | LGA_PCIE_TOP_AXI_VAL;
	writel(val, lga->top + LGA_PCIE_TOP_AXI_CTRL);

	if (lga->l1_pwrgate_disable) {
		val = readl(lga->sii + LGA_PCIE_SII_PWR_CTRL);
		val &= ~LGA_PCIE_SII_L1_PWRGATE;
		writel(val, lga->sii + LGA_PCIE_SII_PWR_CTRL);
	}

	spin_lock_irqsave(&lga->state_lock, flags);
	lga->powered_on = true;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	raw_spin_lock_irqsave(&lga->cfg_lock, flags);
	WRITE_ONCE(lga->cfg_powered, true);
	raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);

	google_lga_pcie_configure_dbi(lga);
	return 0;

err_assert_resets:
	google_lga_pcie_assert_resets(lga);
	pinctrl_pm_select_idle_state(dev);
err_disable_clks:
	google_lga_pcie_disable_clocks(lga);
	return ret;
}

static int google_lga_pcie_power_up_hw(struct google_lga_pcie *lga)
{
	return google_lga_pcie_power_up_hw_scoped(lga, 0);
}

static struct google_lga_pcie *google_lga_pcie_from_bus(struct pci_bus *bus)
{
	struct dw_pcie_rp *pp = bus->sysdata;

	return to_google_lga_pcie(to_dw_pcie_from_pp(pp));
}

static struct pci_ops *google_lga_pcie_orig_ops(struct google_lga_pcie *lga,
						struct pci_bus *bus)
{
	return pci_is_root_bus(bus) ? lga->orig_root_ops : lga->orig_child_ops;
}

static void __iomem *google_lga_pcie_pci_map_bus(struct pci_bus *bus,
						 unsigned int devfn, int where)
{
	struct google_lga_pcie *lga = google_lga_pcie_from_bus(bus);
	struct pci_ops *orig_ops = google_lga_pcie_orig_ops(lga, bus);

	if (!READ_ONCE(lga->cfg_powered) || !orig_ops || !orig_ops->map_bus)
		return NULL;

	return orig_ops->map_bus(bus, devfn, where);
}

static int google_lga_pcie_pci_cfg_access(struct pci_bus *bus,
					  unsigned int devfn, int where,
					  int size, u32 *val, bool write)
{
	struct google_lga_pcie *lga = google_lga_pcie_from_bus(bus);
	struct pci_ops *orig_ops = google_lga_pcie_orig_ops(lga, bus);
	unsigned long flags;
	u32 id;
	int ret;

	raw_spin_lock_irqsave(&lga->cfg_lock, flags);
	if (!lga->cfg_powered || !orig_ops ||
	    (write ? !orig_ops->write : !orig_ops->read)) {
		raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);
		if (!write)
			*val = ~0U;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}
	ret = write ? orig_ops->write(bus, devfn, where, size, *val) :
		      orig_ops->read(bus, devfn, where, size, val);

	/*
	 * The Samsung boot ROM reports one MSI vector. The stock Laguna
	 * controller reports MMC=4 (16 vectors) for this function so the
	 * modem driver can allocate its six boot and data interrupts.
	 * Adjust only the returned capability, leaving config writes to PCI.
	 */
	if (ret == PCIBIOS_SUCCESSFUL && !write && lga->s5400_rom_msi_quirk &&
	    bus->parent && pci_is_root_bus(bus->parent) &&
	    devfn == PCI_DEVFN(0, 0) && where == LGA_PCIE_S5400_ROM_MSI_CTRL &&
	    size == sizeof(u16) && !(*val & PCI_MSI_FLAGS_QMASK) &&
	    orig_ops->read(bus, devfn, PCI_VENDOR_ID, sizeof(u32), &id) ==
	    PCIBIOS_SUCCESSFUL &&
	    id == (LGA_PCIE_S5400_ROM_DEVICE_ID << 16 | PCI_VENDOR_ID_SAMSUNG))
		*val |= FIELD_PREP(PCI_MSI_FLAGS_QMASK, 4);

	raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);

	return ret;
}

static int google_lga_pcie_pci_cfg_read(struct pci_bus *bus, unsigned int devfn,
					int where, int size, u32 *val)
{
	return google_lga_pcie_pci_cfg_access(bus, devfn, where, size, val,
						false);
}

static int google_lga_pcie_pci_cfg_write(struct pci_bus *bus,
					 unsigned int devfn, int where,
					 int size, u32 val)
{
	return google_lga_pcie_pci_cfg_access(bus, devfn, where, size, &val,
						true);
}

static struct pci_ops google_lga_pcie_pci_ops = {
	.map_bus = google_lga_pcie_pci_map_bus,
	.read = google_lga_pcie_pci_cfg_read,
	.write = google_lga_pcie_pci_cfg_write,
};

static void google_lga_pcie_override_child_bus_ops(struct pci_bus *bus)
{
	struct pci_bus *child;

	list_for_each_entry(child, &bus->children, node) {
		pci_bus_set_ops(child, &google_lga_pcie_pci_ops);
		google_lga_pcie_override_child_bus_ops(child);
	}
}

static int google_lga_pcie_setup_rc(struct google_lga_pcie *lga)
{
	struct dw_pcie_rp *pp = &lga->pci.pp;
	int ret;

	if (!lga->orig_child_ops)
		return dw_pcie_setup_rc(pp);

	/*
	 * dw_pcie_setup_rc() skips dw_pcie_iatu_setup() unless child_ops is
	 * dw_child_pcie_ops; temporarily expose orig_child_ops under
	 * pci_rescan_remove_lock so ATU windows are programmed on power-on.
	 */
	pp->bridge->child_ops = lga->orig_child_ops;
	ret = dw_pcie_setup_rc(pp);
	pp->bridge->child_ops = &google_lga_pcie_pci_ops;

	return ret;
}

static int google_lga_pcie_power_down_hw(struct google_lga_pcie *lga, bool verify_perst)
{
	struct device *dev = lga->pci.dev;
	unsigned long flags;
	int gate_ret, pinctrl_ret, reset_ret, perst_ret = -ENODEV;

	raw_spin_lock_irqsave(&lga->cfg_lock, flags);
	WRITE_ONCE(lga->cfg_powered, false);
	raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);

	spin_lock_irqsave(&lga->state_lock, flags);
	lga->powered_on = false;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	gate_ret = google_lga_pcie_set_auto_gate(lga, false);

	/*
	 * Keep the existing shutdown sequence even when PERST cannot be
	 * verified. Capture the pad readback before putting the PM reference.
	 */
	lga->checked_perst = false;
	if (lga->perstn_gpio)
		perst_ret = gpiod_set_value_cansleep(lga->perstn_gpio, 1);

	pinctrl_ret = pinctrl_pm_select_idle_state(dev);
	reset_ret = google_lga_pcie_assert_resets(lga);
	if (verify_perst && !perst_ret && !pinctrl_ret && gpiod_is_active_low(lga->perstn_gpio)) {
		perst_ret = gpiod_get_raw_value_cansleep(lga->perstn_gpio);
		lga->checked_perst = perst_ret == 0;
	}
	google_lga_pcie_disable_clocks(lga);
	return gate_ret ?: pinctrl_ret ?: reset_ret;
}

static irqreturn_t google_lga_pcie_cpl_timeout_isr(int irq, void *data)
{
	struct google_lga_pcie *lga = data;
	unsigned long flags;

	atomic_inc(&lga->cpl_timeout_cnt);

	if (!lga->on_demand) {
		dev_warn_ratelimited(lga->pci.dev,
				     "PCIe completion timeout event (%d)\n",
				     atomic_read(&lga->cpl_timeout_cnt));
		return IRQ_HANDLED;
	}

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->is_link_up) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return IRQ_NONE;
	}
	if (google_lga_pcie_in_recovery(lga)) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return IRQ_HANDLED;
	}

	lga->is_link_up = false;
	set_bit(LGA_REC_CPL_TIMEOUT, &lga->recovery_flags);
	if (lga->link_down_irq > 0)
		disable_irq_nosync(lga->link_down_irq);
	spin_unlock_irqrestore(&lga->state_lock, flags);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t google_lga_pcie_cpl_timeout_thread(int irq, void *data)
{
	struct google_lga_pcie *lga = data;

	dev_warn(lga->pci.dev, "PCIe completion timeout event (%d)\n",
		 atomic_read(&lga->cpl_timeout_cnt));
	if (lga->cb_func)
		lga->cb_func(GPCIE_CB_CPL_TIMEOUT, lga->cb_priv);

	return IRQ_HANDLED;
}

static irqreturn_t google_lga_pcie_link_down_isr(int irq, void *data)
{
	struct google_lga_pcie *lga = data;
	unsigned long flags;
	u32 val;

	atomic_inc(&lga->link_down_cnt);

	if (!lga->on_demand) {
		dev_warn_ratelimited(lga->pci.dev,
				     "PCIe link down event (%d)\n",
				     atomic_read(&lga->link_down_cnt));
		return IRQ_HANDLED;
	}

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->is_link_up || !lga->powered_on) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return IRQ_NONE;
	}

	val = readl(lga->sii + LGA_PCIE_SII_RST_STS);
	if (val & LGA_PCIE_SII_SMLH_REQ_RST_NOT) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return IRQ_NONE;
	}

	if (google_lga_pcie_in_recovery(lga)) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return IRQ_HANDLED;
	}

	lga->is_link_up = false;
	set_bit(LGA_REC_LINK_DOWN, &lga->recovery_flags);
	disable_irq_nosync(lga->link_down_irq);
	spin_unlock_irqrestore(&lga->state_lock, flags);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t google_lga_pcie_link_down_thread(int irq, void *data)
{
	struct google_lga_pcie *lga = data;

	dev_warn(lga->pci.dev, "PCIe link down event (%d)\n",
		 atomic_read(&lga->link_down_cnt));
	if (lga->cb_func)
		lga->cb_func(GPCIE_CB_LINK_DOWN, lga->cb_priv);

	return IRQ_HANDLED;
}

static int google_lga_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	struct device *dev = pci->dev;
	int ret;

	/* Hold PERST# active (low) while bringing up supplies, clocks, and PHY. */
	if (lga->perstn_gpio)
		gpiod_set_value_cansleep(lga->perstn_gpio, 1);

	if (!lga->on_demand) {
		ret = pci_pwrctrl_create_devices(dev);
		if (ret)
			return ret;
		lga->pwrctrl_created = true;

		if (!pp->skip_pwrctrl_off) {
			ret = pci_pwrctrl_power_on_devices(dev);
			if (ret)
				goto err_pwrctrl_destroy;
		}
	}

	ret = google_lga_pcie_power_up_hw(lga);
	if (ret)
		goto err_pwrctrl_off;

	if (lga->on_demand && !pp->ecam_enabled) {
		lga->orig_root_ops = pp->bridge->ops;
		lga->orig_child_ops = pp->bridge->child_ops;
		pp->bridge->ops = &google_lga_pcie_pci_ops;
	}

	return 0;

err_pwrctrl_off:
	if (lga->pwrctrl_created && !pp->skip_pwrctrl_off)
		pci_pwrctrl_power_off_devices(dev);
err_pwrctrl_destroy:
	if (lga->pwrctrl_created && ret != -EPROBE_DEFER) {
		pci_pwrctrl_destroy_devices(dev);
		lga->pwrctrl_created = false;
	}
	return ret;
}

static void google_lga_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);

	if (lga->on_demand) {
		if (!pp->ecam_enabled && lga->orig_child_ops) {
			pci_lock_rescan_remove();
			pp->bridge->child_ops = &google_lga_pcie_pci_ops;
			if (pp->bridge->bus)
				google_lga_pcie_override_child_bus_ops(pp->bridge->bus);
			pci_unlock_rescan_remove();
		}
		lga->msi_irqs_enabled = true;
		return;
	}

	google_lga_pcie_set_auto_gate(lga, true);
	google_lga_pcie_set_err_irqs(lga, true);
}

static void google_lga_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	struct device *dev = pci->dev;

	google_lga_pcie_set_err_irqs(lga, false);
	google_lga_pcie_set_msi_irqs(lga, false);
	if (lga->powered_on)
		google_lga_pcie_power_down_hw(lga, false);

	if (lga->pwrctrl_created) {
		if (!pp->skip_pwrctrl_off)
			pci_pwrctrl_power_off_devices(dev);
		pci_pwrctrl_destroy_devices(dev);
		lga->pwrctrl_created = false;
	}
}

static bool google_lga_pcie_link_up(struct dw_pcie *pci)
{
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	unsigned long flags;
	u32 top_sts;
	u32 dbg1;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->powered_on) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return false;
	}
	top_sts = readl(lga->top + LGA_PCIE_TOP_LINK_STS);
	dbg1 = readl(pci->dbi_base + PCIE_PORT_DEBUG1);
	spin_unlock_irqrestore(&lga->state_lock, flags);

	if ((top_sts & LGA_PCIE_TOP_LINK_UP_MASK) != LGA_PCIE_TOP_LINK_UP_MASK)
		return false;

	return !(dbg1 & PCIE_PORT_DEBUG1_LINK_IN_TRAINING);
}

static int google_lga_pcie_start_link_scoped(struct dw_pcie *pci, bool checked)
{
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	u32 val;

	if (lga->on_demand && !lga->poweron_active)
		return 0;

	if (lga->perstn_gpio) {
		int ret = gpiod_set_value_cansleep(lga->perstn_gpio, 0);

		if (checked && ret)
			return ret;
		usleep_range(lga->perst_delay_us, lga->perst_delay_us + 2000);
	}

	val = readl(lga->top + LGA_PCIE_TOP_LTSSM_CTRL);
	val |= LGA_PCIE_TOP_LTSSM_EN;
	writel(val, lga->top + LGA_PCIE_TOP_LTSSM_CTRL);

	return 0;
}

static int google_lga_pcie_start_link(struct dw_pcie *pci)
{
	return google_lga_pcie_start_link_scoped(pci, false);
}

static void google_lga_pcie_stop_link(struct dw_pcie *pci)
{
	struct google_lga_pcie *lga = to_google_lga_pcie(pci);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->powered_on) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return;
	}
	val = readl(lga->top + LGA_PCIE_TOP_LTSSM_CTRL);
	val &= ~LGA_PCIE_TOP_LTSSM_EN;
	writel(val, lga->top + LGA_PCIE_TOP_LTSSM_CTRL);
	spin_unlock_irqrestore(&lga->state_lock, flags);
}

static void google_lga_pcie_fetch_speed_width(struct google_lga_pcie *lga)
{
	struct dw_pcie *pci = &lga->pci;
	u8 cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 lnksta = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKSTA);

	lga->current_link_speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, lnksta);
	lga->current_link_width = FIELD_GET(PCI_EXP_LNKSTA_NLW, lnksta);
}

static int google_lga_pcie_retrain_link(struct dw_pcie *pci, u64 deadline_ns)
{
	u8 cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	unsigned int timeout_us = LGA_PCIE_RETRAIN_TIMEOUT_US;
	u16 lnkctl, lnksta;
	int ret;

	if (deadline_ns) {
		u64 now = ktime_get_boottime_ns();

		if (deadline_ns <= now || deadline_ns - now < NSEC_PER_USEC)
			return -ETIMEDOUT;
		timeout_us = min_t(u64, timeout_us, (deadline_ns - now) / NSEC_PER_USEC);
	}

	lnkctl = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKCTL);
	lnkctl |= PCI_EXP_LNKCTL_RL;
	dw_pcie_writew_dbi(pci, cap + PCI_EXP_LNKCTL, lnkctl);

	ret = read_poll_timeout(dw_pcie_readw_dbi, lnksta,
				!(lnksta & PCI_EXP_LNKSTA_LT), 100,
				timeout_us, false, pci,
				cap + PCI_EXP_LNKSTA);
	return ret;
}

static int google_lga_pcie_wait_link_fast(struct google_lga_pcie *lga, u64 deadline_ns)
{
	unsigned int i;

	for (i = 0; i < LGA_PCIE_LINK_WAIT_RETRIES; i++) {
		if (!google_lga_pcie_has_time(deadline_ns, 0))
			return -ETIMEDOUT;
		if (google_lga_pcie_link_up(&lga->pci))
			return 0;
		usleep_range(LGA_PCIE_LINK_WAIT_US, LGA_PCIE_LINK_WAIT_US + 2);
	}

	return -ETIMEDOUT;
}

static void google_lga_pcie_send_pme_turn_off(struct google_lga_pcie *lga)
{
	u32 val;
	int ret;

	val = readl(lga->sii + LGA_PCIE_SII_PM_MSG);
	val |= LGA_PCIE_SII_PME_TURNOFF;
	writel(val, lga->sii + LGA_PCIE_SII_PM_MSG);
	val &= ~LGA_PCIE_SII_PME_TURNOFF;
	writel(val, lga->sii + LGA_PCIE_SII_PM_MSG);

	ret = readl_poll_timeout(lga->sii + LGA_PCIE_SII_PM_MSG, val,
				 val & LGA_PCIE_SII_PME_TO_ACK,
				 LGA_PCIE_L2_ACK_POLL_US,
				 LGA_PCIE_L2_ACK_TIMEOUT_US);
	if (!ret)
		writel(LGA_PCIE_SII_PME_TO_ACK, lga->sii + LGA_PCIE_SII_PM_MSG);

	read_poll_timeout(google_lga_pcie_get_link_state, val,
			  val == LGA_LINK_L2, LGA_PCIE_L2_STATE_POLL_US,
			  LGA_PCIE_L2_STATE_TIMEOUT_US, false, lga);
}

static int google_lga_pcie_rc_poweron_locked(struct google_lga_pcie *lga, u64 deadline_ns)
{
	struct device *dev;
	struct dw_pcie *pci;
	struct pci_bus *bus;
	struct pci_dev *rc_dev;
	unsigned long flags;
	bool link_up = false;
	int attempt;
	int ret;

	lockdep_assert_held(&lga->link_lock);
	dev = lga->pci.dev;
	pci = &lga->pci;
	if (!google_lga_pcie_has_time(deadline_ns, 0))
		return -ETIMEDOUT;

	if (lga->resident_stop_frozen || pci->pp.stop_msi_bank0) {
		ret = -ESHUTDOWN;
		goto unlock;
	}
	if (lga->is_link_up) {
		ret = -EINVAL;
		goto unlock;
	}

	bus = pci->pp.bridge->bus;
	rc_dev = pci_get_slot(bus, 0);
	if (!rc_dev) {
		ret = -ENODEV;
		goto unlock;
	}

	if (lga->perstn_gpio) {
		ret = gpiod_set_value_cansleep(lga->perstn_gpio, 1);
		if (deadline_ns && ret)
			goto put_rc_dev;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto put_rc_dev;

	ret = google_lga_pcie_power_up_hw_scoped(lga, deadline_ns);
	if (ret)
		goto rpm_put;
	if (!google_lga_pcie_has_time(deadline_ns, 0)) {
		ret = -ETIMEDOUT;
		goto hw_down;
	}

	if (lga->saved_state) {
		ret = pci_load_saved_state(rc_dev, lga->saved_state);
		if (ret)
			goto hw_down;
		pci_restore_state(rc_dev);
	}

	pci->max_link_speed = lga->target_link_speed ?: lga->max_link_speed;
	ret = google_lga_pcie_setup_rc(lga);
	if (ret)
		goto hw_down;
	google_lga_pcie_configure_dbi(lga);
	google_lga_pcie_set_msi_irqs(lga, true);

	lga->poweron_active = true;
	for (attempt = 0; attempt < LGA_PCIE_LINK_RETRIES; attempt++) {
		if (!google_lga_pcie_has_time(deadline_ns,
					     (lga->perst_delay_us + 2000ULL) * NSEC_PER_USEC)) {
			link_up = false;
			ret = -ETIMEDOUT;
			break;
		}
		if (!link_up)
			ret = google_lga_pcie_start_link_scoped(pci, deadline_ns != 0);
		else
			ret = google_lga_pcie_retrain_link(pci, deadline_ns);

		if (!ret)
			ret = google_lga_pcie_wait_link_fast(lga, deadline_ns);

		if (ret) {
			link_up = false;
			if (!google_lga_pcie_has_time(deadline_ns,
						     (lga->perst_delay_us + 2000ULL) * NSEC_PER_USEC)) {
				ret = -ETIMEDOUT;
				break;
			}
			if (lga->perstn_gpio) {
				int perst = gpiod_set_value_cansleep(lga->perstn_gpio, 1);

				if (deadline_ns && perst) {
					ret = perst;
					break;
				}
			}
			google_lga_pcie_stop_link(pci);
			usleep_range(lga->perst_delay_us,
				     lga->perst_delay_us + 2000);
			continue;
		}

		link_up = true;
		google_lga_pcie_fetch_speed_width(lga);
		if (!lga->target_link_speed ||
		    lga->current_link_speed == lga->target_link_speed)
			break;
	}
	lga->poweron_active = false;

	if (!link_up) {
		dev_err(dev, "PCIe link failed to train\n");
		if (!deadline_ns || !ret)
			ret = -EPIPE;
		goto irq_off;
	}

	if (lga->cpl_timeout_irq > 0)
		synchronize_irq(lga->cpl_timeout_irq);
	if (!google_lga_pcie_has_time(deadline_ns, 0)) {
		ret = -ETIMEDOUT;
		goto irq_off;
	}

	spin_lock_irqsave(&lga->state_lock, flags);
	lga->is_link_up = true;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	google_lga_pcie_set_err_irqs(lga, true);
	google_lga_pcie_set_auto_gate(lga, true);

	if (!lga->enumeration_done) {
		pci_rescan_bus(bus);
		WRITE_ONCE(lga->enumeration_done, true);
	}

	pci_dev_put(rc_dev);
	return 0;

irq_off:
	google_lga_pcie_set_msi_irqs(lga, false);
hw_down:
	if (deadline_ns) {
		lga->poweroff_hw_ret = google_lga_pcie_power_down_hw(lga, false);
		lga->checked_poweroff = true;
	} else {
		google_lga_pcie_power_down_hw(lga, false);
	}
rpm_put:
	lga->current_link_speed = 0;
	lga->current_link_width = 0;
	if (deadline_ns && lga->checked_poweroff)
		lga->poweroff_pm_ret = pm_runtime_put_sync(dev);
	else
		pm_runtime_put_sync(dev);
put_rc_dev:
	pci_dev_put(rc_dev);
unlock:
	return ret;
}

int google_pcie_rc_poweron(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);
	bool rescan;
	int ret;

	if (!lga || !lga->on_demand)
		return -EINVAL;
	rescan = !READ_ONCE(lga->enumeration_done) || lga->orig_child_ops;
	if (rescan)
		pci_lock_rescan_remove();
	mutex_lock(&lga->link_lock);
	ret = google_lga_pcie_rc_poweron_locked(lga, 0);
	mutex_unlock(&lga->link_lock);
	if (rescan)
		pci_unlock_rescan_remove();
	return ret;
}
EXPORT_SYMBOL_GPL(google_pcie_rc_poweron);

static int google_lga_pcie_rc_poweroff_locked(struct google_lga_pcie *lga)
{
	struct dw_pcie *pci = &lga->pci;
	struct pci_dev *rc_dev;
	unsigned long flags;
	bool was_powered;
	bool in_rec;
	bool cpl_to;
	bool disable_ltssm = false;
	bool restore_link_down_irq = false;

	lockdep_assert_held(&lga->link_lock);
	if (lga->resident_stop_frozen)
		return -ESHUTDOWN;
	was_powered = lga->powered_on;
	in_rec = google_lga_pcie_in_recovery(lga);
	if (!lga->is_link_up && !in_rec)
		return -EINVAL;

	rc_dev = pci_get_slot(pci->pp.bridge->bus, 0);
	if (rc_dev && lga->powered_on) {
		pci_save_state(rc_dev);
		kfree(lga->saved_state);
		lga->saved_state = pci_store_saved_state(rc_dev);
	}
	if (rc_dev)
		pci_dev_put(rc_dev);

	google_lga_pcie_set_auto_gate(lga, false);

	spin_lock_irqsave(&lga->state_lock, flags);
	lga->is_link_up = false;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	google_lga_pcie_set_err_irqs(lga, false);
	google_lga_pcie_set_msi_irqs(lga, false);

	lga->current_link_speed = 0;
	lga->current_link_width = 0;

	cpl_to = test_bit(LGA_REC_CPL_TIMEOUT, &lga->recovery_flags);
	if (!in_rec && lga->powered_on) {
		google_lga_pcie_send_pme_turn_off(lga);
		usleep_range(1000, 1200);
		disable_ltssm = true;
	} else if (cpl_to && lga->powered_on) {
		u32 val = readl(lga->top + LGA_PCIE_TOP_RESET_STATUS);

		val |= LGA_PCIE_TOP_APP_INIT_RST;
		writel(val, lga->top + LGA_PCIE_TOP_RESET_STATUS);
	}

	if (disable_ltssm)
		google_lga_pcie_stop_link(pci);

	lga->poweroff_hw_ret = google_lga_pcie_power_down_hw(lga,
							was_powered && lga->stop_msi_verified);
	lga->poweroff_pm_ret = pm_runtime_put_sync(pci->dev);
	lga->checked_poweroff = was_powered;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (test_and_clear_bit(LGA_REC_LINK_DOWN, &lga->recovery_flags))
		restore_link_down_irq = true;
	if (test_and_clear_bit(LGA_REC_CPL_TIMEOUT, &lga->recovery_flags))
		restore_link_down_irq = true;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	/*
	 * Recovery ISRs called disable_irq_nosync(link_down_irq) before
	 * google_lga_pcie_set_err_irqs() checked link_down_irq_enabled; undo any
	 * recovery-path disable reference so enable_irq() stays balanced.
	 */
	if (restore_link_down_irq && lga->link_down_irq > 0)
		enable_irq(lga->link_down_irq);

	return 0;
}

int google_pcie_rc_poweroff(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);
	int ret;

	if (!lga || !lga->on_demand)
		return -EINVAL;
	mutex_lock(&lga->link_lock);
	ret = google_lga_pcie_rc_poweroff_locked(lga);
	mutex_unlock(&lga->link_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(google_pcie_rc_poweroff);

static bool google_lga_pcie_relink_can_drop(struct google_lga_pcie *lga, bool crash_reset)
{
	unsigned long flags, recovery;
	bool link_up;

	spin_lock_irqsave(&lga->state_lock, flags);
	link_up = lga->is_link_up;
	recovery = lga->recovery_flags;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	if (link_up && !recovery)
		return true;

	/* The recorded crash-reset path had an actual link-down IRQ.
	 * Completion-timeout recovery is a different hardware state.
	 */
	return crash_reset && !link_up && recovery == BIT(LGA_REC_LINK_DOWN);
}

static int google_lga_pcie_poweroff_bound(struct device *dev, struct pci_dev *ep,
					  bool crash_reset, u64 deadline_ns)
{
	struct google_lga_pcie *lga;
	int ret = -EAGAIN;

	if (!dev || !of_machine_is_compatible("google,lga-rango"))
		return -ENODEV;
	if (!mutex_trylock(&pci_rescan_remove_lock))
		return ret;
	if (!device_trylock(dev))
		goto unlock_rescan;
	ret = -ENODEV;
	if (!device_is_registered(dev) || dev->driver != &google_lga_pcie_driver.driver)
		goto unlock_device;
	lga = dev_get_drvdata(dev);
	if (!lga || lga->domain || !lga->on_demand)
		goto unlock_device;
	ret = -EAGAIN;
	if (!mutex_trylock(&lga->link_lock))
		goto unlock_device;
	if (ktime_get_boottime_ns() >= deadline_ns)
		ret = -ETIMEDOUT;
	else if (!ep)
		ret = lga->stop_msi_verified ? google_lga_pcie_rc_poweroff_locked(lga) : -ESTALE;
	else if (!lga->pci.pp.bridge || !ep->bus || ep->bus->parent != lga->pci.pp.bridge->bus ||
		 ep->vendor != PCI_VENDOR_ID_SAMSUNG || ep->devfn != PCI_DEVFN(0, 0) ||
		 !device_is_registered(&ep->dev))
		ret = -ESTALE;
	else if (!lga->powered_on || !READ_ONCE(lga->cfg_powered) ||
		 lga->poweron_active || lga->resident_stop_frozen ||
		 lga->stop_msi_verified || lga->pci.pp.stop_msi_bank0 ||
		 !google_lga_pcie_relink_can_drop(lga, crash_reset))
		ret = -EBUSY;
	else {
		ret = google_lga_pcie_rc_poweroff_locked(lga);
		if (!ret)
			ret = lga->poweroff_hw_ret;
		if (!ret && ktime_get_boottime_ns() >= deadline_ns)
			ret = -ETIMEDOUT;
	}

	mutex_unlock(&lga->link_lock);
unlock_device:
	device_unlock(dev);
unlock_rescan:
	mutex_unlock(&pci_rescan_remove_lock);
	return ret;
}
int google_pcie_rango_poweroff_bound(struct device *dev, u64 deadline_ns)
{
	return google_lga_pcie_poweroff_bound(dev, NULL, false, deadline_ns);
}
EXPORT_SYMBOL_GPL(google_pcie_rango_poweroff_bound);

int google_pcie_rango_relink_poweroff(struct device *dev, struct pci_dev *ep,
				     bool crash_reset, u64 deadline_ns)
{
	if (!ep)
		return -EINVAL;
	return google_lga_pcie_poweroff_bound(dev, ep, crash_reset, deadline_ns);
}
EXPORT_SYMBOL_GPL(google_pcie_rango_relink_poweroff);

int google_pcie_rango_get_stop_devices(struct pci_dev **endpoint, struct device **provider)
{
	struct pci_host_bridge *bridge;
	struct google_lga_pcie *lga;
	struct device *dev;
	struct pci_dev *ep;
	int ret = -ENODEV;

	*endpoint = NULL;
	*provider = NULL;
	if (!of_machine_is_compatible("google,lga-rango"))
		return -EOPNOTSUPP;
	if (!mutex_trylock(&pci_rescan_remove_lock))
		return -EAGAIN;
	ep = pci_get_domain_bus_and_slot(0, 1, PCI_DEVFN(0, 0));
	if (!ep || ep->vendor != PCI_VENDOR_ID_SAMSUNG || !pci_upstream_bridge(ep))
		goto put_ep;
	bridge = pci_find_host_bridge(ep->bus);
	if (!bridge || !bridge->dev.parent)
		goto put_ep;
	dev = bridge->dev.parent;
	ret = -EAGAIN;
	if (!device_trylock(dev))
		goto put_ep;
	ret = -ENODEV;
	if (!device_is_registered(dev) || dev->driver != &google_lga_pcie_driver.driver)
		goto unlock_device;
	lga = dev_get_drvdata(dev);
	if (!lga || lga->domain || !lga->on_demand || lga->pci.pp.bridge != bridge)
		goto unlock_device;
	*provider = get_device(dev);
	*endpoint = ep;
	ret = 0;
unlock_device:
	device_unlock(dev);
put_ep:
	if (ret)
		pci_dev_put(ep);
	mutex_unlock(&pci_rescan_remove_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(google_pcie_rango_get_stop_devices);

void google_pcie_rc_prepare_for_forced_poweroff(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);
	unsigned long flags;

	if (!lga)
		return;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (!lga->resident_stop_frozen) {
		lga->is_link_up = false;
		set_bit(LGA_REC_LINK_DOWN, &lga->recovery_flags);
	}
	spin_unlock_irqrestore(&lga->state_lock, flags);
}
EXPORT_SYMBOL_GPL(google_pcie_rc_prepare_for_forced_poweroff);

int google_pcie_poweron_withspeed(int num, unsigned int speed)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	if (!lga)
		return -EINVAL;
	if (!speed || speed > lga->max_link_speed)
		return -EINVAL;

	mutex_lock(&lga->link_lock);
	if (lga->resident_stop_frozen) {
		mutex_unlock(&lga->link_lock);
		return -ESHUTDOWN;
	}
	lga->target_link_speed = speed;
	mutex_unlock(&lga->link_lock);
	return google_pcie_rc_poweron(num);
}
EXPORT_SYMBOL_GPL(google_pcie_poweron_withspeed);

int google_pcie_set_msi_ctrl_addr(int num, u64 msi_ctrl_addr)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	if (!lga)
		return -EINVAL;

	mutex_lock(&lga->link_lock);
	if (lga->resident_stop_frozen) {
		mutex_unlock(&lga->link_lock);
		return -ESHUTDOWN;
	}
	lga->pci.pp.msi_data = msi_ctrl_addr;
	if (lga->powered_on)
		dw_pcie_msi_init(&lga->pci.pp);

	mutex_unlock(&lga->link_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(google_pcie_set_msi_ctrl_addr);

int google_pcie_link_state(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	if (!lga)
		return -EINVAL;

	return google_lga_pcie_get_link_state(lga);
}
EXPORT_SYMBOL_GPL(google_pcie_link_state);

int google_pcie_link_status(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	if (!lga)
		return -EINVAL;

	return google_lga_pcie_get_link_state(lga) < LGA_LINK_L2;
}
EXPORT_SYMBOL_GPL(google_pcie_link_status);

int google_pcie_inbound_atu_cfg(int ch_num, unsigned long long src_addr,
				unsigned long long dst_addr,
				unsigned long size, int atu_index)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(ch_num);

	if (!lga)
		return -EINVAL;
	if (READ_ONCE(lga->resident_stop_frozen))
		return -ESHUTDOWN;
	if (!lga->powered_on)
		return -ENODEV;

	return dw_pcie_prog_inbound_atu(&lga->pci, atu_index,
					PCIE_TLP_TYPE_MEM_RDWR,
					dst_addr, src_addr, size);
}
EXPORT_SYMBOL_GPL(google_pcie_inbound_atu_cfg);

int google_pcie_get_max_link_speed(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	return lga ? lga->max_link_speed : -EINVAL;
}
EXPORT_SYMBOL_GPL(google_pcie_get_max_link_speed);

int google_pcie_get_max_link_width(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	return lga ? lga->max_link_width : -EINVAL;
}
EXPORT_SYMBOL_GPL(google_pcie_get_max_link_width);

int google_pcie_rc_change_link_speed(int num, unsigned int speed)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);
	struct dw_pcie *pci;
	u32 old_speed;
	u8 cap;
	u16 lnkctl2, lnksta;
	u32 port_ctrl;
	enum lga_pcie_link_state state;
	unsigned int i;
	int ret = 0;

	if (!lga)
		return -EINVAL;
	if (!speed || speed > lga->max_link_speed)
		return -EINVAL;
	if (speed == lga->current_link_speed)
		return 0;

	mutex_lock(&lga->link_lock);
	if (lga->resident_stop_frozen) {
		ret = -ESHUTDOWN;
		goto unlock;
	}
	old_speed = lga->target_link_speed;
	lga->target_link_speed = speed;
	if (!lga->is_link_up)
		goto unlock;

	if (google_lga_pcie_get_link_state(lga) != LGA_LINK_L0) {
		lga->target_link_speed = old_speed;
		ret = -EINVAL;
		goto unlock;
	}

	pci = &lga->pci;
	cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	lnkctl2 = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKCTL2);
	lnkctl2 &= ~PCI_EXP_LNKCTL2_TLS;
	lnkctl2 |= speed;
	dw_pcie_writew_dbi(pci, cap + PCI_EXP_LNKCTL2, lnkctl2);

	port_ctrl = dw_pcie_readl_dbi(pci, PCIE_LINK_WIDTH_SPEED_CONTROL);
	port_ctrl &= ~PORT_LOGIC_SPEED_CHANGE;
	dw_pcie_writel_dbi(pci, PCIE_LINK_WIDTH_SPEED_CONTROL, port_ctrl);
	port_ctrl |= PORT_LOGIC_SPEED_CHANGE;
	dw_pcie_writel_dbi(pci, PCIE_LINK_WIDTH_SPEED_CONTROL, port_ctrl);

	for (i = 0; i < LGA_PCIE_SPEED_WAIT_RETRIES; i++) {
		lnksta = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKSTA);
		if (FIELD_GET(PCI_EXP_LNKSTA_CLS, lnksta) == speed)
			break;
		udelay(LGA_PCIE_SPEED_WAIT_US);
	}

	if (FIELD_GET(PCI_EXP_LNKSTA_CLS, lnksta) != speed) {
		lga->target_link_speed = old_speed;
		ret = -EINVAL;
		goto unlock;
	}

	read_poll_timeout(google_lga_pcie_get_link_state, state,
			  state == LGA_LINK_L0, LGA_PCIE_L2_STATE_POLL_US,
			  LGA_PCIE_L0_STATE_TIMEOUT_US, false, lga);

	lga->current_link_speed = speed;
unlock:
	mutex_unlock(&lga->link_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(google_pcie_rc_change_link_speed);

int google_pcie_register_callback(int num, google_pcie_callback_func cb_func,
				  void *priv)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);
	unsigned long flags;

	if (!lga)
		return -EINVAL;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (lga->resident_stop_frozen) {
		spin_unlock_irqrestore(&lga->state_lock, flags);
		return -ESHUTDOWN;
	}
	lga->cb_func = cb_func;
	lga->cb_priv = priv;
	spin_unlock_irqrestore(&lga->state_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(google_pcie_register_callback);

int google_pcie_unregister_callback(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	if (!lga)
		return -EINVAL;

	lga->cb_func = NULL;
	lga->cb_priv = NULL;
	return 0;
}
EXPORT_SYMBOL_GPL(google_pcie_unregister_callback);

void google_pcie_dump_debug(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);
	unsigned long flags;
	u32 pm_sts = 0, link_sts = 0, rst_sts = 0;

	if (!lga)
		return;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (lga->powered_on) {
		pm_sts = readl(lga->sii + LGA_PCIE_SII_PM_STATE);
		rst_sts = readl(lga->sii + LGA_PCIE_SII_RST_STS);
		link_sts = readl(lga->top + LGA_PCIE_TOP_LINK_STS);
	}
	spin_unlock_irqrestore(&lga->state_lock, flags);

	dev_info(lga->pci.dev,
		 "PCIe dom%d: powered=%d link_up=%d pm=%#x link_sts=%#x rst=%#x\n",
		 lga->domain, lga->powered_on, lga->is_link_up,
		 pm_sts, link_sts, rst_sts);
}
EXPORT_SYMBOL_GPL(google_pcie_dump_debug);

bool google_pcie_is_link_down(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	return lga ? test_bit(LGA_REC_LINK_DOWN, &lga->recovery_flags) : false;
}
EXPORT_SYMBOL_GPL(google_pcie_is_link_down);

bool google_pcie_is_cpl_timeout(int num)
{
	struct google_lga_pcie *lga = google_lga_pcie_find(num);

	return lga ? test_bit(LGA_REC_CPL_TIMEOUT, &lga->recovery_flags) : false;
}
EXPORT_SYMBOL_GPL(google_pcie_is_cpl_timeout);

static const struct dw_pcie_ops google_lga_pcie_ops = {
	.read_dbi = google_lga_pcie_read_dbi,
	.write_dbi = google_lga_pcie_write_dbi,
	.link_up = google_lga_pcie_link_up,
	.get_ltssm = google_lga_pcie_get_ltssm,
	.start_link = google_lga_pcie_start_link,
	.stop_link = google_lga_pcie_stop_link,
};

static const struct dw_pcie_host_ops google_lga_pcie_host_ops = {
	.init = google_lga_pcie_host_init,
	.post_init = google_lga_pcie_host_post_init,
	.deinit = google_lga_pcie_host_deinit,
};

static int google_lga_pcie_request_irqs(struct platform_device *pdev,
					struct google_lga_pcie *lga)
{
	struct device *dev = &pdev->dev;
	int ret;

	lga->cpl_timeout_irq = platform_get_irq_byname_optional(pdev, "cpl_timeout");
	if (lga->cpl_timeout_irq > 0) {
		ret = devm_request_threaded_irq(dev, lga->cpl_timeout_irq,
						google_lga_pcie_cpl_timeout_isr,
						google_lga_pcie_cpl_timeout_thread,
						IRQF_NO_AUTOEN,
						"lga-pcie-cpl-timeout", lga);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request cpl_timeout irq\n");
	}

	lga->link_down_irq = platform_get_irq_byname_optional(pdev, "link_down");
	if (lga->link_down_irq > 0) {
		ret = devm_request_threaded_irq(dev, lga->link_down_irq,
						google_lga_pcie_link_down_isr,
						google_lga_pcie_link_down_thread,
						IRQF_NO_AUTOEN,
						"lga-pcie-link-down", lga);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request link_down irq\n");
	}

	return 0;
}

static int google_lga_pcie_get_resources(struct platform_device *pdev,
					 struct google_lga_pcie *lga)
{
	struct device *dev = &pdev->dev;

	lga->sii = devm_platform_ioremap_resource_byname(pdev, "sii");
	if (IS_ERR(lga->sii))
		return PTR_ERR(lga->sii);

	lga->top = devm_platform_ioremap_resource_byname(pdev, "top");
	if (IS_ERR(lga->top))
		return PTR_ERR(lga->top);

	lga->has_phy_sram = platform_get_resource_byname(pdev, IORESOURCE_MEM,
							 "phy_sram") != NULL;

	lga->aux_clk = devm_clk_get_optional(dev, "aux_clk");
	if (IS_ERR(lga->aux_clk))
		return dev_err_probe(dev, PTR_ERR(lga->aux_clk),
				     "failed to get aux_clk\n");

	lga->phy_fw_clk = devm_clk_get(dev, "phy_fw");
	if (IS_ERR(lga->phy_fw_clk))
		return dev_err_probe(dev, PTR_ERR(lga->phy_fw_clk),
				     "failed to get phy_fw clock\n");

	lga->rst_init = devm_reset_control_get_exclusive(dev, "init");
	if (IS_ERR(lga->rst_init))
		return dev_err_probe(dev, PTR_ERR(lga->rst_init),
				     "failed to get init reset\n");

	lga->rst_perst = devm_reset_control_get_exclusive(dev, "perst");
	if (IS_ERR(lga->rst_perst))
		return dev_err_probe(dev, PTR_ERR(lga->rst_perst),
				     "failed to get perst reset\n");

	lga->rst_app_hold = devm_reset_control_get_exclusive(dev, "app_hold_phy");
	if (IS_ERR(lga->rst_app_hold))
		return dev_err_probe(dev, PTR_ERR(lga->rst_app_hold),
				     "failed to get app_hold_phy reset\n");

	lga->rst_power_up = devm_reset_control_get_exclusive(dev, "power_up");
	if (IS_ERR(lga->rst_power_up))
		return dev_err_probe(dev, PTR_ERR(lga->rst_power_up),
				     "failed to get power_up reset\n");

	lga->perstn_gpio = devm_gpiod_get_optional(dev, "perstn", GPIOD_OUT_HIGH);
	if (IS_ERR(lga->perstn_gpio))
		return dev_err_probe(dev, PTR_ERR(lga->perstn_gpio),
				     "failed to get perstn gpio\n");

	return 0;
}

static void google_lga_pcie_parse_dt(struct device *dev,
				     struct google_lga_pcie *lga)
{
	u32 val;

	lga->perst_delay_us = LGA_PCIE_DEFAULT_PERST_US;
	device_property_read_u32(dev, "google,perst-delay-us", &lga->perst_delay_us);
	device_property_read_u32(dev, "google,posted-rx-q-data-credits",
				 &lga->posted_rx_q_credits);
	lga->has_link_timeout = !device_property_read_u32(dev, "link-timeout-ms",
							  &lga->link_timeout_ms);
	lga->skip_link_eq = device_property_read_bool(dev, "google,skip-link-equalization");
	lga->l1_pwrgate_disable = device_property_read_bool(dev, "google,l1-pwrgate-disable");
	lga->allow_suspend_in_linkup =
		device_property_read_bool(dev, "google,allow-suspend-in-linkup");
	lga->on_demand = lga->allow_suspend_in_linkup ||
			 !of_get_available_child_count(dev->of_node);

	lga->domain = of_get_pci_domain_nr(dev->of_node);
	if (lga->domain < 0)
		lga->domain = 0;
	lga->s5400_rom_msi_quirk = lga->domain == 0 &&
		of_machine_is_compatible("google,lga-rango");

	lga->max_link_speed = 4;
	if (!device_property_read_u32(dev, "max-link-speed", &val))
		lga->max_link_speed = val;
	lga->target_link_speed = lga->max_link_speed;

	lga->max_link_width = 1;
	if (!device_property_read_u32(dev, "num-lanes", &val))
		lga->max_link_width = val;
}

static int google_lga_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct google_lga_pcie *lga;
	struct pci_dev *rc_dev;
	unsigned long flags;
	int ret;

	lga = devm_kzalloc(dev, sizeof(*lga), GFP_KERNEL);
	if (!lga)
		return -ENOMEM;

	lga->pci.dev = dev;
	lga->pci.ops = &google_lga_pcie_ops;
	lga->pci.pp.ops = &google_lga_pcie_host_ops;
	mutex_init(&lga->link_lock);
	spin_lock_init(&lga->state_lock);
	raw_spin_lock_init(&lga->cfg_lock);
	INIT_LIST_HEAD(&lga->node);
	platform_set_drvdata(pdev, lga);

	ret = google_lga_pcie_get_resources(pdev, lga);
	if (ret)
		return ret;

	google_lga_pcie_parse_dt(dev, lga);

	ret = google_lga_pcie_request_irqs(pdev, lga);
	if (ret)
		return ret;

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		pm_runtime_disable(dev);
		return dev_err_probe(dev, ret, "failed to runtime-resume PCIe RC\n");
	}

	ret = dw_pcie_host_init(&lga->pci.pp);
	if (ret) {
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
		return ret;
	}

	spin_lock_irqsave(&google_lga_pcie_list_lock, flags);
	list_add_tail(&lga->node, &google_lga_pcie_list);
	spin_unlock_irqrestore(&google_lga_pcie_list_lock, flags);

	if (lga->on_demand) {
		rc_dev = pci_get_slot(lga->pci.pp.bridge->bus, 0);
		if (rc_dev) {
			pci_save_state(rc_dev);
			lga->saved_state = pci_store_saved_state(rc_dev);
			pci_dev_put(rc_dev);
		}
		google_lga_pcie_set_err_irqs(lga, false);
		google_lga_pcie_set_msi_irqs(lga, false);
		google_lga_pcie_power_down_hw(lga, false);
		pm_runtime_put_sync(dev);
	}

	return 0;
}

static void google_lga_pcie_remove(struct platform_device *pdev)
{
	struct google_lga_pcie *lga = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;
	unsigned long flags;

	spin_lock_irqsave(&google_lga_pcie_list_lock, flags);
	list_del_init(&lga->node);
	spin_unlock_irqrestore(&google_lga_pcie_list_lock, flags);

	if (lga->on_demand && lga->is_link_up)
		google_pcie_rc_poweroff(lga->domain);

	if (lga->on_demand) {
		/*
		 * dw_pcie_host_deinit() runs stop_link() and deinit(); keep the
		 * runtime PM reference active while tearing down the bridge.
		 */
		if (pm_runtime_resume_and_get(dev))
			dev_warn(dev, "failed to runtime-resume during remove\n");
		dw_pcie_host_deinit(&lga->pci.pp);
		kfree(lga->saved_state);
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
		return;
	}

	dw_pcie_host_deinit(&lga->pci.pp);
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);
}

static const struct of_device_id google_lga_pcie_of_match[] = {
	{ .compatible = "google,lga-pcie" },
	{ }
};
MODULE_DEVICE_TABLE(of, google_lga_pcie_of_match);

#define RANGO_MODEM_MSI_VECTORS	6

static int google_lga_pcie_stop_msi_bits(struct dw_pcie_rp *pp,
					struct pci_dev *ep, u32 *bits)
{
	unsigned int i;

	*bits = 0;
	if (!ep->msi_enabled || !pp->use_imsi_rx || !pp->irq_domain)
		return -ENODEV;

	for (i = 0; i < RANGO_MODEM_MSI_VECTORS; i++) {
		struct irq_data *data;
		int irq = pci_irq_vector(ep, i);

		if (irq <= 0 || !irq_has_action(irq))
			return -ENODEV;

		data = irq_get_irq_data(irq);
		while (data && data->domain != pp->irq_domain)
			data = data->parent_data;
		if (!data || data->hwirq >= MAX_MSI_IRQS_PER_CTRL)
			return -EINVAL;
		if (*bits & BIT(data->hwirq))
			return -EINVAL;
		*bits |= BIT(data->hwirq);
	}

	return 0;
}

/*
 * Process context, with the exact provider, endpoint binding and registered
 * MSI actions already pinned by the caller. CPIF producers must be closed.
 * This only touches the powered local DWC DBI bank, with no endpoint access.
 * Once the mask is attempted, this binding may only proceed toward power-off.
 */
int google_pcie_rango_mask_msi(struct device *dev, struct pci_dev *ep, u64 deadline_ns,
				u32 *target, u32 *readback)
{
	struct google_lga_pcie *lga;
	struct dw_pcie_rp *pp;
	struct pci_dev *rp;
	unsigned long flags;
	unsigned int i;
	u32 bits, rc_id;
	int ret = -ENODEV;

	if (!target || !readback)
		return -EINVAL;
	*target = 0;
	*readback = 0;
	if (!dev || !ep || !of_machine_is_compatible("google,lga-rango"))
		return ret;
	if (!device_trylock(dev))
		return -EAGAIN;
	if (!device_is_registered(dev) || dev->driver != &google_lga_pcie_driver.driver)
		goto unlock_device;

	lga = dev_get_drvdata(dev);
	if (!lga || lga->domain || !lga->on_demand)
		goto unlock_device;
	pp = &lga->pci.pp;
	if (!mutex_trylock(&lga->link_lock)) {
		ret = -EAGAIN;
		goto unlock_device;
	}

	if (ep->vendor != PCI_VENDOR_ID_SAMSUNG || ep->devfn != PCI_DEVFN(0, 0) ||
	    !ep->bus || ep->bus->parent != pp->bridge->bus)
		goto unlock_link;
	rp = ep->bus->self;
	if (!rp || rp->bus != pp->bridge->bus || !rp->vendor || rp->vendor == 0xffff)
		goto unlock_link;
	rc_id = rp->vendor | (u32)rp->device << 16;

	if (!lga->powered_on || !READ_ONCE(lga->cfg_powered) || lga->poweron_active ||
	    lga->resident_stop_frozen) {
		ret = -EHOSTDOWN;
		goto unlock_link;
	}

	ret = -ENODEV;
	if (pp->num_vectors != MAX_MSI_IRQS_PER_CTRL * MAX_MSI_CTRLS)
		goto unlock_link;
	for (i = 0; i < MAX_MSI_CTRLS; i++)
		if (pp->msi_irq[i] <= 0)
			goto unlock_link;

	ret = google_lga_pcie_stop_msi_bits(pp, ep, &bits);
	if (ret)
		goto unlock_link;
	if (ktime_get_boottime_ns() >= deadline_ns) {
		ret = -ETIMEDOUT;
		goto unlock_link;
	}

	raw_spin_lock_irqsave(&pp->lock, flags);
	if (pp->stop_msi_bank0 && pp->stop_msi_bank0 != bits) {
		lga->stop_msi_verified = false;
		ret = -ESTALE;
	} else if (pp->stop_msi_bank0) {
		ret = lga->stop_msi_verified ? -EALREADY : -EUCLEAN;
	} else if (dw_pcie_readl_dbi(&lga->pci, PCI_VENDOR_ID) != rc_id) {
		ret = -EIO;
	} else {
		*target = bits;
		WRITE_ONCE(pp->stop_msi_bank0, bits);
		pp->irq_mask[0] |= bits;
		dw_pcie_writel_dbi(&lga->pci, PCIE_MSI_INTR0_MASK, pp->irq_mask[0]);
		*readback = dw_pcie_readl_dbi(&lga->pci, PCIE_MSI_INTR0_MASK);
		/* All bits masked can legitimately read back as all ones. */
		lga->stop_msi_verified = *readback == pp->irq_mask[0] &&
			dw_pcie_readl_dbi(&lga->pci, PCI_VENDOR_ID) == rc_id;
		if (!lga->stop_msi_verified)
			ret = -EIO;
	}
	raw_spin_unlock_irqrestore(&pp->lock, flags);

	if (!ret)
		for (i = 0; i < MAX_MSI_CTRLS; i++)
			irq_set_status_flags(pp->msi_irq[i], IRQ_DISABLE_UNLAZY);
	if (ktime_get_boottime_ns() >= deadline_ns)
		ret = -ETIMEDOUT;

unlock_link:
	mutex_unlock(&lga->link_lock);
unlock_device:
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(google_pcie_rango_mask_msi);

static int google_lga_pcie_stop_msi_parents(struct google_lga_pcie *lga)
{
	struct dw_pcie_rp *pp = &lga->pci.pp;
	unsigned int i;

	if (!pp->stop_msi_bank0)
		return 0;
	if (!lga->stop_msi_verified)
		return -EIO;

	for (i = 0; i < MAX_MSI_CTRLS; i++) {
		bool masked, active;
		int ret;

		ret = irq_get_irqchip_state(pp->msi_irq[i], IRQCHIP_STATE_MASKED, &masked);
		if (ret)
			return ret;
		ret = irq_get_irqchip_state(pp->msi_irq[i], IRQCHIP_STATE_ACTIVE, &active);
		if (ret)
			return ret;
		if (!masked || active)
			return -EBUSY;
	}

	return 0;
}

/*
 * The caller pins the exact provider from the resident endpoint and has
 * already closed and drained CPIF producers. This proves only the provider
 * portion of a stop. A successful freeze lasts for this binding; a caller
 * must invalidate any wider witness on provider or endpoint teardown.
 */
static int google_lga_pcie_rango_stop_check(struct device *dev, bool freeze, bool isolate)
{
#ifdef CONFIG_PM
	struct google_lga_pcie *lga;
	unsigned long flags;
	bool cfg, pm_idle = true;
	int ret = -ENODEV;

	if (!dev || !of_machine_is_compatible("google,lga-rango"))
		return ret;
	if (!device_trylock(dev))
		return -EAGAIN;
	if (!device_is_registered(dev) || dev->driver != &google_lga_pcie_driver.driver)
		goto unlock_device;

	lga = dev_get_drvdata(dev);
	if (!lga || lga->domain != 0 || !lga->on_demand)
		goto unlock_device;
	ret = -EAGAIN;
	if (!mutex_trylock(&lga->link_lock))
		goto unlock_device;
	ret = -EBUSY;
	if (!lga->checked_poweroff || lga->poweron_active || lga->clocks_enabled ||
	    lga->auto_gate_enabled || lga->msi_irqs_enabled || lga->cpl_irq_enabled ||
	    lga->link_down_irq_enabled)
		goto unlock_link;
	if (isolate && (!lga->checked_perst || !lga->stop_msi_verified ||
			!lga->pci.pp.stop_msi_bank0))
		goto unlock_link;
	ret = lga->poweroff_hw_ret;
	if (!ret && !isolate)
		ret = min(lga->poweroff_pm_ret, 0);
	if (ret)
		goto unlock_link;
	ret = google_lga_pcie_stop_msi_parents(lga);
	if (ret)
		goto unlock_link;

	raw_spin_lock_irqsave(&lga->cfg_lock, flags);
	cfg = lga->cfg_powered;
	raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);

	if (!isolate) {
		spin_lock_irqsave(&dev->power.lock, flags);
		pm_idle = pm_runtime_enabled(dev) && pm_runtime_suspended(dev) &&
			  !dev->power.runtime_error && !dev->power.request_pending &&
			  !dev->power.deferred_resume && !atomic_read(&dev->power.usage_count) &&
			  !atomic_read(&dev->power.child_count);
		spin_unlock_irqrestore(&dev->power.lock, flags);
	}

	spin_lock_irqsave(&lga->state_lock, flags);
	ret = -EBUSY;
	if (!cfg && pm_idle && !lga->powered_on && !lga->is_link_up &&
	    !lga->recovery_flags) {
		if (isolate)
			ret = 0;
		else if (freeze && lga->resident_stop_frozen)
			ret = -EALREADY;
		else if (!freeze && !lga->resident_stop_frozen)
			ret = -ENODATA;
		else {
			if (freeze)
				WRITE_ONCE(lga->resident_stop_frozen, true);
			ret = 0;
		}
	}
	spin_unlock_irqrestore(&lga->state_lock, flags);

unlock_link:
	mutex_unlock(&lga->link_lock);
unlock_device:
	device_unlock(dev);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
int google_pcie_rango_stop_gate(struct device *dev, bool freeze)
{
	return google_lga_pcie_rango_stop_check(dev, freeze, false);
}
EXPORT_SYMBOL_GPL(google_pcie_rango_stop_gate);

/* Check the recorded controller shutdown, without authorizing a freeze. */
int google_pcie_rango_check_isolated(struct device *dev)
{
	return google_lga_pcie_rango_stop_check(dev, false, true);
}
EXPORT_SYMBOL_GPL(google_pcie_rango_check_isolated);

/* Call with the link lock held. The caller separately checks whether
 * retained PCI children account for a runtime-PM busy status.
 */
static int google_lga_pcie_relink_down_locked(struct google_lga_pcie *lga, bool contained)
{
	unsigned long flags;
	int ret;

	lockdep_assert_held(&lga->link_lock);
	if (!lga->checked_poweroff || lga->poweron_active || lga->clocks_enabled ||
	    lga->auto_gate_enabled || lga->msi_irqs_enabled || lga->cpl_irq_enabled ||
	    lga->link_down_irq_enabled || lga->resident_stop_frozen != contained ||
	    lga->stop_msi_verified || lga->pci.pp.stop_msi_bank0)
		return -EBUSY;
	if (lga->poweroff_hw_ret)
		return lga->poweroff_hw_ret;
	if (lga->poweroff_pm_ret < 0 && lga->poweroff_pm_ret != -EBUSY)
		return lga->poweroff_pm_ret;

	raw_spin_lock_irqsave(&lga->cfg_lock, flags);
	ret = lga->cfg_powered ? -EBUSY : 0;
	raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);
	if (ret)
		return ret;

	spin_lock_irqsave(&lga->state_lock, flags);
	if (lga->powered_on || lga->is_link_up || lga->recovery_flags)
		ret = -EBUSY;
	spin_unlock_irqrestore(&lga->state_lock, flags);
	return ret;
}

int google_pcie_rango_relink_poweron(struct device *dev, struct pci_dev *ep,
				     bool boot_rom, u64 msi_addr, u64 deadline_ns)
{
	struct google_lga_pcie *lga;
	unsigned int previous_speed;
	int ret = -EAGAIN;

	if (!dev || !ep || !msi_addr || !deadline_ns || !of_machine_is_compatible("google,lga-rango"))
		return -EINVAL;
	if (!mutex_trylock(&pci_rescan_remove_lock))
		return ret;
	if (!device_trylock(dev))
		goto unlock_rescan;
	ret = -ENODEV;
	if (!device_is_registered(dev) || dev->driver != &google_lga_pcie_driver.driver)
		goto unlock_device;

	lga = dev_get_drvdata(dev);
	if (!lga || lga->domain || !lga->on_demand || !lga->pci.pp.bridge ||
	    !ep->bus || ep->bus->parent != lga->pci.pp.bridge->bus ||
	    ep->vendor != PCI_VENDOR_ID_SAMSUNG || ep->devfn != PCI_DEVFN(0, 0) ||
	    !device_is_registered(&ep->dev))
		goto unlock_device;
	ret = -EAGAIN;
	if (!mutex_trylock(&lga->link_lock))
		goto unlock_device;
	if (!lga->enumeration_done || lga->pci.pp.msi_data != msi_addr) {
		ret = -ESTALE;
		goto unlock_link;
	}
	if (!google_lga_pcie_has_time(deadline_ns, 0)) {
		ret = -ETIMEDOUT;
		goto unlock_link;
	}
	ret = google_lga_pcie_relink_down_locked(lga, false);
	if (ret)
		goto unlock_link;

	previous_speed = lga->target_link_speed;
	lga->target_link_speed = boot_rom ? PCI_EXP_LNKCTL2_TLS_2_5GT : lga->max_link_speed;
	ret = google_lga_pcie_rc_poweron_locked(lga, deadline_ns);
	if (!ret && (google_lga_pcie_get_link_state(lga) != LGA_LINK_L0 ||
		     (boot_rom && lga->current_link_speed != PCI_EXP_LNKCTL2_TLS_2_5GT)))
		ret = -ENOLINK;
	if (!ret && !google_lga_pcie_has_time(deadline_ns, 0))
		ret = -ETIMEDOUT;
	if (ret)
		lga->target_link_speed = previous_speed;

unlock_link:
	mutex_unlock(&lga->link_lock);
unlock_device:
	device_unlock(dev);
unlock_rescan:
	mutex_unlock(&pci_rescan_remove_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(google_pcie_rango_relink_poweron);

void google_pcie_rango_rpm_put(struct rango_pcie_rpm_topology *topology)
{
	while (topology->count) {
		topology->count--;
		put_device(topology->devs[topology->count]);
		module_put(topology->owners[topology->count]);
		topology->owners[topology->count] = NULL;
		topology->devs[topology->count] = NULL;
		topology->drivers[topology->count] = NULL;
	}
}
EXPORT_SYMBOL_GPL(google_pcie_rango_rpm_put);

#if IS_BUILTIN(CONFIG_PCIE_GOOGLE_LGA) && IS_BUILTIN(CONFIG_PCIEPORTBUS)
struct rango_pcie_rpm_walk {
	struct rango_pcie_rpm_topology *snapshot;
	struct device *ep;
	struct device *subordinate;
	u64 deadline_ns;
};

static int rango_pcie_rpm_pin(struct rango_pcie_rpm_topology *snapshot, struct device *dev)
{
	struct module *owner = dev->driver ? dev->driver->owner : NULL;
	unsigned int index = snapshot->count;

	if (!try_module_get(owner))
		return -ENODEV;

	snapshot->devs[index] = get_device(dev);
	snapshot->drivers[index] = dev->driver;
	snapshot->owners[index] = owner;
	snapshot->count++;
	return 0;
}

/* Keep the lock and reference until the whole snapshot has been checked. */
static int rango_pcie_rpm_add(struct rango_pcie_rpm_topology *snapshot, struct device *dev)
{
	int ret;

	if (snapshot->count == RANGO_PCIE_MAX_RPM_DEVICES)
		return -E2BIG;
	if (!device_trylock(dev))
		return -EAGAIN;
	if (!device_is_registered(dev)) {
		device_unlock(dev);
		return -ESTALE;
	}

	ret = rango_pcie_rpm_pin(snapshot, dev);
	if (ret)
		device_unlock(dev);
	return ret;
}

static int rango_pcie_rpm_service(struct device *dev, void *data)
{
	struct rango_pcie_rpm_walk *walk = data;

	if (ktime_get_boottime_ns() >= walk->deadline_ns)
		return -ETIMEDOUT;
	if (dev == walk->ep || dev == walk->subordinate)
		return 0;
	if (dev->bus != &pcie_port_bus_type)
		return -EOPNOTSUPP;
	return rango_pcie_rpm_add(walk->snapshot, dev);
}

static int rango_pcie_rpm_collect(struct google_lga_pcie *lga, struct pci_dev *ep,
				 struct rango_pcie_rpm_topology *snapshot, u64 deadline_ns)
{
	struct pci_host_bridge *bridge = lga->pci.pp.bridge;
	struct pci_bus *root = bridge ? bridge->bus : NULL;
	struct pci_bus *bus = ep->bus;
	struct pci_dev *rp = bus ? bus->self : NULL;
	struct rango_pcie_rpm_walk walk;
	struct device *targets[5];
	unsigned int i;
	int ret;

	if (!root || !bus || !rp || ep->vendor != PCI_VENDOR_ID_SAMSUNG || ep->devfn ||
	    rp->devfn || pci_domain_nr(root) || root->parent || bus->parent != root ||
	    root->bridge != &bridge->dev || bus->bridge != &rp->dev ||
	    rp->bus != root || rp->subordinate != bus || ep->subordinate ||
	    bridge->dev.parent != snapshot->devs[0] || rp->dev.parent != &bridge->dev ||
	    root->dev.parent != &bridge->dev || ep->dev.parent != &rp->dev ||
	    bus->dev.parent != &rp->dev)
		return -ESTALE;

	if (!list_is_singular(&root->devices) ||
	    list_first_entry(&root->devices, struct pci_dev, bus_list) != rp ||
	    !list_is_singular(&bus->devices) ||
	    list_first_entry(&bus->devices, struct pci_dev, bus_list) != ep ||
	    !list_is_singular(&root->children) ||
	    list_first_entry(&root->children, struct pci_bus, node) != bus ||
	    !list_empty(&bus->children))
		return -EOPNOTSUPP;

	targets[0] = &bridge->dev;
	targets[1] = &root->dev;
	targets[2] = &rp->dev;
	targets[3] = &bus->dev;
	targets[4] = &ep->dev;
	for (i = 0; i < ARRAY_SIZE(targets); i++) {
		ret = rango_pcie_rpm_add(snapshot, targets[i]);
		if (ret)
			return ret;
	}

	if (!rp->dev.driver || strcmp(rp->dev.driver->name, "pcieport") ||
	    !ep->dev.driver || strcmp(ep->dev.driver->name, "s51xx"))
		return -ESTALE;

	walk = (struct rango_pcie_rpm_walk) {
		.snapshot = snapshot,
		.ep = &ep->dev,
		.subordinate = &bus->dev,
		.deadline_ns = deadline_ns,
	};
	return device_for_each_child(&rp->dev, &walk, rango_pcie_rpm_service);
}

static void rango_pcie_rpm_report(struct rango_pcie_rpm_topology *topology,
				 unsigned int index, struct rango_rpm_readiness *readiness)
{
	topology->pm_blocker_index = index;
	topology->pm_blocker_usage = readiness->usage;
	topology->pm_blocker_children = readiness->active_children;
	topology->pm_blocker_sampled = readiness->sampled;
	topology->pm_blocker_pci_probe_ref = readiness->pci_probe_ref;
	topology->pm_blocker_forbid_ref = readiness->forbid_ref;
}

static int rango_pcie_rpm_account_cohort(struct google_lga_pcie *lga, struct pci_dev *ep,
					struct rango_pcie_rpm_topology *expected,
					const struct rango_pcie_rpm_topology *observed,
					enum rango_pcie_rpm_action action, u64 deadline_ns)
{
	unsigned int children[RANGO_PCIE_MAX_RPM_DEVICES] = {};
	unsigned int parents[RANGO_PCIE_MAX_RPM_DEVICES] = {};
	struct rango_rpm_accounting account;
	struct rango_rpm_readiness readiness;
	unsigned int i, parent;
	u16 active_mask = 0;
	int ret;

	if (action == RANGO_PCIE_RPM_ACCOUNT_PREFLIGHT) {
		if (expected->accounted_sealed)
			return -EALREADY;
		account.action = RANGO_RPM_ACCOUNT_PREFLIGHT;
		expected->accounted_preflight = false;
	} else {
		if (!expected->accounted_preflight ||
		    (action == RANGO_PCIE_RPM_ACCOUNT_RECHECK) != expected->accounted_sealed)
			return -ESTALE;
		if (action >= RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN)
			account.action = RANGO_RPM_ACCOUNT_RELINK_DOWN;
		else
			account.action = action == RANGO_PCIE_RPM_ACCOUNT_SEAL ?
				RANGO_RPM_ACCOUNT_SEAL : RANGO_RPM_ACCOUNT_RECHECK;
	}

	/* Every non-provider device must be a child of an earlier captured member. */
	for (i = 1; i < observed->count; i++) {
		for (parent = 0; parent < i; parent++)
			if (observed->devs[parent] == observed->devs[i]->parent)
				break;
		if (parent == i)
			return -ESTALE;
		parents[i] = parent;
	}

	for (i = observed->count; i > 0; i--) {
		unsigned int index = i - 1;

		account.role = RANGO_RPM_ACCOUNT_MEMBER;
		if (!index)
			account.role = RANGO_RPM_ACCOUNT_PROVIDER;
		else if (observed->devs[index] == &ep->dev ||
			 observed->devs[index] == &ep->bus->self->dev)
			account.role = RANGO_RPM_ACCOUNT_PCI_DRIVER;

		account.active_children = children[index];
		account.expected_refs = expected->expected_refs[index];
		ret = rango_rpm_accounted(observed->devs[index], &account, deadline_ns, &readiness);
		if (ret) {
			rango_pcie_rpm_report(expected, index, &readiness);
			return ret;
		}
		if (account.action == RANGO_RPM_ACCOUNT_PREFLIGHT)
			expected->expected_refs[index] =
				(readiness.pci_probe_ref ? RANGO_RPM_REF_PCI : 0) |
				(readiness.forbid_ref ? RANGO_RPM_REF_FORBID : 0);

		if (readiness.active)
			active_mask |= BIT(index);
		if (account.action == RANGO_RPM_ACCOUNT_RECHECK &&
		    readiness.active != !!(expected->sealed_active_mask & BIT(index))) {
			rango_pcie_rpm_report(expected, index, &readiness);
			return -ESTALE;
		}
		if (index && readiness.active)
			children[parents[index]]++;
	}

	if (account.action == RANGO_RPM_ACCOUNT_PREFLIGHT) {
		expected->accounted_preflight = true;
	} else if ((children[0] && (lga->poweroff_pm_ret != -EBUSY || !readiness.active)) ||
		   (!children[0] && (lga->poweroff_pm_ret < 0 || readiness.active))) {
		/* A retained child may hold genpd active, but no other error is allowed. */
		rango_pcie_rpm_report(expected, 0, &readiness);
		return -EBUSY;
	} else if (account.action == RANGO_RPM_ACCOUNT_SEAL) {
		expected->accounted_sealed = true;
		expected->sealed_active_mask = active_mask;
	}
	return 0;
}

static int rango_pcie_rpm_apply(struct google_lga_pcie *lga, struct pci_dev *ep,
			       struct rango_pcie_rpm_topology *expected,
			       const struct rango_pcie_rpm_topology *observed,
			       enum rango_pcie_rpm_action action, u64 deadline_ns)
{
	unsigned int i;
	int ret;

	if (expected->count != observed->count)
		return -ESTALE;
	for (i = 0; i < observed->count; i++)
		if (expected->devs[i] != observed->devs[i] ||
		    expected->drivers[i] != observed->drivers[i])
			return -ESTALE;

	if (action >= RANGO_PCIE_RPM_ACCOUNT_PREFLIGHT)
		return rango_pcie_rpm_account_cohort(lga, ep, expected, observed, action, deadline_ns);

	/* Leaves first. A failed partial seal grants no stop admission. */
	for (i = observed->count; i > 0; i--) {
		if (action == RANGO_PCIE_RPM_PREFLIGHT) {
			struct rango_rpm_readiness readiness;
			unsigned int index = i - 1;

			ret = rango_rpm_preflight(observed->devs[index], !index,
						  deadline_ns, &readiness);
			if (ret) {
				rango_pcie_rpm_report(expected, index, &readiness);
				return ret;
			}
		} else {
			ret = rango_rpm_fence(observed->devs[i - 1], action == RANGO_PCIE_RPM_SEAL,
					      deadline_ns);
			if (ret)
				return ret;
		}
	}
	return 0;
}
#endif

int google_pcie_rango_rpm_topology(struct device *provider, struct pci_dev *ep,
				   struct rango_pcie_rpm_topology *topology,
				   enum rango_pcie_rpm_action action, u64 deadline_ns)
{
#if IS_BUILTIN(CONFIG_PCIE_GOOGLE_LGA) && IS_BUILTIN(CONFIG_PCIEPORTBUS)
	struct rango_pcie_rpm_topology snapshot = {};
	struct google_lga_pcie *lga;
	bool capture = action == RANGO_PCIE_RPM_CAPTURE;
	bool off = action == RANGO_PCIE_RPM_SEAL || action == RANGO_PCIE_RPM_RECHECK;
	bool account_off = action == RANGO_PCIE_RPM_ACCOUNT_SEAL ||
			   action == RANGO_PCIE_RPM_ACCOUNT_RECHECK;
	bool relink_down = action >= RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN;
	bool contained = action == RANGO_PCIE_RPM_ACCOUNT_CONTAIN_RECHECK;
	bool preflight = action == RANGO_PCIE_RPM_PREFLIGHT ||
			 action == RANGO_PCIE_RPM_ACCOUNT_PREFLIGHT;
	unsigned long flags;
	unsigned int i;
	int ret;

	if (!provider || !ep || !topology || (unsigned int)action > RANGO_PCIE_RPM_ACCOUNT_CONTAIN_RECHECK)
		return -EINVAL;
	if ((capture && topology->count) || (!capture && !topology->count))
		return -EINVAL;
	if (preflight)
		topology->pm_blocker_sampled = false;
	if (!of_machine_is_compatible("google,lga-rango"))
		return -EOPNOTSUPP;
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	if (off || account_off) {
		ret = off ? google_pcie_rango_stop_gate(provider, false) :
			    google_pcie_rango_check_isolated(provider);
		if (ret)
			return ret;
	}

	if (!mutex_trylock(&pci_rescan_remove_lock))
		return -EAGAIN;
	ret = -EAGAIN;
	if (!device_trylock(provider))
		goto unlock_rescan;

	ret = -ENODEV;
	if (!device_is_registered(provider) ||
	    provider->driver != &google_lga_pcie_driver.driver)
		goto unlock_provider;

	lga = dev_get_drvdata(provider);
	if (!lga || lga->domain || !lga->on_demand)
		goto unlock_provider;

	ret = -EAGAIN;
	if (!mutex_trylock(&lga->link_lock))
		goto unlock_provider;

	ret = rango_pcie_rpm_pin(&snapshot, provider);
	if (ret)
		goto unlock_snapshot;

	ret = -EHOSTDOWN;
	if (off && (!lga->resident_stop_frozen || READ_ONCE(lga->cfg_powered)))
		goto unlock_snapshot;

	if (account_off && (READ_ONCE(lga->cfg_powered) || !lga->checked_perst ||
			    (action == RANGO_PCIE_RPM_ACCOUNT_RECHECK && !lga->resident_stop_frozen)))
		goto unlock_snapshot;
	if (account_off && lga->poweroff_pm_ret < 0 && lga->poweroff_pm_ret != -EBUSY) {
		ret = lga->poweroff_pm_ret;
		goto unlock_snapshot;
	}

	if (preflight &&
	    (!READ_ONCE(lga->powered_on) || !READ_ONCE(lga->cfg_powered) || lga->poweron_active))
		goto unlock_snapshot;

	if (relink_down) {
		ret = google_lga_pcie_relink_down_locked(lga, contained);
		if (ret)
			goto unlock_snapshot;
	}

	ret = rango_pcie_rpm_collect(lga, ep, &snapshot, deadline_ns);
	if (!ret && !capture)
		ret = rango_pcie_rpm_apply(lga, ep, topology, &snapshot, action, deadline_ns);
	if (!ret && relink_down)
		ret = google_lga_pcie_relink_down_locked(lga, contained);
	if (!ret && ktime_get_boottime_ns() >= deadline_ns)
		ret = -ETIMEDOUT;

	/* The controller is already down, so containment is solely a
	 * power-on fence. Never manufacture a hardware MSI receipt.
	 */
	if (!ret && (action == RANGO_PCIE_RPM_ACCOUNT_SEAL ||
		     action == RANGO_PCIE_RPM_ACCOUNT_CONTAIN_DOWN)) {
		spin_lock_irqsave(&lga->state_lock, flags);
		if (lga->powered_on || lga->is_link_up || lga->recovery_flags)
			ret = -ESTALE;
		else
			WRITE_ONCE(lga->resident_stop_frozen, true);
		spin_unlock_irqrestore(&lga->state_lock, flags);
	}

unlock_snapshot:
	for (i = snapshot.count; i > 1; i--)
		device_unlock(snapshot.devs[i - 1]);
	mutex_unlock(&lga->link_lock);
unlock_provider:
	device_unlock(provider);
unlock_rescan:
	mutex_unlock(&pci_rescan_remove_lock);

	if (!ret && (off || account_off))
		ret = off ? google_pcie_rango_stop_gate(provider, false) :
			    google_pcie_rango_check_isolated(provider);
	if (!ret && ktime_get_boottime_ns() >= deadline_ns)
		ret = -ETIMEDOUT;
	if (!ret && capture)
		*topology = snapshot;
	else
		google_pcie_rango_rpm_put(&snapshot);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
EXPORT_SYMBOL_GPL(google_pcie_rango_rpm_topology);


#ifdef CONFIG_PM
/* Read driver and PM bookkeeping only. The controller may be power-gated. */
static ssize_t rango_stop_state_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct google_lga_pcie *lga = dev_get_drvdata(dev);
	unsigned long flags, recovery;
	bool link_up, powered_on, cfg_powered;
	bool runtime_suspended, pm_request_pending, pm_deferred_resume;
	int pm_usage, pm_children, pm_error;
	ssize_t ret;

	if (!mutex_trylock(&lga->link_lock))
		return -EAGAIN;

	spin_lock_irqsave(&lga->state_lock, flags);
	link_up = lga->is_link_up;
	powered_on = lga->powered_on;
	recovery = lga->recovery_flags;
	spin_unlock_irqrestore(&lga->state_lock, flags);

	raw_spin_lock_irqsave(&lga->cfg_lock, flags);
	cfg_powered = lga->cfg_powered;
	raw_spin_unlock_irqrestore(&lga->cfg_lock, flags);

	spin_lock_irqsave(&dev->power.lock, flags);
	runtime_suspended = pm_runtime_suspended(dev);
	pm_request_pending = dev->power.request_pending;
	pm_deferred_resume = dev->power.deferred_resume;
	pm_usage = atomic_read(&dev->power.usage_count);
	pm_children = atomic_read(&dev->power.child_count);
	pm_error = dev->power.runtime_error;
	spin_unlock_irqrestore(&dev->power.lock, flags);

	ret = sysfs_emit(buf,
			 "link_up=%u powered_on=%u cfg_powered=%u poweron_active=%u recovery=0x%lx\n"
			 "clocks=%u auto_gate=%u msi_irqs=%u cpl_irq=%u link_down_irq=%u\n"
			 "runtime_suspended=%u pm_request_pending=%u pm_deferred_resume=%u "
			 "pm_usage=%d pm_children=%d pm_error=%d\n",
			 link_up, powered_on, cfg_powered, lga->poweron_active, recovery,
			 lga->clocks_enabled, lga->auto_gate_enabled, lga->msi_irqs_enabled,
			 lga->cpl_irq_enabled, lga->link_down_irq_enabled,
			 runtime_suspended, pm_request_pending, pm_deferred_resume,
			 pm_usage, pm_children, pm_error);
	mutex_unlock(&lga->link_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(rango_stop_state);

static ssize_t rango_stop_gate_state_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct google_lga_pcie *lga = dev_get_drvdata(dev);
	ssize_t ret;

	if (!mutex_trylock(&lga->link_lock))
		return -EAGAIN;
	ret = sysfs_emit(buf, "checked_poweroff=%u poweroff_hw_ret=%d poweroff_pm_ret=%d frozen=%u\n",
			 lga->checked_poweroff, lga->poweroff_hw_ret,
			 lga->poweroff_pm_ret, lga->resident_stop_frozen);
	mutex_unlock(&lga->link_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(rango_stop_gate_state);

static struct attribute *google_lga_pcie_stop_attrs[] = {
	&dev_attr_rango_stop_state.attr,
	&dev_attr_rango_stop_gate_state.attr,
	NULL,
};

static umode_t google_lga_pcie_stop_visible(struct kobject *kobj,
					   struct attribute *attr, int index)
{
	struct google_lga_pcie *lga = dev_get_drvdata(kobj_to_dev(kobj));

	if (lga->domain != 0 || !lga->on_demand || !of_machine_is_compatible("google,lga-rango"))
		return 0;
	return attr->mode;
}

static const struct attribute_group google_lga_pcie_stop_group = {
	.is_visible = google_lga_pcie_stop_visible,
	.attrs = google_lga_pcie_stop_attrs,
};

static const struct attribute_group *google_lga_pcie_stop_groups[] = {
	&google_lga_pcie_stop_group,
	NULL,
};
#endif

static struct platform_driver google_lga_pcie_driver = {
	.probe = google_lga_pcie_probe,
	.remove = google_lga_pcie_remove,
	.driver = {
		.name = "google-lga-pcie",
		.of_match_table = google_lga_pcie_of_match,
#ifdef CONFIG_PM
		.dev_groups = google_lga_pcie_stop_groups,
#endif
	},
};
module_platform_driver(google_lga_pcie_driver);

MODULE_AUTHOR("Bobby Bones <saariuscrypto@gmail.com>");
MODULE_DESCRIPTION("Google Laguna (Tensor G5) PCIe host controller driver");
MODULE_LICENSE("GPL");
