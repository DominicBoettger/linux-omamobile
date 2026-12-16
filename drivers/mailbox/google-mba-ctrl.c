// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 / Malibu MBA controller driver ("google,mba-ctrl")
 *
 * Implements single-channel non-queue MBA transport backed by client/global
 * syscon regmaps (such as mba_gsa_client_0 on Malibu/Kodiak).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#define MBA_KICK			0x00
#define MBA_IRQ_CONTROL			0x04
#define MBA_IRQ_STATUS			0x08
#define MBA_DB_KICK			0x20
#define MBA_DB_IRQ_ENABLE		0x24
#define MBA_DB_IRQ_STATUS		0x28
#define MBA_CLIENT_VERSION		0x30
#define MBA_CLIENT_STORAGE_WORDS	0x34
#define MBA_DB_RX_CHANS			0x38
#define MBA_DB_TX_CHANS			0x3c

#define MBA_GLOBAL_VERSION		0x04
#define MBA_GLOBAL_PAYLOAD_WORDS(idx)	(0x10 + (idx) * sizeof(u32))

#define MBA_V1_DATA_BASE		0x20
#define MBA_V2_DATA_BASE		0x100

#define MBA_RX_IRQ			BIT(0)
#define MBA_TX_IRQ			BIT(8)
#define MBA_IRQ_ENABLE_MASK		0x01010100U
#define MBA_VERSION_MAJOR_MASK		GENMASK(31, 24)
#define MBA_MAX_PAYLOAD_WORDS		32U
#define MBA_MAX_DB_CHANS		32U

struct google_mba_ctrl {
	struct device *dev;
	struct regmap *client_regmap;
	struct regmap *global_regmap;
	struct mbox_controller controller;
	struct mbox_chan *chans;
	spinlock_t lock; /* Serializes IRQ masking and TX pending state. */
	u32 *rx_buf;
	u32 data_base;
	u32 payload_words;
	u32 db_rx_chans;
	u32 db_tx_chans;
	unsigned int active_chans;
	int irq;
	bool doorbell_mode;
	bool started;
	bool tx_pending;
	bool irq_disabled;
};

static int mba_ctrl_send_data(struct mbox_chan *chan, void *data)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	const u32 *words = data;
	unsigned long flags;
	u32 i;
	int ret;

	if (!words)
		return -EINVAL;

	spin_lock_irqsave(&mba->lock, flags);
	if (!mba->started || mba->tx_pending) {
		spin_unlock_irqrestore(&mba->lock, flags);
		return -EBUSY;
	}

	for (i = 0; i < mba->payload_words; i++) {
		ret = regmap_write(mba->client_regmap,
				   mba->data_base + i * sizeof(u32), words[i]);
		if (ret) {
			spin_unlock_irqrestore(&mba->lock, flags);
			return ret;
		}
	}

	mba->tx_pending = true;
	ret = regmap_write(mba->client_regmap, MBA_KICK, 1);
	if (ret)
		mba->tx_pending = false;
	spin_unlock_irqrestore(&mba->lock, flags);

	return ret;
}

static int mba_ctrl_chan_index(struct google_mba_ctrl *mba,
			       struct mbox_chan *chan)
{
	ptrdiff_t idx = chan - mba->chans;

	if (idx < 0 || idx >= mba->controller.num_chans)
		return -EINVAL;
	return idx;
}

static int mba_ctrl_db_send_data(struct mbox_chan *chan, void *data)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	int idx = mba_ctrl_chan_index(mba, chan);

	if (idx < 0 || (u32)idx >= mba->db_tx_chans)
		return -EINVAL;

	return regmap_write(mba->client_regmap, MBA_DB_KICK, BIT(idx));
}

static int mba_ctrl_db_startup(struct mbox_chan *chan)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	int idx = mba_ctrl_chan_index(mba, chan);
	unsigned long flags;
	bool need_enable = false;
	u32 mask = 0;
	int ret;

	if (idx < 0)
		return idx;

	spin_lock_irqsave(&mba->lock, flags);
	ret = regmap_read(mba->client_regmap, MBA_DB_IRQ_ENABLE, &mask);
	if (!ret)
		ret = regmap_write(mba->client_regmap, MBA_DB_IRQ_ENABLE,
				   mask | BIT(idx));
	if (!ret) {
		mba->active_chans++;
		if (mba->irq_disabled) {
			mba->irq_disabled = false;
			need_enable = true;
		}
	}
	spin_unlock_irqrestore(&mba->lock, flags);

	if (need_enable)
		enable_irq(mba->irq);

	return ret;
}

static void mba_ctrl_db_shutdown(struct mbox_chan *chan)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	int idx = mba_ctrl_chan_index(mba, chan);
	unsigned long flags;
	bool need_disable = false;
	u32 val = 0;

	if (idx < 0)
		return;

	spin_lock_irqsave(&mba->lock, flags);
	if (!regmap_read(mba->client_regmap, MBA_DB_IRQ_ENABLE, &val))
		regmap_write(mba->client_regmap, MBA_DB_IRQ_ENABLE,
			     val & ~BIT(idx));
	if (mba->active_chans > 0)
		mba->active_chans--;
	if (!mba->active_chans && !mba->irq_disabled) {
		mba->irq_disabled = true;
		need_disable = true;
	}
	spin_unlock_irqrestore(&mba->lock, flags);

	if (need_disable)
		disable_irq(mba->irq);
	else
		synchronize_irq(mba->irq);

	if (!regmap_read(mba->client_regmap, MBA_DB_IRQ_STATUS, &val) &&
	    (val & BIT(idx)))
		regmap_write(mba->client_regmap, MBA_DB_IRQ_STATUS, BIT(idx));
}

static bool mba_ctrl_db_last_tx_done(struct mbox_chan *chan)
{
	return true;
}

static bool mba_ctrl_db_peek_data(struct mbox_chan *chan)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	int idx = mba_ctrl_chan_index(mba, chan);
	u32 status = 0;

	if (idx < 0 || (u32)idx >= mba->db_rx_chans)
		return false;
	if (regmap_read(mba->client_regmap, MBA_DB_IRQ_STATUS, &status))
		return false;
	return !!(status & BIT(idx));
}

static irqreturn_t mba_ctrl_db_isr(struct google_mba_ctrl *mba)
{
	u32 status = 0;
	u32 i;
	int ret;

	ret = regmap_read(mba->client_regmap, MBA_DB_IRQ_STATUS, &status);
	if (ret || !status)
		return IRQ_NONE;

	for (i = 0; i < (u32)mba->controller.num_chans && status; i++) {
		u32 bit = BIT(i);

		if (!(status & bit))
			continue;
		regmap_write(mba->client_regmap, MBA_DB_IRQ_STATUS, bit);
		status &= ~bit;
		if (mba->chans[i].cl)
			mbox_chan_received_data(&mba->chans[i], &bit);
	}

	return IRQ_HANDLED;
}

static irqreturn_t mba_ctrl_isr(int irq, void *data)
{
	struct google_mba_ctrl *mba = data;
	unsigned long flags;
	u32 status = 0;
	bool handled = false;
	bool do_txdone = false;
	bool do_rx = false;
	u32 i;
	int ret;

	if (mba->doorbell_mode)
		return mba_ctrl_db_isr(mba);

	ret = regmap_read(mba->client_regmap, MBA_IRQ_STATUS, &status);
	if (ret || !(status & (MBA_RX_IRQ | MBA_TX_IRQ)))
		return IRQ_NONE;

	if (status & MBA_TX_IRQ) {
		regmap_write(mba->client_regmap, MBA_IRQ_STATUS, MBA_TX_IRQ);
		spin_lock_irqsave(&mba->lock, flags);
		if (mba->started && mba->tx_pending) {
			mba->tx_pending = false;
			do_txdone = true;
		}
		spin_unlock_irqrestore(&mba->lock, flags);
		if (do_txdone)
			mbox_chan_txdone(&mba->chans[0], 0);
		handled = true;
	}

	if (status & MBA_RX_IRQ) {
		spin_lock_irqsave(&mba->lock, flags);
		do_rx = mba->started;
		if (do_rx) {
			for (i = 0; i < mba->payload_words; i++) {
				if (regmap_read(mba->client_regmap,
						mba->data_base + i * sizeof(u32),
						&mba->rx_buf[i]))
					mba->rx_buf[i] = 0;
			}
		}
		spin_unlock_irqrestore(&mba->lock, flags);

		if (do_rx)
			mbox_chan_received_data(&mba->chans[0], mba->rx_buf);
		regmap_write(mba->client_regmap, MBA_IRQ_STATUS, MBA_RX_IRQ);
		handled = true;
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int mba_ctrl_startup(struct mbox_chan *chan)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	unsigned long flags;
	bool need_enable = false;
	u32 status = 0;
	int ret;

	spin_lock_irqsave(&mba->lock, flags);
	if (!regmap_read(mba->client_regmap, MBA_IRQ_STATUS, &status)) {
		status &= MBA_RX_IRQ | MBA_TX_IRQ;
		if (status)
			regmap_write(mba->client_regmap, MBA_IRQ_STATUS, status);
	}

	ret = regmap_update_bits(mba->client_regmap, MBA_IRQ_CONTROL,
				 MBA_IRQ_ENABLE_MASK, MBA_IRQ_ENABLE_MASK);
	if (!ret) {
		mba->started = true;
		mba->tx_pending = false;
		if (mba->irq_disabled) {
			mba->irq_disabled = false;
			need_enable = true;
		}
	}
	spin_unlock_irqrestore(&mba->lock, flags);

	if (need_enable)
		enable_irq(mba->irq);

	return ret;
}

static void mba_ctrl_shutdown(struct mbox_chan *chan)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	unsigned long flags;
	bool need_disable = false;

	spin_lock_irqsave(&mba->lock, flags);
	mba->started = false;
	mba->tx_pending = false;
	regmap_update_bits(mba->client_regmap, MBA_IRQ_CONTROL,
			   MBA_IRQ_ENABLE_MASK, 0);
	if (!mba->irq_disabled) {
		mba->irq_disabled = true;
		need_disable = true;
	}
	spin_unlock_irqrestore(&mba->lock, flags);

	if (need_disable)
		disable_irq(mba->irq);
}

static bool mba_ctrl_peek_data(struct mbox_chan *chan)
{
	struct google_mba_ctrl *mba = chan->con_priv;
	u32 status = 0;

	if (!mba->started)
		return false;
	if (regmap_read(mba->client_regmap, MBA_IRQ_STATUS, &status))
		return false;
	return !!(status & MBA_RX_IRQ);
}

static const struct mbox_chan_ops mba_ctrl_ops = {
	.send_data = mba_ctrl_send_data,
	.startup = mba_ctrl_startup,
	.shutdown = mba_ctrl_shutdown,
	.peek_data = mba_ctrl_peek_data,
};

static const struct mbox_chan_ops mba_ctrl_db_ops = {
	.send_data = mba_ctrl_db_send_data,
	.startup = mba_ctrl_db_startup,
	.shutdown = mba_ctrl_db_shutdown,
	.last_tx_done = mba_ctrl_db_last_tx_done,
	.peek_data = mba_ctrl_db_peek_data,
};

static const struct regmap_config mba_ctrl_mmio_regmap_cfg = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0xfff,
	.fast_io = true,
};

static int mba_ctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct google_mba_ctrl *mba;
	u32 client_idx = 0;
	u32 ver = 0;
	u32 ip_major = 3;
	u32 hw_words = 0;
	u32 dt_words = 0;
	u32 ip_ver[2];
	u32 status = 0;
	u32 num_chans = 1;
	u32 i;
	int ret;

	if (of_property_read_bool(np, "queue-mode"))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "queue mode unsupported\n");

	mba = devm_kzalloc(dev, sizeof(*mba), GFP_KERNEL);
	if (!mba)
		return -ENOMEM;

	mba->dev = dev;
	mba->doorbell_mode = of_property_read_bool(np, "doorbell-mode");
	spin_lock_init(&mba->lock);

	if (of_property_present(np, "google,syscon-client-phandle")) {
		mba->client_regmap = syscon_regmap_lookup_by_phandle(np,
								     "google,syscon-client-phandle");
		if (IS_ERR(mba->client_regmap))
			return dev_err_probe(dev, PTR_ERR(mba->client_regmap),
					     "failed to lookup client syscon\n");
	} else {
		void __iomem *base;

		base = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(base))
			return PTR_ERR(base);

		mba->client_regmap = devm_regmap_init_mmio(dev, base,
							   &mba_ctrl_mmio_regmap_cfg);
		if (IS_ERR(mba->client_regmap))
			return PTR_ERR(mba->client_regmap);
	}

	mba->global_regmap = syscon_regmap_lookup_by_phandle_args(np,
								  "google,syscon-phandle",
								  1, &client_idx);
	if (IS_ERR(mba->global_regmap)) {
		if (PTR_ERR(mba->global_regmap) != -ENOENT)
			return dev_err_probe(dev, PTR_ERR(mba->global_regmap),
					     "failed to lookup global syscon\n");
		mba->global_regmap = NULL;
		client_idx = 0;
	}

	if (!of_property_read_u32_array(np, "mba-ip-version", ip_ver, 2)) {
		ip_major = ip_ver[0];
	} else if (mba->global_regmap) {
		ret = regmap_read(mba->global_regmap, MBA_GLOBAL_VERSION, &ver);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read global MBA version\n");
		ip_major = FIELD_GET(MBA_VERSION_MAJOR_MASK, ver);
	} else {
		ret = regmap_read(mba->client_regmap, MBA_CLIENT_VERSION, &ver);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read client MBA version\n");
		ip_major = FIELD_GET(MBA_VERSION_MAJOR_MASK, ver);
	}

	if (mba->doorbell_mode) {
		ret = regmap_read(mba->client_regmap, MBA_DB_TX_CHANS,
				  &mba->db_tx_chans);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read tx doorbell count\n");
		ret = regmap_read(mba->client_regmap, MBA_DB_RX_CHANS,
				  &mba->db_rx_chans);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read rx doorbell count\n");
		num_chans = max(mba->db_tx_chans, mba->db_rx_chans);
		if (!num_chans || num_chans > MBA_MAX_DB_CHANS)
			return dev_err_probe(dev, -EINVAL,
					     "invalid doorbell channel count %u\n",
					     num_chans);
	} else {
		mba->data_base = (ip_major == 1) ? MBA_V1_DATA_BASE : MBA_V2_DATA_BASE;

		if (mba->global_regmap) {
			ret = regmap_read(mba->global_regmap,
					  MBA_GLOBAL_PAYLOAD_WORDS(client_idx),
					  &hw_words);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to read client %u payload words\n",
						     client_idx);
		} else {
			ret = regmap_read(mba->client_regmap,
					  MBA_CLIENT_STORAGE_WORDS,
					  &hw_words);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to read storage words\n");
		}

		if (!of_property_read_u32(np, "payload-size", &dt_words) &&
		    dt_words > 0)
			mba->payload_words = min(hw_words, dt_words);
		else
			mba->payload_words = hw_words;

		if (!mba->payload_words || mba->payload_words > MBA_MAX_PAYLOAD_WORDS)
			return dev_err_probe(dev, -EINVAL,
					     "invalid payload_words %u\n",
					     mba->payload_words);

		mba->rx_buf = devm_kcalloc(dev, MBA_MAX_PAYLOAD_WORDS,
					   sizeof(u32), GFP_KERNEL);
		if (!mba->rx_buf)
			return -ENOMEM;
	}

	mba->chans = devm_kcalloc(dev, num_chans, sizeof(*mba->chans),
				  GFP_KERNEL);
	if (!mba->chans)
		return -ENOMEM;

	mba->irq = platform_get_irq(pdev, 0);
	if (mba->irq < 0)
		return mba->irq;

	if (mba->doorbell_mode) {
		regmap_write(mba->client_regmap, MBA_DB_IRQ_ENABLE, 0);
		if (!regmap_read(mba->client_regmap, MBA_DB_IRQ_STATUS, &status) &&
		    status)
			regmap_write(mba->client_regmap, MBA_DB_IRQ_STATUS, status);
	} else {
		regmap_update_bits(mba->client_regmap, MBA_IRQ_CONTROL,
				   MBA_IRQ_ENABLE_MASK, 0);
		if (!regmap_read(mba->client_regmap, MBA_IRQ_STATUS, &status)) {
			status &= MBA_RX_IRQ | MBA_TX_IRQ;
			if (status)
				regmap_write(mba->client_regmap, MBA_IRQ_STATUS,
					     status);
		}
	}

	mba->irq_disabled = true;
	ret = devm_request_irq(dev, mba->irq, mba_ctrl_isr,
			       IRQF_NO_AUTOEN | IRQF_NO_SUSPEND,
			       dev_name(dev), mba);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request mailbox IRQ\n");

	for (i = 0; i < num_chans; i++)
		mba->chans[i].con_priv = mba;

	mba->controller.dev = dev;
	mba->controller.chans = mba->chans;
	mba->controller.num_chans = num_chans;
	if (mba->doorbell_mode) {
		mba->controller.ops = &mba_ctrl_db_ops;
		mba->controller.txdone_poll = true;
		mba->controller.txpoll_period = 1;
	} else {
		mba->controller.ops = &mba_ctrl_ops;
		mba->controller.txdone_irq = true;
	}

	ret = devm_mbox_controller_register(dev, &mba->controller);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register mailbox controller\n");

	if (mba->doorbell_mode)
		dev_info(dev, "MBA v%u doorbell ctrl ready (client=%u chans=%u irq=%d)\n",
			 ip_major, client_idx, num_chans, mba->irq);
	else
		dev_info(dev, "MBA v%u ctrl ready (client=%u words=%u data=%#x irq=%d)\n",
			 ip_major, client_idx, mba->payload_words,
			 mba->data_base, mba->irq);
	return 0;
}

static const struct of_device_id mba_ctrl_of_match[] = {
	{ .compatible = "google,mba-ctrl" },
	{ }
};
MODULE_DEVICE_TABLE(of, mba_ctrl_of_match);

static struct platform_driver mba_ctrl_driver = {
	.probe = mba_ctrl_probe,
	.driver = {
		.name = "google-mba-ctrl",
		.of_match_table = mba_ctrl_of_match,
	},
};
module_platform_driver(mba_ctrl_driver);

MODULE_DESCRIPTION("Google Tensor G6 / Malibu MBA controller");
MODULE_LICENSE("GPL");
