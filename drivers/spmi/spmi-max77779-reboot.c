// SPDX-License-Identifier: GPL-2.0-only
/* Google Rango bootloader reboot reason in MAX77779 scratchpad storage. */

#include <linux/bitops.h>
#include <linux/init.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/rango-cp-stop.h>
#include <linux/rango-reboot.h>
#include <linux/spmi.h>
#include <linux/string.h>
#include <asm/byteorder.h>

#define MAX77779_SP_USID		0x1
#define MAX77779_SP_PAGE_CTRL		0x70
#define MAX77779_SP_RSBM		0x80
#define RSBM_VALID			BIT(31)
#define RSBM_NORMAL			(RSBM_VALID | 0x00)
#define RSBM_BOOTLOADER			(RSBM_VALID | 0xfc)

/* Protects the bound SPMI client and serializes its paged transfers. */
static DEFINE_MUTEX(rsbm_lock);
static struct spmi_device *rsbm_client;

static int rsbm_write_verify(struct spmi_device *sdev, __le32 value)
{
	__le32 readback;
	int ret;

	ret = spmi_ext_register_write(sdev, MAX77779_SP_RSBM,
				      (const u8 *)&value, sizeof(value));
	if (ret)
		return ret;

	ret = spmi_ext_register_read(sdev, MAX77779_SP_RSBM,
				     (u8 *)&readback, sizeof(readback));
	if (ret)
		return ret;

	return readback == value ? 0 : -EIO;
}

/* Called under system_transition_mutex before kernel_restart(). */
int rango_reboot_prepare(const char *cmd, u64 *verified_generation)
{
	const u8 page_zero[2] = {};
	struct spmi_device *sdev;
	__le32 previous;
	u64 committed_generation;
	u32 prior;
	int ret, restore;

	*verified_generation = 0;
	if (!cmd || strcmp(cmd, "bootloader"))
		return -EINVAL;

	guard(mutex)(&rsbm_lock);
	sdev = rsbm_client;
	ret = rango_cp_stop_reboot_begin(!!sdev, &committed_generation);
	if (ret)
		return ret;

	ret = spmi_ext_register_write(sdev, MAX77779_SP_PAGE_CTRL,
				      page_zero, sizeof(page_zero));
	if (ret)
		return ret;

	ret = spmi_ext_register_read(sdev, MAX77779_SP_RSBM,
				     (u8 *)&previous, sizeof(previous));
	if (ret)
		return ret;
	prior = le32_to_cpu(previous);
	if (prior == RSBM_BOOTLOADER) {
		ret = rango_cp_stop_reboot_confirm(committed_generation);
		if (!ret)
			*verified_generation = committed_generation;
		return ret;
	}
	/* CP4A ABL writes a valid normal reason on its default boot path. */
	if ((prior & RSBM_VALID) && prior != RSBM_NORMAL) {
		dev_warn_ratelimited(&sdev->dev, "RSBM bootloader request refused: prior word 0x%08x\n", prior);
		return -EBUSY;
	}

	if (prior == RSBM_NORMAL)
		dev_info(&sdev->dev, "RSBM bootloader request replacing normal reason 0x%08x\n", prior);
	ret = rsbm_write_verify(sdev, cpu_to_le32(RSBM_BOOTLOADER));
	if (!ret)
		ret = rango_cp_stop_reboot_confirm(committed_generation);
	if (!ret)
		goto verified;

	/* A failed write or veto after readback requires restoring the prior word. */
	restore = rsbm_write_verify(sdev, previous);
	if (restore) {
		dev_crit(&sdev->dev, "RSBM restore unverified: prior 0x%08x, prepare %d, restore %d\n",
			 prior, ret, restore);
		return -EUCLEAN;
	}

	return ret;

verified:
	*verified_generation = committed_generation;
	return 0;
}

static int rsbm_probe(struct spmi_device *sdev)
{
	if (!of_machine_is_compatible("google,lga-rango") ||
	    sdev->usid != MAX77779_SP_USID ||
	    !of_device_is_compatible(sdev->ctrl->dev.of_node, "smartdv,spmi") ||
	    !of_device_is_compatible(sdev->dev.of_node, "maxim,max77779sp-spmi"))
		return -ENODEV;

	guard(mutex)(&rsbm_lock);
	if (rsbm_client)
		return -EBUSY;

	rsbm_client = sdev;
	return 0;
}

static void rsbm_remove(struct spmi_device *sdev)
{
	guard(mutex)(&rsbm_lock);
	if (rsbm_client == sdev)
		rsbm_client = NULL;
}

static const struct of_device_id rsbm_of_match[] = {
	{ .compatible = "maxim,max77779sp-spmi" },
	{}
};

static struct spmi_driver rsbm_driver = {
	.driver = {
		.name = "max77779-rango-reboot",
		.of_match_table = rsbm_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = rsbm_probe,
	.remove = rsbm_remove,
};

static int __init rsbm_init(void)
{
	return spmi_driver_register(&rsbm_driver);
}
device_initcall(rsbm_init);
