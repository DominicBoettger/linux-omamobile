/* SPDX-License-Identifier: GPL-2.0 */
/* CP4A test build only. No ASoC, runtime PM, IRQ or recovery worker. */
#include <crypto/sha2.h>
#include <linux/hex.h>
#include <linux/vmalloc.h>
#include <linux/kernel_read_file.h>
#include <linux/unaligned.h>

#define TEST_ROOT "/run/rango-dsp-input/"
#define CAL_ADDR (0xb6a + 0x193)

struct cs35l43_image {
	const char *name;
	const char *sha256;
};

static const struct cs35l43_image cs35l43_program[] = {
	{ "cs35l43-dsp1-spk-prot.wmfw",
	  "8cc9da15eb630f1a957c40ce5b7f46fca472044d101e2024b4afe97cc95154de" },
	{ "R-cs35l43-dsp1-spk-prot.wmfw",
	  "8cc9da15eb630f1a957c40ce5b7f46fca472044d101e2024b4afe97cc95154de" },
};

static const struct cs35l43_image cs35l43_model[] = {
	{ "cs35l43-dsp1-spk-prot.bin",
	  "565f9604eb64c87c6749fe6537d8f40b784b1880d97f5dbb63250ba7a51870e6" },
	{ "R-cs35l43-dsp1-spk-prot.bin",
	  "13a799b6288e17ef6cbc54aabcb2db85d0d4c313a6868df1b770766587294856" },
};

static const struct cs35l43_image cs35l43_media[] = {
	{ "cs35l43-delta-3-spk-prot.bin",
	  "c0849977f835579dd2ee6ea74046d6e320043045e3dde96d4553cc31190d76f7" },
	{ "cs35l43-delta-4-spk-prot.bin",
	  "579f477fa8c3f652d0071f5249e2f6693859b955c2f70eed2dbd7d650e1172ae" },
};

struct test_amp {
	struct cs35l43_private amp;
	struct spi_device *spi;
	int error;
};

struct test_inputs {
	struct firmware program, model, delta;
	u32 resistance;
};

static DEFINE_MUTEX(pair_lock);
static struct test_amp *pair[2];
static bool attempted;
static unsigned long deadline;
static bool timed;

/*
 * Synchronous, uncached SPI only. Catch errors even in void HALO helpers.
 * Refuse both enable paths, PLAY and any multi-write outside DSP memory.
 */
static int test_error(struct test_amp *a, int ret)
{
	if (ret && !a->error)
		a->error = ret;
	return ret;
}

static int test_write(void *ctx, const void *buf, size_t len)
{
	struct test_amp *a = ctx;
	u32 reg, v;

	if (len < 10 || (len - 6) % 4)
		return test_error(a, -EINVAL);
	reg = get_unaligned_be32(buf);
	v = get_unaligned_be32(buf + 6);
	if ((len != 10 && reg < CS35L43_DSP1_XMEM_PACKED_0) ||
	    (reg == CS35L43_GLOBAL_ENABLES && v) ||
	    (reg == CS35L43_BLOCK_ENABLES && v != 0x20) ||
	    (reg == CS35L43_DSP_VIRTUAL1_MBOX_1 &&
	     v != CS35L43_MBOX_CMD_PREVENT_HIBERNATE))
		return test_error(a, -EPERM);
	if (timed && time_after(jiffies, deadline))
		return test_error(a, -ETIMEDOUT);
	return test_error(a, spi_write(a->spi, buf, len));
}

static int test_read(void *ctx, const void *reg, size_t n, void *val, size_t len)
{
	struct test_amp *a = ctx;

	if (timed && time_after(jiffies, deadline))
		return test_error(a, -ETIMEDOUT);
	return test_error(a, spi_write_then_read(a->spi, reg, n, val, len));
}

static const struct regmap_bus test_bus = {
	.write = test_write,
	.read = test_read,
	.read_flag_mask = 0x80,
};

static bool test_private(struct device *dev, unsigned int reg)
{
	return true;
}

static const struct regmap_config test_map = {
	.reg_bits = 32,
	.val_bits = 32,
	.pad_bits = 16,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = CS35L43_DSP1_PMEM_5114,
	.precious_reg = test_private,
	.cache_type = REGCACHE_NONE,
};

static int test_image(const struct cs35l43_image *image, struct firmware *fw,
		      size_t size)
{
	u8 hash[SHA256_DIGEST_SIZE], expected[SHA256_DIGEST_SIZE];
	char path[128];
	void *data = NULL;
	int ret;

	snprintf(path, sizeof(path), TEST_ROOT "%s", image->name);
	ret = kernel_read_file_from_path_initns(path, 0, &data, size, NULL, READING_FIRMWARE);
	if (ret < 0)
		return ret;
	fw->data = data;
	fw->size = ret;
	sha256(data, ret, hash);
	if (ret != size || hex2bin(expected, image->sha256, sizeof(expected)) ||
	    memcmp(hash, expected, sizeof(hash)))
		return -EBADMSG;
	return 0;
}

static int test_calibration(struct test_inputs *in)
{
	u8 raw[48] = {};
	void *data = raw;
	int i, ret;

	ret = kernel_read_file_from_path_initns(TEST_ROOT "speaker.cal", 0, &data,
						sizeof(raw), NULL, READING_FIRMWARE);
	if (ret != sizeof(raw)) {
		ret = -EINVAL;
		goto out;
	}
	ret = 0;
	for (i = 0; i < 2; i++) {
		const u8 *record = raw + 24 * i;
		u32 r = get_unaligned_le32(record);

		if (!r || r >= 0xfffffd || get_unaligned_le32(record + 4) != 1 ||
		    get_unaligned_le32(record + 8) != r + 1) {
			ret = -EBADMSG;
			break;
		}
		in[i].resistance = r;
	}
out:
	memzero_explicit(raw, sizeof(raw));
	return ret;
}

/* XM algorithm header from the pinned CP4A program, in 24-bit words. */
static const struct {
	u32 id, ver, base, words;
} test_xm[] = {
	{ 0x500a2, 0xd0001, 0x1b38, 0x34 },
	{ 0x5200f, 0x30001, 0x1a66, 0xa1 },
	{ 0x5f203, 0x10002, 0x1cff, 0x5 },
	{ 0x5f206, 0x10101, 0xd4, 0xd2 },
	{ 0x5f20e, 0x20103, 0x167f, 0x2f },
	{ 0x5f20f, 0x10101, 0x308, 0xc },
	{ 0x5f210, 0x60603, 0xb6a, 0x582 },
	{ 0x5f211, 0x10102, 0xa06, 0xfa },
	{ 0x5f212, 0x40300, 0x40c, 0x1e },
	{ 0x5f213, 0x10200, 0x14cf, 0x35 },
	{ 0x5f214, 0x10100, 0x15da, 0xa4 },
	{ 0x5f215, 0x10300, 0x16ae, 0x94 },
	{ 0x5f216, 0x20102, 0x1791, 0x2b },
	{ 0x5f217, 0x10004, 0x17f5, 0x2e },
	{ 0x5f218, 0x10005, 0x1870, 0x29 },
	{ 0x5f219, 0x10400, 0x880, 0x80 },
	{ 0x5f21a, 0x20001, 0x192a, 0x100 },
	{ 0x5f21c, 0x10101, 0x1b07, 0x31 },
	{ 0x5f21d, 0x10100, 0x1ba5, 0x16 },
	{ 0x5f21f, 0x10300, 0x1bbb, 0x11 },
	{ 0x5f220, 0x20200, 0x1a38, 0x1e },
	{ 0x5f223, 0x30100, 0x700, 0x76 },
	{ 0x5f224, 0x60501, 0x479, 0x3b },
	{ 0x5f225, 0x10502, 0x776, 0x26 },
	{ 0x5f227, 0x20003, 0x7de, 0xa2 },
	{ 0x5f230, 0x10000, 0x189e, 0x40 },
	{ 0x5f231, 0x20203, 0x18de, 0x34 },
	{ 0x5f232, 0x10100, 0x1748, 0x12 },
};

static bool test_region(const struct cs_dsp_alg_region *region, u32 end)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(test_xm); i++)
		if (test_xm[i].id == region->alg)
			return region->base == test_xm[i].base &&
			       region->ver == test_xm[i].ver &&
			       end <= test_xm[i].words * (region->type == WMFW_ADSP2_XM ? 4 : 3);
	return false;
}

/* Validate all destinations before writing. Packed offsets are byte offsets. */
enum test_op { TEST_VALIDATE, TEST_WRITE, TEST_VERIFY };

static int test_coeff(struct cs_dsp *dsp, const struct firmware *fw,
		      bool delta, enum test_op op)
{
	const struct wmfw_coeff_hdr *hdr = (const void *)fw->data;
	unsigned int pos = sizeof(*hdr), blocks = 0, bytes = 0;
	int ret;

	u8 *check __free(kfree) = kmalloc(552, GFP_KERNEL);

	if (!check)
		return -ENOMEM;
	guard(mutex)(&dsp->pwr_lock);
	if (fw->size != (delta ? 356 : 11684) || memcmp(hdr->magic, "WMDR", 4) ||
	    le32_to_cpu(hdr->len) != pos)
		return -EINVAL;
	while (pos < fw->size) {
		const struct wmfw_coeff_item *item = (const void *)(fw->data + pos);
		struct cs_dsp_alg_region *region;
		unsigned int type, off, len, reg, addr, limit;

		if (fw->size - pos < sizeof(*item))
			return -EINVAL;
		pos += sizeof(*item);
		len = le32_to_cpu(item->len);
		off = le16_to_cpu(item->offset);
		type = le16_to_cpu(item->type);
		if (!len || len > 552 || len > fw->size - pos || (len | off) & 3 ||
		    item->offset32 || (type != WMFW_ADSP2_XM &&
				      (delta || type != WMFW_HALO_XM_PACKED)))
			return -EINVAL;
		region = cs_dsp_find_alg_region(dsp, type, le32_to_cpu(item->id));
		if (!region || !test_region(region, off + len) ||
		    region->ver != le32_to_cpu(item->ver) >> 8)
			return -EINVAL;
		if (type == WMFW_ADSP2_XM) {
			reg = CS35L43_DSP1_XMEM_UNPACKED24_0;
			addr = region->base * 4 + off;
			limit = 8192 * 4;
			if (delta && addr <= CAL_ADDR * 4 && addr + len > CAL_ADDR * 4)
				return -EINVAL;
		} else {
			reg = CS35L43_DSP1_XMEM_PACKED_0;
			addr = (region->base * 3 & ~3U) + off;
			limit = 8192 * 3;
		}
		if (addr + len > limit)
			return -ERANGE;
		if (op == TEST_WRITE) {
			ret = regmap_raw_write(dsp->regmap, reg + addr, item->data, len);
			if (ret)
				return ret;
		}
		if (op != TEST_VALIDATE) {
			ret = regmap_raw_read(dsp->regmap, reg + addr, check, len);
			if (ret || memcmp(item->data, check, len))
				return ret ?: -EIO;
		}
		pos += len;
		bytes += len;
		blocks++;
	}
	if (blocks != (delta ? 14 : 323) || bytes != (delta ? 60 : 5208))
		return -EINVAL;
	return 0;
}

static int test_expect(struct regmap *map, u32 reg, u32 mask, u32 expected)
{
	unsigned int v;
	int ret = regmap_read_bypassed(map, reg, &v);

	return ret ?: ((v & mask) == expected ? 0 : -EIO);
}

static int test_masks(struct regmap *map, bool set)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		u32 reg = CS35L43_IRQ1_MASK_1 + 4 * i;

		if (set) {
			ret = regmap_write(map, reg, U32_MAX);
			if (ret)
				return ret;
		}
		ret = test_expect(map, reg, U32_MAX, U32_MAX);
		if (ret)
			return ret;
	}
	return 0;
}

static int test_off(int active)
{
	int i, ret;

	for (i = 0; i < 2; i++) {
		struct test_amp *a = pair[i];
		struct regmap *map = a->amp.regmap;
		unsigned int gain;
		int pcm;

		if (a->error)
			return a->error;
		ret = cs35l43_read_levels(&a->amp, &gain, &pcm);
		if (ret || gain > 6 || pcm > 817)
			return ret ?: -ERANGE;
		if (test_masks(map, false) ||
		    test_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ||
		    test_expect(map, CS35L43_BLOCK_ENABLES, U32_MAX, 0x20) ||
		    test_expect(map, CS35L43_IRQ1_STS_1, U32_MAX, 0x10000) ||
		    test_expect(map, CS35L43_IRQ1_EINT_1, GENMASK(29, 18) | BIT(15), 0) ||
		    test_expect(map, CS35L43_IRQ1_EINT_2, 0x27ca0600, 0) ||
		    test_expect(map, CS35L43_IRQ1_EINT_3, 0x400c1, 0) ||
		    test_expect(map, CS35L43_IRQ1_STS_3, 0x400c1, 0) ||
		    test_expect(map, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), i == active))
			return -EIO;
		/* Only the clock flags may change under PLL force. */
		if (test_expect(map, CS35L43_IRQ1_STS_2, i == active ? 0xffffff80 : U32_MAX,
				i == active ? 0x145000 : 0x145008))
			return -EIO;
	}
	return 0;
}

static int test_live(struct regmap *map, u32 *beat, u32 *audio)
{
	int i, ret;

	if (test_expect(map, 0x2800fa8, U32_MAX, 2) ||
	    test_expect(map, 0x2801070, U32_MAX, 0))
		return -EIO;
	for (i = 0; i < 4; i++)
		if (test_expect(map, CS35L43_DSP1_SCRATCH1 + 8 * i, U32_MAX, 0))
			return -EIO;
	ret = regmap_read(map, 0x280105c, audio);
	return ret ?: regmap_read(map, 0x2800fac, beat);
}

static int test_cal_word(struct cs_dsp *dsp, u32 value, bool write)
{
	struct cs_dsp_alg_region *region;
	u32 actual;
	int ret;

	guard(mutex)(&dsp->pwr_lock);
	region = cs_dsp_find_alg_region(dsp, WMFW_ADSP2_XM, 0x5f210);
	if (!region || region->base != 0xb6a || !dsp->running)
		return -EINVAL;
	if (write) {
		ret = cs_dsp_write_data_word(dsp, WMFW_ADSP2_XM, CAL_ADDR, value);
		if (ret)
			return ret;
	}
	ret = cs_dsp_read_data_word(dsp, WMFW_ADSP2_XM, CAL_ADDR, &actual);
	return ret ?: (actual == value ? 0 : -EIO);
}

static int test_run(struct cs_dsp *dsp, struct test_inputs *in, int side, u32 *audio)
{
	u32 before, after;
	int ret;

	/* The generic coefficient loader can log and swallow write failures. */
	ret = cs_dsp_power_up(dsp, &in->program, cs35l43_program[side].name,
			      NULL, NULL, "Protection");
	if (ret)
		return ret;
	if (dsp->fw_id != 0x1820d6 || dsp->fw_id_version != 0x071d01)
		return -EINVAL;
	ret = test_coeff(dsp, &in->model, false, TEST_VALIDATE);
	if (!ret)
		ret = test_coeff(dsp, &in->delta, true, TEST_VALIDATE);
	if (!ret)
		ret = test_coeff(dsp, &in->model, false, TEST_WRITE);
	if (!ret)
		ret = test_coeff(dsp, &in->model, false, TEST_VERIFY);
	if (!ret)
		ret = regmap_write(dsp->regmap, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY);
	if (!ret)
		ret = test_expect(dsp->regmap, CS35L43_PWRMGT_CTL,
				  CS35L43_MEM_RDY, CS35L43_MEM_RDY);
	if (!ret)
		ret = cs_dsp_run(dsp);
	if (!ret)
		ret = regmap_write(dsp->regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
				   CS35L43_MBOX_CMD_PREVENT_HIBERNATE);
	if (ret)
		return ret;

	msleep(100);
	ret = test_off(side);
	if (!ret)
		ret = test_live(dsp->regmap, &before, audio);
	if (!ret)
		ret = test_cal_word(dsp, in->resistance, true);
	if (!ret)
		ret = test_coeff(dsp, &in->delta, true, TEST_WRITE);
	if (!ret)
		ret = test_cal_word(dsp, in->resistance, false);
	if (!ret)
		ret = test_off(side);
	if (!ret)
		ret = test_live(dsp->regmap, &before, audio);
	if (ret)
		return ret;

	msleep(50);
	ret = test_live(dsp->regmap, &after, audio);
	if (ret || (s32)(after - before) <= 0)
		return ret ?: -ETIMEDOUT;
	ret = test_coeff(dsp, &in->delta, true, TEST_VERIFY);
	if (!ret)
		ret = test_cal_word(dsp, in->resistance, false);
	return ret ?: test_off(side);
}

static int test_side(int side, struct test_inputs *in)
{
	struct test_amp *a = pair[side];
	struct regmap *map = a->amp.regmap;
	struct cs_dsp *dsp = &a->amp.dsp.cs_dsp;
	u32 ref, power, audio = 0;
	int ret, cleanup = 0;

	ret = test_off(-1);
	if (!ret)
		ret = regmap_read(map, CS35L43_REFCLK_INPUT, &ref);
	if (!ret)
		ret = regmap_read(map, CS35L43_PWRMGT_CTL, &power);
	if (ret || (ref & CS35L43_PLL_FORCE_EN_MASK))
		return ret ?: -EBUSY;

	dsp->num = 1;
	dsp->type = WMFW_HALO;
	dsp->dev = a->amp.dev;
	dsp->regmap = map;
	dsp->base = CS35L43_DSP1_CLOCK_FREQ;
	dsp->base_sysinfo = CS35L43_DSP1_SYS_INFO_ID;
	dsp->mem = cs35l43_dsp1_regions;
	dsp->num_mems = ARRAY_SIZE(cs35l43_dsp1_regions);
	dsp->lock_regions = U32_MAX;
	ret = cs_dsp_halo_init(dsp);
	if (ret)
		return ret;

	/* Keep the SPI clock at the conservative no-PLL rate throughout. */
	ret = regmap_write(map, CS35L43_REFCLK_INPUT, ref | CS35L43_PLL_FORCE_EN_MASK);
	if (!ret) {
		deadline = jiffies + 10 * HZ;
		timed = true;
		ret = test_run(dsp, in, side, &audio);
		timed = false;
	}

	if (dsp->running)
		cs_dsp_stop(dsp);
	if (test_expect(map, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0))
		cleanup = -EIO;
	cs_dsp_power_down(dsp);
	cs_dsp_remove(dsp);
	if (regmap_write(map, CS35L43_PWRMGT_CTL, power))
		cleanup = -EIO;
	if (regmap_write(map, CS35L43_REFCLK_INPUT, ref))
		cleanup = -EIO;
	usleep_range(2000, 2500);
	if (test_expect(map, CS35L43_REFCLK_INPUT, U32_MAX, ref) ||
	    test_expect(map, CS35L43_PWRMGT_CTL, U32_MAX, power) ||
	    test_off(-1) || a->error)
		cleanup = -EIO;
	if (ret || cleanup) {
		dev_err(a->amp.dev, "standby error=%d cleanup=%d bus=%d\n",
			ret, cleanup, a->error);
		return ret ?: cleanup;
	}

	dev_info(a->amp.dev, "standby side=%d fw=1820d6 version=071d01 model=323 cal=ok delta=%d words=15 halo=2 heartbeat=ok error=0 scratch=0 audio=%u off=both stopped=1\n",
		 side, side + 3, audio);
	return 0;
}

static int test_pair(void)
{
	struct test_inputs in[2] = {};
	int i, ret;

	ret = test_calibration(in);
	for (i = 0; i < 2 && !ret; i++) {
		ret = test_image(&cs35l43_program[i], &in[i].program, 39396);
		if (!ret)
			ret = test_image(&cs35l43_model[i], &in[i].model, 11684);
		if (!ret)
			ret = test_image(&cs35l43_media[i], &in[i].delta, 356);
	}

	for (i = 0; i < 2 && !ret; i++)
		ret = test_side(i, &in[i]);
	for (i = 0; i < 2; i++) {
		vfree(in[i].program.data);
		vfree(in[i].model.data);
		vfree(in[i].delta.data);
	}
	memzero_explicit(in, sizeof(in));
	return ret;
}

static int test_prepare(struct test_amp *a)
{
	struct regmap *map = a->amp.regmap;
	u32 blocks;
	int ret;

	if (test_expect(map, CS35L43_DEVID, U32_MAX, 0x35a43) ||
	    test_expect(map, CS35L43_REVID, U32_MAX, 0xb1) ||
	    test_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0))
		return -ENODEV;
	ret = test_masks(map, true);
	if (ret)
		return ret;
	ret = regmap_read(map, CS35L43_BLOCK_ENABLES, &blocks);
	/* A bare codec still has the four monitor bits normally cleared by DAPM. */
	if (ret || (blocks != 0x3321 && blocks != 0x21 && blocks != 0x20))
		return ret ?: -EINVAL;
	ret = regmap_write(map, CS35L43_BLOCK_ENABLES, 0x20);
	if (!ret)
		ret = regmap_multi_reg_write(map, cs35l43_errata_patch,
					     ARRAY_SIZE(cs35l43_errata_patch));
	if (!ret)
		ret = cs35l43_apply_cap(&a->amp);
	if (!ret)
		ret = regmap_write(map, CS35L43_IRQ1_EINT_1,
				   CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK);
	/* The ROM is already running at reset release. Mirror HALO stop,
	 * checking each operation before either side can load firmware.
	 */
	if (!ret)
		ret = regmap_update_bits(map, CS35L43_DSP1_WDT_CONTROL, BIT(0), 0);
	if (!ret)
		ret = regmap_update_bits(map, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0);
	if (!ret)
		ret = regmap_write_bits(map, CS35L43_DSP1_CORE_SOFT_RESET, BIT(0), BIT(0));
	if (!ret)
		ret = test_expect(map, CS35L43_DSP1_WDT_CONTROL, BIT(0), 0);
	if (!ret)
		ret = test_expect(map, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0);
	return ret ?: a->error;
}

static int test_reset(void)
{
	int i;

	for (i = 0; i < 2; i++)
		if (pair[i] && pair[i]->amp.reset_gpio) {
			struct gpio_desc *gpio = pair[i]->amp.reset_gpio;

			if (gpiod_set_value_cansleep(gpio, 0) || gpiod_get_value_cansleep(gpio))
				return -EIO;
			return 0;
		}
	return -ENODEV;
}

/* No wait in the first probe. Only the second may start the pair. */
int cs35l43_standby_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	unsigned int side = spi_get_chipselect(spi, 0);
	struct cs35l43_private *amp;
	struct test_amp *a;
	const char *prefix;
	int ret, i;

	guard(mutex)(&pair_lock);
	if (attempted || side > 1 || pair[side] || !of_machine_is_compatible("google,lga-rango") ||
	    !of_device_is_compatible(dev->of_node, "cirrus,cs35l43") ||
	    !of_property_read_bool(dev->of_node, "cirrus,low-pwr-mode-standby") ||
	    max_gain != 6 || max_pcm != 817)
		return -EPERM;
	if (side ? (of_property_read_string(dev->of_node, "sound-name-prefix", &prefix) ||
		    strcmp(prefix, "R")) : of_property_present(dev->of_node, "sound-name-prefix"))
		return -EINVAL;
	if (pair[!side] && pair[!side]->spi->controller != spi->controller)
		return -EINVAL;
	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	amp = &a->amp;
	a->spi = spi;
	amp->dev = dev;
	amp->max_spi_freq = spi->max_speed_hz;
	spi_set_drvdata(spi, a);
	amp->regmap = devm_regmap_init(dev, &test_bus, a, &test_map);
	if (IS_ERR(amp->regmap))
		return PTR_ERR(amp->regmap);
	amp->num_supplies = ARRAY_SIZE(cs35l43_supplies);
	for (i = 0; i < amp->num_supplies; i++)
		amp->supplies[i].supply = cs35l43_supplies[i];
	ret = devm_regulator_bulk_get(dev, amp->num_supplies, amp->supplies);
	if (ret)
		return ret;
	ret = regulator_bulk_enable(amp->num_supplies, amp->supplies);
	if (ret)
		return ret;

	if (!pair[!side]) {
		amp->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
		if (IS_ERR(amp->reset_gpio)) {
			ret = PTR_ERR(amp->reset_gpio);
			goto fail;
		}
		pair[side] = a;
		return 0;
	}

	attempted = true;
	pair[side] = a;
	usleep_range(2000, 2100);
	ret = gpiod_set_value_cansleep(pair[!side]->amp.reset_gpio, 1);
	if (ret || gpiod_get_value_cansleep(pair[!side]->amp.reset_gpio) != 1) {
		ret = ret ?: -EIO;
		goto reset;
	}
	usleep_range(2000, 2100);
	for (i = 0; i < 2; i++) {
		pair[i]->spi->max_speed_hz = CS35L43_SPI_MAX_FREQ_NO_PLL;
		ret = spi_setup(pair[i]->spi);
		if (!ret)
			ret = test_prepare(pair[i]);
		if (ret)
			break;
	}
	if (!ret)
		ret = test_pair();
reset:
	if (test_reset()) {
		dev_err(dev, "standby reset failed, first error=%d\n", ret);
		ret = ret ?: -EIO;
	}
	for (i = 0; i < 2; i++) {
		pair[i]->spi->max_speed_hz = pair[i]->amp.max_spi_freq;
		if (spi_setup(pair[i]->spi))
			ret = ret ?: -EIO;
	}
	if (!ret) {
		dev_info(dev, "standby pair complete, reset asserted\n");
		return 0;
	}
	pair[side] = NULL;
fail:
	regulator_bulk_disable(amp->num_supplies, amp->supplies);
	return ret;
}

void cs35l43_standby_shutdown(void)
{
	guard(mutex)(&pair_lock);
	attempted = true;
	if (test_reset())
		pr_err("cs35l43 standby shutdown reset failed\n");
}

void cs35l43_standby_remove(struct spi_device *spi)
{
	struct test_amp *a = spi_get_drvdata(spi);

	guard(mutex)(&pair_lock);
	attempted = true;
	test_reset();
	pair[spi_get_chipselect(spi, 0)] = NULL;
	regulator_bulk_disable(a->amp.num_supplies, a->amp.supplies);
}
