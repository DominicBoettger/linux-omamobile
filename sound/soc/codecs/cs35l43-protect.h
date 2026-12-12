/* SPDX-License-Identifier: GPL-2.0 */
/* Rango CP4A speaker protection. No firmware fallback. */
#include <crypto/sha2.h>
#include <linux/hex.h>
#include <linux/vmalloc.h>
#include <linux/kernel_read_file.h>
#include <linux/unaligned.h>

#define PROT_ROOT "/run/rango-dsp-input/"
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


struct cs35l43_protection {
	struct cs_dsp dsp;
	struct spi_device *spi;
	struct delayed_work monitor;
	const struct firmware *delta;
	const struct firmware *loading_model;
	size_t model_pos;
	unsigned int model_writes;
	bool applied;
	int error;
	bool pm_compared;
	bool initialized;
	bool playing;
};

struct prot_inputs {
	const struct firmware *program, *model, *delta;
	u32 resistance;
};

/* Separate uncached transport. Keep even errors swallowed by HALO helpers. */
static int prot_error(struct cs35l43_protection *a, int ret)
{
	if (ret && !a->error)
		a->error = ret;
	return ret;
}

/* Observation only. Never acknowledge a latch. */
static int prot_sample(struct cs35l43_protection *p, const char *phase)
{
	static const u32 regs[] = {
		CS35L43_IRQ1_EINT_3, CS35L43_DSP1_MPU_XM_VIO_STATUS,
		CS35L43_DSP1_MPU_YM_VIO_STATUS, CS35L43_DSP1_MPU_PM_VIO_STATUS,
		CS35L43_DSP1_MPU_LOCK_STATE,
	};
	struct cs35l43_private *amp = spi_get_drvdata(p->spi);
	u32 v[ARRAY_SIZE(regs)];
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read_bypassed(amp->regmap, regs[i], &v[i]);
		if (ret) {
			dev_err(amp->dev, "mpu phase=%s reg=%#x rc=%d\n",
				phase, regs[i], ret);
			return prot_error(p, ret);
		}
	}
	dev_info(amp->dev,
		 "mpu phase=%s EINT3=0x%08x XM=0x%08x YM=0x%08x PM=0x%08x LOCK=0x%08x rc=0\n",
		 phase, v[0], v[1], v[2], v[3], v[4]);
	return 0;
}

/* At ROM stop the private regmap does not exist yet. */
static int prot_vio(struct cs35l43_protection *p, const char *phase)
{
	struct device *dev = &p->spi->dev;
	u8 request[6] = {};
	__be32 pair[6];
	int ret;

	put_unaligned_be32(BIT(31) | (CS35L43_DSP1_MPU_XM_VIO_STATUS - 4), request);
	ret = spi_write_then_read(p->spi, request, sizeof(request), pair, sizeof(pair));
	if (ret) {
		dev_err(dev, "mpu-vio phase=%s rc=%d\n", phase, ret);
		return prot_error(p, ret);
	}
	dev_info(dev,
		 "mpu-vio phase=%s XM_ADDR=0x%08x XM=0x%08x YM_ADDR=0x%08x YM=0x%08x PM_ADDR=0x%08x PM=0x%08x rc=0\n",
		 phase, be32_to_cpu(pair[0]), be32_to_cpu(pair[1]), be32_to_cpu(pair[2]),
		 be32_to_cpu(pair[3]), be32_to_cpu(pair[4]), be32_to_cpu(pair[5]));
	return 0;
}

static int prot_model_write(struct cs35l43_protection *p, u32 reg,
			    const void *payload, size_t bytes);

static int prot_write(void *ctx, const void *buf, size_t len)
{
	struct cs35l43_protection *a = ctx;
	u32 reg, v;
	int ret;

	if (len < 10 || (len - 6) % 4)
		return prot_error(a, -EINVAL);
	reg = get_unaligned_be32(buf);
	v = get_unaligned_be32(buf + 6);
	if (reg == CS35L43_DSP1_CCM_CORE_CONTROL ||
	    reg == CS35L43_DSP_VIRTUAL1_MBOX_1)
		return prot_error(a, -EPERM);
	if ((len != 10 && reg < CS35L43_DSP1_XMEM_PACKED_0) ||
	    (reg == CS35L43_GLOBAL_ENABLES && v) ||
	    (reg == CS35L43_BLOCK_ENABLES && v != 0x20))
		return prot_error(a, -EPERM);
	/* setup_algs populates the list after WMFW, before the first BIN write. */
	if (a->loading_model && !list_empty(&a->dsp.alg_regions)) {
		if (a->error)
			return a->error;
		ret = prot_model_write(a, reg, buf + 6, len - 6);
		if (ret)
			return prot_error(a, ret);
	}
	return prot_error(a, spi_write(a->spi, buf, len));
}

static int prot_read(void *ctx, const void *reg, size_t n, void *val, size_t len)
{
	struct cs35l43_protection *a = ctx;

	return prot_error(a, spi_write_then_read(a->spi, reg, n, val, len));
}

static const struct regmap_bus prot_bus = {
	.write = prot_write,
	.read = prot_read,
	.read_flag_mask = 0x80,
};

static bool prot_private(struct device *dev, unsigned int reg)
{
	return true;
}

static const struct regmap_config prot_map = {
	.reg_bits = 32,
	.val_bits = 32,
	.pad_bits = 16,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = CS35L43_DSP1_PMEM_5114,
	.precious_reg = prot_private,
	.cache_type = REGCACHE_NONE,
};


static int prot_image(struct device *dev, const struct cs35l43_image *image,
		      const struct firmware **fw, size_t size)
{
	u8 hash[SHA256_DIGEST_SIZE], expected[SHA256_DIGEST_SIZE];
	char path[128];
	int ret;

	snprintf(path, sizeof(path), "cirrus/rango/%s", image->name);
	ret = request_firmware_direct(fw, path, dev);
	if (ret)
		return ret;
	if ((*fw)->size != size || hex2bin(expected, image->sha256, sizeof(expected)))
		return -EBADMSG;
	sha256((*fw)->data, size, hash);
	return memcmp(hash, expected, sizeof(hash)) ? -EBADMSG : 0;
}

static int prot_calibration(struct prot_inputs *in, int side)
{
	u8 raw[48] = {};
	void *data = raw;
	int i, ret;

	ret = kernel_read_file_from_path_initns(PROT_ROOT "speaker.cal", 0, &data,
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
		if (i == side)
			in->resistance = r;
	}
out:
	memzero_explicit(raw, sizeof(raw));
	return ret;
}

/* XM algorithm header from the pinned CP4A program, in 24-bit words. */
static const struct {
	u32 id, ver, base, words;
} prot_xm[] = {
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

/*
 * cs_dsp retains the loaded bases and versions. Sizes come from the
 * pinned WMFW header, not from the lengths of individual BIN writes.
 */
static int prot_log_xm(struct cs_dsp *dsp)
{
	struct cs_dsp_alg_region *region;
	int i;

	guard(mutex)(&dsp->pwr_lock);
	for (i = 0; i < ARRAY_SIZE(prot_xm); i++) {
		region = cs_dsp_find_alg_region(dsp, WMFW_ADSP2_XM, prot_xm[i].id);
		if (!region || region->base != prot_xm[i].base ||
		    region->ver != prot_xm[i].ver)
			return -EBADMSG;
		dev_info(dsp->dev, "mpu-xm id=0x%06x ver=0x%06x base=0x%04x words=0x%04x\n",
			 region->alg, region->ver, region->base, prot_xm[i].words);
	}
	return 0;
}

static bool prot_region(const struct cs_dsp_alg_region *region, u32 end)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(prot_xm); i++)
		if (prot_xm[i].id == region->alg)
			return region->base == prot_xm[i].base &&
			       region->ver == prot_xm[i].ver &&
			       end <= prot_xm[i].words * (region->type == WMFW_ADSP2_XM ? 4 : 3);
	return false;
}

/* Validate all destinations before writing. Packed offsets are byte offsets. */
/*
 * The generic loader can skip a block or swallow a transport error.
 * While it holds pwr_lock, check each transfer against the pinned BIN
 * and the loaded regions without performing recursive regmap I/O.
 */
static int prot_model_write(struct cs35l43_protection *p, u32 reg,
			    const void *payload, size_t bytes)
{
	const struct firmware *fw = p->loading_model;
	const struct wmfw_coeff_item *item;
	struct cs_dsp_alg_region *region;
	unsigned int type, off, addr;

	lockdep_assert_held(&p->dsp.pwr_lock);
	if (p->dsp.fw_id != 0x1820d6 || p->dsp.fw_id_version != 0x071d01 ||
	    p->model_pos > fw->size || fw->size - p->model_pos < sizeof(*item))
		return -EBADMSG;
	item = (const void *)(fw->data + p->model_pos);
	off = le16_to_cpu(item->offset);
	type = le16_to_cpu(item->type);
	if (bytes != le32_to_cpu(item->len) || bytes > 552 || (bytes | off) & 3 ||
	    bytes > fw->size - p->model_pos - sizeof(*item) || item->offset32 ||
	    (type != WMFW_ADSP2_XM && type != WMFW_HALO_XM_PACKED))
		return -EBADMSG;
	region = cs_dsp_find_alg_region(&p->dsp, type, le32_to_cpu(item->id));
	if (!region || !prot_region(region, off + bytes) ||
	    region->ver != le32_to_cpu(item->ver) >> 8)
		return -EBADMSG;
	if (type == WMFW_ADSP2_XM)
		addr = CS35L43_DSP1_XMEM_UNPACKED24_0 + region->base * 4;
	else
		addr = CS35L43_DSP1_XMEM_PACKED_0 + (region->base * 3 & ~3U);
	if (reg != addr + off || memcmp(payload, item->data, bytes))
		return -EBADMSG;
	p->model_pos += sizeof(*item) + bytes;
	p->model_writes++;
	return 0;
}

enum prot_op { PROT_VALIDATE, PROT_WRITE, PROT_VERIFY };

static int prot_coeff(struct cs_dsp *dsp, const struct firmware *fw,
		      bool delta, enum prot_op op)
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
		if (!region || !prot_region(region, off + len) ||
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
		if (op == PROT_WRITE) {
			ret = regmap_raw_write(dsp->regmap, reg + addr, item->data, len);
			if (ret)
				return ret;
		}
		if (op != PROT_VALIDATE) {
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

static int prot_expect(struct regmap *map, u32 reg, u32 mask, u32 expected)
{
	unsigned int v;
	int ret = regmap_read_bypassed(map, reg, &v);

	return ret ?: ((v & mask) == expected ? 0 : -EIO);
}

/* Keep the stock writes. Only bits 29:0 of IRQ bank 2 have sources. */
static int prot_set_mask(struct regmap *map, u32 reg, u32 value)
{
	u32 valid = reg == CS35L43_IRQ1_MASK_2 ? GENMASK(29, 0) : U32_MAX;
	int ret;

	ret = regmap_write(map, reg, value);
	if (!ret)
		ret = prot_expect(map, reg, valid, value & valid);
	if (ret)
		dev_err(regmap_get_device(map), "protection IRQ mask %#x failed: %d\n",
			reg, ret);
	return ret;
}

/* CP4A checks these words at DSP_AUDIO events, not during preload. */
static int prot_live(struct cs35l43_protection *p)
{
	static const u32 regs[] = {
		0x2800fa8, 0x2801070, CS35L43_DSP1_SCRATCH1, CS35L43_DSP1_SCRATCH2,
		CS35L43_DSP1_SCRATCH3, CS35L43_DSP1_SCRATCH4,
	};
	unsigned int i;
	u32 value;
	int ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(p->dsp.regmap, regs[i], &value);
		if (ret) {
			dev_err(p->dsp.dev, "protection read %#x failed: %d\n", regs[i], ret);
			return prot_error(p, ret);
		}
		if (value != (i ? 0 : 2)) {
			dev_err(p->dsp.dev, "protection check %#x failed\n", regs[i]);
			return prot_error(p, -EIO);
		}
	}
	return p->error;
}

/* CP4A only. Both digest-pinned images have a single packed PM block. */
#define PROT_PM_OFFSET 0x1350
#define PROT_PM_BYTES (4072 * 5)

static int prot_stopped(struct cs35l43_protection *p)
{
	struct regmap *map = p->dsp.regmap;

	if (p->error || !p->dsp.booted || p->dsp.running || p->playing)
		return -EIO;
	return prot_expect(map, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0) ?:
	       prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
	       prot_expect(map, CS35L43_BLOCK_ENABLES, U32_MAX, 0x20) ?:
	       prot_expect(map, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY, CS35L43_MEM_RDY);
}

static int prot_compare_pm(struct cs35l43_protection *p, const struct firmware *fw)
{
	struct device *dev = p->dsp.dev;
	const u8 *image;
	unsigned int off, i, len;
	int first = -1, ret;
	u8 buf[500];

	if (fw->size < PROT_PM_OFFSET + PROT_PM_BYTES)
		return -EBADMSG;
	image = fw->data + PROT_PM_OFFSET;
	if (get_unaligned_le32(image - 8) != (WMFW_HALO_PM_PACKED << 24) ||
	    get_unaligned_le32(image - 4) != PROT_PM_BYTES)
		return -EBADMSG;

	/* Four 40-bit words per five registers. Preserve wire byte order. */
	for (off = 0; off < PROT_PM_BYTES; off += len) {
		len = min_t(unsigned int, sizeof(buf), PROT_PM_BYTES - off);
		ret = regmap_raw_read(p->dsp.regmap, CS35L43_DSP1_PMEM_0 + off, buf, len);
		if (ret) {
			dev_err(dev, "pm-read offset=%u rc=%d\n", off, ret);
			memzero_explicit(buf, sizeof(buf));
			return ret;
		}
		for (i = 0; first < 0 && i < len; i++)
			if (buf[i] != image[off + i])
				first = off + i;
	}
	memzero_explicit(buf, sizeof(buf));
	/* Complete both observations even on mismatch. Never start the core. */
	dev_info(dev, "pm-compare bytes=%u match=%u first=%d rc=0\n", off, first < 0, first);
	p->pm_compared = true;
	return 0;
}

static int prot_run(struct cs_dsp *dsp, struct prot_inputs *in, int side,
		    const char **phase)
{
	struct cs35l43_protection *p = container_of(dsp, struct cs35l43_protection, dsp);
	int ret;

	/* CP4A loads coefficients before initializing the control caches. */
	if (!list_empty(&dsp->alg_regions))
		return -EINVAL;
	p->model_pos = sizeof(struct wmfw_coeff_hdr);
	p->model_writes = 0;
	p->loading_model = in->model;
	ret = cs_dsp_power_up(dsp, in->program, cs35l43_program[side].name,
			      in->model, cs35l43_model[side].name, "Protection");
	p->loading_model = NULL;
	if (ret || p->error)
		return ret ?: p->error;
	if (p->model_pos != in->model->size || p->model_writes != 323)
		return -EBADMSG;
	if (dsp->fw_id != 0x1820d6 || dsp->fw_id_version != 0x071d01)
		return -EINVAL;
	*phase = "model";
	ret = prot_coeff(dsp, in->model, false, PROT_VALIDATE);
	if (!ret)
		ret = prot_coeff(dsp, in->delta, true, PROT_VALIDATE);
	if (!ret)
		ret = prot_coeff(dsp, in->model, false, PROT_VERIFY);
	if (ret)
		return ret;

	ret = prot_sample(p, "tuned");
	if (!ret)
		ret = prot_vio(p, "tuned");
	if (ret)
		return ret;
	*phase = "MEM_RDY";
	ret = regmap_write(dsp->regmap, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY);
	if (ret)
		return ret;
	*phase = "pm";
	return prot_stopped(p) ?: prot_sample(p, "before") ?: prot_vio(p, "before") ?:
	       prot_compare_pm(p, in->program) ?: prot_stopped(p) ?:
	       prot_sample(p, "after") ?: prot_vio(p, "after");
}

static int prot_preloaded(struct cs35l43_protection *p)
{
	if (!p->initialized || !p->dsp.booted || !p->dsp.running)
		return -ESHUTDOWN;
	return p->error;
}

static int prot_active(struct cs35l43_protection *p)
{
	int ret;

	ret = prot_preloaded(p);
	if (!ret && !p->applied)
		ret = -EIO;
	if (!ret)
		ret = prot_live(p);
	if (!ret)
		ret = prot_expect(p->dsp.regmap, 0x280105c, U32_MAX, 2);
	return prot_error(p, ret);
}

static int prot_route(struct cs35l43_private *amp)
{
	static const u32 inputs[] = { 8, 8, 0x29, 0x19, 0x18, 0x28 };
	struct regmap *map = amp->regmap;
	int i;

	for (i = 0; i < ARRAY_SIZE(inputs); i++)
		if (prot_expect(map, CS35L43_DSP1RX1_INPUT + 4 * i,
				CS35L43_INPUT_MASK, inputs[i]))
			return -EIO;
	if (!cs35l43_within_cap(amp) ||
	    prot_expect(map, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_MASK, CS35L43_INPUT_DSP_TX5) ||
	    prot_expect(map, CS35L43_BLOCK_ENABLES, 0x3700, 0x3700) ||
	    prot_expect(map, CS35L43_ASP_ENABLES1, CS35L43_ASP_RX1_EN_MASK,
			CS35L43_ASP_RX1_EN_MASK))
		return -EIO;
	return 0;
}

static int prot_command(struct cs35l43_private *amp, bool play)
{
	struct cs35l43_protection *p = amp->protection;
	struct regmap *map = p->dsp.regmap;
	const char *phase = "precondition";
	u32 state, allowed = play ? 0xc6 : 0x45;
	int ret;

	lockdep_assert_held(&amp->amp_lock);
	if (play) {
		ret = prot_preloaded(p);
		if (!ret)
			ret = prot_route(amp);
		if (!ret)
			ret = prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0);
		if (!ret)
			ret = prot_expect(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0);
		if (ret)
			goto fail;
		/* Even a failed PLAY may have reached the device. */
		p->playing = true;
	} else {
		cancel_delayed_work(&p->monitor);
		if (!p->playing || !p->initialized)
			return 0;
	}
	phase = "mailbox";
	ret = regmap_write(map, CS35L43_DSP_VIRTUAL1_MBOX_1,
			   play ? CS35L43_MBOX_CMD_AUDIO_PLAY : CS35L43_MBOX_CMD_AUDIO_PAUSE);
	if (ret)
		goto fail;
	usleep_range(2000, 2200);
	phase = "audio state";
	ret = regmap_read(map, 0x280105c, &state);
	if (ret)
		goto fail;
	/* CP4A accepts transient states at this first sample only. */
	if (state > 7 || !(allowed & BIT(state))) {
		dev_err(amp->dev, "protection unexpected audio state %u\n", state);
		ret = -EIO;
		goto fail;
	}
	phase = "DSP status";
	ret = prot_live(p);
	if (ret)
		goto fail;
	if (!play) {
		p->playing = false;
		return 0;
	}

	/* A single fixed media profile per side, reset on each preload. */
	if (!p->applied) {
		phase = "media delta";
		ret = prot_coeff(&p->dsp, p->delta, true, PROT_WRITE);
		if (!ret)
			ret = prot_coeff(&p->dsp, p->delta, true, PROT_VERIFY);
		if (ret)
			goto fail;
		p->applied = true;
	}
	phase = "pre-enable";
	ret = prot_preloaded(p);
	if (!ret)
		ret = prot_route(amp);
	if (ret)
		goto fail;
	mod_delayed_work(system_wq, &p->monitor, msecs_to_jiffies(200));
	return 0;

fail:
	dev_err(amp->dev, "protection %s %s failed: %d\n",
		play ? "PLAY" : "PAUSE", phase, ret);
	return prot_error(p, ret);
}

static int prot_power(struct cs35l43_private *amp)
{
	return prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, 1) ||
	       prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES, U32_MAX, 0x3721) ||
	       prot_expect(amp->regmap, CS35L43_IRQ1_STS_2, 0x107, 7);
}

static void prot_monitor(struct work_struct *work)
{
	struct cs35l43_protection *p = container_of(to_delayed_work(work),
						   struct cs35l43_protection, monitor);
	struct cs35l43_private *amp = spi_get_drvdata(p->spi);

	guard(mutex)(&amp->amp_lock);
	if (!p->playing)
		return;
	if (prot_power(amp) || prot_route(amp) || prot_active(p)) {
		prot_error(p, -EIO);
		dev_err(amp->dev, "protection lost\n");
		cs35l43_amp_off(amp);
		return;
	}
	schedule_delayed_work(&p->monitor, msecs_to_jiffies(200));
}

static ssize_t protection_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct cs35l43_private *amp = dev_get_drvdata(dev);
	struct cs35l43_protection *p = amp->protection;

	guard(mutex)(&amp->amp_lock);
	if (!p->initialized || !p->pm_compared || p->error || !p->dsp.booted ||
	    p->dsp.running || p->playing || amp->amp_powered)
		return -EIO;
	return sysfs_emit(buf, "fw=1820d6 version=071d01 model=323 pm=compared booted=1 running=0 playing=0\n");
}
DEVICE_ATTR_RO(protection);

static void prot_exit(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	int ret;

	if (!p || !p->initialized)
		return;
	disable_delayed_work_sync(&p->monitor);
	guard(mutex)(&amp->amp_lock);
	amp->clock_ready = false;
	cs35l43_amp_off(amp);
	p->playing = false;
	p->initialized = false;
	if (p->dsp.running)
		cs_dsp_stop(&p->dsp);
	ret = prot_expect(p->dsp.regmap, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0);
	if (ret || p->error)
		dev_err(amp->dev, "protection shutdown unverified: core=%d latched=%d\n",
			ret, p->error);
	cs_dsp_power_down(&p->dsp);
	cs_dsp_remove(&p->dsp);
	regmap_exit(p->dsp.regmap);
	release_firmware(p->delta);
}

static int prot_init(struct cs35l43_private *amp)
{
	struct device *dev = amp->dev;
	struct spi_device *spi = to_spi_device(dev);
	unsigned int side = spi_get_chipselect(spi, 0);
	struct cs35l43_protection *p;
	struct prot_inputs in = {};
	struct cs_dsp *dsp;
	const char *prefix;
	const char *phase = "inputs";
	u32 ref;
	int ret;

	if (!of_machine_is_compatible("google,lga-rango") || side > 1 ||
	    amp->low_pwr_mode != CS35L43_LOW_PWR_MODE_STANDBY ||
	    max_gain != 6 || max_pcm != 817 ||
	    prot_expect(amp->regmap, CS35L43_DEVID, U32_MAX, 0x35a43) ||
	    prot_expect(amp->regmap, CS35L43_REVID, U32_MAX, 0xb1))
		return -ENODEV;
	if (side ? (of_property_read_string(dev->of_node, "sound-name-prefix", &prefix) ||
		    strcmp(prefix, "R")) : of_property_present(dev->of_node, "sound-name-prefix"))
		return -EINVAL;
	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	amp->protection = p;
	p->spi = spi;
	INIT_DELAYED_WORK(&p->monitor, prot_monitor);
	for (int i = 0; i < 3; i++) {
		ret = prot_set_mask(amp->regmap, CS35L43_IRQ1_MASK_1 + 4 * i, U32_MAX);
		if (ret)
			return ret;
	}
	if (prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ||
	    regmap_write(amp->regmap, CS35L43_BLOCK_ENABLES, 0x20) ||
	    prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES, U32_MAX, 0x20) ||
	    prot_expect(amp->regmap, CS35L43_DSP1_WDT_CONTROL, BIT(0), 0) ||
	    prot_expect(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0) ||
	    cs35l43_apply_cap(amp) ||
	    regmap_read_bypassed(amp->regmap, CS35L43_REFCLK_INPUT, &ref) ||
	    (ref & CS35L43_PLL_FORCE_EN_MASK))
		return -EIO;
	ret = prot_sample(p, "rom");
	if (!ret)
		ret = prot_vio(p, "rom");
	if (ret)
		return ret;
	dsp = &p->dsp;
	dsp->num = 1;
	dsp->type = WMFW_HALO;
	dsp->dev = dev;
	dsp->base = CS35L43_DSP1_CLOCK_FREQ;
	dsp->base_sysinfo = CS35L43_DSP1_SYS_INFO_ID;
	dsp->mem = cs35l43_dsp1_regions;
	dsp->num_mems = ARRAY_SIZE(cs35l43_dsp1_regions);
	dsp->lock_regions = U32_MAX;
	dsp->regmap = regmap_init(NULL, &prot_bus, p, &prot_map);
	if (IS_ERR(dsp->regmap))
		return PTR_ERR(dsp->regmap);
	ret = cs_dsp_halo_init(dsp);
	if (ret) {
		regmap_exit(dsp->regmap);
		return ret;
	}
	p->initialized = true;
	ret = prot_calibration(&in, side);
	if (!ret)
		ret = prot_image(dev, &cs35l43_program[side], &in.program, 39396);
	if (!ret)
		ret = prot_image(dev, &cs35l43_model[side], &in.model, 11684);
	if (!ret)
		ret = prot_image(dev, &cs35l43_media[side], &in.delta, 356);
	if (!ret)
		ret = regmap_write(amp->regmap, CS35L43_REFCLK_INPUT,
				   ref | CS35L43_PLL_FORCE_EN_MASK);
	if (!ret) {
		phase = "load";
		ret = prot_run(dsp, &in, side, &phase);
	}
	release_firmware(in.program);
	release_firmware(in.model);
	p->delta = in.delta;
	memzero_explicit(&in, sizeof(in));
	if (regmap_write(amp->regmap, CS35L43_REFCLK_INPUT, ref) ||
	    prot_expect(amp->regmap, CS35L43_REFCLK_INPUT, U32_MAX, ref)) {
		dev_err(dev, "protection clock restore failed\n");
		ret = ret ?: -EIO;
	}
	if (!ret) {
		phase = "preload";
		ret = prot_sample(p, "ref");
		if (!ret)
			ret = prot_vio(p, "ref");
		if (!ret)
			ret = prot_stopped(p);
		if (!ret)
			ret = prot_log_xm(dsp);
		if (!ret)
			ret = p->pm_compared ? 0 : -EIO;
	}
	if (ret) {
		dev_err(dev, "protection %s failed: %d\n", phase, ret);
		prot_exit(amp);
	}
	return ret;
}
