/* SPDX-License-Identifier: GPL-2.0 */
/* Rango CP4A speaker protection. No firmware fallback. */
#include <crypto/sha2.h>
#include <linux/hex.h>
#include <linux/ktime.h>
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

/* Pinned CP4A algorithm 0x5f212, using its unpacked XM24 view. */
struct prot_window {
	u64 begin, end;
	u32 clock, state, last;
	int rc;
};

struct prot_trace {
	struct prot_window pre, mailbox, active;
	u64 begin, play, sent, enable_begin, enable_end;
	u64 pll_begin, pll_end, delta, verified;
	u32 ref, sts, before, after, pll_sts;
	/* @rc: the last single read; @result: the whole PLAY's return value. */
	int rc, result;
};

struct cs35l43_protection {
	struct prot_trace trace;
	struct cs_dsp dsp;
	struct spi_device *spi;
	u64 epoch;
	bool pup_pending, pause_attempted;
	int off_error;
	u32 play_state;
	u32 status_state;
	u32 active_state[5], active_last;
	unsigned int route_count;
	u32 route_reg, route_mask, route_expected, route_actual;
	int route_rc, active_rc;
	bool status_sampled;
	unsigned int active_count;
	bool play_sampled;
	const struct firmware *delta;
	const struct firmware *loading_model;
	size_t model_pos;
	unsigned int model_writes;
	bool applied;
	int error;
	bool mpu_locked;
	u32 ccm_request[2];
	unsigned int ccm_writes;
	bool ccm_armed;
	bool ccm_read;
	bool pm_match;
	bool ready;
	bool tdm_running;
	bool sleep_prepared;
	u32 sleep_ram_count;
	u64 cal_tag;
	bool initialized;
	bool playing;
	bool play_attempted;
	/*
	 * @rested: this side's DSP has played and paused since its preload,
	 * and the paired stop was verified clean (cs35l43_daily_stop). Cleared
	 * by each PLAY, by system sleep and by hibernate; a side that paused
	 * any other way refuses PLAY until its next preload.
	 * @warm: the current stream started from a rested side (set before
	 * its PLAY); only then may PLAY find RUNNING at once instead of
	 * WAITING. A fault is sticky in @error anyway.
	 */
	bool rested, warm;
	/* The fault path's PAUSE poll, logged after the stop. */
	struct prot_pause_read {
		/* after the sleep, and around the read; no @begin: not read */
		u64 wake, begin, at;
		u32 state;
		int rc;
	} pause_reads[4];
	unsigned int pause_count;
	u64 pause_sent;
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

/* The DSP map can already be locked here. Use the independent codec
 * transport, never its cache, to check the disabled output and latches.
 */
static int prot_cold_check(struct cs35l43_protection *p, const char *phase, u32 ccm)
{
	static const u32 regs[] = {
		CS35L43_DSP1_CCM_CORE_CONTROL, CS35L43_PWRMGT_CTL,
		CS35L43_GLOBAL_ENABLES, CS35L43_BLOCK_ENABLES, CS35L43_IRQ1_EINT_3,
		CS35L43_DSP1_MPU_XM_VIO_STATUS, CS35L43_DSP1_MPU_YM_VIO_STATUS,
		CS35L43_DSP1_MPU_PM_VIO_STATUS,
	};
	struct cs35l43_private *amp = spi_get_drvdata(p->spi);
	u32 v[ARRAY_SIZE(regs)];
	unsigned int i;
	int ret;

	if (p->error)
		return p->error;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read_bypassed(amp->regmap, regs[i], &v[i]);
		if (ret)
			return prot_error(p, ret);
	}

	dev_info(amp->dev,
		 "cold %s CCM=%#x PWR=%#x GLOBAL=%#x BLOCK=%#x EINT3=%#x XM=%#x YM=%#x PM=%#x\n",
		 phase, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
	if (v[0] != ccm || !(v[1] & CS35L43_MEM_RDY) || v[2] || v[3] != 0x20 ||
	    (v[4] & 0x400c1) || ((v[5] | v[6] | v[7]) & GENMASK(22, 17)))
		return prot_error(p, -EIO);
	return 0;
}

/*
 * CP4A stops ROM and starts FW through the same nonvolatile CCM cache.
 * Keep the private, uncached path for all other transfers, including
 * stop_core on a failed start. A failed bus write can dirty the cache.
 */
static int prot_ccm_pair(struct cs35l43_private *amp, const char *phase,
			 u32 *cached, u32 *live)
{
	int ret;

	ret = regmap_read(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, cached);
	if (!ret)
		ret = regmap_read_bypassed(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, live);
	if (ret)
		dev_err(amp->dev, "ccm phase=%s rc=%d\n", phase, ret);
	else
		dev_info(amp->dev, "ccm phase=%s cache=0x%08x live=0x%08x rc=0\n",
			 phase, *cached, *live);
	return ret;
}

static int prot_ccm_arm(struct cs35l43_protection *p)
{
	struct cs35l43_private *amp = spi_get_drvdata(p->spi);
	u32 cached, live;
	int ret;

	if (p->error || !p->pm_match || !p->mpu_locked || p->ccm_armed || p->ccm_writes)
		return prot_error(p, -EPERM);
	ret = prot_ccm_pair(amp, "locked", &cached, &live);
	if (ret || cached != BIT(7) || live)
		return prot_error(p, ret ?: -ENOLINK);
	p->ccm_armed = true;
	return 0;
}

/* Return the codec map value only to the two cs_dsp_halo_start_core
 * read-modify-writes. cs_dsp still computes both outgoing words.
 */
static int prot_ccm_read(struct cs35l43_protection *p, void *val, size_t len)
{
	struct cs35l43_private *amp = spi_get_drvdata(p->spi);
	u32 cached;
	int ret;

	if (p->ccm_read || len != 4 || p->ccm_writes > 1)
		return prot_error(p, -EPROTO);
	ret = regmap_read(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, &cached);
	if (ret || cached != (p->ccm_writes ? 0x281 : 0x80))
		return prot_error(p, ret ?: -EPROTO);
	put_unaligned_be32(cached, val);
	p->ccm_read = true;
	return 0;
}

static int prot_ccm_write(struct cs35l43_protection *p, u32 v, size_t len)
{
	struct cs35l43_private *amp = spi_get_drvdata(p->spi);
	int ret;

	if (p->error || !p->pm_match || !p->mpu_locked || !p->ccm_armed ||
	    !p->ccm_read || len != 10 || p->ccm_writes > 1 ||
	    v != (p->ccm_writes ? 0x81 : 0x281))
		return prot_error(p, -EPROTO);

	p->ccm_read = false;
	p->ccm_request[p->ccm_writes] = v;
	ret = regmap_write(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, v);
	if (ret)
		return prot_error(p, ret);
	if (++p->ccm_writes == 2)
		p->ccm_armed = false;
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
	if (reg == CS35L43_DSP1_CCM_CORE_CONTROL && (v & BIT(0)))
		return prot_ccm_write(a, v, len);
	if ((len != 10 && reg < CS35L43_DSP1_XMEM_PACKED_0) ||
	    (reg == CS35L43_GLOBAL_ENABLES && v) ||
	    (reg == CS35L43_BLOCK_ENABLES && v != 0x20) ||
	    (reg == CS35L43_DSP_VIRTUAL1_MBOX_1 &&
	     v != CS35L43_MBOX_CMD_AUDIO_PLAY && v != CS35L43_MBOX_CMD_AUDIO_PAUSE &&
	     v != CS35L43_MBOX_CMD_PREVENT_HIBERNATE))
		return prot_error(a, -EPERM);
	/* setup_algs populates the list after WMFW, before the first BIN write. */
	if (a->loading_model && !list_empty(&a->dsp.alg_regions)) {
		if (a->error)
			return a->error;
		ret = prot_model_write(a, reg, buf + 6, len - 6);
		if (ret)
			return prot_error(a, ret);
	}
	ret = spi_write(a->spi, buf, len);
	if (ret)
		return prot_error(a, ret);
	/* Final write of cs_dsp_halo_configure_mpu(), before start_core. */
	if (reg == CS35L43_DSP1_MPU_LOCK_STATE && len == 10 && !v) {
		if (a->mpu_locked)
			return prot_error(a, -EIO);
		a->mpu_locked = true;
		return prot_cold_check(a, "locked", 0) ?: prot_ccm_arm(a);
	}
	return 0;
}

static int prot_read(void *ctx, const void *reg, size_t n, void *val, size_t len)
{
	struct cs35l43_protection *a = ctx;

	if (a->ccm_armed && !a->error && n == 6 &&
	    get_unaligned_be32(reg) == (CS35L43_DSP1_CCM_CORE_CONTROL | BIT(31)))
		return prot_ccm_read(a, val, len);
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
	if (ret != sizeof(raw) || side < 0 || side > 1) {
		ret = ret < 0 ? ret : -EINVAL;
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
			if (delta) {
				struct cs35l43_protection *p;

				p = container_of(dsp, struct cs35l43_protection, dsp);
				if (atomic64_read(&rango_generation) != p->epoch)
					return -ECANCELED;
			}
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

#define CS35L43_RANGO_IPK_MAX	0x14

static int prot_peak_code(struct cs35l43_private *amp)
{
	int code = amp->pdata.bst_ipk;

	if (code < 0x10 || code > 0x4a)
		return -EINVAL;
	return min(code, CS35L43_RANGO_IPK_MAX);
}

static int prot_peak_check(struct cs35l43_private *amp)
{
	int code = prot_peak_code(amp);

	if (code < 0)
		return code;
	return prot_expect(amp->regmap, CS35L43_BST_IPK_CTL,
			   CS35L43_BST_IPK_MASK, code);
}

/* Only cold probe may change this limit. Never repair drift on a live path. */
static int prot_peak_init(struct cs35l43_private *amp)
{
	struct regmap *map = amp->regmap;
	unsigned int old, peak;
	int ret, code = prot_peak_code(amp);

	if (code < 0)
		return code;
	ret = prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
	      prot_expect(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ?:
	      regmap_read_bypassed(map, CS35L43_BST_IPK_CTL, &old);
	if (ret)
		return ret;

	peak = old & CS35L43_BST_IPK_MASK;
	if (peak < code || peak > 0x4a)
		return -ERANGE;

	ret = regmap_write(map, CS35L43_BST_IPK_CTL,
			   (old & ~CS35L43_BST_IPK_MASK) | code);
	return ret ?: prot_peak_check(amp);
}

/*
 * M2 reset samples show GLOBAL=0 but BLOCK=0x3321. Establish the
 * quiescent block image before touching peak current, with no attempt
 * to recover a live output or to retry a lost write.
 */
static int prot_cold_peak(struct cs35l43_private *amp)
{
	struct regmap *map = amp->regmap;
	const char *step = "initial GLOBAL";
	int ret;

	ret = prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0);
	if (ret)
		goto fail;
	step = "BLOCK write";
	ret = regmap_write(map, CS35L43_BLOCK_ENABLES, 0x20);
	if (ret)
		goto fail;
	step = "BLOCK readback";
	ret = prot_expect(map, CS35L43_BLOCK_ENABLES, U32_MAX, 0x20);
	if (ret)
		goto fail;
	step = "GLOBAL recheck";
	ret = prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0);
	if (ret)
		goto fail;
	step = "peak init";
	ret = prot_peak_init(amp);
	if (!ret)
		return 0;
fail:
	dev_err(amp->dev, "cold setup %s failed: %d\n", step, ret);
	return ret;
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

/*
 * Report these reads independently of any older latched error. In
 * particular a verified PAUSE can complete teardown after failed PLAY.
 * prot_preloaded() still rejects any further start on the same boot.
 */
static int prot_live_until(struct cs35l43_protection *p, u64 end)
{
	static const u32 regs[] = {
		0x2800fa8, 0x2801070, CS35L43_DSP1_SCRATCH1, CS35L43_DSP1_SCRATCH2,
		CS35L43_DSP1_SCRATCH3, CS35L43_DSP1_SCRATCH4,
	};
	unsigned int i;
	u32 value;
	int ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (end) {
			ret = cs35l43_trial_valid(end);
			if (ret)
				return ret;
		}
		ret = regmap_read(p->dsp.regmap, regs[i], &value);
		if (end && (ret || value != (i ? 0 : 2)))
			return ret ?: -EIO;
		if (ret) {
			dev_err(p->dsp.dev, "protection read %#x failed: %d\n", regs[i], ret);
			return prot_error(p, ret);
		}
		if (value != (i ? 0 : 2)) {
			dev_err(p->dsp.dev, "protection check %#x failed\n", regs[i]);
			return prot_error(p, -EIO);
		}
	}
	return 0;
}

static int prot_live(struct cs35l43_protection *p)
{
	return prot_live_until(p, 0);
}

/* Select by chip select at input validation. Keep the two checks under
 * pwr_lock and never expose the resistance through the codec regcache.
 */
static int prot_cal_word(struct cs_dsp *dsp, u32 expected, bool program)
{
	struct cs_dsp_alg_region *region;
	u32 value = 0;
	int ret;

	guard(mutex)(&dsp->pwr_lock);
	region = cs_dsp_find_alg_region(dsp, WMFW_ADSP2_XM, 0x5f210);
	if (!region || region->base != 0xb6a || region->ver != 0x60603 ||
	    !dsp->running || !expected || expected >= 0xfffffd)
		return -EINVAL;
	if (program) {
		ret = cs_dsp_write_data_word(dsp, WMFW_ADSP2_XM, CAL_ADDR, expected);
		if (ret)
			return ret;
	}

	ret = cs_dsp_read_data_word(dsp, WMFW_ADSP2_XM, CAL_ADDR, &value);
	if (!ret && value != expected)
		ret = -EBADMSG;
	memzero_explicit(&value, sizeof(value));
	return ret;
}

/* CP4A EVLOG_HEADER at 5f224 + 3. As in wm_adsp_post_run, give the
 * firmware five attempts. No host buffer content is dereferenced.
 */
static int prot_progress(struct cs35l43_protection *p, const char *phase)
{
	const u32 xm = CS35L43_DSP1_XMEM_UNPACKED24_0;
	struct regmap *map = p->dsp.regmap;
	__be32 header[6];
	u32 count;
	unsigned int i;
	int ret;

	for (i = 0; i < 5; i++) {
		ret = regmap_raw_read(map, xm + 4 * 0x47c, header, sizeof(header));
		if (ret)
			return ret;
		if (header[0])
			break;
		usleep_range(1000, 2000);
	}
	if (i == 5)
		return -ETIMEDOUT;
	ret = regmap_read(map, xm + 4 * 0x48f, &count);
	if (ret)
		return ret;
	dev_info(p->dsp.dev, "cold %s EVLOG=%#x poll=%u RAM_INIT_COUNT=%u\n",
		 phase, be32_to_cpu(header[0]), i + 1, count);
	return prot_live(p);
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
	/* Record mismatches separately from transport errors. */
	dev_info(dev, "pm-compare bytes=%u match=%u first=%d rc=0\n", off, first < 0, first);
	p->pm_match = first < 0;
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

	*phase = "MEM_RDY";
	ret = regmap_write(dsp->regmap, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY);
	if (ret)
		return ret;
	*phase = "PM compare";
	ret = prot_stopped(p) ?: prot_compare_pm(p, in->program) ?: prot_stopped(p);
	if (ret || !p->pm_match)
		return ret ?: -EBADMSG;
	*phase = "run";
	ret = cs_dsp_run(dsp);
	dev_info(dsp->dev, "ccm start request1=0x%08x request2=0x%08x completed=%u rc=%d\n",
		 p->ccm_request[0], p->ccm_request[1], p->ccm_writes, ret);
	if (ret)
		return ret;
	if (!p->mpu_locked || p->ccm_armed || p->ccm_writes != 2 || p->error)
		return p->error ?: -EIO;
	*phase = "live start";
	ret = prot_cold_check(p, "started", 0x81) ?: prot_progress(p, "started");
	if (ret)
		return ret;
	*phase = "prevent hibernate";
	ret = regmap_write(dsp->regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
			   CS35L43_MBOX_CMD_PREVENT_HIBERNATE);
	if (ret)
		return ret;

	*phase = "calibration";
	msleep(100);
	return prot_cal_word(dsp, in->resistance, true);
}

/* Hold both channels from the first prepare through the last complete. */
static bool prot_sleeping(void)
{
	int i;

	lockdep_assert_held(&rango_lock);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++)
		if (rango_amps[i] && rango_amps[i]->protection->sleep_prepared)
			return true;
	return false;
}

static int prot_preloaded(struct cs35l43_protection *p)
{
	if (!p->ready || !p->initialized || !p->dsp.booted || !p->dsp.running)
		return -ESHUTDOWN;
	return p->error;
}

/* Trace only the fixed media controls. Never print calibration data. */
static int prot_route_check(struct cs35l43_private *amp, u32 reg, u32 mask, u32 expected)
{
	struct cs35l43_protection *p = amp->protection;
	u32 v;
	int ret;

	ret = regmap_read_bypassed(amp->regmap, reg, &v);
	if (!ret && (v & mask) == expected)
		return 0;
	if (!p->route_reg) {
		p->route_reg = reg;
		p->route_mask = mask;
		p->route_expected = expected;
		p->route_actual = ret ? 0 : v & mask;
		p->route_rc = ret;
	}

	return ret ?: -EIO;
}

/*
 * Keep the original read order. The first active check follows delta
 * verification and prot_live(). Subsequent checks include the pair
 * validation and the daily guard. Do not retry a transient or print before
 * PAUSE.
 */
static int prot_window_read(struct cs35l43_protection *p, struct prot_window *w)
{
	__be32 raw[3];

	/* One uncached transfer, not a firmware latch. No intervening XM. */
	w->begin = ktime_get_boottime_ns();
	w->rc = regmap_raw_read(p->dsp.regmap, 0x02801058, raw, sizeof(raw));
	w->end = ktime_get_boottime_ns();
	if (w->rc)
		return w->rc;

	w->clock = be32_to_cpu(raw[0]);
	w->state = be32_to_cpu(raw[1]);
	w->last = be32_to_cpu(raw[2]);
	if ((w->clock | w->state | w->last) & 0xff000000)
		w->rc = -EIO;
	return w->rc;
}

/*
 * PLAY's first answer: WAITING (1) before GLOBAL; on a warm side RUNNING
 * (2) as well (stock GOS accepts 1/2/6/7 here; RAMPDOWN and AUX are never
 * accepted). Never back from RUNNING to WAITING.
 */
static bool prot_play_state(struct cs35l43_protection *p, u32 state, bool running)
{
	if (state == CS35L43_AUDIO_STATE_RUNNING)
		return p->warm;
	return state == CS35L43_AUDIO_STATE_WAITING && !running;
}

/* The firmware's LAST_CMD: the mailbox command's low byte. */
#define PROT_LAST_PLAY	(CS35L43_MBOX_CMD_AUDIO_PLAY & 0xff)
#define PROT_LAST_PAUSE	(CS35L43_MBOX_CMD_AUDIO_PAUSE & 0xff)

static int prot_before_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	struct prot_trace *t = &p->trace;

	t->begin = ktime_get_boottime_ns();
	t->rc = regmap_read_bypassed(amp->regmap, CS35L43_REFCLK_INPUT, &t->ref);
	if (!t->rc && t->ref != CS35L43_TDM0_REF)
		t->rc = -EIO;
	if (t->rc)
		return t->rc;
	t->rc = prot_expect(amp->regmap, CS35L43_FS_MON_0, U32_MAX, CS35L43_TDM0_MON) ?:
		regmap_read_bypassed(amp->regmap, CS35L43_IRQ1_STS_2, &t->sts) ?:
		regmap_read(p->dsp.regmap, 0x02801030, &t->before) ?:
		prot_window_read(p, &t->pre);
	if (t->before & 0xff000000)
		t->rc = t->rc ?: -EIO;
	/*
	 * READY before every PLAY: after the preload no command yet (X2 cold
	 * 0/0), on a rested side the verified PAUSE.
	 */
	p->warm = READ_ONCE(p->rested);
	if (!t->rc && (t->pre.state != CS35L43_AUDIO_STATE_READY ||
		       t->pre.last != (p->warm ? PROT_LAST_PAUSE : 0)))
		t->rc = -EPROTO;
	/* A rested side has played, so its delta is applied: never warm without. */
	if (!t->rc && p->warm && !p->applied)
		t->rc = -EPROTO;
	return t->rc;
}

static int prot_audio_sample(struct cs35l43_protection *p)
{
	u32 state;
	int ret;

	ret = regmap_read_bypassed(p->dsp.regmap, 0x280105c, &state);
	if (ret) {
		p->active_rc = ret;
		return ret;
	}
	if (p->active_count < ARRAY_SIZE(p->active_state))
		p->active_state[p->active_count] = state;
	p->active_count++;
	p->active_last = state;
	return state == 2 ? 0 : -EIO;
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
		ret = prot_audio_sample(p);
	return prot_error(p, ret);
}

static int prot_route(struct cs35l43_private *amp)
{
	static const u32 inputs[] = { 8, 8, 0x29, 0x19, 0x18, 0x28 };
	unsigned int index = amp->protection->route_count++;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(inputs); i++) {
		ret = prot_route_check(amp, CS35L43_DSP1RX1_INPUT + 4 * i,
				       CS35L43_INPUT_MASK, inputs[i]);
		if (ret)
			return ret;
	}
	if (!cs35l43_within_cap(amp, index))
		return -EIO;

	return prot_route_check(amp, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_MASK,
				CS35L43_INPUT_DSP_TX5) ?:
	       prot_route_check(amp, CS35L43_BLOCK_ENABLES, 0x3700, 0x3700) ?:
	       prot_route_check(amp, CS35L43_ASP_ENABLES1, CS35L43_ASP_RX1_EN_MASK,
				CS35L43_ASP_RX1_EN_MASK);
}

/*
 * PAUSE outside the paired stop: after the caller's 2 ms, reads 400-500 us
 * apart while RAMPDOWN, each begun and ended before 5 ms after the sent
 * command (as cs35l43_trial_pause(); at the deadline is late). READY ends
 * the poll. Stock samples once and accepts 0/2/6; here only a READY read
 * in time lets the FE drop BCLK. The reads stay recorded on any failure.
 */
#define PROT_PAUSE_NS	(5 * NSEC_PER_MSEC)

static int prot_pause_poll(struct cs35l43_protection *p, u32 *state)
{
	u64 end = p->pause_sent + PROT_PAUSE_NS;
	struct prot_pause_read *r;
	u64 begin;

	for (p->pause_count = 0; p->pause_count < ARRAY_SIZE(p->pause_reads);) {
		if (p->pause_count)
			usleep_range(400, 500);
		r = &p->pause_reads[p->pause_count++];
		*r = (struct prot_pause_read) { .wake = ktime_get_boottime_ns() };
		begin = ktime_get_boottime_ns();
		if (begin >= end)
			return -ETIMEDOUT;
		r->begin = begin;
		r->rc = regmap_read(p->dsp.regmap, 0x280105c, &r->state);
		r->at = ktime_get_boottime_ns();
		if (r->rc)
			return r->rc;
		if (r->at >= end)
			return -ETIMEDOUT;
		*state = r->state;
		if (r->state != CS35L43_AUDIO_STATE_RAMPDOWN)
			return 0;
	}
	return -ETIMEDOUT;
}

static int prot_play_error(struct cs35l43_private *amp, const char *phase, int ret)
{
	amp->protection->trace.result = ret;
	dev_err(amp->dev, "protection PLAY %s failed: %d\n", phase, ret);
	return prot_error(amp->protection, ret);
}

static int prot_prepare_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	int ret;

	lockdep_assert_held(&rango_lock);
	memset(&p->trace, 0, sizeof(p->trace));
	/*
	 * Until this side's final route check, sent distinguishes a skipped
	 * command from an incomplete PLAY. Record actual errors at their source.
	 */
	p->trace.result = -ECANCELED;
	ret = prot_preloaded(p) ?: prot_route(amp) ?:
	      prot_expect(p->dsp.regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
	      prot_expect(p->dsp.regmap, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0);
	if (ret)
		return prot_play_error(amp, "precondition", ret);
	ret = prot_before_play(amp);
	return ret ? prot_play_error(amp, "pre-PLAY snapshot", ret) : 0;
}

static int prot_send_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	int ret;

	if (atomic64_read(&rango_generation) != p->epoch)
		return -ECANCELED;
	p->trace.play = ktime_get_boottime_ns();
	if (atomic64_read(&rango_generation) != p->epoch)
		return -ECANCELED;
	/* Even a failed write may have reached the device. */
	p->play_attempted = true;
	p->pause_attempted = false;
	p->playing = true;
	WRITE_ONCE(p->rested, false);
	ret = regmap_write(p->dsp.regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
			   CS35L43_MBOX_CMD_AUDIO_PLAY);
	p->trace.sent = ktime_get_boottime_ns();
	return ret ? prot_play_error(amp, "mailbox", ret) : 0;
}

static int prot_play_reply(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	struct prot_window *m = &p->trace.mailbox;
	int ret;

	ret = prot_window_read(p, m);
	if (ret)
		return prot_play_error(amp, "audio state", ret);
	p->play_state = m->state;
	p->play_sampled = true;
	if (m->last != PROT_LAST_PLAY)
		return prot_play_error(amp, "audio state", -EPROTO);
	if (!prot_play_state(p, m->state, false)) {
		dev_err(amp->dev, "protection unexpected audio state %u\n", m->state);
		return prot_play_error(amp, "audio state", -EIO);
	}
	ret = prot_live(p);
	return ret ? prot_play_error(amp, "DSP status", ret) : 0;
}

static int prot_apply_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	struct regmap *map = p->dsp.regmap;
	struct prot_trace *t = &p->trace;
	const char *phase;
	int ret;

	/* A single fixed media profile per side, reset on each preload. */
	if (!p->applied) {
		/*
		 * Never span the unrelated words between EN and CLOCK_OK. The
		 * read must succeed and fit 24 bits; its value is not judged.
		 */
		phase = "pre-delta enable";
		t->enable_begin = ktime_get_boottime_ns();
		t->rc = regmap_read(map, 0x02801030, &t->after);
		t->enable_end = ktime_get_boottime_ns();
		if (t->after & 0xff000000)
			t->rc = t->rc ?: -EIO;
		ret = t->rc;
		if (ret)
			goto fail;
		/* One status read before the delta, without polling; only its success counts. */
		phase = "pre-delta STS2";
		t->pll_begin = ktime_get_boottime_ns();
		t->rc = regmap_read_bypassed(amp->regmap, CS35L43_IRQ1_STS_2, &t->pll_sts);
		t->pll_end = ktime_get_boottime_ns();
		ret = t->rc;
		if (ret)
			goto fail;
		if (atomic64_read(&rango_generation) != p->epoch)
			return -ECANCELED;
		phase = "media delta";
		t->delta = ktime_get_boottime_ns();
		ret = prot_coeff(&p->dsp, p->delta, true, PROT_WRITE);
		if (!ret)
			ret = prot_coeff(&p->dsp, p->delta, true, PROT_VERIFY);
		if (ret)
			goto fail;
		t->verified = ktime_get_boottime_ns();
		if (atomic64_read(&rango_generation) != p->epoch)
			return -ECANCELED;
		p->applied = true;
	}
	phase = "post-delta waiting";
	ret = prot_live(p) ?: prot_window_read(p, &t->active);
	if (!ret && (t->active.last != PROT_LAST_PLAY ||
		     !prot_play_state(p, t->active.state,
				      t->mailbox.state == CS35L43_AUDIO_STATE_RUNNING)))
		ret = -EPROTO;
	if (ret)
		goto fail;
	phase = "route";
	ret = prot_route(amp);
	if (ret)
		goto fail;
	return 0;

fail:
	return prot_play_error(amp, phase, ret);
}

static int prot_command_run(struct cs35l43_private *amp, bool play)
{
	struct cs35l43_protection *p = amp->protection;
	const char *phase = "mailbox";
	u32 state;
	int ret;

	lockdep_assert_held(&rango_lock);
	if (play) {
		ret = prot_prepare_play(amp) ?: cs35l43_play_permitted() ?: prot_send_play(amp);
		if (ret)
			return ret;
		usleep_range(2000, 2200);
		return prot_play_reply(amp) ?: prot_apply_play(amp);
	}
	if (!p->playing || !p->initialized)
		return 0;
	p->pause_count = 0;
	ret = regmap_write(p->dsp.regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
			   CS35L43_MBOX_CMD_AUDIO_PAUSE);
	if (ret)
		goto fail;
	p->pause_sent = ktime_get_boottime_ns();
	usleep_range(2000, 2200);
	phase = "audio state";
	ret = prot_pause_poll(p, &state);
	if (ret)
		goto fail;
	if (state != CS35L43_AUDIO_STATE_READY && state != CS35L43_AUDIO_STATE_RAMPDOWN) {
		dev_err(amp->dev, "protection unexpected audio state %u\n", state);
		ret = -EIO;
		goto fail;
	}
	phase = "DSP status";
	ret = prot_live(p);
	if (!ret && state != CS35L43_AUDIO_STATE_READY)
		ret = -EAGAIN;
	if (!ret) {
		p->playing = false;
		return 0;
	}
fail:
	dev_err(amp->dev, "protection PAUSE %s failed: %d\n", phase, ret);
	return prot_error(p, ret);
}

/* Each PLAY records only its own reads and its own result. */
static int prot_command(struct cs35l43_private *amp, bool play)
{
	struct prot_trace *t = &amp->protection->trace;
	int ret;

	ret = prot_command_run(amp, play);
	if (play)
		t->result = ret;
	return ret;
}

/*
 * The three IRQ words are consecutive, big endian and W1C. Reading the
 * middle word does not acknowledge it or replace the separate PLL check.
 * IRQ handling can race this transfer: trial_valid also checks the latch.
 */
static int prot_eint(struct cs35l43_private *amp, u64 end)
{
	__be32 raw[3];
	int ret;

	if (!end || !rango_daily.starting || !rango_daily.was_warm || rango_daily.rx)
		return prot_expect(amp->regmap, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
		       (end ? cs35l43_trial_valid(end) : 0) ?:
		       prot_expect(amp->regmap, CS35L43_IRQ1_EINT_3, 0x400c1, 0);

	ret = regmap_raw_read(amp->protection->dsp.regmap, CS35L43_IRQ1_EINT_1,
			      raw, sizeof(raw));
	if (ret)
		return ret;
	if ((be32_to_cpu(raw[0]) & GENMASK(29, 18)) || (be32_to_cpu(raw[2]) & 0x400c1))
		return -EIO;
	return 0;
}

/* GLOBAL is allowed only inside the paired daily start. */
static int prot_blocks(struct cs35l43_private *amp, bool enabled, u64 end)
{
	return prot_peak_check(amp) ?:
	       (end ? cs35l43_trial_valid(end) : 0) ?:
	       prot_expect(amp->regmap, CS35L43_REFCLK_INPUT, U32_MAX, CS35L43_TDM0_REF) ?:
	       (end ? cs35l43_trial_valid(end) : 0) ?:
	       prot_eint(amp, end) ?:
	       (end ? cs35l43_trial_valid(end) : 0) ?:
	       prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, amp->amp_powered) ?:
	       (end ? cs35l43_trial_valid(end) : 0) ?:
	       prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES, U32_MAX, 0x3720 | enabled);
}

static int prot_levels(struct cs35l43_private *amp)
{
	return prot_blocks(amp, false, 0);
}

static int prot_power(struct cs35l43_private *amp)
{
	if (amp->amp_powered)
		return prot_expect(amp->regmap, CS35L43_IRQ1_STS_2, 0x107, 7) ?:
		       prot_levels(amp);
	return prot_levels(amp);
}

static ssize_t protection_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct cs35l43_private *amp = dev_get_drvdata(dev);
	struct cs35l43_protection *p = amp->protection;
	int len;

	guard(mutex)(&rango_lock);
	/* The daily guard owns a running stream; never stop it from here. */
	if (prot_sleeping() || prot_daily_active())
		return -EBUSY;
	if (prot_preloaded(p) || prot_peak_check(amp) || p->playing != amp->amp_powered ||
	    prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, amp->amp_powered) ||
	    prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ||
	    (p->playing && (prot_active(p) || prot_power(amp) || prot_route(amp)))) {
		cs35l43_pair_off(amp, -EIO);
		return -EIO;
	}

	/* No idle DSP memory reads. Always verify the hardware output bits. */
	len = sysfs_emit(buf, "fw=1820d6 version=071d01 model=323 cal=verified delta=%u ",
			 spi_get_chipselect(p->spi, 0) + 3);
	len += sysfs_emit_at(buf, len, "media=%s booted=1 running=1 ",
			     p->applied ? "applied" : "validated");
	if (!p->playing)
		return len + sysfs_emit_at(buf, len, "playing=0 global=0 amp=0\n");
	return len + sysfs_emit_at(buf, len,
				   "playing=1 halo=2 error=0 scratch=0 audio=2 global=1 amp=0\n");
}
DEVICE_ATTR_RO(protection);

static void prot_exit(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	u32 live;
	int ret;

	if (!p || !p->initialized)
		return;
	guard(mutex)(&rango_lock);
	amp->clock_pending = false;
	amp->clock_ready = false;
	cs35l43_pair_off(amp, 0);
	p->playing = false;
	p->ready = false;
	p->initialized = false;
	p->ccm_armed = false;
	if (p->dsp.running)
		cs_dsp_stop(&p->dsp);
	ret = regmap_read_bypassed(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, &live);
	if (!ret) {
		dev_info(amp->dev, "ccm phase=shutdown live=0x%08x rc=0\n", live);
		if (live & BIT(0))
			ret = -EIO;
	}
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
	    !amp->limit_spi_clock || amp->max_spi_freq != 10000000 ||
	    amp->low_pwr_mode != CS35L43_LOW_PWR_MODE_STANDBY ||
	    max_gain != CS35L43_CAP_GAIN || max_pcm != CS35L43_CAP_PCM ||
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
	if (prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ||
	    prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES, U32_MAX, 0x20) ||
	    prot_expect(amp->regmap, CS35L43_DSP1_WDT_CONTROL, BIT(0), 0) ||
	    prot_expect(amp->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, BIT(0), 0) ||
	    cs35l43_apply_cap(amp) ||
	    regmap_read_bypassed(amp->regmap, CS35L43_REFCLK_INPUT, &ref) ||
	    (ref & CS35L43_PLL_FORCE_EN_MASK))
		return -EIO;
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
	if (!ret) {
		phase = "force reference";
		ret = regmap_write(amp->regmap, CS35L43_REFCLK_INPUT,
				   ref | CS35L43_PLL_FORCE_EN_MASK);
		if (!ret)
			ret = prot_expect(amp->regmap, CS35L43_REFCLK_INPUT, U32_MAX,
					  ref | CS35L43_PLL_FORCE_EN_MASK);
	}
	if (!ret) {
		phase = "SPI speed";
		ret = amp->limit_spi_clock(amp, false);
		if (!ret) {
			phase = "load";
			ret = prot_run(dsp, &in, side, &phase);
		}
		if (amp->limit_spi_clock(amp, true)) {
			dev_err(dev, "protection SPI restore failed\n");
			ret = ret ?: -EIO;
		}
	}
	release_firmware(in.program);
	release_firmware(in.model);
	p->delta = in.delta;
	if (regmap_write(amp->regmap, CS35L43_REFCLK_INPUT, ref) ||
	    prot_expect(amp->regmap, CS35L43_REFCLK_INPUT, U32_MAX, ref)) {
		dev_err(dev, "protection clock restore failed\n");
		ret = ret ?: -EIO;
	}
	if (!ret) {
		phase = "live reference";
		ret = prot_peak_check(amp) ?: prot_cold_check(p, "ref", 0x81) ?: prot_progress(p, "ref");
	}
	if (!ret) {
		phase = "calibration persistence";
		ret = prot_cal_word(dsp, in.resistance, false);
	}
	if (!ret)
		ret = p->error;
	if (!ret)
		p->cal_tag = siphash_1u32(in.resistance, &rango_cal_key);
	memzero_explicit(&in, sizeof(in));
	if (!ret) {
		p->ready = true;
		dev_info(dev, "cold preload verified, calibration matched twice\n");
	} else {
		dev_err(dev, "protection %s failed: %d\n", phase, ret);
		prot_exit(amp);
	}
	return ret;
}
