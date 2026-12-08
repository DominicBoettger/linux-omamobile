/* SPDX-License-Identifier: GPL-2.0 */
#include <crypto/sha2.h>
#include <linux/ktime.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/pcie_google_if.h>
#include <linux/sched.h>
#include <linux/shm_ipc.h>
#include <linux/unaligned.h>
#include "modem_prj.h"
#include "modem_utils.h"
#include "modem_ctrl.h"
#include "link_device.h"
#include "rango-cp4a-bl2.h"

#define CP4A_IPC_BASE 0xea400000UL
#define CP4A_SR_OFFSET SZ_4M
#define CP4A_SR_COPY 0x800U
#define CP4A_SR_CAPACITY (0x300000U - RANGO_CP4A_SR_HEADER)
#define CP4A_SR_POINTER 0x02c20314U
#define CP4A_SETTLE_NS (200ULL * NSEC_PER_MSEC)
#define CP4A_IMAGE_OFFSET SZ_64K
#define CP4A_BL1_SIZE 0xb400U
#define CP4A_BL2_SIZE 0x16800U
/* google_pcie_link_state() maps the Laguna L0 enum to zero. */
#define CP4A_LGA_L0 0

static const u8 cp4a_bl1_sha[SHA256_DIGEST_SIZE] = {
	0x15, 0x87, 0xdc, 0xd2, 0x6f, 0x49, 0x8f, 0x9d,
	0xcc, 0xcd, 0xba, 0xc9, 0xf7, 0x2c, 0xd2, 0xf3,
	0x83, 0x4e, 0x9b, 0xdd, 0x36, 0x4e, 0x76, 0x53,
	0xf5, 0x34, 0xc4, 0x29, 0x16, 0x37, 0x03, 0xc6,
};

static const u8 cp4a_bl2_sha[SHA256_DIGEST_SIZE] = {
	0x2f, 0xc7, 0x76, 0xd0, 0xdb, 0x0e, 0x7a, 0x0d,
	0x49, 0x83, 0xa5, 0x9c, 0x30, 0x79, 0x69, 0x78,
	0x87, 0x7b, 0x18, 0x51, 0xd0, 0x50, 0x66, 0xc7,
	0x51, 0x5c, 0xc9, 0x8f, 0x06, 0x6c, 0xa9, 0xa0,
};

static bool rango_bl2_matches(struct mem_link_device *mld, struct modem_ctl *mc,
			      struct pci_dev *ep)
{
	device_lock_assert(mld->link_dev.dev);
	return mld->rango_dump_rx_gate_enabled && mc && mc->variant == MODEM_SEC_5400 &&
	       mc->pcie_ch_num == 0 && READ_ONCE(mc->phone_state) == STATE_CRASH_EXIT &&
	       !READ_ONCE(mc->device_reboot) && READ_ONCE(mc->s51xx_pdev) == ep &&
	       mld->link_dev.mdm_data->cp_num == 0 &&
	       !mld->link_dev.mdm_data->legacy_raw_rx_buffer_cached &&
	       cp_shmem_get_base(0, SHMEM_IPC) == CP4A_IPC_BASE &&
	       mld->base && mld->size == SZ_8M && mld->srinfo_size >= CP4A_SR_COPY &&
	       mld->srinfo_base == (u32 __iomem *)(mld->base + CP4A_SR_OFFSET);
}

static void rango_bl2_read_header(struct mem_link_device *mld, u8 *header)
{
	/* The already pinned AP IPC map is coherent, normal memory. */
	dma_rmb();
	memcpy(header, (const void *)mld->srinfo_base, RANGO_CP4A_SR_HEADER);
}

static bool rango_bl2_hash_matches(const void *image, size_t size, const u8 *expected)
{
	u8 digest[SHA256_DIGEST_SIZE];

	sha256(image, size, digest);
	return !memcmp(digest, expected, sizeof(digest));
}

int rango_cp4a_bl2_check_images(const struct rango_cp4a_boot_images *images)
{
	if (!images || !images->bl1 || !images->bl2 ||
	    images->bl1_size != CP4A_BL1_SIZE || images->bl2_size != CP4A_BL2_SIZE)
		return -EINVAL;
	if (!rango_bl2_hash_matches(images->bl1, images->bl1_size, cp4a_bl1_sha) ||
	    !rango_bl2_hash_matches(images->bl2, images->bl2_size, cp4a_bl2_sha))
		return -EBADMSG;
	return 0;
}

static int rango_bl2_live(const struct rango_cp4a_bl2_proof *proof)
{
	if (!proof->mld || proof->owner != current ||
	    READ_ONCE(proof->mld->link_dev.mc) != proof->mc ||
	    !rango_bl2_matches(proof->mld, proof->mc, proof->ep))
		return -ESTALE;
	return ktime_get_boottime_ns() < proof->deadline_ns ? 0 : -ETIMEDOUT;
}

int rango_cp4a_bl2_check_msi(const struct rango_cp4a_bl2_proof *proof,
			    const struct mem_link_device *mld,
			    enum rango_cp4a_bl2_phase expected)
{
	int ret;

	if (!proof || !mld || proof->mld != mld)
		return -ESTALE;
	ret = rango_bl2_live(proof);
	if (ret)
		return ret;
	if (proof->phase != expected)
		return -EPROTO;
	return mld->msi_reg_base ? 0 : -ENXIO;
}

int rango_cp4a_bl2_check_poll(const struct rango_cp4a_bl2_proof *proof,
			     const struct mem_link_device *mld, bool check_bl1)
{
	return rango_cp4a_bl2_check_msi(proof, mld,
				       check_bl1 ? RANGO_BL2_LOAD1 : RANGO_BL2_LOAD2);
}

int rango_cp4a_bl2_begin(struct rango_cp4a_bl2_proof *proof, struct mem_link_device *mld,
			struct pci_dev *ep, u64 deadline_ns)
{
	struct modem_ctl *mc;

	if (!proof || !mld || !ep || proof->phase != RANGO_BL2_IDLE || proof->mld)
		return -EINVAL;
	mc = READ_ONCE(mld->link_dev.mc);
	if (!rango_bl2_matches(mld, mc, ep))
		return -ESTALE;
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;

	proof->mld = mld;
	proof->mc = mc;
	proof->ep = ep;
	proof->owner = current;
	proof->deadline_ns = deadline_ns;
	rango_bl2_read_header(mld, proof->before);
	return 0;
}

int rango_cp4a_bl2_note(struct rango_cp4a_bl2_proof *proof, enum rango_cp4a_bl2_phase phase,
			 const u32 *sampled_stage)
{
	bool needs_sample;
	int ret;

	if (!proof)
		return -EINVAL;
	ret = rango_bl2_live(proof);

	if (ret)
		goto fail;
	if (phase != proof->phase + 1 || phase > RANGO_BL2_RELINKED) {
		ret = -EPROTO;
		goto fail;
	}

	needs_sample = phase == RANGO_BL2_CLEAR1 || phase == RANGO_BL2_CLEAR2 ||
		       phase == RANGO_BL2_DONE1 || phase == RANGO_BL2_DONE2;
	if (needs_sample != (sampled_stage != NULL)) {
		ret = -EINVAL;
		goto fail;
	}

	switch (phase) {
	case RANGO_BL2_CLEAR1:
	case RANGO_BL2_CLEAR2:
		ret = *sampled_stage == 0 ? 0 : -EBADMSG;
		break;
	case RANGO_BL2_INITIAL_DOWN:
	case RANGO_BL2_WARM_RESET:
	case RANGO_BL2_LOAD1:
		ret = -EPROTO;
		break;
	case RANGO_BL2_DONE1:
		ret = *sampled_stage == BOOT_STAGE_BL1_DOWNLOAD_DONE_MASK ? 0 : -EBADMSG;
		break;
	case RANGO_BL2_LOAD2:
		ret = -EPROTO;
		break;
	case RANGO_BL2_DONE2:
		ret = *sampled_stage == BOOT_STAGE_5400_DONE_MASK ? 0 : -EBADMSG;
		break;
	case RANGO_BL2_WAKE:
		ret = -EPROTO;
		break;
	case RANGO_BL2_ROM_READY:
	case RANGO_BL2_RELINKED:
		if (!READ_ONCE(proof->mc->pcie_powered_on) ||
		    google_pcie_link_state(0) != CP4A_LGA_L0)
			ret = -ENOLINK;
		break;
	default:
		ret = -EPROTO;
	}
	if (ret)
		goto fail;
	ret = rango_bl2_live(proof);
	if (ret)
		goto fail;
	if (phase == RANGO_BL2_RELINKED)
		proof->relinked_ns = ktime_get_boottime_ns();
	proof->phase = phase;
	return 0;

fail:
	proof->phase = RANGO_BL2_FAILED;
	return ret;
}

int rango_cp4a_bl2_submit_image(struct rango_cp4a_bl2_proof *proof, const void *image,
			    size_t size, bool *changed)
{
	enum rango_cp4a_bl2_phase next;
	struct mem_link_device *mld;
	unsigned int expected_size;
	const u8 *expected;
	void __iomem *dest;
	int ret;

	if (!proof || !image || !changed)
		return -EINVAL;
	ret = rango_bl2_live(proof);
	if (ret)
		return ret;
	if (proof->phase == RANGO_BL2_ROM_READY) {
		next = RANGO_BL2_LOAD1;
		expected_size = CP4A_BL1_SIZE;
		expected = cp4a_bl1_sha;
	} else if (proof->phase == RANGO_BL2_DONE1) {
		next = RANGO_BL2_LOAD2;
		expected_size = CP4A_BL2_SIZE;
		expected = cp4a_bl2_sha;
	} else {
		ret = -EPROTO;
		goto fail;
	}

	mld = proof->mld;
	if (!(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) ||
	    round_up(mld->link_dev.mdm_data->legacy_raw_buffer_offset, SZ_64K) !=
		CP4A_IMAGE_OFFSET || size != expected_size ||
	    mld->size < CP4A_IMAGE_OFFSET + expected_size) {
		ret = -EINVAL;
		goto fail;
	}

	if (!rango_bl2_hash_matches(image, size, expected)) {
		ret = -EBADMSG;
		goto fail;
	}
	if (!mutex_trylock(&mld->vmap_lock)) {
		ret = -EAGAIN;
		goto fail;
	}
	ret = rango_bl2_live(proof);
	if (ret)
		goto unlock;

	dest = (void __iomem *)(mld->base + CP4A_IMAGE_OFFSET);
	/* Gate any following ROM load on the exact bytes copied in this lock
	 * scope. The ticket must stop the CP if anything from here fails.
	 */
	*changed = true;
	memcpy_toio(dest, image, size);
	dma_wmb();
	if (!rango_bl2_hash_matches((const void __force *)dest, size, expected)) {
		ret = -EBADMSG;
		goto unlock;
	}
	ret = rango_bl2_live(proof);
	if (ret)
		goto unlock;

	ret = s5100_rango_kick_dump_image(proof, next == RANGO_BL2_LOAD1,
					 CP4A_IMAGE_OFFSET, expected_size);
	if (ret)
		goto unlock;

	mld->boot_img_offset = CP4A_IMAGE_OFFSET;
	mld->boot_img_size = expected_size;
	proof->phase = next;
unlock:
	mutex_unlock(&mld->vmap_lock);
	if (!ret)
		return 0;
fail:
	proof->phase = RANGO_BL2_FAILED;
	return ret;
}

static int rango_bl2_check_down(struct rango_cp4a_bl2_proof *proof, struct device *provider,
				struct rango_pcie_rpm_topology *topology)
{
	int ret = rango_cp4a_bl2_check_msi(proof, proof->mld, RANGO_BL2_CLEAR2);

	if (ret)
		return ret;
	if (READ_ONCE(proof->mc->pcie_powered_on))
		return -EBUSY;
	ret = google_pcie_rango_rpm_topology(provider, proof->ep, topology,
					     RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, proof->deadline_ns);
	if (ret)
		return ret;
	return rango_bl2_live(proof);
}

int rango_cp4a_bl2_wait_wakeup(struct rango_cp4a_bl2_proof *proof, struct device *provider,
			      struct rango_pcie_rpm_topology *topology)
{
	const unsigned int wait_us = 20500;
	struct cpif_gpio *wakeup;
	unsigned int polls;
	int sample, ret;
	u64 now;

	if (!proof || !provider || !topology)
		return -EINVAL;
	ret = rango_bl2_check_down(proof, provider, topology);
	if (ret)
		goto fail;
	wakeup = &proof->mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP];

	/* The legacy path waits 20 ms after an immediately observed high. */
	sample = mif_gpio_get_value(wakeup, false);
	if (sample < 0) {
		ret = sample;
		goto fail;
	}
	for (polls = 0; polls < 200; polls++) {
		now = ktime_get_boottime_ns();
		if (now >= proof->deadline_ns ||
		    proof->deadline_ns - now <= (u64)wait_us * NSEC_PER_USEC) {
			ret = -ETIMEDOUT;
			goto fail;
		}
		usleep_range(20000, wait_us);
		ret = rango_bl2_check_down(proof, provider, topology);
		if (ret)
			goto fail;
		sample = mif_gpio_get_value(wakeup, false);
		if (sample < 0) {
			ret = sample;
			goto fail;
		}
		if (sample == 1)
			break;
	}
	if (sample != 1) {
		ret = -ETIMEDOUT;
		goto fail;
	}
	ret = rango_bl2_check_down(proof, provider, topology);
	if (ret)
		goto fail;
	proof->phase = RANGO_BL2_WAKE;
	return 0;

fail:
	proof->phase = RANGO_BL2_FAILED;
	return ret;
}

static bool rango_bl2_header_valid(const u8 *h)
{
	u32 end = get_unaligned_le32(h + 16);

	return !memcmp(h, "SRINFO\0", 8) && get_unaligned_le32(h + 8) == CP4A_SR_POINTER &&
	       get_unaligned_le32(h + 12) == CP4A_SR_CAPACITY &&
	       end > RANGO_CP4A_SR_HEADER && end <= CP4A_SR_COPY;
}

int rango_cp4a_bl2_settle(struct rango_cp4a_bl2_proof *proof)
{
	u8 header[RANGO_CP4A_SR_HEADER];
	u64 now;
	int ret = rango_bl2_live(proof);

	if (ret)
		goto fail;
	if (proof->phase != RANGO_BL2_RELINKED)
		return -ESTALE;
	if (!READ_ONCE(proof->mc->pcie_powered_on) ||
	    google_pcie_link_state(0) != CP4A_LGA_L0) {
		ret = -ENOLINK;
		goto fail;
	}
	now = ktime_get_boottime_ns();
	if (now - proof->relinked_ns < CP4A_SETTLE_NS)
		return -EAGAIN;

	rango_bl2_read_header(proof->mld, header);
	if (!rango_bl2_header_valid(header) || !memcmp(header, proof->before, sizeof(header)))
		return -EAGAIN;
	rango_bl2_read_header(proof->mld, proof->verified);
	if (memcmp(header, proof->verified, sizeof(header)))
		return -EAGAIN;
	ret = rango_bl2_live(proof);
	if (ret)
		goto fail;
	proof->phase = RANGO_BL2_VERIFIED;
	return 0;

fail:
	proof->phase = RANGO_BL2_FAILED;
	return ret;
}

int rango_cp4a_bl2_validate(const struct rango_cp4a_bl2_proof *proof)
{
	u8 header[RANGO_CP4A_SR_HEADER];
	int ret = rango_bl2_live(proof);

	if (ret)
		return ret;
	if (proof->phase != RANGO_BL2_VERIFIED)
		return -ESTALE;
	if (!READ_ONCE(proof->mc->pcie_powered_on) ||
	    google_pcie_link_state(0) != CP4A_LGA_L0)
		return -ENOLINK;
	rango_bl2_read_header(proof->mld, header);
	if (memcmp(header, proof->verified, sizeof(header)))
		return -ESTALE;
	return rango_bl2_live(proof);
}
