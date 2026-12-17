// SPDX-License-Identifier: GPL-2.0-only
/* Board wiring and the qualified set of HALO protection images. */
#include <linux/of.h>
#include <linux/spi/spi.h>
#include "cs35l43-dsp.h"

static const struct cs35l43_profile stereo = {
	.machine = "google,lga-rango",
	.calibration = "/run/rango-dsp-input/speaker.cal",
	.gain = 1,
	.pcm = 817,
	.boost = CS35L43_BST_EN_DEFAULT,
	.peak_ma = 1800,
	.program = {
		{ "cirrus/rango/cs35l43-dsp1-spk-prot.wmfw",
		  "8cc9da15eb630f1a957c40ce5b7f46fca472044d101e2024b4afe97cc95154de" },
		{ "cirrus/rango/R-cs35l43-dsp1-spk-prot.wmfw",
		  "8cc9da15eb630f1a957c40ce5b7f46fca472044d101e2024b4afe97cc95154de" },
	},
	.model = {
		{ "cirrus/rango/cs35l43-dsp1-spk-prot.bin",
		  "565f9604eb64c87c6749fe6537d8f40b784b1880d97f5dbb63250ba7a51870e6" },
		{ "cirrus/rango/R-cs35l43-dsp1-spk-prot.bin",
		  "13a799b6288e17ef6cbc54aabcb2db85d0d4c313a6868df1b770766587294856" },
	},
	.media = {
		{ "cirrus/rango/cs35l43-delta-3-spk-prot.bin",
		  "c0849977f835579dd2ee6ea74046d6e320043045e3dde96d4553cc31190d76f7" },
		{ "cirrus/rango/cs35l43-delta-4-spk-prot.bin",
		  "579f477fa8c3f652d0071f5249e2f6693859b955c2f70eed2dbd7d650e1172ae" },
	},
};

const struct cs35l43_profile *cs35l43_profile __ro_after_init;

int cs35l43_select_profile(void)
{
	if (!of_machine_is_compatible(stereo.machine))
		return -ENODEV;

	/* No runtime writes or unqualified boost modes. */
	if (stereo.gain > 1 || stereo.pcm > CS35L43_PCM_VOL_0DB ||
	    stereo.boost != CS35L43_BST_EN_DEFAULT ||
	    stereo.peak_ma < 1600 || stereo.peak_ma > 1800 || stereo.peak_ma % 50)
		return -ERANGE;

	cs35l43_profile = &stereo;
	return 0;
}

/* Validate the channel mapping before touching either shared line. */
int cs35l43_board_config(struct cs35l43_private *amp)
{
	struct device_node *np = amp->dev->of_node;
	struct cs35l43_platform_data *pd = &amp->pdata;
	unsigned int side = spi_get_chipselect(to_spi_device(amp->dev), 0);
	struct device_node *card, *left, *right;
	const char *prefix;
	bool match;
	u32 ma, hiz, gpio2, gate;

	if (!np || side > 1 || amp->max_spi_freq != 10000000 ||
	    !of_property_read_bool(np, "cirrus,low-pwr-mode-standby"))
		return -EINVAL;

	card = of_find_compatible_node(NULL, NULL, "google,lga-aoc");
	if (!card)
		return -ENODEV;

	left = of_parse_phandle(card, "google,speaker-codecs", 0);
	right = of_parse_phandle(card, "google,speaker-codecs", 1);
	match = left && right && left != right && of_device_is_available(card) &&
		of_device_is_available(left) && of_device_is_available(right) &&
		of_property_count_u32_elems(card, "google,speaker-codecs") == 2 &&
		left->parent == right->parent && np == (side ? right : left);
	of_node_put(right);
	of_node_put(left);
	of_node_put(card);
	if (!match)
		return -ENODEV;

	if (side ? (of_property_read_string(np, "sound-name-prefix", &prefix) ||
		    strcmp(prefix, "R")) : of_property_present(np, "sound-name-prefix"))
		return -EINVAL;

	if (of_property_read_u32(np, "cirrus,boost-peak-milliamp", &ma) ||
	    of_property_read_u32(np, "cirrus,asp-sdout-hiz", &hiz) ||
	    of_property_read_u32(np, "cirrus,gpio2-src-sel", &gpio2) ||
	    of_property_read_u32(np, "cirrus,hw-noise-gate-select", &gate))
		return -EINVAL;
	if (ma < 1600 || ma > 4500 || ma % 50 || hiz != 3 || gpio2 != 2 || gate != 63)
		return -ERANGE;

	pd->bst_ipk = 0x10 + (min(ma, cs35l43_profile->peak_ma) - 1600) / 50;
	pd->asp_sdout_hiz = hiz | CS35L43_VALID_PDATA;
	pd->gpio2_src_sel = gpio2 | CS35L43_VALID_PDATA;
	pd->hw_ng_sel = gate | CS35L43_VALID_PDATA;
	pd->dsp_part_name = "cs35l43";
	amp->low_pwr_mode = CS35L43_LOW_PWR_MODE_STANDBY;
	return 0;
}
