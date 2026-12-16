/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2023 VeriSilicon Holdings Co., Ltd.
 * Copyright 2023-2025 Google LLC
 */
#ifndef _LGA_DC9X00_INTERNAL_H_
#define _LGA_DC9X00_INTERNAL_H_

#include <linux/types.h>

struct drm_dsc_config;

struct dc9x00_dsc_usage {
	bool enable;
	bool video_mode;
	u8 slices_per_line;
	u8 ss_num;
	bool split_panel_enable;
	bool multiplex_mode_enable;
	u8 multiplex_out_sel;
	bool multiplex_eoc_enable;
	bool de_raster_enable;
};

int dc9x00_dsc_configure(void __iomem *base, u8 panel_id,
			 const struct dc9x00_dsc_usage *sw_cfg,
			 const struct drm_dsc_config *dsc_cfg);

const struct drm_dsc_config *lga_dc9x00_get_dsc_by_mode(u16 hdisplay, u16 vdisplay);
void lga_dc9x00_get_te_info(u16 hdisplay, u16 vdisplay,
			    u32 *te_fps, u32 *te_usec);

#endif /* _LGA_DC9X00_INTERNAL_H_ */
