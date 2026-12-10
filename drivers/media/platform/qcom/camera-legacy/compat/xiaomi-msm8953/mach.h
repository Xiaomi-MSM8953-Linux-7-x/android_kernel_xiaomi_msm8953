/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The board types the Xiaomi MSM8953 kernel tells apart at boot. camera_v2
 * carries per-board changes keyed on them.
 */
#ifndef _XIAOMI_MSM8953_MACH_H
#define _XIAOMI_MSM8953_MACH_H

enum xiaomi_msm8953_mach_types {
	XIAOMI_MSM8953_MACH_UNKNOWN = 0,
	XIAOMI_MSM8953_MACH_UTER,
	XIAOMI_MSM8953_MACH_ROSY,
	XIAOMI_MSM8953_MACH_YSL,
	XIAOMI_MSM8953_MACH_VINCE,
	XIAOMI_MSM8953_MACH_MIDO,
	XIAOMI_MSM8953_MACH_MARKW,
	XIAOMI_MSM8953_MACH_DAISY,
	XIAOMI_MSM8953_MACH_SAKURA,
	XIAOMI_MSM8953_MACH_TISSOT,
	XIAOMI_MSM8953_MACH_MAX,
};

enum xiaomi_msm8953_mach_types xiaomi_msm8953_mach_get(void);

#endif
