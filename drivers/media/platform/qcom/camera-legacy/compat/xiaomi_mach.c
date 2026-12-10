// SPDX-License-Identifier: GPL-2.0-only
/*
 * The Xiaomi MSM8953 kernel detected its board once at boot and camera_v2
 * asks for it. Tell the board from the machine compatible instead.
 */
#include <linux/kernel.h>
#include <linux/of.h>
#include <xiaomi-msm8953/mach.h>

static const char * const camlg_xiaomi_machs[XIAOMI_MSM8953_MACH_MAX] = {
	[XIAOMI_MSM8953_MACH_UTER] = "xiaomi,uter",
	[XIAOMI_MSM8953_MACH_ROSY] = "xiaomi,rosy",
	[XIAOMI_MSM8953_MACH_YSL] = "xiaomi,ysl",
	[XIAOMI_MSM8953_MACH_VINCE] = "xiaomi,vince",
	[XIAOMI_MSM8953_MACH_MIDO] = "xiaomi,mido",
	[XIAOMI_MSM8953_MACH_MARKW] = "xiaomi,markw",
	[XIAOMI_MSM8953_MACH_DAISY] = "xiaomi,daisy",
	[XIAOMI_MSM8953_MACH_SAKURA] = "xiaomi,sakura",
	[XIAOMI_MSM8953_MACH_TISSOT] = "xiaomi,tissot",
};

enum xiaomi_msm8953_mach_types xiaomi_msm8953_mach_get(void)
{
	static int mach = -1;
	int i;

	if (mach >= 0)
		return mach;

	for (i = 1; i < XIAOMI_MSM8953_MACH_MAX; i++)
		if (of_machine_is_compatible(camlg_xiaomi_machs[i]))
			break;
	mach = i < XIAOMI_MSM8953_MACH_MAX ? i : XIAOMI_MSM8953_MACH_UNKNOWN;

	return mach;
}
