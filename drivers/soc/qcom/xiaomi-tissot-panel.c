// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Mi A1 (tissot) panel selection
 *
 * The Mi A1 shipped with three panels (FT8716, ILI7807 and OTM1911) behind
 * one device tree, which has a single panel node with a placeholder
 * compatible. lk2nd fills the real one in; the stock bootloader does not
 * touch the node, but it names the panel it lit up in mdss_mdp.panel on the
 * kernel command line, as it does for the downstream kernel. Give the panel
 * node the compatible of that panel before the DSI host looks at it.
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>

static const struct {
	const char *name;	/* node name in the downstream device tree */
	const char *compatible;
} tissot_panels[] = {
	{ "qcom,mdss_dsi_ft8716_fhd_video", "mdss,ft8716-fhd" },
	{ "qcom,mdss_dsi_ili7807_fhd_video", "mdss,ili7807-fhd" },
	{ "qcom,mdss_dsi_otm1911_fhd_video", "mdss,otm1911-fhd" },
};

static int __init tissot_panel_init(void)
{
	const char *bootargs, *arg, *compatible = NULL;
	struct device_node *np;
	struct property *prop;
	int i;

	if (!of_machine_is_compatible("xiaomi,tissot") || !of_chosen ||
	    of_property_read_string(of_chosen, "bootargs", &bootargs))
		return 0;

	np = of_find_compatible_node(NULL, NULL, "xiaomi,tissot-panel");
	if (!np)
		return 0;

	arg = strstr(bootargs, "mdss_mdp.panel=");
	for (i = 0; arg && i < ARRAY_SIZE(tissot_panels); i++) {
		const char *name = strstr(arg, tissot_panels[i].name);

		/* within the argument, which ends at the next space */
		if (name && !memchr(arg, 0x20, name - arg)) {
			compatible = tissot_panels[i].compatible;
			break;
		}
	}

	if (!compatible) {
		pr_warn("%pOF: no known panel named by the bootloader\n", np);
		goto out;
	}

	prop = kzalloc(sizeof(*prop), GFP_KERNEL);
	if (!prop)
		goto out;

	prop->name = "compatible";
	prop->value = (void *)compatible;
	prop->length = strlen(compatible) + 1;

	if (of_update_property(np, prop))
		kfree(prop);
	else
		pr_info("%pOF: %s\n", np, compatible);
out:
	of_node_put(np);
	return 0;
}
/* before any device is created from the tree */
core_initcall(tissot_panel_init);
