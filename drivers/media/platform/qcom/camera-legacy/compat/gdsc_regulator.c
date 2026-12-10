// SPDX-License-Identifier: GPL-2.0-only
/*
 * camera_v2 switches the VFE, CPP and JPEG GDSCs as regulators, the way
 * the downstream clock drivers exposed them. Mainline models GDSCs as power
 * domains: present each one as a regulator that holds its power domain
 * on while enabled.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

struct camlg_gdsc {
	struct device *dev;
	bool enabled;
};

static int camlg_gdsc_enable(struct regulator_dev *rdev)
{
	struct camlg_gdsc *gdsc = rdev_get_drvdata(rdev);
	int ret;

	ret = pm_runtime_resume_and_get(gdsc->dev);
	if (ret)
		return ret;
	gdsc->enabled = true;

	return 0;
}

static int camlg_gdsc_disable(struct regulator_dev *rdev)
{
	struct camlg_gdsc *gdsc = rdev_get_drvdata(rdev);

	gdsc->enabled = false;
	pm_runtime_put(gdsc->dev);

	return 0;
}

static int camlg_gdsc_is_enabled(struct regulator_dev *rdev)
{
	struct camlg_gdsc *gdsc = rdev_get_drvdata(rdev);

	return gdsc->enabled;
}

/*
 * The mode of a downstream GDSC regulator is its hardware trigger:
 * REGULATOR_MODE_FAST hands the collapse of the GDSC to a signal of the
 * hardware block, REGULATOR_MODE_NORMAL leaves it to the enable bit. The
 * power domains behind these regulators are under software control at all
 * times: gdsc_init() switches the trigger off and none of the camera GDSCs
 * of MSM8953 has the HW_CTRL flag that would switch it on again. That is
 * what the CPP driver asks for around loading its firmware, so there is
 * nothing to do but to say so. The regulator core does not get as far as
 * set_mode() for the mode get_mode() returns.
 */
static unsigned int camlg_gdsc_get_mode(struct regulator_dev *rdev)
{
	return REGULATOR_MODE_NORMAL;
}

static int camlg_gdsc_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	return mode == REGULATOR_MODE_NORMAL ? 0 : -EINVAL;
}

static const struct regulator_ops camlg_gdsc_ops = {
	.enable = camlg_gdsc_enable,
	.disable = camlg_gdsc_disable,
	.is_enabled = camlg_gdsc_is_enabled,
	.set_mode = camlg_gdsc_set_mode,
	.get_mode = camlg_gdsc_get_mode,
};

static int camlg_gdsc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = {};
	struct regulator_desc *desc;
	struct regulator_dev *rdev;
	struct camlg_gdsc *gdsc;
	int ret;

	gdsc = devm_kzalloc(dev, sizeof(*gdsc), GFP_KERNEL);
	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!gdsc || !desc)
		return -ENOMEM;
	gdsc->dev = dev;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	desc->name = dev_name(dev);
	desc->type = REGULATOR_VOLTAGE;
	desc->owner = THIS_MODULE;
	desc->ops = &camlg_gdsc_ops;

	cfg.dev = dev;
	cfg.driver_data = gdsc;
	cfg.of_node = dev->of_node;
	cfg.init_data = of_get_regulator_init_data(dev, dev->of_node, desc);

	rdev = devm_regulator_register(dev, desc, &cfg);
	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id camlg_gdsc_of_match[] = {
	{ .compatible = "qcom,camlg-gdsc-regulator" },
	{ }
};

static struct platform_driver camlg_gdsc_driver = {
	.probe = camlg_gdsc_probe,
	.driver = {
		.name = "camlg-gdsc-regulator",
		.of_match_table = camlg_gdsc_of_match,
	},
};
module_platform_driver(camlg_gdsc_driver);
