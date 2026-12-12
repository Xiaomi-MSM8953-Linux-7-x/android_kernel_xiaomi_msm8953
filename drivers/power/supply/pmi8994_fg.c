// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2020, The Linux Foundation. All rights reserved. */

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* SOC */
#define BATT_MONOTONIC_SOC		0x009
#define SOC_INT_RT_STS			0x010
#define SOC_BOOT_MOD			0x050
#define SOC_RESTART			0x051

/* BATT */
#define BATT_INT_RT_STS			0x110

/* MEMIF */
#define MEM_INTF_STS			0x410
#define MEM_INTF_IMA_CFG		0x452
#define MEM_INTF_IMA_OPR_STS		0x454
#define MEM_INTF_IMA_EXP_STS		0x455
#define MEM_INTF_IMA_HW_STS		0x456
#define MEM_INTF_FG_BEAT_COUNT		0x457
#define MEM_INTF_IMA_ERR_STS		0x45f
#define MEM_INTF_IMA_BYTE_EN		0x460
#define MEM_IF_DMA_STS			0x470
#define MEM_IF_DMA_CTL			0x471

/* SRAM addresses */
#define CUTOFF_VOLTAGE			0x40c
#define SYS_TERM_CURRENT_OFFSET		2
#define THERMAL_COEFF			0x444
#define THERMAL_COEFF_OFFSET		2
#define TEMP_THRESHOLD			0x454
#define RESUME_SOC			0x45c
#define RESUME_SOC_OFFSET		1
#define BATT_PROFILE			0x4c0
#define CC_CV_SETPOINT			0x4f8
#define CHG_TERM_CURRENT_OFFSET		2
#define PROFILE_INTEGRITY		0x53c
#define CPRED_VOLTAGE			0x540
#define BATT_TEMP			0x550
#define SOC_FULL			0x564
#define BATT_SOC			0x56c
#define SRAM_MONOTONIC_SOC		0x574
#define BATT_ID				0x594
#define BATT_VOLTAGE_CURRENT		0x5cc

#define BATT_PROFILE_LEN		128
#define BATT_PROFILE_COMPARE_LEN	32
#define THERMAL_COEFF_LEN		6

/*
 * The temperature thresholds, a byte each in this order in their word of the
 * SRAM, in degrees Celsius above -30. The battery is cool below the soft cold
 * one and warm above the soft hot one, cold and hot beyond the hard ones.
 */
enum pmi8994_fg_temp_threshold {
	TEMP_SOFT_COLD,
	TEMP_SOFT_HOT,
	TEMP_HARD_COLD,
	TEMP_HARD_HOT,
	TEMP_THRESHOLD_COUNT,
};

#define TEMP_THRESHOLD_BASE		(-30)
/* what the downstream driver takes for a temperature of a battery */
#define TEMP_THRESHOLD_MIN		(-30)
#define TEMP_THRESHOLD_MAX		97

#define MEM_INTF_AVAIL			BIT(0)
#define MEM_INTF_CTL_BURST		BIT(7)
#define MEM_INTF_CTL_WR_EN		BIT(6)
#define RIF_MEM_ACCESS_REQ		BIT(7)
#define MEM_INTF_LOW_LATENCY		BIT(6)
#define IACS_SLCT			BIT(5)
#define IMA_REQ_ACCESS			(IACS_SLCT | RIF_MEM_ACCESS_REQ)
#define IMA_IACS_RDY			BIT(1)
#define BEAT_COUNT_MASK			GENMASK(3, 0)

#define SOC_FIRST_EST_DONE		BIT(5)
#define SOC_EMPTY			BIT(3)
#define NO_OTP_PROF_RELOAD		BIT(6)
#define REDO_FIRST_ESTIMATE		BIT(3)
#define RESTART_GO			BIT(0)
#define BATT_IDED			BIT(3)
#define PROFILE_INTEGRITY_BIT		BIT(0)

#define MEM_IF_TIMEOUT_MS		5000
#define SRAM_ACCESS_RELEASE_DELAY_MS	100
#define IMA_RETRIES			3
#define PROFILE_LOAD_TIMEOUT_MS		5000
/* longer than the cycle of the fuel gauge, which is 1.5 s */
#define FG_SETTLE_MS			2000
/* of the 16 bit voltages and currents of the SRAM, in nV and nA */
#define SRAM_LSB_16B			152587

struct pmi8994_fg_sram_regs {
	const unsigned int cfg;
	const unsigned int ctl;
	const unsigned int addr;
	const unsigned int wr0;
	const unsigned int rd0;
};

struct pmi8994_fg_data {
	const struct pmi8994_fg_sram_regs *sram_regs;
	/* has the interleaved access to the SRAM, which does not wait */
	bool ima;
};

enum pmi8994_fg_profile_state {
	PROFILE_UNTOUCHED,
	PROFILE_KEPT,
	PROFILE_LOADED,
	PROFILE_FAILED,
};

struct pmi8994_fg_chip {
	struct device *dev;
	unsigned int base;
	struct regmap *regmap;
	struct notifier_block nb;

	struct power_supply *batt_psy;
	struct power_supply *chg_psy;
	int status;
	int health;
	struct mutex lock;
	struct delayed_work status_changed_work;

	const struct pmi8994_fg_sram_regs *sram_regs;
	struct wait_queue_head sram_waitq;
	bool no_delayed_release;
	struct workqueue_struct *sram_wq;
	struct delayed_work sram_release_access_work;

	/* The battery profile and what goes with it, see the profile work */
	bool ima;
	struct completion first_est_done;
	struct delayed_work profile_work;
	enum pmi8994_fg_profile_state profile_state;
	const char *profile_name;
	u32 batt_id_ohms;
};

/************************
 * IO FUNCTIONS
 * **********************/

/**
 * @brief pmi8994_fg_read() - Read multiple registers with regmap_bulk_read
 *
 * @param chip Pointer to chip
 * @param val Pointer to read values into
 * @param addr Address to read from
 * @param len Number of registers (bytes) to read
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_read(struct pmi8994_fg_chip *chip, u8 *val, u16 addr, int len)
{
	if (((chip->base + addr) & 0xff00) == 0)
		return -EINVAL;

	dev_vdbg(chip->dev, "%s: Reading 0x%x bytes from 0x%x", __func__, len, addr);

	return regmap_bulk_read(chip->regmap, chip->base + addr, val, len);
}

/**
 * @brief pmi8994_fg_write() - Write multiple registers with regmap_bulk_write
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of registers (bytes) to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_write(struct pmi8994_fg_chip *chip, u8 *val, u16 addr, int len)
{
	bool sec_access = (addr & 0xff) > 0xd0;
	u8 sec_addr_val = 0xa5;
	int ret;

	if (((chip->base + addr) & 0xff00) == 0)
		return -EINVAL;

	dev_vdbg(chip->dev, "%s: Writing 0x%x to 0x%x", __func__, *val, addr);

	if (sec_access) {
		ret = regmap_bulk_write(chip->regmap,
					((chip->base + addr) & 0xff00) | 0xd0,
					&sec_addr_val, 1);
		if (ret)
			return ret;
	}

	return regmap_bulk_write(chip->regmap, chip->base + addr, val, len);
}

/**
 * @brief pmi8994_fg_masked_write() - like pmi8994_fg_write but applies
 * a mask first.
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of registers (bytes) to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_masked_write(struct pmi8994_fg_chip *chip, u16 addr, u8 mask, u8 val)
{
	u8 reg;
	int ret;

	ret = pmi8994_fg_read(chip, &reg, addr, 1);
	if (ret)
		return ret;

	reg &= ~mask;
	reg |= val & mask;

	return pmi8994_fg_write(chip, &reg, addr, 1);
}

/************************
 * SRAM FUNCTIONS
 * **********************/

/**
 * @brief pmi8994_fg_sram_check_access() - Check if SRAM is accessible
 *
 * @param chip Pointer to chip
 * @return bool true if accessible, false otherwise
 */
static bool pmi8994_fg_sram_check_access(struct pmi8994_fg_chip *chip)
{
	u8 mem_if_status;
	int ret;

	ret = pmi8994_fg_read(chip, &mem_if_status, MEM_INTF_STS, 1);

	if (ret || !(mem_if_status & MEM_INTF_AVAIL))
		return false;

	ret = pmi8994_fg_read(chip, &mem_if_status, chip->sram_regs->cfg, 1);

	if (ret)
		return false;

	return !!(mem_if_status & RIF_MEM_ACCESS_REQ);
}

/**
 * @brief pmi8994_fg_sram_request_access() - Request access to SRAM and wait for it
 *
 * @param chip Pointer to chip
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_sram_request_access(struct pmi8994_fg_chip *chip)
{
	bool sram_accessible;
	int ret;

	lockdep_assert_held(&chip->lock);

	/*
	 * Not synchronously: the release work takes the lock that is held
	 * here, and waiting for one that is past its timer and after the
	 * lock would never end. That one finds out by itself that it is not
	 * wanted any more.
	 */
	cancel_delayed_work(&chip->sram_release_access_work);

	sram_accessible = pmi8994_fg_sram_check_access(chip);

	if (!sram_accessible) {
		dev_vdbg(chip->dev, "Requesting SRAM access\n");

		ret = pmi8994_fg_masked_write(chip,
					      chip->sram_regs->cfg,
					      RIF_MEM_ACCESS_REQ,
					      RIF_MEM_ACCESS_REQ);
		if (ret) {
			dev_err(chip->dev,
				"Failed to set SRAM access request bit: %d\n", ret);

			return ret;
		}
	}

	ret = wait_event_timeout(chip->sram_waitq,
				 pmi8994_fg_sram_check_access(chip),
				 msecs_to_jiffies(MEM_IF_TIMEOUT_MS));

	return ret <= 0 ? -ETIMEDOUT : 0;
}

/**
 * @brief pmi8994_fg_sram_release_access() - Release access to SRAM
 *
 * @param chip Pointer to chip
 * @param immediate forbid deferred SRAM release
 * @return int 0 on success, negative errno on error
 */
static void pmi8994_fg_sram_release_access(struct pmi8994_fg_chip *chip, bool immediate)
{
	int ret;

	if (!chip->no_delayed_release && !immediate) {
		mod_delayed_work(chip->sram_wq, &chip->sram_release_access_work,
				 msecs_to_jiffies(SRAM_ACCESS_RELEASE_DELAY_MS));
		return;
	}

	pmi8994_fg_masked_write(chip, chip->sram_regs->cfg, RIF_MEM_ACCESS_REQ, 0);

	ret = wait_event_timeout(chip->sram_waitq,
				 !pmi8994_fg_sram_check_access(chip),
				 msecs_to_jiffies(MEM_IF_TIMEOUT_MS));
	if (ret <= 0)
		dev_err(chip->dev, "SRAM release timeout\n");
}

static void pmi8994_fg_sram_release_access_worker(struct work_struct *work)
{
	struct pmi8994_fg_chip *chip = container_of(work,
			struct pmi8994_fg_chip, sram_release_access_work.work);

	guard(mutex)(&chip->lock);

	/*
	 * An access that got the lock first could not cancel this any more,
	 * and queued the release again when it was done: leave the SRAM to
	 * that one, which comes after the delay.
	 */
	if (delayed_work_pending(&chip->sram_release_access_work))
		return;

	pmi8994_fg_sram_release_access(chip, true);
}

/**
 * @brief pmi8994_fg_sram_config_access() - Configure access to SRAM
 *
 * @param chip Pointer to chip
 * @param write 0 for read access, 1 for write access
 * @param burst 1 to access mutliple addresses successively
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_sram_config_access(struct pmi8994_fg_chip *chip, bool write, bool burst)
{
	u8 intf_ctl;
	int ret;

	intf_ctl = (write ? MEM_INTF_CTL_WR_EN : 0)
			| (burst ? MEM_INTF_CTL_BURST : 0);

	ret = pmi8994_fg_write(chip, &intf_ctl, chip->sram_regs->ctl, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to configure SRAM access: %d\n", ret);
		return ret;
	}

	return 0;
}

/**
 * @brief pmi8994_fg_sram_read() - Read data from SRAM
 *
 * @param chip Pointer to chip
 * @param val Pointer to read values into
 * @param addr Address to read from
 * @param len Number of bytes to read
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_sram_read(struct pmi8994_fg_chip *chip,
				u8 *val,
				u16 addr,
				int len,
				int offset)
{
	u8 *rd_data = val;
	int ret = 0;

	ret = pmi8994_fg_sram_request_access(chip);
	if (ret) {
		dev_err(chip->dev, "Failed to request SRAM access: %d", ret);
		return ret;
	}

	dev_vdbg(chip->dev,
		 "Reading address 0x%x with offset %d of length %d from SRAM",
		 addr, len, offset);

	ret = pmi8994_fg_sram_config_access(chip, 0, (len > 4));
	if (ret) {
		dev_err(chip->dev, "Failed to configure SRAM access: %d", ret);
		goto out;
	}

	while (len > 0) {
		/* Set SRAM address register */
		ret = pmi8994_fg_write(chip, (u8 *)&addr, chip->sram_regs->addr, 2);
		if (ret) {
			dev_err(chip->dev, "Failed to set SRAM address: %d", ret);
			goto out;
		}

		ret = pmi8994_fg_read(chip, rd_data, chip->sram_regs->rd0 + offset, len);

		addr += 4;

		if (ret)
			goto out;

		rd_data += 4 - offset;
		len -= 4 - offset;
		offset = 0;
	}
out:
	pmi8994_fg_sram_release_access(chip, false);

	return ret;
}

/**
 * @brief pmi8994_fg_sram_write() - Write data to SRAM
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of bytes to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_sram_write(struct pmi8994_fg_chip *chip,
				 u8 *val,
				 u16 addr,
				 int len,
				 int offset)
{
	u8 *wr_data = val;
	int ret;

	ret = pmi8994_fg_sram_request_access(chip);
	if (ret) {
		dev_err(chip->dev, "Failed to request SRAM access: %d", ret);
		return ret;
	}

	dev_vdbg(chip->dev,
		 "Wrtiting address 0x%x with offset %d of length %d to SRAM",
		 addr, len, offset);

	ret = pmi8994_fg_sram_config_access(chip, 1, (len > 4));
	if (ret) {
		dev_err(chip->dev, "Failed to configure SRAM access: %d", ret);
		goto out;
	}

	while (len > 0) {
		/* Set SRAM address register */
		ret = pmi8994_fg_write(chip, (u8 *)&addr, chip->sram_regs->addr, 2);
		if (ret) {
			dev_err(chip->dev, "Failed to set SRAM address: %d", ret);
			goto out;
		}

		ret = pmi8994_fg_write(chip, wr_data, chip->sram_regs->wr0 + offset, len);

		addr += 4;

		if (ret)
			goto out;

		wr_data += 4 - offset;
		len -= 4 - offset;
		offset = 0;
	}
out:
	pmi8994_fg_sram_release_access(chip, false);

	return ret;
}

/*************************
 * INTERLEAVED SRAM ACCESS
 * ***********************/

static int pmi8994_fg_clear_ima(struct pmi8994_fg_chip *chip, bool check_hw_sts);

/*
 * The interleaved memory access (IMA) of the later revisions does not wait
 * for the fuel gauge to hand the SRAM over at the end of its cycle. It is
 * what the downstream driver uses for all of the SRAM where it is there, and
 * it is used here for what that driver writes, in its sequence.
 */

/* Wait for the address or the data given last to be taken */
static int pmi8994_fg_ima_wait_ready(struct pmi8994_fg_chip *chip)
{
	int tries = 250;
	u8 sts = 0;
	int ret;

	usleep_range(30, 35);

	while (tries--) {
		ret = pmi8994_fg_read(chip, &sts, MEM_INTF_IMA_OPR_STS, 1);
		if (ret)
			break;

		if (sts & IMA_IACS_RDY)
			return 0;

		usleep_range(5000, 7000);
	}

	dev_err(chip->dev, "IACS not ready, IMA_OPR_STS=%02x\n", sts);
	pmi8994_fg_clear_ima(chip, false);

	return -EBUSY;
}

static int pmi8994_fg_ima_begin(struct pmi8994_fg_chip *chip, u16 addr,
				int offset, int len, bool write)
{
	u8 sram_addr[2];
	int tries = 0;
	u8 cfg;
	int ret;

	/* A conventional access has to be over, which is not at once */
	cancel_delayed_work(&chip->sram_release_access_work);
	pmi8994_fg_sram_release_access(chip, true);

	while (1) {
		ret = pmi8994_fg_read(chip, &cfg, chip->sram_regs->cfg, 1);
		if (ret)
			return ret;

		if (!(cfg & RIF_MEM_ACCESS_REQ))
			break;

		if (++tries > 4)
			return -ETIMEDOUT;

		usleep_range(4000, 4100);
	}

	ret = pmi8994_fg_masked_write(chip, chip->sram_regs->cfg,
				      IMA_REQ_ACCESS, IMA_REQ_ACCESS);
	if (ret)
		return ret;

	ret = pmi8994_fg_sram_config_access(chip, write, offset + len > 4);
	if (ret)
		return ret;

	ret = pmi8994_fg_ima_wait_ready(chip);
	if (ret)
		return ret;

	put_unaligned_le16(addr, sram_addr);
	ret = pmi8994_fg_write(chip, sram_addr, chip->sram_regs->addr, 2);
	if (ret)
		return ret;

	return pmi8994_fg_ima_wait_ready(chip);
}

static void pmi8994_fg_ima_end(struct pmi8994_fg_chip *chip)
{
	int ret;

	ret = pmi8994_fg_masked_write(chip, chip->sram_regs->cfg,
				      IMA_REQ_ACCESS, 0);
	if (ret)
		dev_err(chip->dev, "Failed to end the IMA access: %d\n", ret);
}

static int __pmi8994_fg_ima_read(struct pmi8994_fg_chip *chip, u8 *val,
				 int offset, int len)
{
	u8 ctl = 0;
	int count;
	int ret;

	while (len > 0) {
		count = min(len, 4 - offset);

		ret = pmi8994_fg_read(chip, val, chip->sram_regs->rd0 + offset,
				      count);
		if (ret)
			return ret;

		val += count;
		len -= count;
		offset = 0;

		ret = pmi8994_fg_ima_wait_ready(chip);
		if (ret)
			return ret;

		ret = pmi8994_fg_clear_ima(chip, false);
		if (ret)
			return ret;

		/* Less than a word is left: it is not read as a burst */
		if (len && len < 4) {
			ret = pmi8994_fg_write(chip, &ctl, chip->sram_regs->ctl, 1);
			if (ret)
				return ret;
		}
	}

	return 0;
}

/**
 * @brief pmi8994_fg_ima_read() - Read data from SRAM, interleaved
 *
 * @param chip Pointer to chip
 * @param val Pointer to read values into
 * @param addr Address of the word to read from
 * @param len Number of bytes to read
 * @param offset Offset of the first byte in its word
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_ima_read(struct pmi8994_fg_chip *chip, u8 *val, u16 addr,
			       int len, int offset)
{
	u8 beat[2];
	int tries;
	int ret;

	for (tries = 0; tries < IMA_RETRIES; tries++) {
		ret = pmi8994_fg_ima_begin(chip, addr, offset, len, false);
		if (!ret)
			ret = pmi8994_fg_read(chip, &beat[0],
					      MEM_INTF_FG_BEAT_COUNT, 1);
		if (!ret)
			ret = __pmi8994_fg_ima_read(chip, val, offset, len);
		if (!ret)
			ret = pmi8994_fg_read(chip, &beat[1],
					      MEM_INTF_FG_BEAT_COUNT, 1);

		pmi8994_fg_ima_end(chip);

		if (ret)
			continue;

		/* The fuel gauge did not write between the two: all of a piece */
		if (!((beat[0] ^ beat[1]) & BEAT_COUNT_MASK))
			return 0;

		ret = -EAGAIN;
	}

	dev_err(chip->dev, "Failed to read %d bytes of SRAM at 0x%x: %d\n",
		len, addr + offset, ret);

	return ret;
}

static int __pmi8994_fg_ima_write(struct pmi8994_fg_chip *chip, const u8 *val,
				  int offset, int len)
{
	u8 byte_en, dummy = 0;
	int count;
	int ret;

	while (len > 0) {
		count = min(len, 4 - offset);
		byte_en = GENMASK(offset + count - 1, offset);

		ret = pmi8994_fg_write(chip, &byte_en, MEM_INTF_IMA_BYTE_EN, 1);
		if (ret)
			return ret;

		ret = pmi8994_fg_write(chip, (u8 *)val,
				       chip->sram_regs->wr0 + offset, count);
		if (ret)
			return ret;

		/*
		 * The last byte of the word starts the write. One that is not
		 * enabled does not get to the SRAM.
		 */
		if (!(byte_en & BIT(3))) {
			ret = pmi8994_fg_write(chip, &dummy,
					       chip->sram_regs->wr0 + 3, 1);
			if (ret)
				return ret;
		}

		ret = pmi8994_fg_ima_wait_ready(chip);
		if (ret)
			return ret;

		ret = pmi8994_fg_clear_ima(chip, false);
		if (ret)
			return ret;

		val += count;
		len -= count;
		offset = 0;
	}

	return 0;
}

/**
 * @brief pmi8994_fg_ima_write() - Write data to SRAM, interleaved
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address of the word to write to
 * @param len Number of bytes to write
 * @param offset Offset of the first byte in its word
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_ima_write(struct pmi8994_fg_chip *chip, const u8 *val,
				u16 addr, int len, int offset)
{
	int tries;
	int ret;

	for (tries = 0; tries < IMA_RETRIES; tries++) {
		ret = pmi8994_fg_ima_begin(chip, addr, offset, len, true);
		if (!ret)
			ret = __pmi8994_fg_ima_write(chip, val, offset, len);

		pmi8994_fg_ima_end(chip);

		if (!ret)
			return 0;
	}

	dev_err(chip->dev, "Failed to write %d bytes of SRAM at 0x%x: %d\n",
		len, addr + offset, ret);

	return ret;
}

/* Change bits of one byte of SRAM: the word it is in is written whole */
static int pmi8994_fg_ima_masked_write(struct pmi8994_fg_chip *chip, u16 addr,
				       int offset, u8 mask, u8 val)
{
	u8 word[4];
	int ret;

	ret = pmi8994_fg_ima_read(chip, word, addr, 4, 0);
	if (ret)
		return ret;

	word[offset] &= ~mask;
	word[offset] |= val & mask;

	return pmi8994_fg_ima_write(chip, word, addr, 4, 0);
}

/*************************
 * BATTERY STATUS
 * ***********************/

/**
 * @brief pmi8994_fg_get_capacity() - Get remaining capacity of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_get_capacity(struct pmi8994_fg_chip *chip, int *val)
{
	u8 cap[2];
	int ret;

	ret = pmi8994_fg_read(chip, cap, BATT_MONOTONIC_SOC, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read capacity: %d", ret);
		return ret;
	}

	if (cap[0] != cap[1])
		cap[0] = cap[0] < cap[1] ? cap[0] : cap[1];

	/*
	 * The ends of the scale are empty and full, and what is between them
	 * is 1 to 99 %: 0xfe is not full yet, and 0xff is not 99 %.
	 */
	if (cap[0] == 0)
		*val = 0;
	else if (cap[0] == 0xff)
		*val = 100;
	else
		*val = DIV_ROUND_CLOSEST((cap[0] - 1) * 98, 0xff - 2) + 1;

	return 0;
}

/**
 * @brief pmi8994_fg_get_temperature() - Get temperature of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_get_temperature(struct pmi8994_fg_chip *chip, int *val)
{
	int temp;
	u8 readval[2];
	int ret;

	ret = pmi8994_fg_sram_read(chip, readval, BATT_TEMP, 2, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read temperature: %d", ret);
		return ret;
	}

	temp = readval[1] << 8 | readval[0];
	*val = temp * 625 / 1000 - 2730;
	return 0;
}

/**
 * @brief pmi8994_fg_get_current() - Get current being drawn from battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_get_current(struct pmi8994_fg_chip *chip, int *val)
{
	s16 temp;
	u8 readval[2];
	int ret;

	ret = pmi8994_fg_sram_read(chip, readval, BATT_VOLTAGE_CURRENT, 2, 3);
	if (ret) {
		dev_err(chip->dev, "Failed to read current: %d", ret);
		return ret;
	}

	temp = (s16)(readval[1] << 8 | readval[0]);
	*val = -div_s64((s64)temp * 152587, 1000);

	return 0;
}

/**
 * @brief pmi8994_fg_get_voltage() - Get voltage of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_get_voltage(struct pmi8994_fg_chip *chip, int *val)
{
	int temp;
	u8 readval[2];
	int ret;

	ret = pmi8994_fg_sram_read(chip, readval, BATT_VOLTAGE_CURRENT, 2, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read voltage: %d", ret);
		return ret;
	}

	temp = readval[1] << 8 | readval[0];
	*val = div_u64((u64)temp * 152587, 1000);

	return 0;
}

/**
 * @brief pmi8994_fg_get_temp_threshold() - Get configured temperature thresholds
 *
 * @param chip Pointer to chip
 * @param psp Power supply property of temperature limit
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8994_fg_get_temp_threshold(struct pmi8994_fg_chip *chip,
					 enum power_supply_property psp,
					 int *val)
{
	u8 temp;
	int offset;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
		offset = TEMP_SOFT_COLD;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		offset = TEMP_SOFT_HOT;
		break;
	case POWER_SUPPLY_PROP_TEMP_MIN:
		offset = TEMP_HARD_COLD;
		break;
	case POWER_SUPPLY_PROP_TEMP_MAX:
		offset = TEMP_HARD_HOT;
		break;
	default:
		return -EINVAL;
	}

	ret = pmi8994_fg_sram_read(chip, &temp, TEMP_THRESHOLD, 1, offset);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read JEITA property %d level: %d\n", psp, ret);
		return ret;
	}

	*val = (temp + TEMP_THRESHOLD_BASE) * 10;

	return 0;
}

/*
 * Write the temperature thresholds of the battery: those of the battery node
 * where it has them, the alert range being the soft ones and the operating
 * range the hard ones, and those of the downstream driver where it does not.
 * The charger has the state of the battery from the fuel gauge, and acts on
 * it by itself: it compensates the charging current and the float voltage
 * while the battery is cool or warm, and holds charging off while it is cold
 * or hot unless it is set up not to.
 */
static int pmi8994_fg_init_temp_thresholds(struct pmi8994_fg_chip *chip)
{
	const struct power_supply_battery_info *info = chip->batt_psy->battery_info;
	int temp[TEMP_THRESHOLD_COUNT] = {
		[TEMP_SOFT_COLD] = 10,
		[TEMP_SOFT_HOT] = 40,
		[TEMP_HARD_COLD] = 5,
		[TEMP_HARD_HOT] = 45,
	};
	u8 old[TEMP_THRESHOLD_COUNT], new[TEMP_THRESHOLD_COUNT];
	int i, ret;

	if (info) {
		if (info->temp_alert_min > INT_MIN)
			temp[TEMP_SOFT_COLD] = info->temp_alert_min;
		if (info->temp_alert_max < INT_MAX)
			temp[TEMP_SOFT_HOT] = info->temp_alert_max;
		if (info->temp_min > INT_MIN)
			temp[TEMP_HARD_COLD] = info->temp_min;
		if (info->temp_max < INT_MAX)
			temp[TEMP_HARD_HOT] = info->temp_max;
	}

	if (temp[TEMP_HARD_COLD] < TEMP_THRESHOLD_MIN ||
	    temp[TEMP_HARD_COLD] > temp[TEMP_SOFT_COLD] ||
	    temp[TEMP_SOFT_COLD] >= temp[TEMP_SOFT_HOT] ||
	    temp[TEMP_SOFT_HOT] > temp[TEMP_HARD_HOT] ||
	    temp[TEMP_HARD_HOT] > TEMP_THRESHOLD_MAX) {
		dev_err(chip->dev,
			"Invalid temperature thresholds: cold %d, cool %d, warm %d, hot %d\n",
			temp[TEMP_HARD_COLD], temp[TEMP_SOFT_COLD],
			temp[TEMP_SOFT_HOT], temp[TEMP_HARD_HOT]);
		return -EINVAL;
	}

	for (i = 0; i < TEMP_THRESHOLD_COUNT; i++)
		new[i] = temp[i] - TEMP_THRESHOLD_BASE;

	/* The battery is registered, and its properties read the SRAM too */
	guard(mutex)(&chip->lock);

	if (chip->ima)
		ret = pmi8994_fg_ima_read(chip, old, TEMP_THRESHOLD,
					  sizeof(old), 0);
	else
		ret = pmi8994_fg_sram_read(chip, old, TEMP_THRESHOLD,
					   sizeof(old), 0);
	if (ret)
		return ret;

	if (!memcmp(old, new, sizeof(new)))
		return 0;

	if (chip->ima)
		ret = pmi8994_fg_ima_write(chip, new, TEMP_THRESHOLD,
					   sizeof(new), 0);
	else
		ret = pmi8994_fg_sram_write(chip, new, TEMP_THRESHOLD,
					    sizeof(new), 0);
	if (ret)
		return ret;

	dev_info(chip->dev, "Temperature thresholds %*ph -> %*ph\n",
		 (int)sizeof(old), old, (int)sizeof(new), new);

	return 0;
}

/************************
 * BATTERY POWER SUPPLY
 * **********************/

static enum power_supply_property pmi8994_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_MIN,
	POWER_SUPPLY_PROP_TEMP_MAX,
	POWER_SUPPLY_PROP_TEMP_ALERT_MIN,
	POWER_SUPPLY_PROP_TEMP_ALERT_MAX,
};

static int pmi8994_fg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct pmi8994_fg_chip *chip = power_supply_get_drvdata(psy);
	int temp, ret = 0;

	dev_dbg(chip->dev, "Getting property: %d", psp);

	guard(mutex)(&chip->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		/*
		 * Get status from charger if available, as it is now: the
		 * charger does not signal every change (termination, the
		 * inhibit before recharging), which left a stale "not
		 * charging" behind with a full battery on the charger.
		 */
		if (chip->chg_psy &&
		    !power_supply_get_property(chip->chg_psy,
					       POWER_SUPPLY_PROP_STATUS, val) &&
		    val->intval != POWER_SUPPLY_STATUS_UNKNOWN) {
			/* as the charger has it */
		} else {
			/*
			 * Fall back to capacity and current-based
			 * status checking
			 */
			ret = pmi8994_fg_get_capacity(chip, &temp);
			if (ret) {
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
				break;
			}
			if (temp == 100) {
				val->intval = POWER_SUPPLY_STATUS_FULL;
				break;
			}

			ret = pmi8994_fg_get_current(chip, &temp);
			if (ret) {
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
				break;
			}
			if (temp < 0)
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else if (temp > 0)
				val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		/* Get property from charger */
		ret = power_supply_get_property(chip->chg_psy, psp, val);
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = pmi8994_fg_get_capacity(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = pmi8994_fg_get_current(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pmi8994_fg_get_voltage(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = pmi8994_fg_get_temperature(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_TEMP_MIN:
	case POWER_SUPPLY_PROP_TEMP_MAX:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		ret = pmi8994_fg_get_temp_threshold(chip, psp, &val->intval);
		break;
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		ret = -EINVAL;
	}

	return ret;
}

static const struct power_supply_desc batt_psy_desc = {
	.name = "qcom-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pmi8994_fg_props,
	.num_properties = ARRAY_SIZE(pmi8994_fg_props),
	.get_property = pmi8994_fg_get_property,
};

/********************
 * INIT FUNCTIONS
 * ******************/

static int pmi8994_fg_iacs_clear_sequence(struct pmi8994_fg_chip *chip)
{
	u8 temp;
	int ret;

	/* clear the error */
	ret = pmi8994_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(2), BIT(2));
	if (ret) {
		dev_err(chip->dev, "Failed to write IMA_CFG: %d\n", ret);
		return ret;
	}

	temp = 0x4;
	ret = pmi8994_fg_write(chip, &temp, chip->sram_regs->addr + 1, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to write MEM_INTF_ADDR_MSB: %d\n", ret);
		return ret;
	}

	temp = 0x0;
	ret = pmi8994_fg_write(chip, &temp, chip->sram_regs->wr0 + 3, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to write WR_DATA3: %d\n", ret);
		return ret;
	}

	ret = pmi8994_fg_read(chip, &temp, chip->sram_regs->rd0 + 3, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to write RD_DATA3: %d\n", ret);
		return ret;
	}

	ret = pmi8994_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(2), 0);
	if (ret) {
		dev_err(chip->dev, "Failed to write IMA_CFG: %d\n", ret);
		return ret;
	}

	return 0;
}

static int pmi8994_fg_clear_ima(struct pmi8994_fg_chip *chip, bool check_hw_sts)
{
	u8 err_sts, exp_sts, hw_sts;
	bool run_err_clr_seq = false;
	int ret;

	ret = pmi8994_fg_read(chip, &err_sts, MEM_INTF_IMA_ERR_STS, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read IMA_ERR_STS: %d\n", ret);
		return ret;
	}

	ret = pmi8994_fg_read(chip, &exp_sts, MEM_INTF_IMA_EXP_STS, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read IMA_EXP_STS: %d\n", ret);
		return ret;
	}

	if (check_hw_sts) {
		ret = pmi8994_fg_read(chip, &hw_sts, MEM_INTF_IMA_HW_STS, 1);
		if (ret) {
			dev_err(chip->dev, "Failed to read IMA_HW_STS: %d\n", ret);
			return ret;
		}
		/*
		 * Lower nibble should be equal to upper nibble before SRAM
		 * transactions begins from SW side.
		 */
		if ((hw_sts & 0x0f) != hw_sts >> 4) {
			dev_dbg(chip->dev, "IMA HW not in correct state, hw_sts=%x\n", hw_sts);
			run_err_clr_seq = true;
		}
	}

	if (exp_sts & (BIT(0) | BIT(1) | BIT(3) |
		BIT(4) | BIT(5) | BIT(6) |
		BIT(7))) {
		dev_dbg(chip->dev, "IMA exception bit set, exp_sts=%x\n", exp_sts);
		run_err_clr_seq = true;
	}

	if (run_err_clr_seq) {
		ret = pmi8994_fg_iacs_clear_sequence(chip);
		if (!ret)
			return -EAGAIN;
	}

	return 0;
}

static irqreturn_t pmi8994_fg_handle_soc_delta(int irq, void *data)
{
	struct pmi8994_fg_chip *chip = data;

	/* Signal change in state of charge */
	power_supply_changed(chip->batt_psy);
	dev_dbg(chip->dev, "SOC changed");

	return IRQ_HANDLED;
}

static irqreturn_t pmi8994_fg_handle_mem_avail(int irq, void *data)
{
	struct pmi8994_fg_chip *chip = data;

	dev_vdbg(chip->dev, "MEM avail IRQ");
	wake_up_all(&chip->sram_waitq);

	return IRQ_HANDLED;
}

static void pmi8994_fg_status_changed_worker(struct work_struct *work)
{
	struct pmi8994_fg_chip *chip = container_of(work, struct pmi8994_fg_chip,
						status_changed_work.work);

	power_supply_changed(chip->batt_psy);
}

static int pmi8994_fg_notifier_call(struct notifier_block *nb, unsigned long val, void *v)
{
	struct pmi8994_fg_chip *chip = container_of(nb, struct pmi8994_fg_chip, nb);
	struct power_supply *psy = v;
	union power_supply_propval propval;
	int status, health;
	int ret;

	if (psy != chip->chg_psy)
		return NOTIFY_OK;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &propval);
	status = ret ? POWER_SUPPLY_STATUS_UNKNOWN : propval.intval;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_HEALTH, &propval);
	health = ret ? POWER_SUPPLY_HEALTH_UNKNOWN : propval.intval;

	/*
	 * The battery has its status and its health from the charger, and
	 * nothing else: most of what the charger reports (AICL done, its
	 * input, the taper) changes neither, and user space hears of it from
	 * the charger itself. A change of the battery on top of each of them
	 * only wakes it up once more, and holds a wakeup source again.
	 */
	if (status == chip->status && health == chip->health &&
	    status != POWER_SUPPLY_STATUS_UNKNOWN)
		return NOTIFY_OK;

	chip->status = status;
	chip->health = health;

	power_supply_changed(chip->batt_psy);

	if (chip->status == POWER_SUPPLY_STATUS_UNKNOWN) {
		/*
		 * REVISIT: Find better solution or remove current-based
		 * status checking once checking is properly implemented
		 * in charger drivers

		 * Sometimes it take a while for current to stabilize,
		 * so signal property change again later to make sure
		 * current-based status is properly detected.
		 */
		cancel_delayed_work_sync(&chip->status_changed_work);
		schedule_delayed_work(&chip->status_changed_work, msecs_to_jiffies(1000));
	}

	return NOTIFY_OK;
}

/************************
 * BATTERY PROFILE
 * **********************/

/*
 * The fuel gauge comes up with the battery profile of its OTP, which is not
 * that of the battery of any board: the SOC is off, and so is the end of
 * charging where the charger takes it from the fuel gauge, as the threshold
 * of the constant voltage phase and the termination current are part of the
 * profile. The downstream driver writes the profile of the battery it finds
 * into the SRAM, restarts the fuel gauge for a first estimate of the SOC with
 * it, and writes the settings of the board. This is its sequence
 * (fg_hw_init(), fg_batt_profile_init() and fg_do_restart() of qpnp-fg), for
 * the revisions with the interleaved access.
 *
 * The SRAM keeps all of it for as long as the fuel gauge is not reset: a
 * profile that is there, marked whole and the one of the battery is left
 * alone, and so is the SOC that the fuel gauge worked out with it.
 */

/* A voltage in uV or a current in uA as the 16 bits the SRAM has */
static void pmi8994_fg_to_sram16(int val, u8 *buf)
{
	put_unaligned_le16(div_s64((s64)val * 1000, SRAM_LSB_16B), buf);
}

static int pmi8994_fg_sram16_to_uv(const u8 *buf)
{
	return div_u64((u64)get_unaligned_le16(buf) * SRAM_LSB_16B, 1000);
}

static int pmi8994_fg_sram16_to_ua(const u8 *buf)
{
	return div_s64((s64)(s16)get_unaligned_le16(buf) * SRAM_LSB_16B, 1000);
}

/*
 * What does not depend on the profile, and what the first estimate is made
 * with: the voltage of an empty battery and the charging current of a full
 * one, between which the SOC is spread, the coefficients of the thermistor
 * of the battery and the SOC below which the charger is told to resume.
 */
static int pmi8994_fg_write_system_settings(struct pmi8994_fg_chip *chip,
					    struct power_supply_battery_info *info)
{
	u8 coeff[THERMAL_COEFF_LEN];
	u8 old[4], new[4];
	u32 val;
	int ret;

	guard(mutex)(&chip->lock);

	ret = pmi8994_fg_ima_read(chip, old, CUTOFF_VOLTAGE, 4, 0);
	if (ret)
		return ret;

	memcpy(new, old, sizeof(new));

	if (info->voltage_min_design_uv > 0)
		pmi8994_fg_to_sram16(info->voltage_min_design_uv, new);

	/* Currents into the battery are negative */
	if (!device_property_read_u32(chip->dev,
				      "qcom,sys-term-current-microamp", &val))
		pmi8994_fg_to_sram16(-(int)val, new + SYS_TERM_CURRENT_OFFSET);

	if (memcmp(old, new, sizeof(new))) {
		ret = pmi8994_fg_ima_write(chip, new, CUTOFF_VOLTAGE, 4, 0);
		if (ret)
			return ret;

		dev_info(chip->dev,
			 "Cutoff voltage %d -> %d uV, full at %d -> %d uA\n",
			 pmi8994_fg_sram16_to_uv(old),
			 pmi8994_fg_sram16_to_uv(new),
			 -pmi8994_fg_sram16_to_ua(old + SYS_TERM_CURRENT_OFFSET),
			 -pmi8994_fg_sram16_to_ua(new + SYS_TERM_CURRENT_OFFSET));
	}

	if (!device_property_read_u8_array(chip->dev, "qcom,thermal-coefficients",
					   coeff, sizeof(coeff))) {
		ret = pmi8994_fg_ima_write(chip, coeff, THERMAL_COEFF,
					   sizeof(coeff), THERMAL_COEFF_OFFSET);
		if (ret)
			return ret;
	}

	if (!device_property_read_u32(chip->dev, "qcom,resume-soc-raw", &val) &&
	    val > 0 && val < 0xff) {
		ret = pmi8994_fg_ima_masked_write(chip, RESUME_SOC,
						  RESUME_SOC_OFFSET, 0xff, val);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * What the charger ends charging on where the fuel gauge is its source of
 * the termination current: a charging current below the termination current
 * with the battery above the threshold of the constant voltage phase. Both
 * are in the word of the profile that this overwrites, and neither is a
 * limit of the charger: the float voltage and the currents stay its own.
 */
static int pmi8994_fg_write_charge_settings(struct pmi8994_fg_chip *chip,
					    struct power_supply_battery_info *info)
{
	u8 old[4], new[4];
	u32 val;
	int ret;

	guard(mutex)(&chip->lock);

	ret = pmi8994_fg_ima_read(chip, old, CC_CV_SETPOINT, 4, 0);
	if (ret)
		return ret;

	memcpy(new, old, sizeof(new));

	if (!device_property_read_u32(chip->dev,
				      "qcom,cc-cv-threshold-microvolt", &val)) {
		/* Never above what the charger is to charge the battery to */
		if (info->voltage_max_design_uv <= 0 ||
		    val > info->voltage_max_design_uv)
			dev_err(chip->dev,
				"CC-CV threshold of %u uV not below the battery maximum\n",
				val);
		else
			put_unaligned_le16(DIV_ROUND_CLOSEST_ULL((u64)val * 32768,
								 5000000), new);
	}

	if (info->charge_term_current_ua > 0)
		pmi8994_fg_to_sram16(-info->charge_term_current_ua,
				     new + CHG_TERM_CURRENT_OFFSET);

	if (!memcmp(old, new, sizeof(new)))
		return 0;

	ret = pmi8994_fg_ima_write(chip, new, CC_CV_SETPOINT, 4, 0);
	if (ret)
		return ret;

	dev_info(chip->dev,
		 "CC-CV threshold %d -> %d uV, charge termination %d -> %d uA\n",
		 pmi8994_fg_sram16_to_uv(old), pmi8994_fg_sram16_to_uv(new),
		 -pmi8994_fg_sram16_to_ua(old + CHG_TERM_CURRENT_OFFSET),
		 -pmi8994_fg_sram16_to_ua(new + CHG_TERM_CURRENT_OFFSET));

	return 0;
}

/* The resistor of the battery pack that tells the packs of a board apart */
static int pmi8994_fg_get_batt_id(struct pmi8994_fg_chip *chip, u32 *ohms)
{
	static const u8 bias_ua[] = { 0, 5, 15, 150 };
	int tries = PROFILE_LOAD_TIMEOUT_MS / 100;
	u8 word[4], sts;
	int ret;

	while (1) {
		ret = pmi8994_fg_read(chip, &sts, BATT_INT_RT_STS, 1);
		if (ret)
			return ret;

		if (sts & BATT_IDED)
			break;

		if (!tries--)
			return -ETIMEDOUT;

		msleep(100);
	}

	scoped_guard(mutex, &chip->lock)
		ret = pmi8994_fg_ima_read(chip, word, BATT_ID, 4, 0);
	if (ret)
		return ret;

	/* The voltage over it in steps of 9.8 mV, and the current it took */
	if (!bias_ua[word[3] & 0x3])
		return -ENODATA;

	*ohms = word[1] * 9800 / bias_ua[word[3] & 0x3];

	return 0;
}

/* The profile with the resistor closest to that of the battery, within range */
static struct device_node *pmi8994_fg_find_profile(struct pmi8994_fg_chip *chip,
						   u32 id_ohms)
{
	struct device_node *best = NULL;
	u32 ohms, delta, best_delta = 0;
	u32 range_pct = 0;

	device_property_read_u32(chip->dev, "qcom,battery-id-range-percent",
				 &range_pct);

	for_each_available_child_of_node_scoped(chip->dev->of_node, node) {
		if (of_property_read_u32(node, "qcom,battery-id-ohms", &ohms))
			continue;

		delta = abs_diff(ohms, id_ohms);
		if (delta > mult_frac(ohms, range_pct, 100))
			continue;

		if (best && delta >= best_delta)
			continue;

		of_node_put(best);
		best = of_node_get(node);
		best_delta = delta;
	}

	return best;
}

static bool pmi8994_fg_first_est_done(struct pmi8994_fg_chip *chip)
{
	u8 sts;

	return !pmi8994_fg_read(chip, &sts, SOC_INT_RT_STS, 1) &&
	       (sts & SOC_FIRST_EST_DONE);
}

/*
 * Write the profile, and have the fuel gauge start over with it: it takes
 * the voltage of the battery for its open circuit voltage and the SOC from
 * that, which is why the charger is to leave the battery alone meanwhile.
 * Nothing else gets to the fuel gauge until it is done, which takes seconds:
 * what it has of the battery meanwhile is of no use.
 */
static int pmi8994_fg_load_profile(struct pmi8994_fg_chip *chip,
				   const u8 *profile)
{
	const u8 restart = REDO_FIRST_ESTIMATE | RESTART_GO;
	u8 buf[BATT_PROFILE_COMPARE_LEN];
	int tries = PROFILE_LOAD_TIMEOUT_MS / 100;
	int ret, err;
	u8 val;

	guard(mutex)(&chip->lock);

	ret = pmi8994_fg_masked_write(chip, SOC_BOOT_MOD, NO_OTP_PROF_RELOAD, 0);
	if (!ret)
		ret = pmi8994_fg_masked_write(chip, SOC_RESTART, restart, 0);
	if (ret)
		return ret;

	/* One access with a low latency, for a cycle to pass */
	ret = pmi8994_fg_masked_write(chip, chip->sram_regs->cfg,
				      MEM_INTF_LOW_LATENCY, MEM_INTF_LOW_LATENCY);
	if (ret)
		return ret;

	ret = pmi8994_fg_ima_read(chip, &val, PROFILE_INTEGRITY, 1, 0);
	err = pmi8994_fg_masked_write(chip, chip->sram_regs->cfg,
				      MEM_INTF_LOW_LATENCY, 0);
	if (ret || err)
		return ret ?: err;

	ret = pmi8994_fg_ima_write(chip, profile, BATT_PROFILE,
				   BATT_PROFILE_LEN, 0);
	if (ret)
		return ret;

	/* Not marked whole unless it is there: the next boot tries again */
	ret = pmi8994_fg_ima_read(chip, buf, BATT_PROFILE, sizeof(buf), 0);
	if (ret)
		return ret;

	if (memcmp(buf, profile, sizeof(buf))) {
		dev_err(chip->dev, "The battery profile is not in the SRAM\n");
		return -EIO;
	}

	ret = pmi8994_fg_ima_masked_write(chip, PROFILE_INTEGRITY, 0,
					  PROFILE_INTEGRITY_BIT,
					  PROFILE_INTEGRITY_BIT);
	if (ret)
		return ret;

	/* A first estimate that is under way has to be over */
	while (!pmi8994_fg_first_est_done(chip) && tries--)
		msleep(100);

	reinit_completion(&chip->first_est_done);

	/* The restart is to keep the profile of the SRAM, not load the OTP one */
	ret = pmi8994_fg_masked_write(chip, SOC_BOOT_MOD, NO_OTP_PROF_RELOAD,
				      NO_OTP_PROF_RELOAD);
	if (!ret)
		ret = pmi8994_fg_masked_write(chip, SOC_RESTART, restart, restart);
	if (!ret && !wait_for_completion_timeout(&chip->first_est_done,
				msecs_to_jiffies(PROFILE_LOAD_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	if (!ret && !pmi8994_fg_first_est_done(chip))
		ret = -EIO;

	/* Whatever came of it, the fuel gauge is not to restart over and over */
	err = pmi8994_fg_masked_write(chip, SOC_BOOT_MOD, NO_OTP_PROF_RELOAD, 0);
	if (!ret)
		ret = err;
	err = pmi8994_fg_masked_write(chip, SOC_RESTART, restart, 0);
	if (!ret)
		ret = err;

	return ret;
}

static int pmi8994_fg_inhibit_charging(struct pmi8994_fg_chip *chip, bool inhibit)
{
	union power_supply_propval val = {
		.intval = inhibit ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
				    POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO,
	};

	if (!chip->chg_psy)
		return 0;

	return power_supply_set_property(chip->chg_psy,
					 POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
}

static void pmi8994_fg_profile_worker(struct work_struct *work)
{
	struct pmi8994_fg_chip *chip = container_of(work, struct pmi8994_fg_chip,
						    profile_work.work);
	struct device_node *node __free(device_node) = NULL;
	struct power_supply_battery_info *info;
	u8 profile[BATT_PROFILE_LEN], sram[BATT_PROFILE_COMPARE_LEN];
	u8 integrity, soc_sts, vbat[2], vpred[2], cccv[4];
	u32 est_diff_uv = 30000;
	bool same, in_range;
	int ret;

	ret = power_supply_get_battery_info(chip->batt_psy, &info);
	if (ret) {
		dev_err(chip->dev, "Failed to get battery info: %d\n", ret);
		return;
	}

	ret = pmi8994_fg_write_system_settings(chip, info);
	if (ret) {
		dev_err(chip->dev, "Failed to write the settings: %d\n", ret);
		goto out;
	}

	ret = pmi8994_fg_get_batt_id(chip, &chip->batt_id_ohms);
	if (ret) {
		dev_err(chip->dev, "Failed to identify the battery: %d\n", ret);
		goto out;
	}

	node = pmi8994_fg_find_profile(chip, chip->batt_id_ohms);
	if (!node) {
		dev_warn(chip->dev, "No profile for a battery of %u ohms\n",
			 chip->batt_id_ohms);
		goto out;
	}

	ret = of_property_read_variable_u8_array(node, "qcom,battery-profile",
						 profile, sizeof(profile),
						 sizeof(profile));
	if (ret < 0) {
		dev_err(chip->dev, "%pOFn: no profile of %zu bytes: %d\n", node,
			sizeof(profile), ret);
		goto out;
	}

	device_property_read_u32(chip->dev, "qcom,vbat-estimate-diff-microvolt",
				 &est_diff_uv);

	/*
	 * No charging for a cycle of the fuel gauge, for the voltage to be
	 * that of the battery, and none until the fuel gauge is set up.
	 */
	ret = pmi8994_fg_inhibit_charging(chip, true);
	if (ret) {
		dev_err(chip->dev, "Failed to hold charging off: %d\n", ret);
		goto out;
	}

	msleep(FG_SETTLE_MS);

	scoped_guard(mutex, &chip->lock) {
		ret = pmi8994_fg_ima_read(chip, &integrity, PROFILE_INTEGRITY, 1, 0);
		if (!ret)
			ret = pmi8994_fg_ima_read(chip, sram, BATT_PROFILE,
						  sizeof(sram), 0);
		if (!ret)
			ret = pmi8994_fg_ima_read(chip, vpred, CPRED_VOLTAGE, 2, 0);
		if (!ret)
			ret = pmi8994_fg_ima_read(chip, vbat,
						  BATT_VOLTAGE_CURRENT, 2, 1);
		if (!ret)
			ret = pmi8994_fg_ima_read(chip, cccv, CC_CV_SETPOINT, 4, 0);
		if (!ret)
			ret = pmi8994_fg_read(chip, &soc_sts, SOC_INT_RT_STS, 1);
	}
	if (ret)
		goto charge;

	/*
	 * The profile that is there is kept if it is this one, and the SOC
	 * with it unless the fuel gauge lost track: the battery empty, or
	 * its voltage far from the one that the fuel gauge expects of it.
	 */
	same = !memcmp(sram, profile, sizeof(sram));
	in_range = abs_diff(pmi8994_fg_sram16_to_uv(vbat),
			    pmi8994_fg_sram16_to_uv(vpred)) < est_diff_uv;

	if ((integrity & PROFILE_INTEGRITY_BIT) && same && in_range &&
	    !(soc_sts & SOC_EMPTY)) {
		chip->profile_state = PROFILE_KEPT;
	} else {
		dev_info(chip->dev,
			 "Loading the profile %pOFn: integrity %02x, %s, battery at %d uV for %d uV%s\n",
			 node, integrity, same ? "same" : "differs",
			 pmi8994_fg_sram16_to_uv(vbat),
			 pmi8994_fg_sram16_to_uv(vpred),
			 soc_sts & SOC_EMPTY ? ", empty" : "");
		dev_info(chip->dev,
			 "The one it replaces ends charging below %d uA above %d uV\n",
			 -pmi8994_fg_sram16_to_ua(cccv + CHG_TERM_CURRENT_OFFSET),
			 pmi8994_fg_sram16_to_uv(cccv));

		ret = pmi8994_fg_load_profile(chip, profile);
		if (ret) {
			chip->profile_state = PROFILE_FAILED;
			goto charge;
		}

		chip->profile_state = PROFILE_LOADED;
	}

	chip->profile_name = devm_kasprintf(chip->dev, GFP_KERNEL, "%pOFn", node);

	ret = pmi8994_fg_write_charge_settings(chip, info);

charge:
	if (ret)
		dev_err(chip->dev, "Failed to set the battery profile up: %d\n", ret);
	else
		dev_info(chip->dev, "Battery of %u ohms, profile %pOFn %s\n",
			 chip->batt_id_ohms, node,
			 chip->profile_state == PROFILE_KEPT ? "kept" : "loaded");

	ret = pmi8994_fg_inhibit_charging(chip, false);
	if (ret)
		dev_err(chip->dev, "Failed to let charging go on: %d\n", ret);
out:
	power_supply_put_battery_info(chip->batt_psy, info);
	power_supply_changed(chip->batt_psy);
}

static irqreturn_t pmi8994_fg_handle_first_est_done(int irq, void *data)
{
	struct pmi8994_fg_chip *chip = data;

	complete(&chip->first_est_done);

	return IRQ_HANDLED;
}

static int pmi8994_fg_profile_show(struct seq_file *s, void *unused)
{
	static const char * const states[] = {
		[PROFILE_UNTOUCHED] = "untouched",
		[PROFILE_KEPT] = "kept",
		[PROFILE_LOADED] = "loaded",
		[PROFILE_FAILED] = "failed",
	};
	struct pmi8994_fg_chip *chip = s->private;
	u8 term[4], cccv[4], resume, integrity, coeff[THERMAL_COEFF_LEN];
	u8 boot_mod, restart;
	int ret;

	guard(mutex)(&chip->lock);

	ret = pmi8994_fg_ima_read(chip, term, CUTOFF_VOLTAGE, 4, 0);
	if (!ret)
		ret = pmi8994_fg_ima_read(chip, cccv, CC_CV_SETPOINT, 4, 0);
	if (!ret)
		ret = pmi8994_fg_ima_read(chip, &resume, RESUME_SOC, 1,
					  RESUME_SOC_OFFSET);
	if (!ret)
		ret = pmi8994_fg_ima_read(chip, coeff, THERMAL_COEFF,
					  sizeof(coeff), THERMAL_COEFF_OFFSET);
	if (!ret)
		ret = pmi8994_fg_ima_read(chip, &integrity, PROFILE_INTEGRITY, 1, 0);
	if (!ret)
		ret = pmi8994_fg_read(chip, &boot_mod, SOC_BOOT_MOD, 1);
	if (!ret)
		ret = pmi8994_fg_read(chip, &restart, SOC_RESTART, 1);
	if (ret)
		return ret;

	seq_printf(s, "battery_id_ohms: %u\n", chip->batt_id_ohms);
	seq_printf(s, "profile: %s (%s)\n", chip->profile_name ?: "none",
		   states[chip->profile_state]);
	seq_printf(s, "profile_integrity: %02x\n", integrity);
	seq_printf(s, "cc_cv_threshold_uv: %d\n", pmi8994_fg_sram16_to_uv(cccv));
	seq_printf(s, "chg_term_current_ua: %d\n",
		   -pmi8994_fg_sram16_to_ua(cccv + CHG_TERM_CURRENT_OFFSET));
	seq_printf(s, "sys_term_current_ua: %d\n",
		   -pmi8994_fg_sram16_to_ua(term + SYS_TERM_CURRENT_OFFSET));
	seq_printf(s, "cutoff_voltage_uv: %d\n", pmi8994_fg_sram16_to_uv(term));
	seq_printf(s, "resume_soc_raw: %u\n", resume);
	seq_printf(s, "thermal_coefficients: %*ph\n", (int)sizeof(coeff), coeff);
	seq_printf(s, "boot_mod: %02x\n", boot_mod);
	seq_printf(s, "restart: %02x\n", restart);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pmi8994_fg_profile);

/*
 * What the capacity comes from: the monotonic SOC as the SOC peripheral and
 * the SRAM have it, which is the SOC of the battery scaled by the SOC taken
 * for full, the one the downstream driver writes when the charger is done.
 */
static int pmi8994_fg_soc_show(struct seq_file *s, void *unused)
{
	struct pmi8994_fg_chip *chip = s->private;
	u8 msoc[2], smsoc[2], bsoc[3], full[3], integrity;
	int ret;

	guard(mutex)(&chip->lock);

	ret = pmi8994_fg_read(chip, msoc, BATT_MONOTONIC_SOC, 2);
	if (!ret)
		ret = pmi8994_fg_sram_read(chip, smsoc, SRAM_MONOTONIC_SOC, 2, 2);
	if (!ret)
		ret = pmi8994_fg_sram_read(chip, bsoc, BATT_SOC, 3, 1);
	if (!ret)
		ret = pmi8994_fg_sram_read(chip, full, SOC_FULL, 3, 3);
	if (!ret)
		ret = pmi8994_fg_sram_read(chip, &integrity, PROFILE_INTEGRITY, 1, 0);
	if (ret)
		return ret;

	seq_printf(s, "monotonic_soc: %02x %02x\n", msoc[0], msoc[1]);
	seq_printf(s, "sram_monotonic_soc: %02x%02x\n", smsoc[1], smsoc[0]);
	seq_printf(s, "battery_soc: %02x%02x%02x\n", bsoc[2], bsoc[1], bsoc[0]);
	seq_printf(s, "soc_full: %02x%02x%02x\n", full[2], full[1], full[0]);
	seq_printf(s, "profile_integrity: %02x\n", integrity);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pmi8994_fg_soc);

static void pmi8994_fg_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static const struct pmi8994_fg_sram_regs sram_regs_rev1 = {
	.cfg = 0x440,
	.ctl = 0x441,
	.addr = 0x442,
	.wr0 = 0x448,
	.rd0 = 0x44c,
};

static const struct pmi8994_fg_sram_regs sram_regs_rev3 = {
	.cfg = 0x450,
	.ctl = 0x451,
	.addr = 0x461,
	.wr0 = 0x463,
	.rd0 = 0x467,
};

static const struct pmi8994_fg_data pmi8994_data = {
	.sram_regs = &sram_regs_rev1,
};

static const struct pmi8994_fg_data pmi8996_data = {
	.sram_regs = &sram_regs_rev3,
	.ima = true,
};

static void pmi8994_fg_cleanup(void *data)
{
	struct pmi8994_fg_chip *chip = data;

	disable_delayed_work_sync(&chip->profile_work);
	disable_delayed_work_sync(&chip->sram_release_access_work);
	disable_delayed_work_sync(&chip->status_changed_work);
	destroy_workqueue(chip->sram_wq);
}

static int pmi8994_fg_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct pmi8994_fg_chip *chip;
	struct dentry *debugfs;
	const struct pmi8994_fg_data *data;
	const __be32 *prop_addr;
	int irq;
	u8 dma_status;
	bool error_present;
	int ret;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	data = of_device_get_match_data(&pdev->dev);

	chip->dev = &pdev->dev;
	chip->nb.notifier_call = pmi8994_fg_notifier_call;
	chip->sram_regs = data->sram_regs;
	chip->ima = data->ima;
	mutex_init(&chip->lock);
	init_completion(&chip->first_est_done);
	INIT_DELAYED_WORK(&chip->profile_work, pmi8994_fg_profile_worker);
	init_waitqueue_head(&chip->sram_waitq);
	INIT_DELAYED_WORK(&chip->sram_release_access_work,
			pmi8994_fg_sram_release_access_worker);
	INIT_DELAYED_WORK(&chip->status_changed_work,
			pmi8994_fg_status_changed_worker);

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap) {
		dev_err(chip->dev, "Failed to locate the regmap\n");
		return -ENODEV;
	}

	/* Get base address */
	prop_addr = of_get_address(pdev->dev.of_node, 0, NULL, NULL);
	if (!prop_addr) {
		dev_err(chip->dev, "Failed to read SOC base address from dt\n");
		return -EINVAL;
	}
	chip->base = be32_to_cpu(*prop_addr);

	/*
	 * Change the FG_MEM_INT interrupt to track IACS_READY
	 * condition instead of end-of-transaction. This makes sure
	 * that the next transaction starts only after the hw is ready.
	 * IACS_INTR_SRC_SLCT is BIT(3)
	 */
	ret = pmi8994_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(3), BIT(3));
	if (ret) {
		dev_err(chip->dev,
			"Failed to configure interrupt sourete: %d\n", ret);
		return ret;
	}

	ret = pmi8994_fg_clear_ima(chip, true);
	if (ret && ret != -EAGAIN) {
		dev_err(chip->dev, "Failed to clear IMA exception: %d\n", ret);
		return ret;
	}

	/* Check and clear DMA errors */
	ret = pmi8994_fg_read(chip, &dma_status, MEM_IF_DMA_STS, 1);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read dma_status: %d\n", ret);
		return ret;
	}

	error_present = dma_status & (BIT(1) | BIT(2));
	ret = pmi8994_fg_masked_write(chip, MEM_IF_DMA_CTL, BIT(0), error_present ? BIT(0) : 0);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to write dma_ctl: %d\n", ret);
		return ret;
	}

	chip->sram_wq = create_singlethread_workqueue("pmi8994_fg");
	if (!chip->sram_wq)
		return -ENOMEM;

	ret = devm_add_action_or_reset(chip->dev, pmi8994_fg_cleanup, chip);
	if (ret)
		return ret;

	/* Get charger power supply */
	chip->chg_psy = devm_power_supply_get_by_reference(chip->dev, "power-supplies");
	ret = PTR_ERR_OR_ZERO(chip->chg_psy);
	if (ret) {
		if (ret == -EPROBE_DEFER)
			return ret;

		dev_err(chip->dev, "Failed to get charger supply: %d\n", ret);
		chip->chg_psy = NULL;
	}

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	chip->batt_psy = devm_power_supply_register(chip->dev, &batt_psy_desc, &supply_config);
	if (IS_ERR(chip->batt_psy)) {
		if (PTR_ERR(chip->batt_psy) != -EPROBE_DEFER)
			dev_err(&pdev->dev, "Failed to register battery\n");
		return PTR_ERR(chip->batt_psy);
	}

	platform_set_drvdata(pdev, chip);

	/* Initialize SRAM */
	irq = of_irq_get_byname(pdev->dev.of_node, "mem-avail");
	if (irq < 0) {
		dev_err(&pdev->dev, "Failed to get irq mem-avail byname: %d\n",
			irq);
		return irq;
	}

	ret = devm_request_threaded_irq(chip->dev, irq, NULL,
					pmi8994_fg_handle_mem_avail,
					IRQF_ONESHOT, "mem-avail", chip);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to request mem-avail IRQ: %d\n", ret);
		return ret;
	}

	ret = pmi8994_fg_init_temp_thresholds(chip);
	if (ret) {
		dev_err(chip->dev,
			"Failed to set the temperature thresholds: %d\n", ret);
		return ret;
	}

	/* Get soc-delta IRQ */
	irq = of_irq_get_byname(pdev->dev.of_node, "soc-delta");
	if (irq < 0) {
		dev_err(&pdev->dev, "Failed to get irq soc-delta byname: %d\n",
			irq);
		return irq;
	}

	ret = devm_request_threaded_irq(chip->dev, irq, NULL,
					pmi8994_fg_handle_soc_delta,
					IRQF_ONESHOT, "soc-delta", chip);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to request soc-delta IRQ: %d\n", ret);
		return ret;
	}

	if (chip->chg_psy) {
		ret = power_supply_reg_notifier(&chip->nb);
		if (ret) {
			dev_err(chip->dev,
				"Failed to register notifier: %d\n", ret);
			return ret;
		}
	}

	debugfs = debugfs_create_dir("pmi8994_fg", NULL);
	debugfs_create_file("soc", 0400, debugfs, chip, &pmi8994_fg_soc_fops);
	if (chip->ima)
		debugfs_create_file("profile", 0400, debugfs, chip,
				    &pmi8994_fg_profile_fops);

	ret = devm_add_action_or_reset(chip->dev, pmi8994_fg_debugfs_remove,
				       debugfs);
	if (ret)
		return ret;

	/*
	 * The battery profile, where the board has any and the fuel gauge
	 * can tell when it is done with its first estimate. Not from here:
	 * it takes seconds.
	 */
	if (!chip->ima || !of_get_available_child_count(pdev->dev.of_node))
		return 0;

	irq = of_irq_get_byname(pdev->dev.of_node, "first-est-done");
	if (irq < 0) {
		dev_warn(chip->dev,
			 "No first-est-done interrupt, battery profile not loaded\n");
		return 0;
	}

	ret = devm_request_threaded_irq(chip->dev, irq, NULL,
					pmi8994_fg_handle_first_est_done,
					IRQF_ONESHOT, "first-est-done", chip);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to request first-est-done IRQ: %d\n", ret);
		return ret;
	}

	schedule_delayed_work(&chip->profile_work, 0);

	return 0;
}

static int pmi8994_fg_suspend(struct device *dev)
{
	struct pmi8994_fg_chip *chip = dev_get_drvdata(dev);

	scoped_guard(mutex, &chip->lock)
		chip->no_delayed_release = true;

	/* Ensure SRAM access is released before suspend */
	flush_delayed_work(&chip->sram_release_access_work);

	return 0;
}

static int pmi8994_fg_resume(struct device *dev)
{
	struct pmi8994_fg_chip *chip = dev_get_drvdata(dev);

	chip->no_delayed_release = false;

	return 0;
}

DEFINE_SIMPLE_DEV_PM_OPS(pmi8994_fg_pm_ops, pmi8994_fg_suspend, pmi8994_fg_resume);

static const struct of_device_id fg_match_id_table[] = {
	{ .compatible = "qcom,pmi8994-fg", .data = &pmi8994_data },
	{ .compatible = "qcom,pmi8996-fg", .data = &pmi8996_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fg_match_id_table);

static struct platform_driver pmi8994_fg_driver = {
	.probe = pmi8994_fg_probe,
	.driver = {
		.name = "qcom-pmi8994-fg",
		.of_match_table = fg_match_id_table,
		.pm = &pmi8994_fg_pm_ops,
	},
};

module_platform_driver(pmi8994_fg_driver);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_AUTHOR("Joel Selvaraj <jo@jsfamily.in>");
MODULE_AUTHOR("Yassine Oudjana <y.oudjana@protonmail.com>");
MODULE_DESCRIPTION("Qualcomm PMIC 8994 Fuel Gauge Driver");
MODULE_LICENSE("GPL v2");
