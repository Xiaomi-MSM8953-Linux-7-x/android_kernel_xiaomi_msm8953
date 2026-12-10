/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The secure camera path loads a trusted application through the QSEECOM
 * kernel client API, which mainline does not have: it finds no application
 * here.
 */
#ifndef __CAMLG_QSEECOM_KERNEL_H
#define __CAMLG_QSEECOM_KERNEL_H

#include <linux/errno.h>
#include <linux/types.h>

#define QSEECOM_ALIGN_SIZE	0x40
#define QSEECOM_ALIGN_MASK	(QSEECOM_ALIGN_SIZE - 1)
#define QSEECOM_ALIGN(x)	\
	((x + QSEECOM_ALIGN_MASK) & (~QSEECOM_ALIGN_MASK))

struct qseecom_handle {
	void *dev;
	unsigned char *sbuf;
	uint32_t sbuf_len;
};

static inline int qseecom_start_app(struct qseecom_handle **handle,
				    char *app_name, uint32_t size)
{
	return -ENODEV;
}

static inline int qseecom_shutdown_app(struct qseecom_handle **handle)
{
	return -ENODEV;
}

static inline int qseecom_send_command(struct qseecom_handle *handle,
				       void *send_buf, uint32_t sbuf_len,
				       void *resp_buf, uint32_t rbuf_len)
{
	return -ENODEV;
}

#endif
