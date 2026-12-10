# SPDX-License-Identifier: GPL-2.0-only
#
# Qualcomm camera_v2 stack (msm-3.18 "legacy" flavour), as the vendor
# camera daemon of the Xiaomi Mi A1 expects it. Taken from msm-4.19
# techpack/camera-legacy.

CAMLG := $(src)

subdir-ccflags-y += -I$(CAMLG) \
		    -I$(CAMLG)/compat -I$(CAMLG)/include -I$(CAMLG)/sensor -I$(CAMLG)/pproc \
		    -I$(CAMLG)/msm_vb2 -I$(CAMLG)/camera -I$(CAMLG)/jpeg_10 \
		    -I$(CAMLG)/fd -I$(CAMLG)/common
subdir-ccflags-y += -include $(CAMLG)/compat/camlg_compat.h
# Imported vendor code: its warnings are not errors, even with CONFIG_WERROR
subdir-ccflags-y += -Wno-error
ccflags-y += $(subdir-ccflags-y)

obj-y += compat/gdsc_regulator.o compat/ion_compat.o compat/xiaomi_mach.o

obj-y += init.o
obj-y += common/
obj-y += msm.o
obj-y += camera/
obj-y += msm_vb2/
obj-y += sensor/
obj-y += pproc/
obj-y += isp/
obj-y += ispif/
obj-$(CONFIG_MSMB_JPEG) += jpeg_10/
obj-y += msm_buf_mgr/
obj-$(CONFIG_MSM_FD) += fd/
