# SPDX-License-Identifier: GPL-2.0-only

# Localized KCONFIG settings
CONFIG_SPECTRA_ISP := y
CONFIG_SPECTRA_ICP := y
CONFIG_SPECTRA_JPEG := y
CONFIG_SPECTRA_SENSOR := y
CONFIG_DOMAIN_ID_SECURE_CAMERA := y
CONFIG_TARGET_SYNX_ENABLE := y

# Flags to pass into C preprocessor
ccflags-y += -DCONFIG_SPECTRA_ISP=1
ccflags-y += -DCONFIG_SPECTRA_ICP=1
ccflags-y += -DCONFIG_SPECTRA_JPEG=1
ccflags-y += -DCONFIG_SPECTRA_SENSOR=1
ccflags-y += -DCONFIG_DOMAIN_ID_SECURE_CAMERA=1
ccflags-y += -DCONFIG_TARGET_SYNX_ENABLE=1

# Kbuild 6.13+ hands modpost this file instead of the Makefile
KBUILD_EXTRA_SYMBOLS += \
    $(OUT_DIR)/../sm8650-modules/qcom/opensource/synx-kernel/Module.symvers
