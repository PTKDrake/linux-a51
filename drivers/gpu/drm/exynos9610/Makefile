# SPDX-License-Identifier: GPL-2.0-only
# One module: the two halves call each other (DECON must stop while DSIM is
# re-initialised, and the DPU attaches DSIM's bridge).
exynos9610_drm-y := exynos9610_dpu.o
exynos9610_drm-$(CONFIG_DRM_EXYNOS9610_DSIM) += exynos9610_dsim.o exynos9610_dsim_dphy.o

obj-$(CONFIG_DRM_EXYNOS9610) += exynos9610_drm.o
