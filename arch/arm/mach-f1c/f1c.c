// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Device Tree support for F1C100s SoCs
 *
 * Copyright (c) 2026 Nhat Tran.
 * Author: Nhat Tran <nhat.tranminhk2@gmail.com>
 */

#include <linux/init.h>
#include <linux/of.h>

#include <asm/mach/arch.h>

static const char * const f1c_board_dt_compat[] = {
	"f1c,f1c-sbc",
	NULL,
};

DT_MACHINE_START(F1C_DT, "F1C100s ARM926EJ-S (Device tree)")
	.dt_compat	= f1c_board_dt_compat,
MACHINE_END

