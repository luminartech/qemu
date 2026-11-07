/*
 * Internals shared by the tc4x SoC models (tc4x.c, tc4x_ports.c,
 * tc4x_tmadc.c, tc4x_i2c.c, tc4x_qspi.c) and the tc4x machines.
 *
 * Copyright (c) 2026 MicroVision, Inc.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TRICORE_TC4X_SOC_H
#define HW_TRICORE_TC4X_SOC_H

#include "qemu/units.h"
#include "hw/net/tc4x_geth.h"
#include "hw/tricore/tc4x.h"
#include "hw/tricore/tc4x_flash.h"
#include "hw/tricore/tc4x_i2c.h"
#include "hw/tricore/tc4x_ports.h"
#include "hw/tricore/tc4x_qspi.h"
#include "hw/tricore/tc4x_sfr_store.h"
#include "hw/tricore/tc4x_timebase.h"
#include "hw/tricore/tc4x_tmadc.h"

#define TC4X_NUM_CORES      7           /* CPU0..5 and CPUcs (core 6) */
#define TC4X_CORE_RAM_SIZE  (2 * MiB)       /* DSPR + PSPR (at +1 MiB) */
#define TC4X_LMU_SIZE       (64 * MiB)


Tc4xPorts *tc4x_soc_ports(Tc4xSoc *soc);
Tc4xTimebase *tc4x_soc_timebase(Tc4xSoc *soc);

Tc4xTmadc *tc4x_soc_tmadc(Tc4xSoc *soc);
/* I2C controller @n (below TC4X_I2C_COUNT) */
Tc4xI2c *tc4x_soc_i2c(Tc4xSoc *soc, unsigned n);
/* QSPI module @n (below TC4X_QSPI_COUNT) */
Tc4xQspi *tc4x_soc_qspi(Tc4xSoc *soc, unsigned n);

/* Add register write semantics and kernel resets, replacing earlier ones */
void tc4x_soc_add_semantics(Tc4xSoc *soc, const Tc4xRegSemantics *sem,
                            size_t n_sem, const Tc4xKernelReset *kr,
                            size_t n_kr);

Tc4xFlashState *tc4x_soc_flash(Tc4xSoc *soc);

/*
 * After the reset: core 0 starts at the address a board set, else at
 * @entry, or stays halted when a board held it
 */
void tc4x_soc_boot(Tc4xSoc *soc, uint32_t entry);

#endif
