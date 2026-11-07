/*
 * The tc4x SoC (TYPE_TC4X_SOC) and its methods for machine code: the code
 * that adds what sits around the SoC on one board.
 *
 * The functions run in the main loop with the BQL held.
 *
 * Copyright (c) 2026 MicroVision, Inc.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TRICORE_TC4X_H
#define HW_TRICORE_TC4X_H

#include "qom/object.h"
#include "exec/hwaddr.h"
#include "system/memory.h"

#define TYPE_TC4X_SOC "tc4x-soc"
OBJECT_DECLARE_SIMPLE_TYPE(Tc4xSoc, TC4X_SOC)

/*
 * GETH0 (TYPE_TC4X_GETH): machine init sets its PHY and port backend links
 * before the SoC realizes
 */
DeviceState *tc4x_soc_geth(Tc4xSoc *soc);

/*
 * The SoC's RAMs: TC4X_SOC_RAM_CORE(c) is the scratch-pad RAM of core c
 * (its DSPR, then its PSPR from TC4X_SOC_RAM_PSPR_OFFSET), TC4X_SOC_RAM_LMU
 * the LMU RAM
 */
#define TC4X_SOC_RAM_CORES          7
#define TC4X_SOC_RAM_CORE(c)        (c)
#define TC4X_SOC_RAM_LMU            TC4X_SOC_RAM_CORES
#define TC4X_SOC_RAM_COUNT          (TC4X_SOC_RAM_CORES + 1)
#define TC4X_SOC_RAM_PSPR_OFFSET    (1 * MiB)

/*
 * RAM @ram (TC4X_SOC_RAM_*) of the realized SoC; *@base gets its address
 * in system memory
 */
MemoryRegion *tc4x_soc_ram(Tc4xSoc *soc, unsigned ram, hwaddr *base);

/*
 * From the machine's reset hook: core 0 starts at @pc instead of the
 * image's entry point, or stays halted (as before a debugger releases it
 * through BOOTCON), for this reset only
 */
void tc4x_soc_set_boot_pc(Tc4xSoc *soc, uint32_t pc);
void tc4x_soc_hold_boot(Tc4xSoc *soc);

/*
 * Start @core, still halted since the reset, at @pc: CPUcs (core 6), or
 * core 0 held by tc4x_soc_hold_boot
 */
void tc4x_soc_start_core(Tc4xSoc *soc, int core, uint32_t pc);

/* Start core 0, held by tc4x_soc_hold_boot, at this reset's start address */
void tc4x_soc_release_boot(Tc4xSoc *soc);

#endif
