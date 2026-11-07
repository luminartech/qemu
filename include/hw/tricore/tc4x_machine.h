/*
 * The tc4x machines: the tc4x SoC and the board around it.  Each board is
 * a machine type derived from TYPE_TC4X_MACHINE whose class describes the
 * board: what the SoC applies itself (console, straps, register
 * semantics) and the hooks that add the board's devices.  Board code kept
 * outside the tree is built in from hw/tricore/boards/ (see the README
 * there).
 *
 * Copyright (c) 2026 MicroVision, Inc.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TRICORE_TC4X_MACHINE_H
#define HW_TRICORE_TC4X_MACHINE_H

#include "hw/core/boards.h"
#include "hw/tricore/tc4x.h"
#include "hw/tricore/tc4x_sfr_store.h"
#include "hw/tricore/tc4x_sim_bridge.h"

#define TYPE_TC4X_MACHINE "tc4x-common-machine"
OBJECT_DECLARE_TYPE(Tc4xMachineState, Tc4xMachineClass, TC4X_MACHINE)

/* A GPIO input the board holds at a fixed level (strap, pull-up) */
typedef struct Tc4xMachineStrap {
    uint8_t port;
    uint8_t pin;
    uint8_t level;
} Tc4xMachineStrap;

struct Tc4xMachineClass {
    MachineClass parent_class;

    unsigned console;           /* ASCLIN instance on serial0 */
    const Tc4xMachineStrap *straps;
    unsigned n_straps;
    /* added to (and replacing entries of) the SoC's own tables */
    const Tc4xRegSemantics *reg_semantics;
    size_t n_reg_semantics;
    const Tc4xKernelReset *kernel_resets;
    size_t n_kernel_resets;
    /*
     * Before the SoC realizes: creates the board devices that SoC devices
     * link to and sets those links (tc4x_soc_geth())
     */
    void (*wire)(Tc4xMachineState *m);
    /* Adds the board's other devices, before the sfr-script runs */
    void (*init)(Tc4xMachineState *m);
    /*
     * At every machine reset, once the devices reset and before core 0
     * starts: may choose where and whether it starts
     */
    void (*reset)(Tc4xMachineState *m);
};

struct Tc4xMachineState {
    MachineState parent_obj;

    Tc4xSoc *soc;
    Tc4xSimBridge *sim_bridge;
    uint32_t entry;         /* entry point of the first image */
    char *sfr_script;
    char *sim_chardev;
    char *shm_dir;
    char *flash_dir;
    bool imprecise_io;
    bool deterministic;
    uint32_t time_scale;
};

#endif
