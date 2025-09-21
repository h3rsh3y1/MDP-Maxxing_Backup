#pragma once
#include "constants.h"
#include <stdint.h>

// Grid is 0 = free, 1 = blocked. Start/Goal inside bounds.
int astar_plan(const uint8_t *grid, int w, int h, Cell start, Cell goal, Path *out);

// Utility to emit S/R/L moves per cell step for your existing motion functions.
// Each forward step = CELL_CM centimeters, turns are 90°.
void execute_path(const Path *p, Heading start_heading);

// For quick tests from PuTTY: parse "<keyDirMag>" frames and call ProcessCommand()
void rpi_serial_poll_and_dispatch(void);
