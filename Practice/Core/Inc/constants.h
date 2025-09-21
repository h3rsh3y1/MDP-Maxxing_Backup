#pragma once
#include <stdint.h>

#define GRID_W         15      // cells in X (tweak to your arena)
#define GRID_H         20      // cells in Y
#define CELL_CM        10      // cell size in cm (matches MDP 10x10 cm obstacles)
                               // (change if your grid differs)
// Externs to use the globals already in main.c
extern float COUNTS_PER_CM;    // defaults to ~68.0 in your main.c; re-calibrate
extern volatile int8_t MOTOR_DIR_A, MOTOR_DIR_B;

// Simple integer 2D point
typedef struct { int8_t x, y; } Cell;

// Path container (no malloc)
#define MAX_PATH_CELLS (GRID_W*GRID_H)
typedef struct {
    Cell waypoints[MAX_PATH_CELLS];
    int  length;               // number of waypoints filled
} Path;

// Robot heading (grid-aligned)
typedef enum { FACE_N=0, FACE_E=1, FACE_S=2, FACE_W=3 } Heading;
