/*
 * loadcell_cal.h - load cell calibration and seed constants.
 *
 * Replace the values marked MATLAB with the lines printed by
 * lc_calibrate.m and lc_seed_mass.m. Until then they are estimates for a
 * TAL221 500 g cell (0.7 mV/V), INA125 gain 404 (R601 150 R).
 *
 * grams = (volts - LOADCELL_CAL_ZERO_V) * LOADCELL_CAL_G_PER_V
 * The sign of G_PER_V takes care of which way the cell bends.
 * Calibrate with the same LOADCELL_FSR the firmware uses: the ADS1115
 * input resistance changes with the range and loads R602 (16k) slightly.
 */
#ifndef LOADCELL_CAL_H
#define LOADCELL_CAL_H

#include "ads1115.h"

/* Which INA125 wiring is on the board:
 *  0 = AS DRAWN (sheet 6): VREFOUT -> VREFBG (1.24 V excitation), IAREF -> GND.
 *      Output = 404 * bridge signal, starting from 0 V. 0.35 V per 500 g.
 *      - The output cannot go below ~0.15 V, so the empty hopper must load the
 *        cell enough to lift it above LOADCELL_V_MIN (about 0.6 x capacity for
 *        a 0.7 mV/V cell, less if the cell's own zero offset is positive).
 *        Load must make the output RISE (swap S+/S- if it falls).
 *      - The bridge outputs sit at ~0.62 V, below the INA125's 1 V minimum
 *        input level on a single supply. It may still work; lc_calibrate.m
 *        shows it (dead or bent calibration line = this).
 *  1 = MODIFIED: VREFOUT -> VREF2.5, IAREF -> VREFOUT. Zero load ~2.5 V,
 *      0.71 V per 500 g, either bending direction, no preload needed. */
#define LOADCELL_WIRING           0

#if LOADCELL_WIRING == 0
/* +-1.024 V: 31 uV steps = 0.044 g. Output up to ~0.6 V at 150 % load. */
#define LOADCELL_FSR              ADS1115_FSR_1V024
/* MATLAB: lc_calibrate.m */
#define LOADCELL_CAL_ZERO_V       0.000f    /* output at 0 g (extrapolated, V) */
#define LOADCELL_CAL_G_PER_V      1425.0f   /* g per volt: 500 g / (1.24 V * 0.7 mV/V * 404) */
#define LOADCELL_STABLE_SD_G      0.16f     /* still: sample sd over 0.5 s below this */
#define LOADCELL_STABLE_DRIFT_G   0.12f     /* still: half-window mean change below this */
/* Linear range: INA125 bottom rail ~0.15 V + margin. */
#define LOADCELL_V_MIN            0.20f
#define LOADCELL_V_MAX            1.00f
#else
#define LOADCELL_FSR              ADS1115_FSR_4V096
/* MATLAB: lc_calibrate.m */
#define LOADCELL_CAL_ZERO_V       2.500f
#define LOADCELL_CAL_G_PER_V      707.0f    /* 500 g / (2.5 V * 0.7 mV/V * 404) */
#define LOADCELL_STABLE_SD_G      0.08f
#define LOADCELL_STABLE_DRIFT_G   0.05f
#define LOADCELL_V_MIN            0.25f
#define LOADCELL_V_MAX            3.50f     /* ADS input <= VDD + 0.3 V at 3.3 V */
#endif

/* MATLAB: lc_seed_mass.m */
#define LOADCELL_SEED_MASS_G      0.35f     /* PLACEHOLDER: mean mass of one seed */

/* The firmware also caps the top of the range at 98 % of LOADCELL_FSR. */

#endif /* LOADCELL_CAL_H */
