#pragma once
// The replacement front sensor is VL53L7CX. Install STM32duino VL53L7CX.
// Override with 5 for VL53L5CX or 0 for the original single-zone VL53L3CX.
#ifndef CARPRESENCE_TOF8_MODEL
#define CARPRESENCE_TOF8_MODEL 7
#endif
// Canonical output is top-left first, viewed looking out of the sensor. ST's example reverses
// each raw row for the Rx lens. Verify left/right and top/bottom with a hand before mapping.
// Checked on the truck (2026-11-23): a hand at the sensor's left showed in the left columns (column
// flip right), but the floor showed in the top rows, nearest at the top (rows were upside down).
#define TOF8_FLIP_COLUMNS 1
#define TOF8_FLIP_ROWS 1
#define TOF8_QUARTER_TURNS 0

#if CARPRESENCE_TOF8_MODEL == 7
#include <vl53l7cx_class.h>
using Tof8Sensor = VL53L7CX;
using Tof8Results = VL53L7CX_ResultsData;
#define TOF8_FN(name) vl53l7cx_##name
#define TOF8_TARGETS VL53L7CX_NB_TARGET_PER_ZONE
#define TOF8_FOV_CENTIDEG 6000
#elif CARPRESENCE_TOF8_MODEL == 5
#include <vl53l5cx_class.h>
using Tof8Sensor = VL53L5CX;
using Tof8Results = VL53L5CX_ResultsData;
#define TOF8_FN(name) vl53l5cx_##name
#define TOF8_TARGETS VL53L5CX_NB_TARGET_PER_ZONE
#define TOF8_FOV_CENTIDEG 4500
#elif CARPRESENCE_TOF8_MODEL != 0
#error "CARPRESENCE_TOF8_MODEL must be 0, 5 or 7"
#endif
