/*
 * tof_scan.h
 *
 *  Created on: 7 oct. 2026
 *      Author: geoff
 */

#ifndef SOFTWARE_MIDDLEWARE_TOF_SCAN_TOF_SCAN_H_
#define SOFTWARE_MIDDLEWARE_TOF_SCAN_TOF_SCAN_H_

#include <stdint.h>
#include <math.h>
#include "tof.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	float   angle_deg;   // angle since the scan started (0 .. sweep), sensor axis
	int16_t dist_mm;     // measured distance, -1 = invalid/timeout, >=TOF_NO_TARGET_MM = nothing seen
	uint32_t t_ms;       // HAL_GetTick() at the end of the measurement
} ScanPoint;

typedef struct {
	float angle_deg;     // bearing of the object's centre (relative to scan start)
	float dist_mm;       // distance to the closest part of the object
	float width_mm;      // approximate chord width (from angular extent at mean distance)
	float x_mm, y_mm;    // centre in robot frame: x = forward at angle 0, y = left (CCW positive)
	int   n_points;
} ScanObject;

typedef float (*HeadingFn)(void);

typedef enum {
	SCAN_STEP_RUNNING = 0,
	SCAN_STEP_DONE    = 1,
	SCAN_STEP_TIMEOUT = -1,
	SCAN_STEP_ERROR   = -2
} ScanStepStatus;

typedef struct {
	ScanPoint *pts;
	int        max_pts;
	int        n;
	float      sweep_deg;
	float      start_heading_deg;
	float      prev_heading_deg;
	float      sample_start_heading_deg;
	float      rel_angle_deg;
	uint32_t   t0_ms;
	uint32_t   timeout_ms;
	uint32_t   sample_t0_ms;
	uint8_t    measuring;
	uint8_t    consec_errors;
	uint8_t    active;
} ScanContext;

//
// Take up to maxPts samples until the robot has turned sweep_deg or timeout_ms elapsed.
// The caller is responsible for turning the robot. Returns the number of points stored.
// The heading is read before and after each measurement and averaged, which removes
// most of the smear caused by the ~20-33 ms measurement time.
//
int scanRun(ScanPoint *pts, int maxPts, float sweep_deg, HeadingFn heading, uint32_t timeout_ms);

//
// Non-blocking scan API (safe for superloop and RTOS tasks):
//   1. Call scanStart() with a ScanContext and caller-owned point buffer.
//   2. Repeatedly call scanStep() with current IMU heading and tick (ms) until != SCAN_STEP_RUNNING.
//
void           scanStart(ScanContext *ctx, ScanPoint *pts, int maxPts, float sweep_deg,
                         float initial_heading_deg, uint32_t timeout_ms, uint32_t now_ms);
ScanStepStatus scanStep(ScanContext *ctx, float current_heading_deg, uint32_t now_ms);

//
// Split a scan into objects.
//   max_range_mm : ignore everything farther than this (walls, far field)
//   jump_mm      : a change larger than this between neighbouring samples starts a new object
//   min_pts      : discard segments with fewer samples (noise)
// Returns the number of objects written to out (max maxObj).
//
int scanFindObjects(const ScanPoint *pts, int n, ScanObject *out, int maxObj,
		int max_range_mm, int jump_mm, int min_pts);

//
// Find the clearest relative bearing (deg from scan start) for exploration.
// Prefers the centre of the longest contiguous clear corridor (>= clear_dist_mm),
// falling back to the angle with the largest local minimum distance.
// Returns 1 if a valid angle was found, 0 if no valid points exist.
//
int scanFindOpenAngle(const ScanPoint *pts, int n, int clear_dist_mm,
                      float *out_angle_deg, int *out_dist_mm);

#ifdef __cplusplus
}
#endif

#endif /* SOFTWARE_MIDDLEWARE_TOF_SCAN_TOF_SCAN_H_ */
