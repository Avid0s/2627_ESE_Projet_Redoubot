/*
 * tof_scan.c
 *
 *  Created on: 7 oct. 2026
 *      Author: geoff
 */
#include "tof_scan.h"
#include <stddef.h>

#define DEG2RAD                0.01745329252f
#define SCAN_SAMPLE_TIMEOUT_MS 250u
#define SCAN_MAX_CONSEC_ERRORS 5u

// wrap an angle difference to (-180, 180]
static float wrap180(float a)
{
	while (a > 180.0f)  a -= 360.0f;
	while (a <= -180.0f) a += 360.0f;
	return a;
}

void scanStart(ScanContext *ctx, ScanPoint *pts, int maxPts, float sweep_deg,
               float initial_heading_deg, uint32_t timeout_ms, uint32_t now_ms)
{
	if (ctx == NULL) {
		return;
	}
	ctx->pts                      = pts;
	ctx->max_pts                  = maxPts;
	ctx->n                        = 0;
	ctx->sweep_deg                = sweep_deg;
	ctx->start_heading_deg        = initial_heading_deg;
	ctx->prev_heading_deg         = initial_heading_deg;
	ctx->sample_start_heading_deg = initial_heading_deg;
	ctx->rel_angle_deg            = 0.0f;
	ctx->t0_ms                    = now_ms;
	ctx->timeout_ms               = timeout_ms;
	ctx->sample_t0_ms             = now_ms;
	ctx->measuring                = 0u;
	ctx->consec_errors            = 0u;
	ctx->active                   = (pts != NULL && maxPts > 0) ? 1u : 0u;
}

ScanStepStatus scanStep(ScanContext *ctx, float current_heading_deg, uint32_t now_ms)
{
	if (ctx == NULL || !ctx->active || ctx->pts == NULL || ctx->max_pts <= 0) {
		return SCAN_STEP_ERROR;
	}

	if ((now_ms - ctx->t0_ms) >= ctx->timeout_ms) {
		ctx->active = 0u;
		return SCAN_STEP_TIMEOUT;
	}

	if (!ctx->measuring) {
		ctx->sample_start_heading_deg = current_heading_deg;
		ctx->sample_t0_ms             = now_ms;
		if (!tofStartMeasurement()) {
			ctx->consec_errors++;
			if (ctx->consec_errors >= SCAN_MAX_CONSEC_ERRORS) {
				ctx->active = 0u;
				return SCAN_STEP_ERROR;
			}
			return SCAN_STEP_RUNNING;
		}
		ctx->measuring = 1u;
		return SCAN_STEP_RUNNING;
	}

	int d = -1;
	int st = tofTryReadDistance(&d);
	if (st == 0) {
		if ((now_ms - ctx->sample_t0_ms) >= SCAN_SAMPLE_TIMEOUT_MS) {
			/* Per-sample timeout: restart next measurement */
			ctx->measuring = 0u;
			ctx->consec_errors++;
			if (ctx->consec_errors >= SCAN_MAX_CONSEC_ERRORS) {
				ctx->active = 0u;
				return SCAN_STEP_ERROR;
			}
		}
		return SCAN_STEP_RUNNING;
	}

	ctx->measuring = 0u;
	if (st < 0) {
		ctx->consec_errors++;
		if (ctx->consec_errors >= SCAN_MAX_CONSEC_ERRORS) {
			ctx->active = 0u;
			return SCAN_STEP_ERROR;
		}
		return SCAN_STEP_RUNNING;
	}

	ctx->consec_errors = 0u;

	float ha   = ctx->sample_start_heading_deg;
	float hb   = current_heading_deg;
	float hmid = ha + wrap180(hb - ha) * 0.5f;
	ctx->rel_angle_deg += wrap180(hmid - ctx->prev_heading_deg);
	ctx->prev_heading_deg = hmid;

	if (fabsf(ctx->rel_angle_deg) >= ctx->sweep_deg) {
		ctx->active = 0u;
		return SCAN_STEP_DONE;
	}

	ctx->pts[ctx->n].angle_deg = ctx->rel_angle_deg;
	ctx->pts[ctx->n].dist_mm   = (int16_t)(d > 32000 ? 32000 : d);
	ctx->pts[ctx->n].t_ms      = now_ms;
	ctx->n++;

	if (ctx->n >= ctx->max_pts) {
		ctx->active = 0u;
		return SCAN_STEP_DONE;
	}

	/* Immediately trigger next ranging cycle to minimize dead time */
	ctx->sample_start_heading_deg = current_heading_deg;
	ctx->sample_t0_ms             = now_ms;
	if (tofStartMeasurement()) {
		ctx->measuring = 1u;
	}

	return SCAN_STEP_RUNNING;
}

int scanRun(ScanPoint *pts, int maxPts, float sweep_deg, HeadingFn heading, uint32_t timeout_ms)
{
	int n = 0;
	uint32_t t0 = HAL_GetTick();
	float prev = heading();
	float rel = 0.0f;                 // unwrapped angle since start

	while (n < maxPts && (HAL_GetTick() - t0) < timeout_ms) {
		float ha = heading();
		int d = tofReadDistance();
		float hb = heading();

		float hmid = ha + wrap180(hb - ha) * 0.5f;      // heading in the middle of the measurement
		rel += wrap180(hmid - prev);
		prev = hmid;

		if (fabsf(rel) > sweep_deg) break;
		pts[n].angle_deg = rel;
		pts[n].dist_mm   = (int16_t)(d > 32000 ? 32000 : d);
		pts[n].t_ms      = HAL_GetTick();
		n++;
	}
	return n;
}

static int valid(const ScanPoint *p, int max_range_mm)
{
	return p->dist_mm > 0 && p->dist_mm < TOF_NO_TARGET_MM && p->dist_mm <= max_range_mm;
}

static int finish_range(const ScanPoint *pts, int a, int b, ScanObject *o)
{
	// segment = samples a..b inclusive
	float sumA = 0.0f, sumD = 0.0f, minD = 1e9f;
	int cnt = b - a + 1;
	for (int i = a; i <= b; i++) {
		sumA += pts[i].angle_deg;
		sumD += pts[i].dist_mm;
		if (pts[i].dist_mm < minD) minD = pts[i].dist_mm;
	}
	float meanA = sumA / cnt, meanD = sumD / cnt;
	float extent = fabsf(pts[b].angle_deg - pts[a].angle_deg);
	if (extent > 170.0f) extent = 170.0f;
	o->angle_deg = meanA;
	o->dist_mm   = minD;
	o->width_mm  = 2.0f * meanD * tanf(0.5f * extent * DEG2RAD);
	o->x_mm      = meanD * cosf(meanA * DEG2RAD);
	o->y_mm      = meanD * sinf(meanA * DEG2RAD);
	o->n_points  = cnt;
	return 1;
}

static int finish_seam(const ScanPoint *pts, int n, int last_start, int first_end,
                       float tail_shift_deg, ScanObject *o)
{
	/* Merged segment across 0/360 seam: tail [last_start..n-1] (shifted near 0) + head [0..first_end] */
	float sumA = 0.0f, sumD = 0.0f, minD = 1e9f;
	int cnt = (n - last_start) + (first_end + 1);

	for (int i = last_start; i < n; i++) {
		sumA += pts[i].angle_deg + tail_shift_deg;
		sumD += pts[i].dist_mm;
		if (pts[i].dist_mm < minD) minD = pts[i].dist_mm;
	}
	for (int i = 0; i <= first_end; i++) {
		sumA += pts[i].angle_deg;
		sumD += pts[i].dist_mm;
		if (pts[i].dist_mm < minD) minD = pts[i].dist_mm;
	}

	float meanA  = wrap180(sumA / cnt);
	float meanD  = sumD / cnt;
	float a0     = pts[last_start].angle_deg + tail_shift_deg;
	float a1     = pts[first_end].angle_deg;
	float extent = fabsf(a1 - a0);
	if (extent > 170.0f) extent = 170.0f;

	o->angle_deg = meanA;
	o->dist_mm   = minD;
	o->width_mm  = 2.0f * meanD * tanf(0.5f * extent * DEG2RAD);
	o->x_mm      = meanD * cosf(meanA * DEG2RAD);
	o->y_mm      = meanD * sinf(meanA * DEG2RAD);
	o->n_points  = cnt;
	return 1;
}

int scanFindObjects(const ScanPoint *pts, int n, ScanObject *out, int maxObj,
		int max_range_mm, int jump_mm, int min_pts)
{
	if (pts == NULL || n <= 0 || out == NULL || maxObj <= 0) {
		return 0;
	}

	int k = 0;
	int i_begin = 0;
	int i_end = n;

	/* On full ~360-degree sweeps, merge an object straddling the 0/360 seam */
	float total_span = pts[n - 1].angle_deg - pts[0].angle_deg;
	int is_full_circle = (n >= 4) && (fabsf(total_span) >= 330.0f);
	if (is_full_circle && valid(&pts[0], max_range_mm) && valid(&pts[n - 1], max_range_mm)) {
		int dd_seam = pts[0].dist_mm - pts[n - 1].dist_mm;
		if (dd_seam < 0) dd_seam = -dd_seam;

		if (dd_seam <= jump_mm) {
			int first_end = 0;
			while ((first_end + 1) < n && valid(&pts[first_end + 1], max_range_mm)) {
				int dd = pts[first_end + 1].dist_mm - pts[first_end].dist_mm;
				if (dd < 0) dd = -dd;
				if (dd > jump_mm) break;
				first_end++;
			}

			/* Only merge across seam if the scan is not one single unbroken ring */
			if (first_end < (n - 1)) {
				int last_start = n - 1;
				while (last_start > (first_end + 1) && valid(&pts[last_start - 1], max_range_mm)) {
					int dd = pts[last_start].dist_mm - pts[last_start - 1].dist_mm;
					if (dd < 0) dd = -dd;
					if (dd > jump_mm) break;
					last_start--;
				}

				int seam_cnt = (n - last_start) + (first_end + 1);
				if (seam_cnt >= min_pts && k < maxObj) {
					float tail_shift = (total_span >= 0.0f) ? -360.0f : 360.0f;
					k += finish_seam(pts, n, last_start, first_end, tail_shift, &out[k]);
				}
				i_begin = first_end + 1;
				i_end   = last_start;
			}
		}
	}

	int start = -1;
	for (int i = i_begin; i <= i_end && k < maxObj; i++) {
		int ok = (i < i_end) && valid(&pts[i], max_range_mm);
		int brk = 0;
		if (ok && start >= 0) {
			int dd = pts[i].dist_mm - pts[i - 1].dist_mm;
			if (dd < 0) dd = -dd;
			brk = (dd > jump_mm);
		}
		if (start >= 0 && (!ok || brk)) {
			if (i - start >= min_pts) k += finish_range(pts, start, i - 1, &out[k]);
			start = -1;
		}
		if (ok && start < 0) start = i;
	}
	return k;
}

int scanFindOpenAngle(const ScanPoint *pts, int n, int clear_dist_mm,
                      float *out_angle_deg, int *out_dist_mm)
{
	if (pts == NULL || n <= 0 || out_angle_deg == NULL) {
		return 0;
	}

	/* Pass 1: find the longest contiguous run of clear points (>= clear_dist_mm).
	 * For full ~360-degree sweeps, wrap across the seam so corridors spanning 0/360 deg stay intact. */
	int is_full_circle = (n >= 4) && (fabsf(pts[n - 1].angle_deg - pts[0].angle_deg) >= 330.0f);
	int limit          = is_full_circle ? (2 * n) : n;
	int best_start     = -1;
	int best_len       = 0;
	int cur_start      = -1;

	for (int i = 0; i <= limit; i++) {
		int idx      = (i < limit) ? (i % n) : 0;
		int is_clear = (i < limit) && (pts[idx].dist_mm > 0) && (pts[idx].dist_mm >= clear_dist_mm);
		if (is_clear) {
			if (cur_start < 0 && i < n) {
				cur_start = i;
			}
		} else if (cur_start >= 0) {
			int len = i - cur_start;
			if (len > n) {
				len = n;
			}
			if (len > best_len) {
				best_len   = len;
				best_start = cur_start;
			}
			cur_start = -1;
		}
	}

	if (best_len >= 2 && best_start >= 0) {
		if (is_full_circle && best_len == n) {
			/* Every direction is clear: prefer straight ahead instead of turning 180 deg */
			*out_angle_deg = 0.0f;
			if (out_dist_mm != NULL) {
				*out_dist_mm = pts[0].dist_mm;
			}
			return 1;
		}
		int mid = (best_start + (best_len / 2)) % n;
		*out_angle_deg = pts[mid].angle_deg;
		if (out_dist_mm != NULL) {
			*out_dist_mm = pts[mid].dist_mm;
		}
		return 1;
	}

	/* Pass 2: fallback — angle with largest 3-sample local minimum distance */
	int   best_idx  = -1;
	int   best_dist = -1;

	for (int i = 0; i < n; i++) {
		if (pts[i].dist_mm <= 0) {
			continue;
		}
		int d_min = pts[i].dist_mm;
		if (d_min > TOF_NO_TARGET_MM) {
			d_min = TOF_NO_TARGET_MM;
		}
		if (i > 0 && pts[i - 1].dist_mm > 0) {
			int d_prev = (pts[i - 1].dist_mm > TOF_NO_TARGET_MM) ? TOF_NO_TARGET_MM : pts[i - 1].dist_mm;
			if (d_prev < d_min) {
				d_min = d_prev;
			}
		}
		if ((i + 1) < n && pts[i + 1].dist_mm > 0) {
			int d_next = (pts[i + 1].dist_mm > TOF_NO_TARGET_MM) ? TOF_NO_TARGET_MM : pts[i + 1].dist_mm;
			if (d_next < d_min) {
				d_min = d_next;
			}
		}
		if (d_min > best_dist) {
			best_dist = d_min;
			best_idx  = i;
		}
	}

	if (best_idx < 0) {
		return 0;
	}

	*out_angle_deg = pts[best_idx].angle_deg;
	if (out_dist_mm != NULL) {
		*out_dist_mm = best_dist;
	}
	return 1;
}
