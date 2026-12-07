/*
 * cycle.h - Mains-cycle zero-crossing detector and discrete cycle-power math.
 *
 * Portability Note:
 *   Implemented in pure standard C with zero Zephyr or STM32 HAL dependencies
 *   so every line of RMS, active/reactive power, and PF arithmetic can be
 *   unit-tested natively on a host PC (`grid_monitor/tests/host`).
 *
 * Timing Assumptions (@ nominal 10,240 Hz sampling):
 *   - 50 Hz cycle = 204.8 samples; valid period window [150..260] covers
 *     grid frequency swings from ~39.4 Hz to ~68.3 Hz while rejecting noise.
 *   - Hysteresis (10 ADC counts) prevents zero-crossing bounce near 2048.
 */
#ifndef CYCLE_H_
#define CYCLE_H_

#include <stdint.h>
#include <stdbool.h>
#include "app.h"

/* Zero-crossing detector timing & hysteresis parameters (@ 10,240 Hz): */
#define CYC_WARM_SAMPLES   2048   /* Initial ~10-cycle DC bias averaging window*/
#define CYC_HYST           10     /* Counts below ofs_v needed to arm trigger  */
#define CYC_NOSIG_SAMPLES  600    /* ~58.6 ms without crossing = mains lost    */
#define CYC_N_MIN          150    /* Min samples/cycle (~68.3 Hz upper bound)  */
#define CYC_N_MAX          260    /* Max samples/cycle (~39.4 Hz lower bound)  */

/* Running 64-bit integer accumulators collected over one complete mains cycle.
 * Using 64-bit sums guarantees zero overflow across 260 12-bit samples
 * (max sum of squares <= 260 * 4095^2 = 4.36e9, which fits easily in int64_t). */
struct cycle_raw {
	uint32_t n;               /* Sample count in current cycle             */
	int64_t  sv, si;          /* Sum of raw V and I ADC counts             */
	int64_t  svv, sii, svi;   /* Sums of V^2, I^2, and V*I cross-products  */
	int32_t  imax, imin;      /* Raw min/max current counts for Ipeak      */
};

/* Stateful cycle detector maintained by Priority-0 protect_thread. */
struct cycle_det {
	bool     warm_done;       /* True once initial 2048-sample bias settled*/
	uint32_t warm_n;          /* Warmup sample counter                     */
	int64_t  warm_sv, warm_si;/* Warmup V and I count sums                 */
	float    ofs_v, ofs_i;    /* Exponentially smoothed DC midpoints       */
	bool     armed, in_cycle; /* Hysteresis arming & active-cycle flags    */
	uint32_t since_cross;     /* Samples elapsed since last rising crossing*/
	struct cycle_raw cur;     /* Accumulators for the in-progress cycle    */
};

/* Event emitted by cycle_push() for each processed (v, i) sample pair. */
enum cyc_ev {
	CYC_NONE = 0,             /* Mid-cycle or still in boot warmup         */
	CYC_DONE,                 /* Valid full cycle completed; `out` filled  */
	CYC_NOSIG                 /* > CYC_NOSIG_SAMPLES with no crossing      */
};

/* Reset cycle detector state and initialize bias midpoints to 2048 counts. */
void cycle_init(struct cycle_det *d);

/* Feed one simultaneous (voltage, current) raw 12-bit ADC sample pair.
 * Populates `out` and returns CYC_DONE when a complete cycle closes. */
enum cyc_ev cycle_push(struct cycle_det *d, uint16_t v, uint16_t i,
		       struct cycle_raw *out);

/* Convert raw cycle sums into calibrated Vrms, Irms, P, S, Q, PF, and f. */
void cycle_finish(const struct cycle_raw *r, const struct app_cfg *c,
		  float fs, struct cycle_metrics *m);

#endif /* CYCLE_H_ */
