/*
 * dsp.h - 2048-point FFT harmonic feature extraction, deterministic NILM
 *         physics-informed classifier, and transient tracker state machine.
 *
 * Portability Note:
 *   Pure C interface abstracted behind fft_port_init() / fft_port_rfft() so
 *   both the target CMSIS-DSP implementation (fft_port.c) and host-side tests
 *   (fft_host.c / fft_cmsis_host.c) share identical classification logic.
 */
#ifndef DSP_H_
#define DSP_H_

#include <stdint.h>
#include <stdbool.h>
#include "app.h"

/* ============================================================================
 * Platform Real-FFT Backend Abstraction
 * ============================================================================
 * Computes an in-place/out-of-place FFT_N (2048) real FFT.
 * `in` may be overwritten. `out` follows CMSIS packed RFFT format:
 *   out[0] = Re X[0] (DC), out[1] = Re X[N/2] (Nyquist),
 *   out[2k] = Re X[k], out[2k+1] = Im X[k] for k = 1 .. N/2 - 1.
 */
void fft_port_init(void);
void fft_port_rfft(float *in, float *out);

/* Precompute symmetric Hann window lookup table and initialize FFT backend. */
void dsp_init(void);

/* Extract fundamental, h3/h5/h7, THD, phi1, Q1, crest, and form factors
 * from FFT_N simultaneous raw ADC sample arrays `v` and `i`. */
bool dsp_features(const uint16_t *v, const uint16_t *i, const struct app_cfg *c,
		  struct features *f);

/* Pure deterministic NILM rule mapping dimensionless features -> load_class. */
enum load_class dsp_classify(const struct app_cfg *c, float irms, float pf,
			     const struct features *f, float inrush);

/* ============================================================================
 * Transient Tracker & Bhattacharya 3-Cycle Temporal Confidence Filter
 * ============================================================================
 * Isolates startup inrush transients (TR_SETTLING) from steady-state operation
 * (TR_STEADY) and debounces classification updates across `debounce` cycles
 * to reject mechanical switch-arcing EMI glitches.
 */
enum tr_state {
	TR_SETTLING = 0, /* Power step detected; awaiting steady Irms         */
	TR_STEADY        /* Current stabilized; periodic FFT & classification */
};

struct tracker {
	enum tr_state state;           /* Current SETTLING vs. STEADY state     */
	bool          have_prev;       /* True after first valid cycle seen     */
	float         prev_irms;       /* Previous cycle RMS current (A)        */
	float         prev_p;          /* Previous cycle active power (W)       */
	float         steady_irms;     /* Baseline Irms captured on STEADY entry*/
	uint32_t      steady_cnt;      /* Consecutive cycles within eps band    */
	uint32_t      since_fft;       /* Steady cycles since last FFT trigger  */
	uint32_t      none_cnt;        /* Consecutive cycles below t_min_irms   */
	float         peak_since_event;/* Highest Ipeak observed during startup */
	float         inrush;          /* Ratio: peak_since_event / steady Ipeak*/
	enum load_class cand;          /* Candidate class pending debounce      */
	uint32_t      cand_cnt;        /* Consecutive identical candidate hits  */
	enum load_class accepted;      /* Debounced public appliance class      */
};

/* Flags emitted to dsp_task.c per cycle or per FFT update. */
struct tracker_out {
	bool need_fft;       /* Trigger 2048-pt FFT on latest ring window now */
	bool event;          /* Load turn-on / turn-off step event detected   */
	bool class_changed;  /* Debounced tracker->accepted class changed     */
};

/* Initialize tracker into TR_SETTLING with LOAD_UNKNOWN. */
void tracker_init(struct tracker *t);

/* Advance state machine on each new per-cycle measurement packet. */
void tracker_on_cycle(struct tracker *t, const struct app_cfg *c,
		      const struct cycle_metrics *m, struct tracker_out *out);

/* Classify steady-state features and apply temporal confidence debouncing. */
void tracker_on_features(struct tracker *t, const struct app_cfg *c,
			 const struct cycle_metrics *m, const struct features *f,
			 struct tracker_out *out);

#endif /* DSP_H_ */
