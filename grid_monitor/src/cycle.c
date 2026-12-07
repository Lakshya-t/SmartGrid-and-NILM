/*
 * cycle.c - Mains-cycle rising zero-crossing detector and O(1) discrete
 *           True RMS, Active/Apparent/Reactive power, and PF integrator.
 *
 * Algorithmic Overview:
 *   1. Boot Warmup (`CYC_WARM_SAMPLES = 2048` ~ 200 ms):
 *      Computes the initial hardware DC bias midpoints (`ofs_v`, `ofs_i`)
 *      centered near 1.65 V (~2048 counts) before detecting zero crossings.
 *   2. Rising Zero-Crossing with Hysteresis (`CYC_HYST = 10` counts):
 *      Requires voltage `(v - ofs_v)` to dip <= -10 counts to arm, then
 *      triggers a cycle boundary when it crosses >= 0. This prevents noise
 *      chatter near zero from producing false short cycles.
 *   3. Adaptive DC Midpoint Cancellation:
 *      On each valid completed cycle (150 <= n <= 260 samples), updates
 *      ofs_v and ofs_i via an exponential single-pole smoother (alpha = 0.25)
 *      with zero phase lag.
 *   4. Discrete Cycle Math (`cycle_finish`):
 *      Uses exact variance & covariance identities on 64-bit integer sums
 *      (eliminating a second pass over samples) evaluated in double precision:
 *        Var(X)   = E[X^2] - E[X]^2
 *        Cov(V,I) = E[V*I] - E[V]*E[I]
 *        P = kv * ki * Cov(V, I),  S = Vrms * Irms,  Q = sqrt(S^2 - P^2).
 */
#include <math.h>
#include <string.h>
#include "cycle.h"

/*
 * reset_cur - Zero raw cycle accumulators and prime min/max current sentinels
 *             before beginning integration of the next mains period.
 */
static void reset_cur(struct cycle_det *d)
{
	/* Zero sample count and all 64-bit integer running sums. */
	memset(&d->cur, 0, sizeof(d->cur));

	/* Initialize extrema to sentinel values so the first sample overwrites both. */
	d->cur.imax = -1;
	d->cur.imin = 0x7fffffff;
}

/*
 * cycle_init - Initialize a cycle_det instance into its boot warmup state
 *              with nominal 12-bit mid-rail DC offsets (2048 counts = 1.65 V).
 */
void cycle_init(struct cycle_det *d)
{
	/* Clear all state flags, warmup counters, and cycle accumulators. */
	memset(d, 0, sizeof(*d));

	/* Seed midpoints at nominal 12-bit half-scale (1.65 V / 3.3 V * 4096). */
	d->ofs_v = 2048.0f;
	d->ofs_i = 2048.0f;
	reset_cur(d);
}

/*
 * accumulate - Update running O(1) statistical moments for one sample pair.
 *              64-bit integers prevent overflow across up to 260 12-bit samples.
 */
static void accumulate(struct cycle_raw *c, uint16_t v, uint16_t i)
{
	/* Increment sample count and linear sums S_v, S_i. */
	c->n++;
	c->sv += v;
	c->si += i;

	/* Cast to int64_t before squaring/multiplying to avoid 32-bit overflow. */
	c->svv += (int64_t)v * v;
	c->sii += (int64_t)i * i;
	c->svi += (int64_t)v * i;

	/* Track raw min and max current ADC counts for cycle Ipeak computation. */
	if ((int32_t)i > c->imax) {
		c->imax = i;
	}
	if ((int32_t)i < c->imin) {
		c->imin = i;
	}
}

/*
 * cycle_push - Stream one simultaneous (v, i) ADC pair into the cycle state
 *              machine. Emits CYC_DONE with filled `out` at each valid rising
 *              zero crossing, or CYC_NOSIG if voltage vanishes > 58.6 ms.
 */
enum cyc_ev cycle_push(struct cycle_det *d, uint16_t v, uint16_t i,
		       struct cycle_raw *out)
{
	enum cyc_ev ev = CYC_NONE;

	/* ---- Phase 1: Boot Bias Warmup (~10 mains cycles = 2048 samples) ---- */
	/* Average raw ADC counts so zero-crossing detection starts centered even
	 * if resistor tolerances shift the 1.65 V divider slightly off 2048. */
	if (!d->warm_done) {
		d->warm_sv += v;
		d->warm_si += i;
		if (++d->warm_n >= CYC_WARM_SAMPLES) {
			/* Compute initial floating-point DC offsets and exit warmup. */
			d->ofs_v = (float)d->warm_sv / (float)d->warm_n;
			d->ofs_i = (float)d->warm_si / (float)d->warm_n;
			d->warm_done = true;
		}
		return CYC_NONE;
	}

	/* ---- Phase 2: Hysteresis Rising Zero-Crossing Detection ---- */
	/* Compute signed AC voltage excursion relative to tracked DC midpoint. */
	float x = (float)v - d->ofs_v;

	d->since_cross++;

	if (x <= -(float)CYC_HYST) {
		/* Voltage went sufficiently negative: arm for next rising crossing. */
		d->armed = true;
	} else if (d->armed && x >= 0.0f) {
		/* Rising zero crossing detected: this sample begins a new cycle. */
		d->armed = false;

		/* Accept cycle only if sample count lies inside valid [39..68 Hz] window.
		 * The very first partial interval (`!d->in_cycle`) is discarded cleanly. */
		if (d->in_cycle && d->cur.n >= CYC_N_MIN && d->cur.n <= CYC_N_MAX) {
			*out = d->cur;
			ev = CYC_DONE;

			/* Over one complete AC period, the arithmetic mean equals the true
			 * DC offset; apply single-pole smoothing (alpha = 0.25, zero lag). */
			float mv = (float)((double)d->cur.sv / d->cur.n);
			float mi = (float)((double)d->cur.si / d->cur.n);

			d->ofs_v += 0.25f * (mv - d->ofs_v);
			d->ofs_i += 0.25f * (mi - d->ofs_i);
		}
		/* Reset sample counter & accumulators to start tracking the new cycle. */
		d->since_cross = 1;
		reset_cur(d);
		d->in_cycle = true;
	} else if (d->since_cross > CYC_NOSIG_SAMPLES) {
		/* No rising zero crossing within ~58.6 ms -> mains signal absent. */
		d->since_cross = 0;
		d->armed = false;
		d->in_cycle = false;
		reset_cur(d);
		ev = CYC_NOSIG;
	}

	/* Accumulate sample into current cycle once first crossing has started. */
	if (d->in_cycle) {
		accumulate(&d->cur, v, i);
	}
	return ev;
}

/*
 * cycle_finish - Convert raw 64-bit cycle sums into calibrated physical units.
 *                Computes Vrms, Irms, P, S, Q, signed PF, Ipeak, and freq_hz.
 */
void cycle_finish(const struct cycle_raw *r, const struct app_cfg *c,
		  float fs, struct cycle_metrics *m)
{
	/* Compute cycle means and centered second moments in double precision
	 * to prevent catastrophic cancellation in (E[X^2] - E[X]^2). */
	double n  = (double)r->n;
	double mv = (double)r->sv / n;
	double mi = (double)r->si / n;
	double vv = (double)r->svv / n - mv * mv;
	double ii = (double)r->sii / n - mi * mi;
	double vi = (double)r->svi / n - mv * mi;

	/* Clamp tiny negative rounding residuals from near-zero signals. */
	if (vv < 0.0) {
		vv = 0.0;
	}
	if (ii < 0.0) {
		ii = 0.0;
	}

	/* Scale raw ADC counts into physical Volts, Amps, Watts, VA, and var. */
	double kv = c->k_v;
	double ki = cfg_ki(c);
	double vrms = sqrt(vv) * kv;
	double irms = sqrt(ii) * ki;

	/* Apply polarity flip when user installed CT clamp backwards (invert_i). */
	double p = vi * kv * ki * (c->invert_i ? -1.0 : 1.0);
	double s = vrms * irms;

	/* Guard against 0/0 when socket is open or voltage is near zero. */
	double pf = (s > 1e-9) ? p / s : 0.0;
	double q2 = s * s - p * p;

	/* Peak current excursion = max(|imax - mi|, |mi - imin|) in ADC counts. */
	double dpk = (double)r->imax - mi;

	if (mi - (double)r->imin > dpk) {
		dpk = mi - (double)r->imin;
	}

	/* Clamp Power Factor to [-1.0, +1.0] against minor floating rounding. */
	if (pf > 1.0) {
		pf = 1.0;
	}
	if (pf < -1.0) {
		pf = -1.0;
	}

	/* Populate published cycle_metrics packet (consumed by zbus & shell). */
	m->valid     = true;
	m->n         = (uint16_t)r->n;
	m->freq_hz   = fs / (float)r->n;
	m->vrms      = (float)vrms;
	m->irms      = (float)irms;
	m->p         = (float)p;
	m->s         = (float)s;
	m->q         = (float)sqrt(q2 > 0.0 ? q2 : 0.0);
	m->pf        = (float)pf;
	m->ipeak     = (float)(dpk * ki);
	m->v_cnt_rms = (float)sqrt(vv);
	m->i_cnt_rms = (float)sqrt(ii);
	m->ofs_v     = (float)mv;
	m->ofs_i     = (float)mi;
}
