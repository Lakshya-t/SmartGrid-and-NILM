/*
 * dsp.c - 2048-point Hann-windowed FFT harmonic extractor, deterministic
 *         physics-informed NILM classifier, and transient tracker.
 *
 * Spectral & NILM Architecture:
 *   1. Window Geometry:
 *      At fs = 10,240 Hz and FFT_N = 2048, bin width df = 5.0 Hz/bin.
 *      50 Hz fundamental sits on bin 10, 150 Hz (h3) on bin 30, 250 Hz (h5)
 *      on bin 50, and 350 Hz (h7) on bin 70.
 *   2. Hann Window Scaling:
 *      A symmetric Hann window attenuates coherent tone amplitude by 0.5, and
 *      the one-sided real FFT splits energy evenly between +k and -k (0.5).
 *      Therefore peak tone amplitude = 4.0 * |X[k]| / FFT_N.
 *   3. Physics-Informed Classifier (`dsp_classify`):
 *      Uses dimensionless ratios (THD, h3, |PF|, startup inrush) grounded in
 *      Hart (1992) and IEC 61000-3-2, requiring zero dataset training.
 *   4. Transient Tracker & Bhattacharya (2026) Temporal Filter:
 *      Suppresses classification during startup transients (TR_SETTLING) and
 *      requires `debounce` consecutive identical steady classifications before
 *      updating `accepted`, eliminating mechanical switch-arcing EMI flicker.
 */
#include <math.h>
#include <string.h>
#include "dsp.h"

/* Fallback PI definition when C11 strict mode omits POSIX M_PI. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Static buffers keep 24 KB of FFT scratch arrays off thread stacks:
 *   - hann[2048]   : precomputed symmetric Hann window weights (8 KB)
 *   - wk_in[2048]  : reusable time-domain windowed input buffer (8 KB)
 *   - wk_out[2048] : reusable CMSIS packed RFFT output spectrum (8 KB) */
static float hann[FFT_N];
static float wk_in[FFT_N];
static float wk_out[FFT_N];

/*
 * dsp_init - Precompute the 2048-point Hann window lookup table and initialize
 *            the platform real-FFT backend (CMSIS-DSP on STM32 or host stub).
 */
void dsp_init(void)
{
	/* Precompute symmetric Hann window coefficients once at thread startup:
	 * w[n] = 0.5 * (1 - cos(2 * pi * n / (N - 1))). */
	for (uint32_t n = 0; n < FFT_N; n++) {
		hann[n] = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)n /
					      (float)(FFT_N - 1)));
	}
	fft_port_init();
}

/* Compute complex bin magnitude |X[k]| from CMSIS packed (Re, Im) pairs. */
static inline float bin_mag(const float *X, uint32_t k)
{
	return hypotf(X[2 * k], X[2 * k + 1]);
}

/*
 * peak_bin - Search bins {k-1, k, k+1} to capture peak spectral energy despite
 *            slight mains frequency drift around nominal 50.0 Hz (49.8-50.2 Hz).
 */
static uint32_t peak_bin(const float *X, uint32_t k)
{
	uint32_t best = k;
	float bm = bin_mag(X, k);

	/* Check lower neighbor bin k - 1 (guard k > 1 to skip DC bin 0). */
	if (k > 1 && bin_mag(X, k - 1) > bm) {
		best = k - 1;
		bm = bin_mag(X, k - 1);
	}
	/* Check upper neighbor bin k + 1 (guard below Nyquist bin FFT_N / 2). */
	if (k + 1 < FFT_N / 2 && bin_mag(X, k + 1) > bm) {
		best = k + 1;
	}
	return best;
}

/*
 * amp - Recover peak sinusoidal amplitude (ADC counts) from a Hann-windowed
 *       real FFT bin: 4 / N compensates for Hann (0.5) and one-sided split (0.5).
 */
static inline float amp(const float *X, uint32_t k)
{
	return 4.0f * bin_mag(X, k) / (float)FFT_N;
}

/*
 * dsp_features - Compute time-domain crest/form factors and 2048-point FFT
 *                spectral features (I1, Vrms1, h3, h5, h7, THD, phi1, Q1)
 *                from simultaneous ADC windows `v[FFT_N]` and `i[FFT_N]`.
 *                Returns false if voltage or current falls below noise floor.
 */
bool dsp_features(const uint16_t *v, const uint16_t *i, const struct app_cfg *c,
		  struct features *f)
{
	/* Zero-initialize output feature struct before populating valid fields. */
	memset(f, 0, sizeof(*f));

	/* ---- 1. Compute DC means and time-domain current crest/form factors ---- */
	/* Accumulate sums across all 2048 samples (~10 mains cycles) in double. */
	double sv = 0, si = 0;

	for (uint32_t n = 0; n < FFT_N; n++) {
		sv += v[n];
		si += i[n];
	}
	float mv = (float)(sv / FFT_N);
	float mi = (float)(si / FFT_N);
	double ss = 0.0, sabs = 0.0;
	float pk = 0;

	/* Measure mean-removed RMS counts, rectified mean, and peak excursion. */
	for (uint32_t n = 0; n < FFT_N; n++) {
		float d = (float)i[n] - mi;

		ss += (double)d * (double)d;
		sabs += (double)fabsf(d);
		if (fabsf(d) > pk) {
			pk = fabsf(d);
		}
	}
	float irms_c = (float)sqrt(ss / FFT_N);
	float iabs_c = (float)(sabs / (double)FFT_N);

	/* Abort cleanly if current signal is below 1 ADC count RMS noise floor. */
	if (irms_c < 1.0f) {
		return false;
	}
	/* Crest factor (Ipeak/Irms) > 2.0 is typical of narrow SMPS diode pulses;
	 * pure sinusoid has crest = sqrt(2) = 1.414 and form = pi/(2*sqrt(2)) = 1.11. */
	f->crest = pk / irms_c;
	f->form = (iabs_c > 0.0f) ? irms_c / iabs_c : 0.0f;

	/* Respect clamp polarity configuration so fundamental phase phi1 is right. */
	float sgn = c->invert_i ? -1.0f : 1.0f;

	/* ---- 2. Voltage spectrum: locate 50 Hz fundamental bin kf (40..60 Hz) ---- */
	/* Remove DC midpoint and apply symmetric Hann window before RFFT. */
	for (uint32_t n = 0; n < FFT_N; n++) {
		wk_in[n] = ((float)v[n] - mv) * hann[n];
	}
	fft_port_rfft(wk_in, wk_out);

	/* Search bins 8..12 (40..60 Hz) to track mains frequency variations. */
	uint32_t kf = 10;
	float best = 0;

	for (uint32_t k = 8; k <= 12; k++) {      /* 40 .. 60 Hz @ 5 Hz/bin */
		float m = bin_mag(wk_out, k);

		if (m > best) {
			best = m;
			kf = k;
		}
	}
	if (best < 1.0f) {
		return false;      /* No usable voltage fundamental present */
	}

	/* Capture V complex phasor at kf for phase angle difference phi1. */
	float vre = wk_out[2 * kf], vim = wk_out[2 * kf + 1];
	float v1_counts_peak = amp(wk_out, peak_bin(wk_out, kf));

	/* ---- 3. Current spectrum: fundamental, harmonics h2..H, and THD ---- */
	/* Apply identical Hann window and optional polarity sign to current. */
	for (uint32_t n = 0; n < FFT_N; n++) {
		wk_in[n] = sgn * ((float)i[n] - mi) * hann[n];
	}
	fft_port_rfft(wk_in, wk_out);

	/* Evaluate current phasor at the exact voltage fundamental bin `kf` so
	 * phase comparison atan2(vim, vre) - atan2(iim, ire) uses common bin. */
	float ire = wk_out[2 * kf], iim = wk_out[2 * kf + 1];
	float i1_peak = amp(wk_out, peak_bin(wk_out, kf));

	if (i1_peak < 0.5f) {
		return false;      /* Current fundamental too weak for harmonic ratios */
	}

	/* Convert peak fundamental counts into calibrated RMS Amps and Volts
	 * using 1 / sqrt(2) = 0.70710678. */
	float ki = cfg_ki(c);
	const float r2 = 0.70710678f;

	f->i1 = i1_peak * r2 * ki;
	f->vrms1 = v1_counts_peak * r2 * c->k_v;

	/* Accumulate harmonic squared magnitudes up to min(thd_max_h, 50).
	 * Clamp H inside [2..50] to keep harmonic bins well below Nyquist (5120 Hz). */
	float hsum2 = 0.0f;
	uint32_t H = c->thd_max_h;

	if (H < 2) {
		H = 2;
	}
	if (H > 50) {
		H = 50;
	}
	for (uint32_t h = 2; h <= H; h++) {
		uint32_t k = h * kf;

		/* Stop safely before Nyquist bin if fundamental bin shifted high. */
		if (k + 1 >= FFT_N / 2) {
			break;
		}
		float a = amp(wk_out, peak_bin(wk_out, k));

		hsum2 += a * a;
		/* Record odd harmonics h3 (150 Hz), h5 (250 Hz), h7 (350 Hz). */
		if (h == 3) {
			f->h3 = a / i1_peak;
		} else if (h == 5) {
			f->h5 = a / i1_peak;
		} else if (h == 7) {
			f->h7 = a / i1_peak;
		}
	}
	/* Total Harmonic Distortion = sqrt(sum_{h=2..H} I_h^2) / I_1. */
	f->thd = sqrtf(hsum2) / i1_peak;

	/* ---- 4. Fundamental phase displacement & reactive power Q1 ---- */
	/* Convention: positive phi1 means current lags voltage (inductive). */
	float phi = atan2f(vim, vre) - atan2f(iim, ire);

	/* Wrap phase difference cleanly into (-pi, +pi]. */
	while (phi > (float)M_PI) {
		phi -= 2.0f * (float)M_PI;
	}
	while (phi <= -(float)M_PI) {
		phi += 2.0f * (float)M_PI;
	}
	/* Compute degrees, displacement PF cos(phi1), and fundamental var Q1. */
	f->phi1_deg = phi * 180.0f / (float)M_PI;
	f->cosphi1 = cosf(phi);
	f->q1 = f->vrms1 * f->i1 * sinf(phi);
	f->valid = true;
	return true;
}

/*
 * dsp_classify - Pure deterministic physics-informed NILM classifier.
 *                Maps steady-state electrical signatures into 1 of 4 physical
 *                categories using dimensionless thresholds (230V/50Hz & bench).
 *
 * Boundary Rationale ("Valley Principle"):
 *   - Heaters/kettles measure THD ~1.5-4.5% and PF >= 0.97.
 *   - SMPS chargers measure THD ~70-115% and h3 >= 40%.
 *   - Motors measure PF ~0.60-0.78 and 2.5x-6x startup inrush.
 *   Setting t_thd_res = t_thd_smps = 0.20 leaves no classification dead zone.
 */
enum load_class dsp_classify(const struct app_cfg *c, float irms, float pf,
			     const struct features *f, float inrush)
{
	float apf = fabsf(pf);

	/* Rule 1: Below minimum current floor -> standby / no load. */
	if (irms < c->t_min_irms) {
		return LOAD_NONE;
	}
	/* Rule 2: Cannot classify without a valid 2048-pt FFT feature vector. */
	if (!f || !f->valid) {
		return LOAD_UNKNOWN;
	}
	/* Rule 3: Bridge-rectifier SMPS (high THD + prominent 150 Hz 3rd harmonic). */
	if (f->thd >= c->t_thd_smps && f->h3 >= c->t_h3_smps) {
		return LOAD_SMPS;
	}
	/* Rule 4: Pure linear resistive load (low distortion + near-unity PF). */
	if (f->thd < c->t_thd_res && apf >= c->t_pf_res) {
		return LOAD_RESISTIVE;
	}
	/* Rule 5: Motor / inductive load (low distortion + lagging PF or inrush). */
	if (f->thd < c->t_thd_smps &&
	    (apf < c->t_pf_res || inrush >= c->t_inrush_motor)) {
		return LOAD_MOTOR;
	}
	/* Fallback: unrecognized mixture or non-standard harmonic profile. */
	return LOAD_UNKNOWN;
}

/* ============================================================================
 * Transient Tracker & 3-Cycle Temporal Confidence Debouncer
 * ============================================================================
 */

/*
 * tracker_init - Initialize transient tracker into TR_SETTLING with neutral
 *                1.0x inrush ratio and LOAD_UNKNOWN accepted class.
 */
void tracker_init(struct tracker *t)
{
	/* Start in TR_SETTLING with neutral 1.0x inrush until first load stabilizes. */
	memset(t, 0, sizeof(*t));
	t->state = TR_SETTLING;
	t->inrush = 1.0f;
	t->accepted = LOAD_UNKNOWN;
	t->cand = LOAD_UNKNOWN;
}

/*
 * start_event - Reset steady-state & debounce counters on a load step event,
 *               capturing initial transient peak for inrush ratio tracking.
 */
static void start_event(struct tracker *t, const struct cycle_metrics *m)
{
	t->state = TR_SETTLING;
	t->steady_cnt = 0;
	t->peak_since_event = m->ipeak;
	t->cand = LOAD_UNKNOWN;
	t->cand_cnt = 0;
}

/*
 * tracker_on_cycle - Advance transient state machine on each completed 50 Hz
 *                    cycle. Handles immediate standby detection, step-event
 *                    detection, startup inrush capture, and FFT triggering.
 */
void tracker_on_cycle(struct tracker *t, const struct app_cfg *c,
		      const struct cycle_metrics *m, struct tracker_out *out)
{
	memset(out, 0, sizeof(*out));
	if (!m->valid) {
		/* Mains voltage lost: return to SETTLING until valid cycles resume. */
		t->have_prev = false;
		t->state = TR_SETTLING;
		t->steady_cnt = 0;
		return;
	}

	/* Adaptive current tolerance: max(t_eps_a, 3% of current Irms) handles
	 * both small bench currents and multi-amp mains appliances. */
	float eps = c->t_eps_a;

	if (0.03f * m->irms > eps) {
		eps = 0.03f * m->irms;
	}

	/* Seed baseline power/current on the very first valid cycle observed. */
	if (!t->have_prev) {
		t->have_prev = true;
		start_event(t, m);
		t->prev_irms = m->irms;
		t->prev_p = m->p;
		return;
	}

	/* Immediate standby transition after 5 consecutive near-zero cycles,
	 * bypassing FFT wait when an appliance is unplugged. */
	if (m->irms < c->t_min_irms) {
		if (++t->none_cnt >= 5 && t->accepted != LOAD_NONE) {
			t->accepted = LOAD_NONE;
			out->class_changed = true;
		}
	} else {
		t->none_cnt = 0;
	}

	/* Detect step turn-on / turn-off via active power delta |dP| > t_event_w. */
	float dp = m->p - t->prev_p;

	if (fabsf(dp) > c->t_event_w) {
		start_event(t, m);
		out->event = true;
	} else if (t->state == TR_SETTLING) {
		/* Track highest transient peak current for startup inrush ratio. */
		if (m->ipeak > t->peak_since_event) {
			t->peak_since_event = m->ipeak;
		}
		if (fabsf(m->irms - t->prev_irms) < eps) {
			t->steady_cnt++;
		} else {
			t->steady_cnt = 0;
		}
		/* Once current stays stable for steady_cycles, enter STEADY and run
		 * FFT immediately so classification updates without extra delay. */
		if (t->steady_cnt >= c->steady_cycles) {
			t->state = TR_STEADY;
			t->steady_irms = m->irms;
			t->inrush = (m->irms < c->t_min_irms || m->ipeak < 1e-3f) ?
				    1.0f : t->peak_since_event / m->ipeak;
			t->since_fft = c->fft_interval;
			out->need_fft = true;
		}
	} else { /* TR_STEADY */
		/* Leave STEADY if current drifts outside max(3*eps, 15% of baseline). */
		float lim = 3.0f * eps;

		if (0.15f * t->steady_irms > lim) {
			lim = 0.15f * t->steady_irms;
		}
		if (fabsf(m->irms - t->steady_irms) > lim) {
			start_event(t, m);
			out->event = true;
		} else if (++t->since_fft >= c->fft_interval) {
			/* Periodically refresh FFT features while load remains steady. */
			t->since_fft = 0;
			out->need_fft = true;
		}
	}

	/* Store current cycle values as reference for the next cycle comparison. */
	t->prev_irms = m->irms;
	t->prev_p = m->p;
}

/*
 * tracker_on_features - Apply Bhattacharya (2026) temporal confidence filter:
 *                       require `c->debounce` consecutive identical steady
 *                       classifications before updating public `t->accepted`.
 */
void tracker_on_features(struct tracker *t, const struct app_cfg *c,
			 const struct cycle_metrics *m, const struct features *f,
			 struct tracker_out *out)
{
	memset(out, 0, sizeof(*out));
	if (t->state != TR_STEADY) {
		/* Never classify during a startup transient or switch bounce. */
		return;
	}
	enum load_class cls = dsp_classify(c, m->irms, m->pf, f, t->inrush);

	/* Bhattacharya temporal confidence gate: require `debounce` identical
	 * consecutive steady classifications before updating public class. */
	if (cls == t->cand) {
		t->cand_cnt++;
	} else {
		t->cand = cls;
		t->cand_cnt = 1;
	}
	if (t->cand_cnt >= c->debounce && t->cand != t->accepted) {
		t->accepted = t->cand;
		out->class_changed = true;
	}
}
