/*
 * test_main.c - Host PC verification suite for cycle.c, dsp.c, and cfg.c.
 *
 * Purpose:
 *   Validates all core Micro-PMU integration, FFT harmonic extraction, and
 *   deterministic NILM state-machine logic natively on a workstation BEFORE
 *   flashing firmware to STM32 silicon.
 *
 * Build Targets (see Makefile):
 *   - `make test`       : Links against stand-in radix-2 FFT (fft_host.c)
 *   - `make test-cmsis` : Links against real ARM CMSIS-DSP sources
 *
 * Scenarios Covered (45 assertions total):
 *   1. FFT Hann scaling & bin amplitude accuracy (0.400 A, 230 Vrms)
 *   2. Pure resistive load across 50.0 Hz, 49.8 Hz, and 50.2 Hz grid drift
 *   3. Inductive motor load with 45-degree lag (PF = 0.707, Q1 = 81.3 var)
 *   4. Nonlinear SMPS bridge-rectifier pulse waveform (h3, h5, THD, crest, PF)
 *   5. Reversed CT clamp detection & `invert_i = 1` polarity recovery
 *   6. Mains voltage loss (`CYC_NOSIG`) detection
 *   7. Dynamic plug/unplug timeline verifying Bhattacharya 3-cycle debouncing
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cycle.h"
#include "dsp.h"

/* Global assertion pass/fail counters printed at exit. */
static int g_fail, g_pass;

/* Lightweight assertion macro reporting exact file line on failure. */
#define CHECK(cond, ...) do { if (cond) { g_pass++; } else { g_fail++; \
	printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* Match target hardware nominal sampling rate (10,240 Hz). */
#define FS 10240.0

/* Synthetic appliance waveform topologies. */
enum kind {
	K_NONE,  /* Zero current, healthy mains voltage                        */
	K_RES,   /* Pure Ohmic sine wave in phase with voltage                 */
	K_IND,   /* Sinusoidal current lagging voltage by phi_deg              */
	K_SMPS,  /* Capacitor-input rectifier conducting only at voltage peaks */
	K_NOV    /* Mains voltage disconnected (flat DC bias + noise only)     */
};

/* Simulated peak voltage ADC swing around DC bias (counts). */
static double vamp = 800.0;

/*
 * clip - Clamp floating-point sample into 12-bit STM32 ADC range [0 .. 4095].
 *        Emulates unipolar SAR ADC rail saturation during high peaks.
 */
static uint16_t clip(double x)
{
	/* Emulate 12-bit unipolar SAR ADC saturation limits. */
	if (x < 0) { x = 0; }
	if (x > 4095) { x = 4095; }
	return (uint16_t)lround(x);
}

/*
 * amps_to_counts_pk - Convert target RMS amps (1 primary turn) into peak
 *                     ADC counts using nominal k_i1 = 0.007324 A/count.
 */
static double amps_to_counts_pk(double irms)
{
	return irms * sqrt(2.0) / 0.007324;
}

/* Waveform generator scenario parameters. */
struct scn {
	enum kind k;     /* Load topology                                        */
	double f;        /* Mains frequency (Hz)                                 */
	double irms;     /* Target RMS current (or pulse scale for K_SMPS)       */
	double phi_deg;  /* Inductive lag angle in degrees                       */
	double noise;    /* Additive uniform ADC noise amplitude (counts)        */
	int reverse;     /* Nonzero simulates backwards CT clamp installation    */
};

/* Uniform pseudo-random noise in [-1.0, +1.0]. */
static double frand(void) { return (double)rand() / RAND_MAX * 2.0 - 1.0; }

/*
 * gen - Synthesize one simultaneous (voltage, current) 12-bit ADC sample pair
 *       at simulation time `t` seconds according to scenario `s`.
 */
static void gen(const struct scn *s, double t, uint16_t *v, uint16_t *i)
{
	double th = 2.0 * M_PI * s->f * t;
	double vs = sin(th);
	double ia = 0.0;

	/* Compute instantaneous load current in ADC counts based on load topology. */
	switch (s->k) {
	case K_RES:  ia = amps_to_counts_pk(s->irms) * vs; break;
	case K_IND:  ia = amps_to_counts_pk(s->irms) * sin(th - s->phi_deg * M_PI / 180.0); break;
	case K_SMPS: {
		/* Capacitor-input bridge rectifier: conducts only when |sin(wt)| > 0.80,
		 * producing narrow high-crest current spikes rich in 3rd/5th harmonics. */
		double thr = 0.80, a = fabs(vs) - thr;

		ia = (a > 0 ? a / (1.0 - thr) : 0.0) * (vs > 0 ? 1 : -1) *
		     amps_to_counts_pk(s->irms);
		break;
	}
	default: break;
	}

	/* Negate current waveform when simulating a backwards-clamped CT. */
	if (s->reverse) { ia = -ia; }

	/* Offset voltage at 2100 and current at 2048 to verify DC midpoint removal
	 * works accurately even when V and I hardware biases differ slightly. */
	*v = clip(2100.0 + (s->k == K_NOV ? 0.0 : vamp * vs) + s->noise * frand());
	*i = clip(2048.0 + ia + s->noise * frand());
}

/* Complete firmware pipeline simulation harness mirroring protect.c + dsp_task.c. */
struct sim {
	struct app_cfg cfg;          /* Active simulated firmware configuration     */
	struct cycle_det det;        /* Zero-crossing & cycle accumulator state     */
	struct tracker tr;           /* NILM transient tracker & 3-cycle debouncer  */
	uint16_t wv[FFT_N], wi[FFT_N]; /* Circular 2048-sample V and I ring buffers */
	uint32_t wpos, nsamp;        /* Ring write cursor and total samples pushed  */
	struct cycle_metrics last;   /* Most recent completed cycle_metrics         */
	struct features feat;        /* Most recent 2048-pt FFT feature vector      */
	int cycles, nosig, ffts, class_changes; /* Diagnostic event counters        */
	enum load_class last_cls;
	double t;                    /* Elapsed simulation time (seconds)           */
};

/*
 * sim_init - Initialize simulated node calibrated to 230 Vrms mains and 2.0 W
 *            power-step threshold (`t_event_w = 2.0f`).
 */
static void sim_init(struct sim *m)
{
	memset(m, 0, sizeof(*m));
	cfg_defaults(&m->cfg);

	/* Calibrate k_v so simulated `vamp = 800` counts peak equals 230.0 Vrms. */
	m->cfg.k_v = (float)(230.0 * sqrt(2.0) / vamp);

	/* Use 2.0 W mains event threshold (cfg_defaults uses 0.20 W for bench). */
	m->cfg.t_event_w = 2.0f;
	cycle_init(&m->det);
	tracker_init(&m->tr);
}

/*
 * sim_run - Advance simulation by `seconds` at 10,240 Hz, executing the exact
 *           firmware pipeline: cycle_push -> cycle_finish -> tracker_on_cycle
 *           -> 2048-pt FFT (dsp_features) -> tracker_on_features.
 *
 * Invariants Verified:
 *   - 2048-sample circular ring linearization preserves oldest-to-newest order.
 *   - CYC_NOSIG feeds `valid = false` cycle packets matching protect.c.
 *   - FFT runs immediately on TR_SETTLING -> TR_STEADY and every fft_interval.
 */
static void sim_run(struct sim *m, const struct scn *s, double seconds)
{
	uint32_t n = (uint32_t)(seconds * FS);

	for (uint32_t k = 0; k < n; k++) {
		uint16_t v, i;
		struct cycle_raw raw;

		/* Synthesize next simultaneous sample pair at t = k / FS. */
		gen(s, m->t, &v, &i);
		m->t += 1.0 / FS;

		/* Store sample into rolling 2048-sample ring identical to sampler.c. */
		m->wv[m->wpos] = v; m->wi[m->wpos] = i;
		m->wpos = (m->wpos + 1) % FFT_N;
		m->nsamp++;

		/* Feed sample into rising zero-crossing cycle detector. */
		enum cyc_ev ev = cycle_push(&m->det, v, i, &raw);

		if (ev == CYC_NOSIG) {
			/* Mains lost: emit invalid cycle packet so tracker resets cleanly. */
			struct cycle_metrics inv = { .valid = false };
			struct tracker_out o;

			m->nosig++;
			tracker_on_cycle(&m->tr, &m->cfg, &inv, &o);
		} else if (ev == CYC_DONE) {
			/* Completed mains cycle: compute metrics and advance NILM tracker. */
			struct tracker_out o;

			cycle_finish(&raw, &m->cfg, (float)FS, &m->last);
			m->cycles++;
			tracker_on_cycle(&m->tr, &m->cfg, &m->last, &o);
			if (o.class_changed) { m->class_changes++; }

			/* Run 2048-pt FFT & classifier whenever tracker requests spectral update. */
			if (o.need_fft && m->nsamp >= FFT_N) {
				uint16_t v2[FFT_N], i2[FFT_N];

				/* Linearize circular buffer oldest-first before Hann/FFT. */
				for (uint32_t q = 0; q < FFT_N; q++) {
					v2[q] = m->wv[(m->wpos + q) % FFT_N];
					i2[q] = m->wi[(m->wpos + q) % FFT_N];
				}
				if (dsp_features(v2, i2, &m->cfg, &m->feat)) {
					m->ffts++;
					tracker_on_features(&m->tr, &m->cfg, &m->last, &m->feat, &o);
					if (o.class_changed) { m->class_changes++; }
				}
			}
		}
	}
}

/*
 * test_resistive - Verify pure resistive metrics & LOAD_RESISTIVE class
 *                  across grid frequency tolerance `f` (49.8, 50.0, 50.2 Hz).
 */
static void test_resistive(double f)
{
	/* Simulate 3 seconds of 0.5 A pure resistive load with 1 count noise. */
	struct sim m; struct scn s = { K_RES, f, 0.5, 0, 1.0, 0 };

	sim_init(&m);
	sim_run(&m, &s, 3.0);
	printf("resistive %.1f Hz: Vrms %.1f Irms %.3f P %.1f PF %.3f f %.2f THD %.3f cos %.3f class=%s\n",
	       f, m.last.vrms, m.last.irms, m.last.p, m.last.pf, m.last.freq_hz,
	       m.feat.thd, m.feat.cosphi1, load_class_str(m.tr.accepted));

	/* Assert Vrms, Irms, Active Power, unity PF, frequency, low THD, and class.
	 * Tolerances account for +/-1 count quantization noise and finite 2048-pt
	 * frequency resolution around 49.8 / 50.0 / 50.2 Hz grid drift. */
	CHECK(fabs(m.last.vrms - 230.0) < 3.0, "vrms %.2f", m.last.vrms);
	CHECK(fabs(m.last.irms - 0.5) < 0.01, "irms %.3f", m.last.irms);
	CHECK(fabs(m.last.p - 115.0) < 3.0, "p %.2f", m.last.p);
	CHECK(m.last.pf > 0.98, "pf %.3f", m.last.pf);
	CHECK(fabs(m.last.freq_hz - f) < 0.6, "freq %.2f", m.last.freq_hz);
	CHECK(m.feat.valid && m.feat.thd < 0.06, "thd %.3f", m.feat.thd);
	CHECK(m.tr.accepted == LOAD_RESISTIVE, "class %s", load_class_str(m.tr.accepted));
}

/*
 * test_inductive - Verify 45-degree lagging inductive load: PF = 0.7071,
 *                  positive phi1 (+45 deg), positive Q1 (81.3 var), LOAD_MOTOR.
 */
static void test_inductive(void)
{
	/* Simulate 0.5 A sinusoidal current lagging voltage by +45 degrees. */
	struct sim m; struct scn s = { K_IND, 50.0, 0.5, 45.0, 1.0, 0 };

	sim_init(&m);
	sim_run(&m, &s, 3.0);
	printf("inductive 45deg: P %.1f PF %.3f phi1 %.1f deg Q1 %.1f THD %.3f class=%s\n",
	       m.last.p, m.last.pf, m.feat.phi1_deg, m.feat.q1, m.feat.thd,
	       load_class_str(m.tr.accepted));

	/* Assert cos(45)=0.7071, positive inductive phi1 & Q1, and LOAD_MOTOR. */
	CHECK(fabs(m.last.pf - 0.7071) < 0.03, "pf %.3f", m.last.pf);
	CHECK(fabs(m.feat.phi1_deg - 45.0) < 3.0, "phi1 %.1f (positive = lagging)", m.feat.phi1_deg);
	CHECK(m.feat.q1 > 0, "q1 sign %.1f", m.feat.q1);
	CHECK(fabs(m.feat.q1 - 230.0 * 0.5 * 0.7071) < 6.0, "q1 %.1f", m.feat.q1);
	CHECK(m.tr.accepted == LOAD_MOTOR, "class %s", load_class_str(m.tr.accepted));
}

/*
 * test_smps - Verify pulsed rectifier SMPS waveform: heavy h3/h5, THD > 50%,
 *             crest > 1.9, IEEE 1459 PF = cos(phi1)/sqrt(1+THD^2), LOAD_SMPS.
 */
static void test_smps(void)
{
	/* Simulate nonlinear capacitor-input rectifier load at 50 Hz. */
	struct sim m; struct scn s = { K_SMPS, 50.0, 0.8, 0, 1.0, 0 };

	sim_init(&m);
	sim_run(&m, &s, 3.0);
	printf("smps: Irms %.3f P %.1f PF %.3f h3 %.2f h5 %.2f h7 %.2f THD %.2f crest %.2f class=%s\n",
	       m.last.irms, m.last.p, m.last.pf, m.feat.h3, m.feat.h5, m.feat.h7,
	       m.feat.thd, m.feat.crest, load_class_str(m.tr.accepted));

	/* Assert heavy odd harmonics (h3, h5), high THD, high crest factor, and SMPS. */
	CHECK(m.feat.thd > 0.5, "thd %.2f", m.feat.thd);
	CHECK(m.feat.h3 > 0.3 && m.feat.h5 > 0.1, "h3 %.2f h5 %.2f", m.feat.h3, m.feat.h5);
	CHECK(m.last.pf < 0.85 && m.last.pf > 0.3, "pf %.2f", m.last.pf);
	CHECK(m.feat.crest > 1.9, "crest %.2f", m.feat.crest);
	CHECK(m.tr.accepted == LOAD_SMPS, "class %s", load_class_str(m.tr.accepted));

	/* Cross-check total PF against distortion PF identity: cos(phi1)/sqrt(1+THD^2). */
	double pf2 = m.feat.cosphi1 / sqrt(1.0 + m.feat.thd * m.feat.thd);

	CHECK(fabs(pf2 - m.last.pf) < 0.06, "PF identity %.3f vs %.3f", pf2, m.last.pf);
}

/*
 * test_reversed_clamp - Verify reversed CT reads negative power and enabling
 *                       `cfg.invert_i = 1` restores positive P and class.
 */
static void test_reversed_clamp(void)
{
	struct sim m; struct scn s = { K_RES, 50.0, 0.5, 0, 1.0, 1 };

	/* First run without invert_i: power must read ~ -115 W. */
	sim_init(&m);
	sim_run(&m, &s, 2.0);
	CHECK(m.last.p < -100.0, "reversed clamp should read negative P, got %.1f", m.last.p);

	/* Second run with invert_i = 1: power and LOAD_RESISTIVE must recover. */
	sim_init(&m);
	m.cfg.invert_i = 1;
	sim_run(&m, &s, 2.0);
	CHECK(m.last.p > 100.0, "invert_i should fix sign, got %.1f", m.last.p);
	CHECK(m.tr.accepted == LOAD_RESISTIVE, "class %s", load_class_str(m.tr.accepted));
}

/*
 * test_no_mains - Verify CYC_NOSIG triggers cleanly when mains V is absent.
 */
static void test_no_mains(void)
{
	struct sim m; struct scn s = { K_NOV, 50.0, 0.0, 0, 0.5, 0 };

	/* 1 second without mains voltage should produce 0 cycles and multiple nosig events. */
	sim_init(&m);
	sim_run(&m, &s, 1.0);
	CHECK(m.cycles == 0, "no cycles expected, got %d", m.cycles);
	CHECK(m.nosig > 5, "nosig events %d", m.nosig);
}

/*
 * test_transitions - Verify dynamic plug/unplug sequence across time:
 *                    Idle -> SMPS charger -> Unplugged -> Resistive heater.
 */
static void test_transitions(void)
{
	struct sim m; struct scn none = { K_RES, 50.0, 0.0, 0, 0.7, 0 };
	struct scn smps = { K_SMPS, 50.0, 0.6, 0, 0.7, 0 };
	struct scn res = { K_RES, 50.0, 1.0, 0, 0.7, 0 };

	/* Phase 1: 2.0 s idle socket -> expect No load or Unknown.
	 * Allows initial CYC_WARM_SAMPLES (200 ms) + 5 standby cycles to settle. */
	sim_init(&m);
	sim_run(&m, &none, 2.0);
	printf("t=2s no load -> class=%s\n", load_class_str(m.tr.accepted));
	CHECK(m.tr.accepted == LOAD_NONE || m.tr.accepted == LOAD_UNKNOWN, "idle class %s", load_class_str(m.tr.accepted));

	/* Phase 2: 2.5 s laptop charger plugged in -> expect Switch-mode supply.
	 * Verifies TR_SETTLING -> TR_STEADY + Bhattacharya 3-cycle debounce. */
	sim_run(&m, &smps, 2.5);
	printf("charger plugged: class=%s THD %.2f\n", load_class_str(m.tr.accepted), m.feat.thd);
	CHECK(m.tr.accepted == LOAD_SMPS, "after charger: %s", load_class_str(m.tr.accepted));

	/* Phase 3: 1.5 s load unplugged -> expect rapid transition to No load.
	 * Verifies 5-cycle standby shortcut bypasses steady-state FFT wait. */
	sim_run(&m, &none, 1.5);
	printf("removed: class=%s\n", load_class_str(m.tr.accepted));
	CHECK(m.tr.accepted == LOAD_NONE, "after removal: %s", load_class_str(m.tr.accepted));

	/* Phase 4: 2.5 s resistive heater plugged in -> expect Resistive.
	 * Verifies full state recovery from LOAD_NONE to a clean linear load. */
	sim_run(&m, &res, 2.5);
	printf("heater plugged: class=%s\n", load_class_str(m.tr.accepted));
	CHECK(m.tr.accepted == LOAD_RESISTIVE, "after heater: %s", load_class_str(m.tr.accepted));
}

/*
 * test_fft_scaling - Verify Hann window coherent-gain compensation recovers
 *                    exact RMS fundamental current I1 (0.400 A) and Vrms1.
 */
static void test_fft_scaling(void)
{
	struct app_cfg c; struct features f;
	static uint16_t v[FFT_N], i[FFT_N];
	double irms = 0.4;

	cfg_defaults(&c);
	c.k_v = (float)(230.0 * sqrt(2.0) / vamp);

	/* Synthesize noiseless 50 Hz sine pair (exact bin 10) for 2048 samples. */
	for (uint32_t n = 0; n < FFT_N; n++) {
		double th = 2 * M_PI * 50.0 * n / FS;

		v[n] = clip(2100 + vamp * sin(th));
		i[n] = clip(2048 + amps_to_counts_pk(irms) * sin(th));
	}
	dsp_init();
	CHECK(dsp_features(v, i, &c, &f), "features failed");
	printf("fft scaling: I1 %.4f A (want 0.400) Vrms1 %.1f V\n", f.i1, f.vrms1);
	CHECK(fabs(f.i1 - irms) < 0.01, "i1 %.4f", f.i1);
	CHECK(fabs(f.vrms1 - 230.0) < 4.0, "vrms1 %.1f", f.vrms1);
	CHECK(fabs(f.phi1_deg) < 1.0, "phi %.2f", f.phi1_deg);
}

/*
 * main - Run all 9 deterministic verification scenarios and exit nonzero on fail.
 *        Covers FFT scaling, 49.8-50.2 Hz resistive, 45-deg inductive, SMPS,
 *        reversed clamp recovery, mains loss, and dynamic plug/unplug transitions.
 */
int main(void)
{
	/* Fixed PRNG seed guarantees deterministic repeatability across runs. */
	srand(1);
	dsp_init();

	/* Execute all unit & integration tests sequentially. */
	test_fft_scaling();
	test_resistive(50.0);
	test_resistive(49.8);
	test_resistive(50.2);
	test_inductive();
	test_smps();
	test_reversed_clamp();
	test_no_mains();
	test_transitions();
	printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
	return g_fail ? 1 : 0;
}
