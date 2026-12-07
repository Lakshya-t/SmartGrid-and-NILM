/*
 * cfg.c - Default configuration values, enum string lookup tables, and
 *         turns-compensated current scaling helper.
 *
 * Physics-Informed Threshold Rationale ("Valley Principle"):
 *   - Real resistive loads measure THD ~1.5-4.5% and PF ~0.97-0.999.
 *   - Real SMPS chargers measure THD ~70-115% and h3 ~40-75%.
 *   - Real induction motors measure PF ~0.60-0.78 and 2.5x-6x startup inrush.
 *   Setting t_thd_res = t_thd_smps = 0.20 (20%) places the decision boundary
 *   squarely inside the empty valley between 5% and 70% with zero dead zone.
 *
 * Bench vs. Mains Operating Modes:
 *   - Compiled defaults target mains protection limits (14 A peak, 8 A rms)
 *     while using sensitive event/power steps (t_event_w = 0.20 W) so both
 *     low-voltage AFG bench rigs (20 Vpp / 7.071 Vrms) and mains loads react.
 */
#include <string.h>
#include "app.h"

/* Global active configuration shared across protection, DSP, and shell. */
struct app_cfg g_cfg;

/* Human-readable names indexed by enum load_class (app.h). */
static const char *const class_names[LOAD_CLASS_COUNT] = {
	"Unknown", "No load", "Resistive", "Switch-mode supply", "Motor/inductive"
};

/* Human-readable names indexed by enum trip_reason (app.h). */
static const char *const reason_names[TRIP_REASON_COUNT] = {
	"none", "peak current", "rms current", "thermal overload",
	"policy (banned appliance)", "manual", "sensor/sampling lost", "voltage"
};

const char *load_class_str(enum load_class c)
{
	/* Bounds-check enum before indexing lookup table to avoid OOB reads. */
	return (c < LOAD_CLASS_COUNT) ? class_names[c] : "?";
}

const char *trip_reason_str(enum trip_reason r)
{
	/* Bounds-check enum before indexing lookup table to avoid OOB reads. */
	return (r < TRIP_REASON_COUNT) ? reason_names[r] : "?";
}

void cfg_defaults(struct app_cfg *c)
{
	/* Zero entire struct (including compiler padding) so CRC-32 is deterministic
	 * across NVS flash saves and loads. */
	memset(c, 0, sizeof(*c));
	c->magic          = CFG_MAGIC;
	c->version        = CFG_VERSION;

	/* ---- Analog Scaling Calibration ---- */
	/* Placeholder k_v; run "grid cal v 7.071" for 20.00 Vpp (50 Hz) AFG sine
	 * or "grid cal v 230.0" when calibrated against 230 V AC mains. */
	c->k_v            = 0.33f;
	/* Nominal current scale for SCT-013-000 (100A:50mA = 2000:1) across a
	 * 220 ohm burden resistor with 1 primary turn: (3.3/4096) / 0.110 V/A. */
	c->k_i1           = 0.007324f;
	c->turns          = 1;
	c->invert_i       = 0;
	/* Auto-energize relay after 2048-sample bias warmup completes at boot. */
	c->auto_on        = 1;

	/* ---- Multi-Tier Safety Limits ---- */
	c->i_peak_limit   = 14.0f;  /* Instantaneous ISR + cycle peak cutoff (A) */
	c->i_rms_limit    = 8.0f;   /* Sustained RMS overload threshold (A rms)  */
	c->rms_cycles     = 3;      /* Consecutive cycles above limit -> trip    */
	c->i_rated        = 6.0f;   /* Continuous thermal rating (A rms)         */
	c->e_max          = 60.0f;  /* Accumulated I^2*t trip energy (A^2*s)     */
	c->v_high         = 0.0f;   /* Over-voltage limit disabled by default    */
	c->v_low          = 0.0f;   /* Under-voltage limit disabled by default   */
	c->banned_mask    = 0;      /* No appliance classes banned by default    */

	/* ---- NILM Classifier & Transient Tracker Parameters ---- */
	c->t_min_irms     = 0.080f; /* Ambient CT noise floor rejection (80 mA)  */
	c->t_thd_res      = 0.20f;  /* Matches t_thd_smps to eliminate dead zone */
	c->t_pf_res       = 0.90f;  /* Minimum |PF| for pure resistive load      */
	c->t_thd_smps     = 0.20f;  /* Minimum THD for nonlinear rectifier SMPS  */
	c->t_h3_smps      = 0.10f;  /* Minimum 150 Hz 3rd-harmonic ratio (h3)    */
	c->t_inrush_motor = 1.6f;   /* Startup peak / steady peak ratio for motor*/
	c->t_event_w      = 0.20f;  /* Sensitive bench/mains step power trigger  */
	c->t_eps_a        = 0.035f; /* Steady-state Irms tolerance band (35 mA)  */
	c->steady_cycles  = 3;      /* Cycles of stable Irms before running FFT  */
	c->fft_interval   = 10;     /* Re-run FFT every 10 steady cycles (200ms) */
	c->debounce       = 3;      /* Bhattacharya 3-cycle EMI confidence gate  */
	c->thd_max_h      = 50;     /* Sum harmonics h=2..50 (up to 2.5 kHz)     */
}

float cfg_ki(const struct app_cfg *c)
{
	/* Looping N primary wire turns through the SCT-013 core multiplies mutual
	 * flux by N, so load current per ADC count divides k_i1 by N.
	 * Guard against turns == 0 to prevent divide-by-zero faults. */
	uint32_t t = c->turns ? c->turns : 1;

	return c->k_i1 / (float)t;
}
