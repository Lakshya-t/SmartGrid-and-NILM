/*
 * grid_shell.c - Interactive Zephyr UART shell (`grid` command family) running
 *                at 115200 baud 8-N-1 over ST-LINK USART2 (PA2/PA3).
 *
 * Role in System:
 *   Serves both human operators (PuTTY / screen / grid_console.py) and the
 *   Python Streamlit dashboard (`Grid_Monitor_Dashboard/app.py`), which parses
 *   structured text from `grid status`, `grid stats`, `grid feat`,
 *   `grid cfg show`, and `grid dump <n>`.
 *
 * Available Subcommands:
 *   status | feat | stats | dump [n] | fault_log [clear] |
 *   on | off | reset | trip | cal v|i <val> | cfg show|set|save|default |
 *   policy show|ban|allow|clear <class> | help
 *
 * Concurrency:
 *   Shell runs at Priority 5, so printouts never preempt Priority-0 protection
 *   or Priority-2 FFT analysis. Shared state is read via spinlock snapshots.
 */
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include "app.h"
#include "protect.h"
#include "sampler.h"
#include "logstore.h"

/* ============================================================================
 * Live Telemetry & Diagnostics (`status`, `feat`, `stats`)
 * ============================================================================
 */

/*
 * cmd_status - Print relay status, cycle-integrated Micro-PMU measurements,
 *              debounced NILM load class, and latest FFT harmonic summary.
 *
 * Output Format (parsed by Grid_Monitor_Dashboard/gridmon/parser.py):
 *   relay      : ON (load energised) | OFF | OFF - TRIPPED (<reason>)...
 *   mains      : <V> V rms, <Hz> Hz
 *   current    : <I> A rms, <Ipk> A peak
 *   power      : P <W> W   S <VA> VA   Q(non-active) <var> var   PF <pf>
 *   load class : <class>
 *   FFT        : I1 <A> A  h3 <r> h5 <r> h7 <r>  THD <pct> %
 */
static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	struct cycle_metrics m;
	struct features f;
	enum load_class cls;

	/* Atomically fetch latest cycle, FFT, and debounced load class. */
	protect_get_snapshot(&m, &f, &cls);

	/* Format relay state; highlight trip reason and recovery hint if tripped. */
	if (protect_is_tripped()) {
		shell_print(sh, "relay      : OFF - TRIPPED (%s). Use 'grid reset' after fixing the cause.",
			    trip_reason_str(protect_last_reason()));
	} else {
		shell_print(sh, "relay      : %s", protect_relay_state() ? "ON (load energised)" : "OFF");
	}

	/* Print calibrated RMS, frequency, and four-quadrant power metrics. */
	if (!m.valid) {
		shell_print(sh, "mains      : no usable voltage signal yet");
	} else {
		shell_print(sh, "mains      : %.1f V rms, %.2f Hz", (double)m.vrms, (double)m.freq_hz);
		shell_print(sh, "current    : %.3f A rms, %.3f A peak", (double)m.irms, (double)m.ipeak);
		shell_print(sh, "power      : P %.1f W   S %.1f VA   Q(non-active) %.1f var   PF %.3f",
			    (double)m.p, (double)m.s, (double)m.q, (double)m.pf);

		/* Warn operator if CT clamp orientation yields negative active power. */
		if (m.p < -0.2f * m.s && m.s > 5.0f) {
			shell_warn(sh, "P is negative: clamp is probably backwards (try: grid cfg set invert_i 1)");
		}
	}

	/* Print debounced NILM class and latest harmonic summary when valid. */
	shell_print(sh, "load class : %s", load_class_str(cls));
	if (f.valid) {
		shell_print(sh, "FFT        : I1 %.3f A  h3 %.2f h5 %.2f h7 %.2f  THD %.1f %%",
			    (double)f.i1, (double)f.h3, (double)f.h5, (double)f.h7, (double)(f.thd * 100.0f));
	}
	return 0;
}

/*
 * cmd_feat - Print full spectral & phasor vector extracted by 2048-point FFT.
 *            Includes fundamental RMS I1/Vrms1, harmonic ratios h3/h5/h7,
 *            THD, phase displacement phi1 (+ = lagging), Q1, crest, and form.
 */
static int cmd_feat(const struct shell *sh, size_t argc, char **argv)
{
	struct features f;

	/* Read latest FFT feature vector populated by Priority-2 dsp_task. */
	protect_get_snapshot(NULL, &f, NULL);
	if (!f.valid) {
		shell_print(sh, "no FFT result yet (needs a steady load)");
		return 0;
	}

	/* Print full spectral ratios, phase lag phi1, Q1, crest, and form factor. */
	shell_print(sh, "I1 %.4f A   Vrms1 %.1f V", (double)f.i1, (double)f.vrms1);
	shell_print(sh, "h3 %.3f  h5 %.3f  h7 %.3f  THD %.3f", (double)f.h3, (double)f.h5,
		    (double)f.h7, (double)f.thd);
	shell_print(sh, "phi1 %.1f deg (+ = current lags)  cos(phi1) %.3f  Q1 %.1f var",
		    (double)f.phi1_deg, (double)f.cosphi1, (double)f.q1);
	shell_print(sh, "crest %.2f  form %.2f", (double)f.crest, (double)f.form);
	return 0;
}

/*
 * cmd_stats - Print hardware TIM2 clock, DMA/ADC error counts, fast trips,
 *             completed cycles, ring overruns, and FFT invocation counts.
 *             Useful for verifying 10,240 Hz timing and zero DMA overruns.
 */
static int cmd_stats(const struct shell *sh, size_t argc, char **argv)
{
	struct sampler_stats s;
	struct protect_stats p;

	/* Print low-level hardware timer, DMA, ring, and FFT execution counters. */
	sampler_get_stats(&s);
	protect_get_stats(&p);
	shell_print(sh, "timer clock %u Hz, ARR %u, sampling rate %.3f Hz", s.timer_hz, s.arr,
		    (double)sampler_fs());
	shell_print(sh, "blocks %u  adc_err %u  dma_err %u  fast_trips %u", s.blocks, s.adc_err,
		    s.dma_err, s.fast_trips);
	shell_print(sh, "cycles %u  no-signal %u  ring overruns %u  fft runs %u", p.cycles, p.nosig,
		    p.overruns, p.feature_runs);
	return 0;
}

/* ============================================================================
 * Raw Simultaneous ADC Snapshot Export (`grid dump [n]`)
 * ============================================================================
 */

/* Static scratch arrays avoid putting 8 KB onto the 3 KB shell stack. */
static uint16_t dv[FFT_N], di[FFT_N];

/*
 * cmd_dump - Stream `n` (16..2048) filtered simultaneous ADC pairs as CSV
 *            framed between `DUMP BEGIN ...` and `DUMP END` markers.
 *            Consumed by `tools/analyze_dump.py` and `app.py` oscilloscope.
 */
static int cmd_dump(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t n = 1024;

	/* Parse optional sample window length (default 1024, max FFT_N = 2048). */
	if (argc > 1) {
		n = (uint32_t)strtoul(argv[1], NULL, 10);
	}
	if (n < 16 || n > FFT_N) {
		shell_error(sh, "n must be 16..%u", (unsigned)FFT_N);
		return -EINVAL;
	}

	/* Copy newest contiguous window safely without DMA wraparound corruption. */
	if (!sampler_copy_window(dv, di, n)) {
		shell_error(sh, "not enough samples yet, try again");
		return -EAGAIN;
	}

	/* Header carries fs, n, kv, and ki so host tools/dashboard scale counts. */
	shell_print(sh, "DUMP BEGIN fs=%.3f n=%u kv=%.6f ki=%.6f", (double)sampler_fs(),
		    (unsigned)n, (double)g_cfg.k_v, (double)cfg_ki(&g_cfg));
	/* Print raw 12-bit simultaneous (V, I) pairs in comma-separated format.
	 * Streaming via shell_print keeps UART overhead compatible with dashboards. */
	for (uint32_t k = 0; k < n; k++) {
		shell_print(sh, "%u,%u", dv[k], di[k]);
	}
	shell_print(sh, "DUMP END");
	return 0;
}

/* ============================================================================
 * Persistent NVS Fault History (`grid fault_log [clear]`)
 * ============================================================================
 */

/*
 * cmd_fault_log - Display up to 32 NVS-persisted fault records newest-first,
 *                 or erase all stored fault records when `clear` is passed.
 *                 Reads from the circular ring managed by logstore.c.
 */
static int cmd_fault_log(const struct shell *sh, size_t argc, char **argv)
{
	/* Handle `grid fault_log clear` subcommand to erase stored fault ring. */
	if (argc > 1 && strcmp(argv[1], "clear") == 0) {
		int rc = logstore_clear_faults();

		shell_print(sh, rc ? "clear failed (%d)" : "fault log cleared", rc);
		return rc;
	}
	uint32_t total = logstore_fault_count();

	/* Walk newest-first (k = 0 is most recent event, max 32 stored).
	 * Stop immediately when logstore_read_fault returns -ENOENT. */
	shell_print(sh, "fault log: %u event(s) recorded in total (newest first)", total);
	for (uint32_t k = 0; k < 32; k++) {
		struct fault_event e;

		if (logstore_read_fault(k, &e) != 0) {
			break;
		}
		/* Format single-line summary matching struct fault_event snapshot. */
		shell_print(sh, "#%u  t=%u ms  %s  | load=%s  value=%.3f  Irms=%.3f A  Ipeak=%.3f A  Vrms=%.1f V  P=%.1f W  THD=%.2f",
			    e.seq, e.t_ms, trip_reason_str((enum trip_reason)e.reason),
			    load_class_str((enum load_class)e.load_class), (double)e.value,
			    (double)e.irms, (double)e.ipeak, (double)e.vrms, (double)e.p, (double)e.thd);
	}
	return 0;
}

/* ============================================================================
 * Manual Relay Control & Trip Testing (`on`, `off`, `reset`, `trip`)
 * ============================================================================
 */

/* `grid on`: Energize relay if no protection trip is currently latched. */
static int cmd_on(const struct shell *sh, size_t argc, char **argv)
{
	/* Blocked if a fault trip is still latched; requires `grid reset`. */
	if (!protect_relay_on()) {
		shell_error(sh, "a trip is latched: use 'grid reset' after fixing the cause");
		return -EPERM;
	}
	shell_print(sh, "relay ON");
	return 0;
}

/* `grid off`: Open relay gracefully without latching a trip fault. */
static int cmd_off(const struct shell *sh, size_t argc, char **argv)
{
	/* Disconnect load cleanly without latching a trip fault. */
	protect_relay_off();
	shell_print(sh, "relay OFF");
	return 0;
}

/* `grid reset`: Clear latched trip + thermal integrators and re-energize. */
static int cmd_reset(const struct shell *sh, size_t argc, char **argv)
{
	/* Clear trip latch, zero thermal/overload counters, and close relay. */
	protect_reset();
	shell_print(sh, "trip cleared, relay ON");
	return 0;
}

/* `grid trip`: Issue manual protection trip to verify relay & flash logging. */
static int cmd_trip(const struct shell *sh, size_t argc, char **argv)
{
	/* Exercise full trip-latch + NVS fault-log pipeline manually. */
	(void)protect_trip(TRIP_MANUAL, 0.0f);
	shell_print(sh, "manual trip issued");
	return 0;
}

/* ============================================================================
 * Live Sensor Calibration (`grid cal v|i <rms_reference>`)
 * ============================================================================
 */

/*
 * cmd_cal - Calibrate `k_v` or `k_i1` against a known RMS multimeter/AFG
 *           reading using unscaled cycle count RMS (`v_cnt_rms`, `i_cnt_rms`).
 *           Note: Run `grid cfg save` afterward to persist across reboots.
 */
static int cmd_cal(const struct shell *sh, size_t argc, char **argv)
{
	struct cycle_metrics m;

	/* Require exactly `grid cal <v|i> <positive_rms_value>`. */
	if (argc != 3) {
		shell_error(sh, "usage: grid cal v <volts_rms> | grid cal i <amps_rms>");
		return -EINVAL;
	}
	float val = strtof(argv[2], NULL);

	/* Require valid mains zero-crossings before dividing by raw count RMS. */
	protect_get_snapshot(&m, NULL, NULL);
	if (!m.valid || val <= 0.0f) {
		shell_error(sh, "need a valid mains signal and a positive value");
		return -EINVAL;
	}

	if (argv[1][0] == 'v') {
		/* Guard against calibrating on noise when AC input is disconnected. */
		if (m.v_cnt_rms < 5.0f) {
			shell_error(sh, "voltage signal too small");
			return -EINVAL;
		}
		/* k_v = reference_Vrms / unscaled_ADC_count_rms. */
		g_cfg.k_v = val / m.v_cnt_rms;
		shell_print(sh, "k_v = %.6f V/count  (read the multimeter, then 'grid cfg save')",
			    (double)g_cfg.k_v);
	} else if (argv[1][0] == 'i') {
		/* Guard against calibrating current on an unloaded/open socket. */
		if (m.i_cnt_rms < 2.0f) {
			shell_error(sh, "current signal too small - connect a known load");
			return -EINVAL;
		}
		/* Normalize k_i1 back to 1 primary turn so `turns` stays explicit. */
		g_cfg.k_i1 = val * (float)g_cfg.turns / m.i_cnt_rms;
		shell_print(sh, "k_i1 = %.6f A/count at 1 turn  (turns = %u)", (double)g_cfg.k_i1,
			    (unsigned)g_cfg.turns);
	} else {
		return -EINVAL;
	}
	return 0;
}

/* ============================================================================
 * Runtime Configuration Table (`grid cfg show|set|save|default`)
 * ============================================================================
 */

/* Field type tags & reflection macros for generic struct app_cfg editing. */
enum ft { T_F, T_U };
struct field {
	const char *name;
	enum ft t;
	size_t off;
};
#define FF(n) { #n, T_F, offsetof(struct app_cfg, n) }
#define FU(n) { #n, T_U, offsetof(struct app_cfg, n) }

/* Reflection table mapping string field names to struct app_cfg offsets.
 * Grouping:
 *   - Calibration & boot: k_v, k_i1, turns, invert_i, auto_on
 *   - Protection limits : i_peak_limit, i_rms_limit, rms_cycles, i_rated,
 *                         e_max, v_high, v_low, banned_mask
 *   - NILM & tracker    : t_min_irms .. thd_max_h */
static const struct field fields[] = {
	FF(k_v), FF(k_i1), FU(turns), FU(invert_i), FU(auto_on),
	FF(i_peak_limit), FF(i_rms_limit), FU(rms_cycles), FF(i_rated), FF(e_max),
	FF(v_high), FF(v_low), FU(banned_mask),
	FF(t_min_irms), FF(t_thd_res), FF(t_pf_res), FF(t_thd_smps), FF(t_h3_smps),
	FF(t_inrush_motor), FF(t_event_w), FF(t_eps_a),
	FU(steady_cycles), FU(fft_interval), FU(debounce), FU(thd_max_h),
};

/*
 * show_field - Format and print one configuration field from g_cfg using its
 *              reflection metadata entry (`T_F` float vs `T_U` uint32_t).
 */
static void show_field(const struct shell *sh, const struct field *f)
{
	const uint8_t *base = (const uint8_t *)&g_cfg;

	/* Dispatch print format based on field type tag (float vs. uint32_t). */
	if (f->t == T_F) {
		shell_print(sh, "  %-16s = %.6g", f->name, (double)*(const float *)(base + f->off));
	} else {
		shell_print(sh, "  %-16s = %u", f->name, *(const uint32_t *)(base + f->off));
	}
}

/*
 * cmd_cfg - Inspect, mutate, reset to defaults, or persist `g_cfg` to NVS.
 *
 * Subcommands:
 *   grid cfg show              - Print all 25 active runtime fields
 *   grid cfg set <name> <val>  - Mutate RAM parameter & clamp safe bounds
 *   grid cfg save              - Write CRC-32 protected g_cfg to flash
 *   grid cfg default           - Reload compiled defaults into RAM only
 */
static int cmd_cfg(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		shell_error(sh, "usage: grid cfg show | set <name> <value> | save | default");
		return -EINVAL;
	}

	/* `grid cfg show`: print all 25 active runtime fields. */
	if (strcmp(argv[1], "show") == 0) {
		for (size_t k = 0; k < ARRAY_SIZE(fields); k++) {
			show_field(sh, &fields[k]);
		}
		return 0;
	}

	/* `grid cfg default`: restore RAM defaults (requires `save` to persist). */
	if (strcmp(argv[1], "default") == 0) {
		cfg_defaults(&g_cfg);
		shell_print(sh, "defaults loaded (not saved yet)");
		return 0;
	}

	/* `grid cfg save`: commit g_cfg with CRC-32 into NVS internal flash. */
	if (strcmp(argv[1], "save") == 0) {
		int rc = logstore_save_cfg(&g_cfg);

		shell_print(sh, rc ? "save failed (%d)" : "configuration saved to flash", rc);
		return rc;
	}

	/* `grid cfg set <name> <value>`: mutate field and clamp critical bounds. */
	if (strcmp(argv[1], "set") == 0 && argc == 4) {
		for (size_t k = 0; k < ARRAY_SIZE(fields); k++) {
			if (strcmp(argv[2], fields[k].name) != 0) {
				continue;
			}
			uint8_t *base = (uint8_t *)&g_cfg;

			/* Parse string argument as float or base-auto uint32_t. */
			if (fields[k].t == T_F) {
				*(float *)(base + fields[k].off) = strtof(argv[3], NULL);
			} else {
				*(uint32_t *)(base + fields[k].off) = (uint32_t)strtoul(argv[3], NULL, 0);
			}

			/* Clamp critical integer counts to safe, non-degenerate ranges:
			 *   - turns [1..50] prevents divide-by-zero in cfg_ki()
			 *   - thd_max_h [2..50] keeps harmonics below 5.12 kHz Nyquist
			 *   - steady_cycles >= 2, fft_interval/debounce/rms_cycles >= 1 */
			if (g_cfg.turns < 1) { g_cfg.turns = 1; }
			if (g_cfg.turns > 50) { g_cfg.turns = 50; }
			if (g_cfg.thd_max_h < 2) { g_cfg.thd_max_h = 2; }
			if (g_cfg.thd_max_h > 50) { g_cfg.thd_max_h = 50; }
			if (g_cfg.steady_cycles < 2) { g_cfg.steady_cycles = 2; }
			if (g_cfg.fft_interval < 1) { g_cfg.fft_interval = 1; }
			if (g_cfg.debounce < 1) { g_cfg.debounce = 1; }
			if (g_cfg.rms_cycles < 1) { g_cfg.rms_cycles = 1; }
			show_field(sh, &fields[k]);
			return 0;
		}
		shell_error(sh, "unknown field '%s' (see: grid cfg show)", argv[2]);
		return -EINVAL;
	}
	shell_error(sh, "usage: grid cfg show | set <name> <value> | save | default");
	return -EINVAL;
}

/* ============================================================================
 * Appliance Policy Enforcement (`grid policy show|ban|allow|clear`)
 * ============================================================================
 */

/*
 * class_from_name - Map CLI policy class keyword (`resistive`, `smps`,
 *                   `motor`, `unknown`) to its enum load_class bit index.
 *                   Returns -1 on unrecognized class name.
 */
static int class_from_name(const char *s)
{
	if (strcmp(s, "resistive") == 0) { return LOAD_RESISTIVE; }
	if (strcmp(s, "smps") == 0)      { return LOAD_SMPS; }
	if (strcmp(s, "motor") == 0)     { return LOAD_MOTOR; }
	if (strcmp(s, "unknown") == 0)   { return LOAD_UNKNOWN; }
	return -1;
}

/*
 * cmd_policy - View or mutate `g_cfg.banned_mask` to auto-trip on banned loads.
 *              Bit `(1 << enum load_class)` triggers TRIP_POLICY in dsp_task.c.
 */
static int cmd_policy(const struct shell *sh, size_t argc, char **argv)
{
	/* Update banned_mask bits or validate `show` invocation. */
	if (argc >= 2 && strcmp(argv[1], "clear") == 0) {
		g_cfg.banned_mask = 0;
	} else if (argc == 3 && (strcmp(argv[1], "ban") == 0 || strcmp(argv[1], "allow") == 0)) {
		int c = class_from_name(argv[2]);

		if (c < 0) {
			shell_error(sh, "class must be: resistive | smps | motor | unknown");
			return -EINVAL;
		}
		/* Set or clear `(1 << class)` bit inside policy mask. */
		if (argv[1][0] == 'b') {
			g_cfg.banned_mask |= (1u << c);
		} else {
			g_cfg.banned_mask &= ~(1u << c);
		}
	} else if (argc != 2 || strcmp(argv[1], "show") != 0) {
		shell_error(sh, "usage: grid policy show | ban <class> | allow <class> | clear");
		return -EINVAL;
	}

	/* Print human-readable list of currently banned appliance classes.
	 * Displays `(none)` when banned_mask has no class bits set. */
	shell_print(sh, "banned classes:");
	bool any = false;

	for (int c = 0; c < LOAD_CLASS_COUNT; c++) {
		if ((g_cfg.banned_mask >> c) & 1u) {
			shell_print(sh, "  %s", load_class_str((enum load_class)c));
			any = true;
		}
	}
	if (!any) {
		shell_print(sh, "  (none)");
	}
	return 0;
}

/* ============================================================================
 * Shell Help & Zephyr Command Registration
 * ============================================================================
 */

/* `grid help`: Print interactive command reference on UART terminal. */
static int cmd_help(const struct shell *sh, size_t argc, char **argv)
{
	/* Print concise reference of all `grid` subcommands plus `kernel threads`. */
	shell_print(sh,
		"grid status              live power numbers, relay and load class\n"
		"grid feat                FFT features (harmonics, THD, phase)\n"
		"grid stats               sampler and thread statistics\n"
		"grid dump [n]            raw samples as CSV (for tools/analyze_dump.py)\n"
		"grid fault_log [clear]   trip history stored in flash\n"
		"grid on | off | reset    relay control (reset clears a latched trip)\n"
		"grid trip                manual trip (test)\n"
		"grid cal v <V>           calibrate voltage against a multimeter\n"
		"grid cal i <A>           calibrate current against a known load\n"
		"grid cfg show|set|save|default   settings and thresholds\n"
		"grid policy show|ban|allow|clear <resistive|smps|motor|unknown>\n"
		"kernel threads           thread priorities, stack and CPU use");
	return 0;
}

/* Register `grid <subcommand>` dispatch table with Zephyr shell subsystem.
 * Minimum/maximum argument counts enforce CLI validation before handlers run:
 *   - SHELL_CMD_ARG(name, subcmd, help, handler, mandatory_args, optional_args)
 *   - `dump` accepts optional sample count `n` (1 mandatory + 1 optional).
 *   - `cfg` takes 2 mandatory args + up to 2 optional (`set <field> <val>`). */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_grid,
	SHELL_CMD_ARG(help, NULL, "list commands", cmd_help, 1, 0),
	SHELL_CMD_ARG(status, NULL, "live status", cmd_status, 1, 0),
	SHELL_CMD_ARG(feat, NULL, "FFT features", cmd_feat, 1, 0),
	SHELL_CMD_ARG(stats, NULL, "statistics", cmd_stats, 1, 0),
	SHELL_CMD_ARG(dump, NULL, "dump [n]: raw samples", cmd_dump, 1, 1),
	SHELL_CMD_ARG(fault_log, NULL, "fault_log [clear]", cmd_fault_log, 1, 1),
	SHELL_CMD_ARG(on, NULL, "relay on", cmd_on, 1, 0),
	SHELL_CMD_ARG(off, NULL, "relay off", cmd_off, 1, 0),
	SHELL_CMD_ARG(reset, NULL, "clear trip, relay on", cmd_reset, 1, 0),
	SHELL_CMD_ARG(trip, NULL, "manual trip", cmd_trip, 1, 0),
	SHELL_CMD_ARG(cal, NULL, "cal v|i <value>", cmd_cal, 3, 0),
	SHELL_CMD_ARG(cfg, NULL, "cfg show|set|save|default", cmd_cfg, 2, 2),
	SHELL_CMD_ARG(policy, NULL, "policy show|ban|allow|clear", cmd_policy, 2, 1),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(grid, &sub_grid, "Grid monitor commands", NULL);
