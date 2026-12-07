/*
 * dsp_task.c - Priority-2 DSP & NILM classification thread.
 *
 * Execution Flow:
 *   1. Subscribes to `cycle_chan` over Zephyr `zbus` (wakes once per 50 Hz
 *      mains cycle, ~20 ms, preempted cleanly by Priority-0 protect_thread).
 *   2. Feeds cycle metrics into `tracker_on_cycle()` to track turn-on/off
 *      transients and decide when steady-state FFT analysis is needed.
 *   3. When `o.need_fft` is asserted, copies a contiguous 2048-sample (200 ms)
 *      V+I window from `sampler_copy_window()` and executes CMSIS-DSP RFFT.
 *   4. Feeds extracted features into `tracker_on_features()` for 3-cycle
 *      temporal debouncing; on `class_changed`, publishes load class and
 *      enforces `g_cfg.banned_mask` policy trips.
 *
 * Memory & Concurrency Notes:
 *   - Static 4 KB buffers `wv` and `wi` live in BSS to keep the thread stack small.
 *   - If `sampler_copy_window()` detects a DMA ring overrun mid-copy, the FFT
 *     cycle is skipped cleanly without corrupting spectral features.
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "protect.h"
#include "sampler.h"
#include "dsp.h"

LOG_MODULE_REGISTER(dsp, LOG_LEVEL_INF);

/* Static zbus message subscriber bound to cycle_chan in protect.c. */
ZBUS_MSG_SUBSCRIBER_DEFINE(dsp_sub);

/* Module-private tracker and 2048-sample capture buffers (8 KB SRAM). */
static struct tracker trk;
static uint16_t wv[FFT_N], wi[FFT_N];

/* Publish newly accepted appliance class and enforce load policy mask. */
static void announce(const struct cycle_metrics *m)
{
	enum load_class cls = trk.accepted;

	/* Update atomic load class visible to UART shell and fault logs. */
	protect_set_class(cls);

	/* Log integer-scaled summary (avoids heavy float formatting in LOG_INF). */
	LOG_INF("Load: %s  (Irms %d mA, P %d W, PF x100 %d)", load_class_str(cls),
		(int)(m->irms * 1000.0f), (int)m->p, (int)(m->pf * 100.0f));

	/* If this appliance category is banned in policy, trip the relay. */
	if ((g_cfg.banned_mask >> cls) & 1u) {
		LOG_WRN("Policy: appliance class not allowed -> trip");
		(void)protect_trip(TRIP_POLICY, (float)cls);
	}
}

static void dsp_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	const struct zbus_channel *chan;
	struct cycle_metrics m;

	k_thread_name_set(NULL, "dsp_fft");

	/* Precompute Hann window and initialize CMSIS-DSP 2048-pt RFFT tables. */
	dsp_init();
	tracker_init(&trk);

	for (;;) {
		/* Sleep until Priority-0 protect_thread publishes a cycle packet. */
		if (zbus_sub_wait_msg(&dsp_sub, &chan, &m, K_FOREVER) != 0) {
			continue;
		}
		struct tracker_out o;

		/* Step 1: Advance transient tracker; handles immediate LOAD_NONE. */
		tracker_on_cycle(&trk, &g_cfg, &m, &o);
		if (o.class_changed) {
			announce(&m);
		}

		/* Step 2: Run 2048-pt FFT when steady transition or interval hits. */
		if (o.need_fft && sampler_copy_window(wv, wi, FFT_N)) {
			struct features f;

			/* Extract harmonics, THD, and phase lag; skip update if signal
			 * fell below the 1-count noise floor mid-window. */
			if (dsp_features(wv, wi, &g_cfg, &f)) {
				f.t_ms = k_uptime_get_32();
				protect_set_features(&f);
				protect_count_feature_run();

				/* Step 3: Classify and apply 3-cycle EMI debounce. */
				tracker_on_features(&trk, &g_cfg, &m, &f, &o);
				if (o.class_changed) {
					announce(&m);
				}
			}
		}
	}
}

/* Priority-2 thread with 4 KB stack for CMSIS-DSP floating-point calls. */
K_THREAD_DEFINE(dsp_tid, 4096, dsp_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(2), 0, 0);
