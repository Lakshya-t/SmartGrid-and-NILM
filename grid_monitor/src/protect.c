/*
 * protect.c - Priority-0 preemptive protection thread, relay actuator control,
 *             zbus cycle-metrics publisher, and thread-safe telemetry snapshots.
 *
 * Thread Responsibilities:
 *   1. Wakes every 1.5625 ms on `sampler_blk_sem` (or trips TRIP_SENSOR after
 *      SENSOR_TIMEOUT_MS = 20 ms if DMA stalls).
 *   2. Converts any ISR-triggered fast peak trip (`pending_fast`) into a full
 *      floating-point `struct fault_event` on `fault_q` (since Zephyr forbids
 *      FPU operations inside ISRs).
 *   3. Feeds each (V, I) pair from `sampler.c` ring into `cycle_push()` to
 *      detect rising zero crossings and integrate per-cycle True RMS / P / Q / PF.
 *   4. Publishes each `struct cycle_metrics` over Zephyr `zbus` (`cycle_chan`)
 *      using static net_buf allocation (zero heap inside Priority-0).
 *   5. Evaluates backup peak, multi-cycle RMS overload, I^2*t thermal energy,
 *      and optional over/under-voltage window limits.
 *   6. Auto-energizes the relay once the 2048-sample bias warmup completes.
 *
 * Relay Pin Convention (see boards/nucleo_f446re.overlay):
 *   Logical "active" (1) = relay energized = LOAD ON (PA8 LOW for active-low).
 *   Logical "inactive" (0) = tripped / load OFF (PA8 HIGH).
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <math.h>
#include <string.h>
#include "protect.h"
#include "sampler.h"
#include "cycle.h"
#include <errno.h>

LOG_MODULE_REGISTER(protect, LOG_LEVEL_INF);

/* Compile-time guard: static zbus net_buf slots are 64 bytes (prj.conf). */
BUILD_ASSERT(sizeof(struct cycle_metrics) <= CONFIG_ZBUS_MSG_SUBSCRIBER_NET_BUF_STATIC_DATA_SIZE,
	     "raise CONFIG_ZBUS_MSG_SUBSCRIBER_NET_BUF_STATIC_DATA_SIZE");

/* Fail-safe watchdog timeout if DMA blocks stop arriving (~12.8 blocks). */
#define SENSOR_TIMEOUT_MS 20

/* Relay GPIO resolved from devicetree `zephyr,user { relay-gpios = ...; }`. */
static const struct gpio_dt_spec relay =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), relay_gpios);

/* Zephyr zbus channel delivering cycle_metrics to Priority-2 dsp_sub. */
ZBUS_CHAN_DEFINE(cycle_chan, struct cycle_metrics, NULL, NULL,
		 ZBUS_OBSERVERS(dsp_sub), ZBUS_MSG_INIT(0));

/* Lock-free message queue forwarding fault events to Priority-5 telemetry. */
K_MSGQ_DEFINE(fault_q, sizeof(struct fault_event), 8, 4);

/* Startup gate released by main() after sampler_start() succeeds. */
K_SEM_DEFINE(start_sem, 0, 1);

/* Atomic status flags shared safely across ISRs, threads, and UART shell. */
static atomic_t tripped;
static atomic_t relay_state;
static atomic_t last_reason;
static atomic_t g_class = ATOMIC_INIT(LOAD_UNKNOWN);
static atomic_t clear_req;       /* Signals protect_thread to zero integrators */
static atomic_t pending_fast;    /* Set by DMA ISR fast-trip path            */
static atomic_t pending_counts;  /* Worst peak ADC excursion caught by ISR   */

/* Spinlock protecting multi-field snapshot structs (`latest`, `latest_f`). */
static struct k_spinlock lock;
static struct cycle_metrics latest;
static struct features latest_f;
static struct protect_stats pstats;

/* ============================================================================
 * Relay Control & Latching Trip Logic
 * ============================================================================
 */

/*
 * protect_init - Initialize relay GPIO in fail-safe OFF state before starting
 *                ADC acquisition or RTOS worker threads.
 */
int protect_init(void)
{
	/* Verify GPIO port controller initialized cleanly in Zephyr pre-kernel. */
	if (!gpio_is_ready_dt(&relay)) {
		LOG_ERR("relay GPIO not ready");
		return -ENODEV;
	}

	/* Always configure relay INACTIVE (load OFF) at boot for fail-safety. */
	int ret = gpio_pin_configure_dt(&relay, GPIO_OUTPUT_INACTIVE);

	if (ret < 0) {
		LOG_ERR("Failed to configure relay GPIO: %d", ret);
		return ret;
	}

	/* Initialize relay & trip state atoms as disconnected and unlatched. */
	atomic_set(&relay_state, 0);
	atomic_set(&tripped, 0);

	LOG_INF("Relay initialized: OFF");
	return 0;
}

/*
 * protect_relay_on - Energize load relay unless a trip latch is active.
 *                    Arms ISR-level fast peak protection upon closure.
 */
bool protect_relay_on(void)
{
	/* Refuse to energize while a fault trip remains latched. */
	if (atomic_get(&tripped)) {
		return false;
	}

	/* Drive logical active (PA8 LOW) and arm ISR-level fast peak checks. */
	gpio_pin_set_dt(&relay, 1);
	atomic_set(&relay_state, 1);
	sampler_fast_enable(true);
	return true;
}

/*
 * protect_relay_off - Gracefully open the relay without setting a trip latch.
 */
void protect_relay_off(void)
{
	/* Manual/graceful turn-off without latching a fault trip. */
	gpio_pin_set_dt(&relay, 0);
	atomic_set(&relay_state, 0);
}

/*
 * protect_reset - Clear any latched fault trip, schedule overload/thermal
 *                 accumulator reset in protect_thread, and re-energize relay.
 */
bool protect_reset(void)
{
	/* Clear trip latch, request integrator reset in thread, and re-close. */
	atomic_set(&tripped, 0);
	atomic_set(&clear_req, 1);
	return protect_relay_on();
}

/*
 * trip_latch - ISR-safe, integer-only atomic trip latch.
 *              Opens the relay GPIO immediately before setting status atoms.
 */
static bool trip_latch(enum trip_reason r)
{
	/* Ignore automatic trips if load is already disconnected (except manual). */
	if (r != TRIP_MANUAL && !atomic_get(&relay_state)) {
		return false;
	}

	/* Compare-and-swap ensures only the first fault claims the trip latch.
	 * Subsequent faults while already tripped are suppressed cleanly. */
	if (!atomic_cas(&tripped, 0, 1)) {
		return false;
	}

	/* Open the relay FIRST: hardware safety precedes all logging/bookkeeping.
	 * On direct active-low wiring, gpio_pin_set_dt(0) drives PA8 HIGH. */
	gpio_pin_set_dt(&relay, 0);
	atomic_set(&relay_state, 0);
	atomic_set(&last_reason, r);
	return true;
}

/*
 * queue_event - Thread-context helper building a complete floating-point
 *               struct fault_event snapshot and sending it to telemetry.
 *               Non-blocking put (K_NO_WAIT) keeps Priority-0 deterministic.
 */
static void queue_event(enum trip_reason r, float value, uint16_t counts)
{
	/* Populate metadata fields that do not require spinlock protection. */
	struct fault_event ev = {
		.t_ms = k_uptime_get_32(),
		.reason = (uint8_t)r,
		.load_class = (uint8_t)atomic_get(&g_class),
		.peak_counts = counts,
		.value = value,
	};

	/* Capture consistent Vrms, Irms, Ipeak, P, and THD under spinlock. */
	k_spinlock_key_t key = k_spin_lock(&lock);

	ev.irms = latest.irms;
	ev.ipeak = latest.ipeak;
	ev.vrms = latest.vrms;
	ev.p = latest.p;
	ev.thd = latest_f.thd;
	k_spin_unlock(&lock, key);

	/* Drop rather than block Priority-0 if telemetry queue is temporarily full. */
	(void)k_msgq_put(&fault_q, &ev, K_NO_WAIT);
}

/*
 * protect_trip - Thread-context trip API: latches relay open and logs fault.
 *                Used by cycle-level RMS, peak, thermal, voltage, sensor,
 *                policy, and manual trip paths.
 */
bool protect_trip(enum trip_reason r, float value)
{
	/* Attempt atomic latch; skip duplicate logging if already tripped. */
	if (!trip_latch(r)) {
		return false;
	}
	queue_event(r, value, 0);
	return true;
}

/*
 * protect_fast_trip - ISR-safe instantaneous trip entry point from sampler.c.
 *                     Opens relay immediately and defers float log to thread.
 */
void protect_fast_trip(int32_t peak_counts)
{
	/* Called from DMA ISR: open relay via integer-only trip_latch() and defer
	 * float conversion + NVS logging to protect_thread via atomic flags. */
	if (trip_latch(TRIP_PEAK)) {
		atomic_set(&pending_counts, peak_counts);
		atomic_set(&pending_fast, 1);
	}
}

/* Return true if a protection trip is currently latched. */
bool protect_is_tripped(void)
{
	return atomic_get(&tripped) != 0;
}

/* Return true if the load relay is currently energized. */
bool protect_relay_state(void)
{
	return atomic_get(&relay_state) != 0;
}

/* Return enum trip_reason of the most recent latched fault. */
enum trip_reason protect_last_reason(void)
{
	return (enum trip_reason)atomic_get(&last_reason);
}

/* ============================================================================
 * Thread-Safe Telemetry & Feature Snapshot Accessors
 * ============================================================================
 */

/* Update latest 2048-point FFT feature snapshot under spinlock protection. */
void protect_set_features(const struct features *f)
{
	/* Called by Priority-2 dsp_task; spinlock prevents torn reads by shell. */
	k_spinlock_key_t key = k_spin_lock(&lock);

	latest_f = *f;
	k_spin_unlock(&lock, key);
}

/* Atomically publish latest debounced NILM load classification. */
void protect_set_class(enum load_class c)
{
	atomic_set(&g_class, c);
}

/*
 * protect_get_snapshot - Atomically read consistent cycle metrics, FFT
 *                        features, and NILM class for shell/dashboard output.
 */
void protect_get_snapshot(struct cycle_metrics *m, struct features *f,
			  enum load_class *c)
{
	/* Copy requested cycle & feature structs consistently under spinlock. */
	k_spinlock_key_t key = k_spin_lock(&lock);

	if (m) {
		*m = latest;
	}
	if (f) {
		*f = latest_f;
	}
	k_spin_unlock(&lock, key);
	if (c) {
		*c = (enum load_class)atomic_get(&g_class);
	}
}

/* Copy protection thread counters for `grid stats`. */
void protect_get_stats(struct protect_stats *s)
{
	*s = pstats;
}

/* Increment completed FFT feature run counter (called by dsp_task). */
void protect_count_feature_run(void)
{
	pstats.feature_runs++;
}

/* ============================================================================
 * Priority-0 Protection & Cycle-Integration Thread
 * ============================================================================
 */

/* Unblock Priority-0 protection loop after hardware sampler starts. */
void protect_start(void)
{
	k_sem_give(&start_sem);
}

/*
 * update_isr_limits - Translate calibrated i_peak_limit (A) and tracked current
 *                     DC offset into integer counts for the DMA ISR fast check.
 *                     Runs at end of each mains cycle so adaptive bias drift is
 *                     reflected immediately in the sub-2ms fast trip window.
 */
static void update_isr_limits(const struct cycle_det *d)
{
	float ki = cfg_ki(&g_cfg);
	int32_t pk = (ki > 0.0f) ? (int32_t)(g_cfg.i_peak_limit / ki) : 1900;

	/* Clamp between 8 counts (avoid noise trips) and 2040 counts (half-scale). */
	if (pk < 8) {
		pk = 8;
	}
	if (pk > 2040) {
		pk = 2040;
	}
	sampler_set_peak_counts(pk);
	sampler_set_ofs_i((int32_t)(d->ofs_i + 0.5f));
}

/*
 * protect_thread - High-priority real-time loop consuming 16-sample DMA blocks,
 *                  detecting mains cycles, publishing zbus packets, and
 *                  enforcing all multi-tier protection rules.
 *
 * Safety & Timing Guarantees:
 *   - Preempts Priority-2 FFT and Priority-5 UART/NVS threads immediately.
 *   - Uses static zbus buffers (no heap allocation in critical safety path).
 *   - Trips TRIP_SENSOR if DMA block semaphore stalls > 20 ms.
 *   - Tier 1 backup peak, Tier 2 RMS overload, Tier 3 I^2*t thermal energy,
 *     and Tier 4 voltage window run after every completed 50 Hz cycle.
 */
static void protect_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	static struct cycle_det det;
	static uint32_t over_cnt, volt_cnt;
	static float therm;
	bool auto_done = false;

	k_thread_name_set(NULL, "protection");
	cycle_init(&det);

	/* Wait until main() completes hardware initialization and starts TIM2. */
	k_sem_take(&start_sem, K_FOREVER);
	uint32_t ridx = sampler_widx();

	for (;;) {
		/* Block until DMA ISR delivers 16 samples; trip fail-safe on stall. */
		if (k_sem_take(&sampler_blk_sem, K_MSEC(SENSOR_TIMEOUT_MS)) != 0) {
			(void)protect_trip(TRIP_SENSOR, 0.0f);
			continue;
		}

		/* Drain any deferred ISR fast-trip record in safe thread context. */
		if (atomic_cas(&pending_fast, 1, 0)) {
			int32_t pc = (int32_t)atomic_get(&pending_counts);

			queue_event(TRIP_PEAK, (float)pc * cfg_ki(&g_cfg), (uint16_t)pc);
		}

		/* Reset cumulative protection counters following `grid reset`. */
		if (atomic_cas(&clear_req, 1, 0)) {
			over_cnt = 0;
			volt_cnt = 0;
			therm = 0.0f;
		}

		uint32_t w = sampler_widx();

		/* Detect ring buffer overrun if Priority-0 fell behind > 4080 samples.
		 * Resync read index to newest block to recover real-time tracking. */
		if ((w - ridx) > (RING_SAMPLES - BLOCK_SAMPLES)) {
			pstats.overruns++;
			ridx = w - BLOCK_SAMPLES;
		}

		/* Consume every newly arrived sample pair from the circular ring. */
		while (ridx != w) {
			uint32_t s = sampler_ring_at(ridx++);
			struct cycle_raw raw;
			struct cycle_metrics m;
			enum cyc_ev ev = cycle_push(&det, (uint16_t)(s & 0xFFFFu),
						    (uint16_t)(s >> 16), &raw);

			/* Continue accumulating samples until a cycle completes or times out. */
			if (ev == CYC_NONE) {
				continue;
			}

			memset(&m, 0, sizeof(m));
			m.t_ms = k_uptime_get_32();
			if (ev == CYC_DONE) {
				/* Convert raw 64-bit cycle sums into Vrms, Irms, P, S, Q, PF. */
				cycle_finish(&raw, &g_cfg, sampler_fs(), &m);
				m.t_ms = k_uptime_get_32();
				pstats.cycles++;
			} else {
				/* CYC_NOSIG: voltage signal absent for > 58.6 ms. */
				m.valid = false;
				pstats.nosig++;
			}
			m.seq = pstats.cycles + pstats.nosig;

			/* Publish latest cycle metrics for shell/dashboard and DSP thread. */
			k_spinlock_key_t key = k_spin_lock(&lock);

			latest = m;
			k_spin_unlock(&lock, key);
			(void)zbus_chan_pub(&cycle_chan, &m, K_NO_WAIT);
			update_isr_limits(&det);

			/* Skip protection evaluations when no valid mains signal exists. */
			if (!m.valid) {
				over_cnt = 0;
				volt_cnt = 0;
				continue;
			}

			/* ---- Tier 2: Sustained RMS Over-Current ---- */
			/* Requires `rms_cycles` consecutive cycles above limit to ride
			 * through brief motor/capacitor startup inrush without false trips. */
			if (m.irms > g_cfg.i_rms_limit) {
				if (++over_cnt >= g_cfg.rms_cycles) {
					(void)protect_trip(TRIP_RMS, m.irms);
				}
			} else {
				over_cnt = 0;
			}

			/* ---- Tier 1 Backup: Cycle-Level Peak Current ---- */
			if (m.ipeak > g_cfg.i_peak_limit) {
				(void)protect_trip(TRIP_PEAK, m.ipeak);
			}

			/* ---- Tier 3: I^2 * t Thermal Overload Accumulator ---- */
			/* Models conductor/winding heating proportional to (I^2 - I_rated^2)*dt. */
			if (g_cfg.i_rated > 0.0f) {
				float T = (float)m.n / sampler_fs();

				/* Accumulate excess heating energy; cool down toward zero. */
				therm += (m.irms * m.irms -
					  g_cfg.i_rated * g_cfg.i_rated) * T;
				if (therm < 0.0f) {
					therm = 0.0f;
				}
				if (therm > g_cfg.e_max) {
					(void)protect_trip(TRIP_THERMAL, therm);
				}
			}

			/* ---- Tier 4: Over/Under-Voltage Window (0 = disabled) ---- */
			/* Debounced over 3 cycles to reject single-cycle sag/swell glitches. */
			bool bad_v = (g_cfg.v_high > 0.0f && m.vrms > g_cfg.v_high) ||
				     (g_cfg.v_low > 0.0f && m.vrms < g_cfg.v_low);

			if (bad_v) {
				if (++volt_cnt >= 3) {
					(void)protect_trip(TRIP_VOLTAGE, m.vrms);
				}
			} else {
				volt_cnt = 0;
			}
		}

		/* Auto-energize relay once initial 2048-sample bias measurement settles. */
		if (!auto_done && det.warm_done) {
			auto_done = true;
			if (g_cfg.auto_on && protect_relay_on()) {
				LOG_INF("warm-up done, load energised");
			} else {
				LOG_INF("warm-up done, relay left OFF (grid on to energise)");
			}
		}
	}
}

/* Statically allocate Priority-0 protection thread (preempts DSP and Shell). */
K_THREAD_DEFINE(protect_tid, 2560, protect_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(0), 0, 0);
