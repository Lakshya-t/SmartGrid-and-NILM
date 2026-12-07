/*
 * protect.h - Priority-0 protection thread, relay latch state machine,
 *             zbus cycle-metrics publisher, and thread-safe telemetry snapshots.
 *
 * Safety Contract:
 *   - All trip functions open the relay GPIO FIRST before queuing any NVS log.
 *   - Once latched, `tripped` blocks protect_relay_on() until protect_reset()
 *     is explicitly invoked by the operator.
 */
#ifndef PROTECT_H_
#define PROTECT_H_

#include <zephyr/kernel.h>
#include <zephyr/zbus/zbus.h>
#include "app.h"

/* Zephyr zbus channel carrying one struct cycle_metrics per mains cycle. */
ZBUS_CHAN_DECLARE(cycle_chan);
ZBUS_OBS_DECLARE(dsp_sub);

/* Lock-free message queue passing fault_event records to Priority-5 telemetry. */
extern struct k_msgq fault_q;

/* Protection thread health & throughput counters (exposed via `grid stats`). */
struct protect_stats {
	uint32_t cycles;       /* Valid zero-crossing mains cycles completed   */
	uint32_t nosig;        /* Signal-loss timeouts (CYC_NOSIG)             */
	uint32_t overruns;     /* Ring buffer overruns detected by protect_thd */
	uint32_t feature_runs; /* Completed 2048-pt FFT feature extractions    */
};

/* Configure PA8 relay GPIO inactive (OFF) and clear initial latch flags. */
int  protect_init(void);

/* Unblock Priority-0 protection thread once sampler DMA is running. */
void protect_start(void);

/* Relay control API; protect_relay_on() returns false if a trip is latched. */
bool protect_relay_on(void);
void protect_relay_off(void);
bool protect_reset(void);               /* Clear trip latch & re-energise relay */

/* Thread-context trip: latches relay open first, then queues NVS fault log. */
bool protect_trip(enum trip_reason r, float value);

/* ISR-safe integer-only trip: Zephyr forbids FPU use inside ISRs.
 * Opens relay immediately; protect_thread constructs float fault_event later. */
void protect_fast_trip(int32_t peak_counts);

/* Atomic state accessors for shell, telemetry LED, and dashboard polling. */
bool protect_is_tripped(void);
bool protect_relay_state(void);
enum trip_reason protect_last_reason(void);

/* Thread-safe getters/setters synchronizing cycle, FFT, and class snapshots. */
void protect_set_features(const struct features *f);
void protect_set_class(enum load_class c);
void protect_get_snapshot(struct cycle_metrics *m, struct features *f,
			  enum load_class *c);
void protect_get_stats(struct protect_stats *s);
void protect_count_feature_run(void);

#endif /* PROTECT_H_ */
