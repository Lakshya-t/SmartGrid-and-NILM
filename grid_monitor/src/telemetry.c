/*
 * telemetry.c - Priority-5 background worker for flash fault persistence and
 *               visual status indication on the Nucleo LD2 green LED (PA5).
 *
 * Design Rationale:
 *   Internal STM32 flash writes stall flash reads / erase sectors for tens of
 *   milliseconds. Running NVS persistence here at Priority 5 keeps flash I/O
 *   completely decoupled from Priority-0 protection and Priority-2 FFT DSP.
 *
 * LD2 Visual Patterns:
 *   - Slow 1 Hz blink (500 ms ON / 500 ms OFF): healthy monitoring running.
 *   - Solid ON: a protection trip is currently latched (`protect_is_tripped`).
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include "protect.h"
#include "logstore.h"

LOG_MODULE_REGISTER(telemetry, LOG_LEVEL_INF);

/* On-board Nucleo-F446RE green LED (PA5, `led0` devicetree alias). */
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static void telemetry_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	uint32_t tick = 0;

	k_thread_name_set(NULL, "telemetry");

	/* Configure LD2 LED pin as output OFF; ignore safely if board lacks led0. */
	if (gpio_is_ready_dt(&led)) {
		gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	}

	for (;;) {
		struct fault_event ev;

		/* Wait up to 250 ms for a queued fault event from protect_thread.
		 * Timeout serves as the LED heartbeat timer tick when idle. */
		if (k_msgq_get(&fault_q, &ev, K_MSEC(250)) == 0) {
			/* Commit fault snapshot into the 32-entry NVS circular log. */
			int rc = logstore_append_fault(&ev);

			LOG_WRN("TRIP: %s (value x1000 = %d)%s",
				trip_reason_str((enum trip_reason)ev.reason),
				(int)(ev.value * 1000.0f), rc ? " [log write failed]" : "");
		}

		/* Drive LD2 heartbeat / latched-trip indicator every ~250 ms tick. */
		tick++;
		if (gpio_is_ready_dt(&led)) {
			if (protect_is_tripped()) {
				/* Solid ON alerts user without needing UART serial connected. */
				gpio_pin_set_dt(&led, 1);
			} else {
				/* Bit 1 toggles every 2 * 250 ms = 500 ms half-period (1 Hz). */
				gpio_pin_set_dt(&led, (tick & 2u) ? 1 : 0);
			}
		}
	}
}

/* Priority-5 worker thread matching the UART shell priority level. */
K_THREAD_DEFINE(telemetry_tid, 3072, telemetry_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(5), 0, 0);
