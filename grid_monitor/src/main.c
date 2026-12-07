/*
 * main.c - System boot orchestration for the Smart Grid Edge Monitor.
 *
 * Boot & Initialization Order (Safety-Critical):
 *   1. Load compiled-in defaults into g_cfg.
 *   2. Initialize relay GPIO in the OFF (inactive) state BEFORE enabling any
 *      ADC/DMA or threads, guaranteeing a fail-safe power-up state.
 *   3. Mount Zephyr NVS on the dedicated 256 KB storage flash partition and
 *      restore CRC-validated calibration/threshold settings if present.
 *   4. Enforce auto_on = 1 so the load energizes after bias warmup.
 *   5. Initialize and start TIM2 + Dual-ADC (Mode 2) + DMA2 circular capture.
 *   6. Release the Priority-0 protection thread via start_sem.
 *
 * Thread Priority Hierarchy (Preemptive):
 *   - Priority 0: protect_thread   (protect.c)   - Cycle math & fast trip
 *   - Priority 2: dsp_thread       (dsp_task.c)  - 2048-pt FFT & NILM tracker
 *   - Priority 5: telemetry_thread (telemetry.c) - Flash fault log & LD2 blink
 *   - Priority 5: Zephyr shell     (grid_shell.c)- Interactive 115200 UART CLI
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "app.h"
#include "sampler.h"
#include "protect.h"
#include "logstore.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	/* Step 1: Seed global configuration with known-safe defaults. */
	cfg_defaults(&g_cfg);

	/* Step 2: Configure PA8 relay output as INACTIVE (load disconnected). */
	int rc = protect_init();

	if (rc < 0) {
		LOG_ERR("Relay initialization failed: %d", rc);
		return rc;
	}

	/* Step 3: Mount NVS flash storage and overlay any saved user settings. */
	if (logstore_init() == 0) {
		if (logstore_load_cfg(&g_cfg)) {
			LOG_INF("configuration loaded from flash");
		} else {
			LOG_INF("no saved configuration, using defaults");
		}
	}

	/* Step 4: Ensure relay auto-energizes once 2048-sample bias warmup ends. */
	g_cfg.auto_on = 1;

	/* Step 5: Configure TIM2, ADC1/ADC2 simultaneous mode, and DMA2 Stream 0. */
	rc = sampler_init();

	if (rc) {
		/* Leave relay OFF if analog acquisition cannot be established. */
		LOG_ERR("sampler init failed (%d) - relay stays OFF", rc);
		return rc;
	}

	/* Begin hardware-timed conversions and circular DMA ring population. */
	rc = sampler_start();
	if (rc) {
		LOG_ERR("sampler start failed (%d) - relay stays OFF", rc);
		return rc;
	}

	/* Step 6: Unblock Priority-0 protection thread to process sample blocks. */
	protect_start();
	LOG_INF("Grid monitor running. Type: grid help");

	/* main() returns cleanly; Zephyr reclaims main stack or idles in threads. */
	return 0;
}
