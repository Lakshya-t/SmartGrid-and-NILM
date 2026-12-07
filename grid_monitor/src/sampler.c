/*
 * sampler.c - Hardware-synchronized dual-ADC, TIM2-triggered, circular-DMA
 *             acquisition engine for STM32F446RE.
 *
 * Signal Pipeline:
 *   1. TIM2 TRGO emits a hardware update pulse at 10,240 Hz (exact clock
 *      derived dynamically from APB1 PCLK1 prescaler).
 *   2. ADC1 (master, PA0 = IN0, Voltage) and ADC2 (slave, PA1 = IN1, Current)
 *      execute in Dual Regular-Simultaneous mode (`ADC_DUALMODE_REGSIMULT`),
 *      latching V and I on the exact same clock edge (0.0 deg phase skew).
 *   3. STM32 Dual DMA Mode 2 (`ADC_DMAACCESSMODE_2`) packs each simultaneous
 *      pair into one 32-bit word (ADC1 in bits 15..0, ADC2 in bits 31..16)
 *      and transfers it via DMA2 Stream 0 into `dma_buf[2 * BLOCK_SAMPLES]`.
 *      (Note: Mode 1 caused ADC2 to read zero and trigger false trips.)
 *   4. DMA Half-Transfer and Transfer-Complete IRQs invoke `block_done()` every
 *      16 samples (1.5625 ms), which:
 *        - Applies an identical fixed-point IIR low-pass filter to V and I
 *        - Writes packed filtered samples to lock-free `ring[4096]`
 *        - Signals `sampler_blk_sem` for Priority-0 `protect_thread`
 *        - Executes an integer-only instantaneous peak/clip trip check
 *
 * Driver Choice:
 *   Zephyr's generic ADC/DMA APIs do not expose STM32 Dual Regular-Simultaneous
 *   Mode 2, so STM32Cube HAL is invoked directly (selected via Kconfig).
 */
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <stm32f4xx_hal.h>
#include "sampler.h"
#include "protect.h"

LOG_MODULE_REGISTER(sampler, LOG_LEVEL_INF);

/* 12-bit ADC rail saturation guard bands: hitting 0..5 or 4090..4095 on the
 * current channel indicates severe overload / sensor clipping -> fast trip. */
#define CLIP_LO 6      /* Current channel at negative rail = clipping */
#define CLIP_HI 4089   /* Current channel at positive rail = clipping */

/* Binary semaphore given every 16-sample DMA half/full block (1.5625 ms). */
K_SEM_DEFINE(sampler_blk_sem, 0, 1);

/* STM32 HAL peripheral handles owned exclusively by this module. */
static ADC_HandleTypeDef hadc1, hadc2;
static DMA_HandleTypeDef hdma_adc1;
static TIM_HandleTypeDef htim2;

/* Ping-pong DMA buffer: first half [0..15], second half [16..31].
 * 4-byte aligned for single-cycle 32-bit word DMA transfers. */
static uint32_t dma_buf[2 * BLOCK_SAMPLES] __aligned(4);

/* Circular 4096-sample (~400 ms) lock-free history ring of packed V|I words.
 * Power-of-two size enables fast bitmask wrapping in ISR and reader loops. */
static uint32_t ring[RING_SAMPLES];
static volatile uint32_t widx;

/* Runtime ISR thresholds updated by Priority-0 protect_thread (integer-only). */
static volatile int32_t ofs_i = 2048;     /* Mid-rail DC bias (~1.65 V)      */
static volatile int32_t peak_cnt = 1900;  /* Max allowed |i - ofs_i| counts  */
static volatile bool fast_en;             /* Armed once relay is energized   */

/* Diagnostic statistics and realized TIM2 sampling frequency. */
static struct sampler_stats stats;
static float fs_actual = FS_NOMINAL_HZ;

/*
 * Balanced Dual-Channel IIR Low-Pass Filter State:
 *   y[n] = y[n-1] + ((x[n] - y[n-1]) >> IIR_SHIFT)
 *
 * With IIR_SHIFT = 2 (alpha = 0.25) at fs = 10,240 Hz:
 *   - Effective -3 dB cutoff fc ~ 540 Hz (passes harmonics up to ~10th while
 *     attenuating high-frequency switching noise and contact-bounce EMI).
 *   - Phase lag at 50 Hz (~5 deg) is applied identically to BOTH V and I,
 *     so the relative V-I phase angle (and thus P and PF) is preserved exactly.
 *   - Pure integer bit-shift arithmetic obeys Zephyr's no-FPU-in-ISR rule.
 */
#define IIR_SHIFT 2
static int32_t iir_v;   /* Voltage channel IIR filter accumulator (counts) */
static int32_t iir_i;   /* Current channel IIR filter accumulator (counts) */

/* ============================================================================
 * DMA Interrupt Path (Runs Every 16 Samples = 1.5625 ms, Integer-Only)
 * ============================================================================
 */

/*
 * block_done - Process one 16-sample DMA half-buffer inside interrupt context.
 *              Filters V and I symmetrically, writes packed words into ring[],
 *              wakes protect_thread, and triggers sub-2ms fast trip on overload.
 */
static void block_done(const uint32_t *blk)
{
	/* Cache volatile limits locally for the 16-iteration ISR loop. */
	uint32_t w = widx;
	int32_t ofs = ofs_i;
	int32_t pk = peak_cnt;
	int32_t worst = 0;
	bool trip = false;

	for (uint32_t k = 0; k < BLOCK_SAMPLES; k++) {
		/* Unpack simultaneous 32-bit word: low 16 bits = ADC1 (V),
		 * high 16 bits = ADC2 (I). */
		uint32_t s = blk[k];
		int32_t v_raw = (int32_t)(s & 0xFFFFu);
		int32_t c = (int32_t)((s >> 16) & 0xFFFFu);

		/* Apply identical single-pole IIR low-pass filter to V and I. */
		iir_v += (v_raw - iir_v) >> IIR_SHIFT;
		iir_i += (c     - iir_i) >> IIR_SHIFT;

		/* Re-pack filtered V and I into 32-bit word and store into circular
		 * ring (power-of-two mask avoids modulo division in ISR). */
		uint32_t filtered = ((uint32_t)(iir_i & 0xFFFFu) << 16)
				  |  ((uint32_t)(iir_v & 0xFFFFu));
		ring[(w + k) & (RING_SAMPLES - 1u)] = filtered;

		/* Compute filtered current excursion from bias midpoint. */
		int32_t d = iir_i - ofs;
		if (d < 0) {
			d = -d;
		}

		/* Trip if filtered excursion exceeds peak_cnt OR raw ADC2 hit rail.
		 * Checking raw `c` against CLIP_LO/HI catches instantaneous rail hits
		 * without waiting for the IIR filter to slew all the way to the rail. */
		if (d > pk || c < CLIP_LO || c > CLIP_HI) {
			trip = true;
			if (d > worst) {
				worst = d;
			}
		}
	}

	/* Publish updated write index with release semantics before waking thread. */
	__atomic_store_n(&widx, w + BLOCK_SAMPLES, __ATOMIC_RELEASE);
	stats.blocks++;
	k_sem_give(&sampler_blk_sem);

	/* If relay is energized and an over-current/clipping sample occurred,
	 * open the relay immediately inside the ISR (< 1.56 ms worst case). */
	if (trip && fast_en) {
		stats.fast_trips++;
		protect_fast_trip(worst);
	}
}

/* HAL callback invoked when DMA fills the first half of dma_buf [0..15]. */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
	ARG_UNUSED(hadc);
	block_done(&dma_buf[0]);
}

/* HAL callback invoked when DMA fills the second half of dma_buf [16..31]. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	ARG_UNUSED(hadc);
	block_done(&dma_buf[BLOCK_SAMPLES]);
}

/* HAL callback invoked on ADC overrun or hardware error. */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
	ARG_UNUSED(hadc);
	stats.adc_err++;
}

/* Zephyr direct ISR wrapper forwarding DMA2 Stream 0 IRQ to STM32 HAL. */
static void dma_isr(const void *arg)
{
	ARG_UNUSED(arg);
	HAL_DMA_IRQHandler(&hdma_adc1);
}

/* Zephyr direct ISR wrapper servicing shared ADC1/ADC2/ADC3 IRQ line. */
static void adc_isr(const void *arg)
{
	ARG_UNUSED(arg);
	/* ADC1/ADC2/ADC3 share one interrupt line: serve both active ADCs. */
	HAL_ADC_IRQHandler(&hadc1);
	HAL_ADC_IRQHandler(&hadc2);
}

/* ============================================================================
 * Hardware Peripheral Initialization (Clocks, GPIO, TIM2, DMA2, ADC1 & ADC2)
 * ============================================================================
 */

/*
 * tim2_clock_hz - Derive actual TIM2 input clock frequency from RCC registers.
 *                 Accounts for APB1 prescaler doubling rule on STM32F4.
 */
static uint32_t tim2_clock_hz(void)
{
	/* STM32F4 RCC APB1 prescaler decoding table (bits PPRE1[2:0]). */
	static const uint8_t shift[8] = { 0, 0, 0, 0, 1, 2, 3, 4 };
	uint32_t hclk = sys_clock_hw_cycles_per_sec();
	uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
	uint32_t pclk1 = hclk >> shift[ppre1];

	/* Per STM32F4 clock tree rules, APB1 timers (TIM2) run at 2 x PCLK1
	 * whenever the APB1 prescaler is not 1 (ppre1 >= 4). */
	return (ppre1 < 4u) ? pclk1 : pclk1 * 2u;
}

/*
 * sampler_init - Configure GPIOA analog inputs, TIM2 TRGO sample clock,
 *                DMA2 Stream 0 circular buffer, ADC1/ADC2 Dual Mode 2, and IRQs.
 */
int sampler_init(void)
{
	/* ---- 1. Enable peripheral bus clocks ---- */
	/* Power on GPIOA, ADC1/ADC2, DMA2 (AHB1), and TIM2 (APB1). */
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_ADC1_CLK_ENABLE();
	__HAL_RCC_ADC2_CLK_ENABLE();
	__HAL_RCC_DMA2_CLK_ENABLE();
	__HAL_RCC_TIM2_CLK_ENABLE();

	/* ---- 2. Configure PA0 (ADC1_IN0) and PA1 (ADC2_IN1) as pure analog ---- */
	/* Disables digital Schmitt trigger & pull resistors for clean analog reads. */
	GPIO_InitTypeDef gi = {0};

	gi.Pin = GPIO_PIN_0 | GPIO_PIN_1;
	gi.Mode = GPIO_MODE_ANALOG;
	gi.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &gi);

	/* ---- 3. Configure TIM2 update event -> TRGO at 10,240 Hz ---- */
	uint32_t tclk = tim2_clock_hz();
	/* Round divider to nearest integer to minimize fs drift from 10,240 Hz. */
	uint32_t period = (uint32_t)((tclk + (uint32_t)(FS_NOMINAL_HZ / 2.0f)) /
				     (uint32_t)FS_NOMINAL_HZ);

	/* Store clock diagnostics and exact realized sampling frequency. */
	stats.timer_hz = tclk;
	stats.arr = period - 1u;
	fs_actual = (float)tclk / (float)period;

	/* Prescaler = 0 gives finest possible period resolution on 32-bit TIM2. */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 0;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = period - 1u;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
		return -EIO;
	}

	/* Route TIM2 Update Event directly to TRGO so ADC1 converts hardware-timed
	 * with zero interrupt latency jitter. */
	TIM_MasterConfigTypeDef mc = {0};

	mc.MasterOutputTrigger = TIM_TRGO_UPDATE;
	mc.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &mc) != HAL_OK) {
		return -EIO;
	}

	/* ---- 4. Configure DMA2 Stream 0 Channel 0 (32-bit circular words) ---- */
	/* Direct-mode word transfers copy ADC_CDR (packed ADC2|ADC1) to dma_buf. */
	hdma_adc1.Instance = DMA2_Stream0;
	hdma_adc1.Init.Channel = DMA_CHANNEL_0;
	hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
	hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
	hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
	hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
	hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
	hdma_adc1.Init.Mode = DMA_CIRCULAR;
	hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
	hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
	if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
		return -EIO;
	}

	/* ---- 5. Configure ADC1 (Master, Voltage on PA0 / Channel 0) ---- */
	/* Triggered on rising edge of TIM2_TRGO; issues continuous DMA requests. */
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
	hadc1.Init.Resolution = ADC_RESOLUTION_12B;
	hadc1.Init.ScanConvMode = DISABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
	hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.NbrOfConversion = 1;
	hadc1.Init.DMAContinuousRequests = ENABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	__HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
	if (HAL_ADC_Init(&hadc1) != HAL_OK) {
		return -EIO;
	}

	/* 56-cycle sample time balances low source-impedance settling with speed. */
	ADC_ChannelConfTypeDef ch = {0};

	ch.Channel = ADC_CHANNEL_0;
	ch.Rank = 1;
	ch.SamplingTime = ADC_SAMPLETIME_56CYCLES;
	if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK) {
		return -EIO;
	}

	/* ---- 6. Configure ADC2 (Slave, Current on PA1 / Channel 1) ---- */
	/* Slave ADC2 disables its own external trigger & DMA requests because it
	 * is triggered synchronously by master ADC1 via Dual MultiMode logic. */
	hadc2.Instance = ADC2;
	hadc2.Init = hadc1.Init;
	hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	hadc2.Init.DMAContinuousRequests = DISABLE;
	if (HAL_ADC_Init(&hadc2) != HAL_OK) {
		return -EIO;
	}
	ch.Channel = ADC_CHANNEL_1;
	if (HAL_ADC_ConfigChannel(&hadc2, &ch) != HAL_OK) {
		return -EIO;
	}

	/* ---- 7. Dual Regular-Simultaneous Mode + DMA Access Mode 2 ---- */
	/* CRITICAL FIX: ADC_DMAACCESSMODE_2 packs ADC1 (low 16b) and ADC2
	 * (high 16b) into one 32-bit CDR word per TIM2 trigger. Mode 1 caused
	 * ADC2 reads to drop to 0 and flood false clipping trips. */
	ADC_MultiModeTypeDef mm = {0};

	mm.Mode = ADC_DUALMODE_REGSIMULT;
	mm.DMAAccessMode = ADC_DMAACCESSMODE_2;
	mm.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_5CYCLES;

	if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &mm) != HAL_OK) {
		return -EIO;
	}

	/* ---- 8. Register DMA and ADC IRQs with Zephyr interrupt dispatcher ---- */
	/* Priority 1 for DMA ensures block completion preempts normal threads. */
	IRQ_CONNECT(DMA2_Stream0_IRQn, 1, dma_isr, NULL, 0);
	irq_enable(DMA2_Stream0_IRQn);
	IRQ_CONNECT(ADC_IRQn, 2, adc_isr, NULL, 0);
	irq_enable(ADC_IRQn);

	LOG_INF("sampler: TIM2 clock %u Hz, ARR %u, fs %d Hz",
		stats.timer_hz, stats.arr, (int)(fs_actual + 0.5f));
	return 0;
}

/*
 * sampler_start - Seed IIR filter accumulators and enable ADC2, MultiMode DMA,
 *                 and TIM2 trigger in strict slave-before-master order.
 */
int sampler_start(void)
{
	/* Seed IIR filter states at mid-rail to prevent a startup step transient. */
	iir_v = 2048;
	iir_i = (ofs_i > 0) ? ofs_i : 2048;

	/* Start slave ADC2 first, then master ADC1 MultiMode DMA, then TIM2 clock.
	 * Starting TIM2 last guarantees no triggers fire before DMA is armed. */
	if (HAL_ADC_Start(&hadc2) != HAL_OK) {
		return -EIO;
	}
	if (HAL_ADCEx_MultiModeStart_DMA(&hadc1, dma_buf, 2 * BLOCK_SAMPLES) != HAL_OK) {
		return -EIO;
	}
	if (HAL_TIM_Base_Start(&htim2) != HAL_OK) {
		return -EIO;
	}
	return 0;
}

/* ============================================================================
 * Thread-Safe Ring & Parameter Accessors
 * ============================================================================
 */

/* Return exact realized TIM2 sample frequency in Hz. */
float sampler_fs(void)
{
	return fs_actual;
}

/* Atomically load monotonic ring write cursor with acquire ordering. */
uint32_t sampler_widx(void)
{
	/* Acquire barrier pairs with release store in block_done(). */
	return __atomic_load_n(&widx, __ATOMIC_ACQUIRE);
}

/* Read packed 32-bit V|I sample word from circular ring buffer. */
uint32_t sampler_ring_at(uint32_t idx)
{
	/* Mask monotonic index with (RING_SAMPLES - 1) for power-of-two wrap. */
	return ring[idx & (RING_SAMPLES - 1u)];
}

/*
 * sampler_copy_window - Lock-free copy of the newest `n` simultaneous (V, I)
 *                       samples into caller buffers `v[]` and `i[]`.
 *                       Returns false if insufficient history or writer lapped.
 */
bool sampler_copy_window(uint16_t *v, uint16_t *i, uint32_t n)
{
	uint32_t e = sampler_widx();

	/* Reject request if fewer than n samples have been captured since boot. */
	if (e < n) {
		return false;
	}
	uint32_t s = e - n;

	/* Copy oldest-to-newest sample pairs out of circular ring buffer. */
	for (uint32_t k = 0; k < n; k++) {
		uint32_t w = ring[(s + k) & (RING_SAMPLES - 1u)];

		v[k] = (uint16_t)(w & 0xFFFFu);
		i[k] = (uint16_t)(w >> 16);
	}

	/* Lock-free consistency check: verify the DMA writer did not lap `s`
	 * (advance >= RING_SAMPLES - BLOCK_SAMPLES) while this copy ran. */
	return (sampler_widx() - s) <= (RING_SAMPLES - BLOCK_SAMPLES);
}

/* Update current-channel DC midpoint (counts) used by ISR peak check. */
void sampler_set_ofs_i(int32_t counts)
{
	/* Updated each mains cycle by protect_thread from tracked bias ofs_i. */
	ofs_i = counts;
}

/* Update ISR instantaneous over-current threshold (ADC counts from ofs_i). */
void sampler_set_peak_counts(int32_t counts)
{
	/* Updated each mains cycle by protect_thread from i_peak_limit / ki. */
	peak_cnt = counts;
}

/* Enable or disarm ISR fast-trip relay triggering. */
void sampler_fast_enable(bool on)
{
	/* Armed by protect_relay_on() so disconnected noise never fast-trips. */
	fast_en = on;
}

/* Copy current sampler diagnostic counters for `grid stats` / dashboard. */
void sampler_get_stats(struct sampler_stats *s)
{
	*s = stats;
}
