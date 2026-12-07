/*
 * sampler.h - Hardware-synchronized dual-ADC, TIM2-triggered, circular-DMA
 *             acquisition interface for STM32F446RE (sampler.c).
 *
 * Acquisition Architecture:
 *   - TIM2 TRGO fires simultaneous conversions on ADC1 (PA0) and ADC2 (PA1)
 *     at 10,240 Hz (0.0 deg inter-channel hardware phase skew).
 *   - STM32 Dual DMA Mode 2 packs each simultaneous pair into one 32-bit word:
 *       bits [15:0]  = Voltage (ADC1)
 *       bits [31:16] = Current (ADC2)
 *   - DMA2 Stream 0 raises half/full-transfer IRQs every BLOCK_SAMPLES (16),
 *     passing filtered samples into ring[4096] and signaling sampler_blk_sem.
 */
#ifndef SAMPLER_H_
#define SAMPLER_H_

#include <zephyr/kernel.h>
#include <stdint.h>
#include <stdbool.h>
#include "app.h"

/* Diagnostic counters exposed via `grid stats` shell command. */
struct sampler_stats {
	uint32_t blocks;     /* Total 16-sample DMA half/full blocks processed */
	uint32_t adc_err;    /* HAL_ADC_ErrorCallback invocations              */
	uint32_t dma_err;    /* DMA transfer error count                       */
	uint32_t fast_trips; /* ISR-level instantaneous peak/clip trip events  */
	uint32_t timer_hz;   /* Computed TIM2 input clock frequency (Hz)       */
	uint32_t arr;        /* TIM2 auto-reload register value (period - 1)   */
};

/* Binary semaphore signaled by DMA ISR every BLOCK_SAMPLES (1.5625 ms). */
extern struct k_sem sampler_blk_sem;

/* Configure GPIOA analog pins, TIM2 TRGO, ADC1+ADC2 Dual Mode 2, and DMA2. */
int      sampler_init(void);

/* Prime IIR filter state, start slave ADC2, master DMA, and TIM2 trigger. */
int      sampler_start(void);

/* Return exact realized sampling rate (timer_hz / (arr + 1)) in Hz. */
float    sampler_fs(void);

/* Atomic monotonic count of total sample pairs written into ring[]. */
uint32_t sampler_widx(void);

/* Read packed 32-bit filtered sample at monotonic index (masked to ring). */
uint32_t sampler_ring_at(uint32_t idx);  /* word: low=voltage, high=current */

/* Lock-free snapshot copy of the newest n samples; returns false on overrun. */
bool     sampler_copy_window(uint16_t *v, uint16_t *i, uint32_t n);

/* Runtime ISR limit setters updated by Priority-0 protect_thread. */
void     sampler_set_ofs_i(int32_t counts);
void     sampler_set_peak_counts(int32_t counts);
void     sampler_fast_enable(bool on);

/* Snapshot diagnostic counters for shell/dashboard reporting. */
void     sampler_get_stats(struct sampler_stats *s);

#endif /* SAMPLER_H_ */
