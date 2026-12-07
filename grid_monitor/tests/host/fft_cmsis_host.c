/*
 * fft_cmsis_host.c - Host-PC wrapper linking the REAL ARM CMSIS-DSP library.
 *
 * Purpose:
 *   Used by `make -C grid_monitor/tests/host test-cmsis` to cross-check the
 *   stand-in radix-2 FFT (`fft_host.c`) directly against the identical
 *   `arm_rfft_fast_f32` C implementation executed on the STM32 Cortex-M4F.
 */
#include "arm_math.h"
#include "dsp.h"

/* Precomputed CMSIS-DSP real-FFT descriptor for FFT_N = 2048. */
static arm_rfft_fast_instance_f32 inst;

/* Initialize twiddle factors and bit-reversal tables once before tests. */
void fft_port_init(void) { arm_rfft_fast_init_f32(&inst, FFT_N); }

/* Run forward real-to-complex FFT matching target `fft_port.c`. */
void fft_port_rfft(float *in, float *out) { arm_rfft_fast_f32(&inst, in, out, 0); }
