/*
 * fft_port.c - Target ARM Cortex-M4F CMSIS-DSP real-FFT backend.
 *
 * Bridges the pure-C DSP module (dsp.h / dsp.c) to ARM's hardware-accelerated
 * `arm_rfft_fast_f32` implementation provided by Zephyr's `cmsis-dsp` module.
 * Isolated here so host PC unit tests can swap in `fft_host.c` or
 * `fft_cmsis_host.c` without changing dsp.c.
 */
#include <arm_math.h>
#include "dsp.h"

/* Precomputed twiddle-factor and bit-reversal instance for FFT_N = 2048. */
static arm_rfft_fast_instance_f32 inst;

void fft_port_init(void)
{
	/* Populate CMSIS-DSP 2048-point real FFT descriptor in RAM/ROM tables. */
	arm_rfft_fast_init_f32(&inst, FFT_N);
}

void fft_port_rfft(float *in, float *out)
{
	/* Execute forward real-to-complex FFT (ifftFlag = 0); `in` is scratch. */
	arm_rfft_fast_f32(&inst, in, out, 0);
}
