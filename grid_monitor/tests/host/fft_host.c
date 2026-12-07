/*
 * fft_host.c - Standalone host-side radix-2 Cooley-Tukey FFT stand-in.
 *
 * Purpose:
 *   Allows `make -C grid_monitor/tests/host test` to run without downloading
 *   or compiling the external CMSIS-DSP repository, while producing the exact
 *   packed real-FFT output layout expected by `dsp.c`:
 *     out[0] = Re X[0] (DC), out[1] = Re X[N/2] (Nyquist),
 *     out[2k] = Re X[k], out[2k+1] = Im X[k] for k = 1 .. N/2 - 1.
 *
 * Complexity:
 *   O(N log N) iterative decimation-in-time radix-2 FFT over N = 2048 points,
 *   computed in double precision and cast back to float32 CMSIS layout.
 */
#include <math.h>
#include <stdlib.h>
#include "dsp.h"

/* No precomputed twiddle tables needed for the direct host DFT/FFT. */
void fft_port_init(void) {}

void fft_port_rfft(float *in, float *out)
{
	const int N = FFT_N;

	/* Allocate double-precision complex scratch arrays for full accuracy. */
	double *re = malloc(sizeof(double) * N), *im = malloc(sizeof(double) * N);

	/* Load real time-domain samples with zero imaginary component. */
	for (int k = 0; k < N; k++) {
		re[k] = in[k];
		im[k] = 0.0;
	}

	/* ---- Stage 1: In-place bit-reversal permutation ---- */
	/* Reorders time samples so butterfly stages execute sequentially in place. */
	for (int i = 1, j = 0; i < N; i++) {
		int bit = N >> 1;

		/* Propagate carry left-to-right across the bit-reversed index `j`. */
		for (; j & bit; bit >>= 1) {
			j ^= bit;
		}
		j ^= bit;
		if (i < j) {
			double t = re[i]; re[i] = re[j]; re[j] = t;
			t = im[i]; im[i] = im[j]; im[j] = t;
		}
	}

	/* ---- Stage 2: Iterative decimation-in-time radix-2 butterflies ---- */
	/* Merge sub-DFTs of size 2, 4, 8, ..., N using twiddle factor W_len^k. */
	for (int len = 2; len <= N; len <<= 1) {
		double ang = -2.0 * M_PI / len;

		for (int i = 0; i < N; i += len) {
			for (int k = 0; k < len / 2; k++) {
				/* Compute twiddle W = cos(ang*k) + j*sin(ang*k). */
				double wr = cos(ang * k), wi = sin(ang * k);
				int a = i + k, b = i + k + len / 2;

				/* Complex multiply lower leg by twiddle factor W. */
				double xr = re[b] * wr - im[b] * wi;
				double xi = re[b] * wi + im[b] * wr;

				/* Store butterfly outputs in place. */
				re[b] = re[a] - xr; im[b] = im[a] - xi;
				re[a] += xr;        im[a] += xi;
			}
		}
	}

	/* ---- Stage 3: Pack positive-frequency bins in CMSIS RFFT format ---- */
	/* Because input is purely real, negative bins are conjugate symmetric;
	 * CMSIS packs real Nyquist bin X[N/2] into out[1] alongside DC out[0]. */
	out[0] = (float)re[0];
	out[1] = (float)re[N / 2];
	for (int k = 1; k < N / 2; k++) {
		out[2 * k] = (float)re[k];
		out[2 * k + 1] = (float)im[k];
	}
	free(re);
	free(im);
}
