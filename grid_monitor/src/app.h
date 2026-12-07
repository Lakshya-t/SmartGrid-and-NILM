/*
 * app.h - Shared data types, constants, and persistent configuration schema
 *         for the Smart Grid Edge Monitor (Micro-PMU + Sub-2ms Protection + NILM).
 *
 * Architectural role:
 *   This header forms the contract between:
 *     1. Hardware acquisition & protection (sampler.c, protect.c)
 *     2. Pure-C DSP / cycle / NILM math modules (cycle.c, dsp.c, cfg.c)
 *     3. Persistent NVS flash storage and UART shell (logstore.c, grid_shell.c)
 *     4. Host-side PC unit tests (tests/host/test_main.c)
 *
 * Design constraint:
 *   Keep this file free of Zephyr-specific headers so pure-C math modules
 *   compile unmodified on both the STM32 target and host PC test runners.
 */
#ifndef APP_H_
#define APP_H_

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * Sampling Geometry & Spectral Resolution
 * ============================================================================
 * At 50 Hz mains and 10,240 Hz sampling:
 *   - 1 mains cycle        = 204.8 samples (20.0 ms)
 *   - 1 DMA half-block     = 16 samples    (1.5625 ms -> sub-2 ms fault check)
 *   - 1 FFT window (2048)  = 10 full 50 Hz cycles (200.0 ms)
 *   - FFT bin spacing (df) = 10240 / 2048  = 5.0 Hz/bin
 *     -> 50 Hz fundamental lands on bin 10, 150 Hz (h3) on bin 30, 250 Hz on 50.
 */
#define BLOCK_SAMPLES   16u      /* Samples per DMA half-buffer (1.5625 ms)   */
#define RING_SAMPLES    4096u    /* Raw sample ring (must be power of two)    */
#define FFT_N           2048u    /* FFT window: 10 cycles of 50 Hz @ 10.24 kHz*/
#define FS_NOMINAL_HZ   10240.0f /* Nominal TIM2 TRGO dual-ADC sample rate    */

/* ============================================================================
 * NILM Appliance Classification Categories
 * ============================================================================
 * Deterministic physics-informed classes derived from steady-state THD,
 * 3rd-harmonic ratio (h3), power factor (|PF|), and startup inrush ratio.
 * Enum indices double as bit positions inside app_cfg.banned_mask.
 */
enum load_class {
	LOAD_UNKNOWN = 0,   /* Settling, insufficient signal, or ambiguous mix  */
	LOAD_NONE,          /* Standby / open socket (Irms < t_min_irms)        */
	LOAD_RESISTIVE,     /* Linear Ohmic loads: heaters, kettles, irons      */
	LOAD_SMPS,          /* Bridge-rectifier nonlinear loads: chargers, LEDs */
	LOAD_MOTOR,         /* Inductive / rotating loads: fans, pumps, motors  */
	LOAD_CLASS_COUNT
};

/* ============================================================================
 * Multi-Tier Protection Trip Reasons
 * ============================================================================
 * Recorded in atomic state and persisted to NVS flash via struct fault_event.
 * Once any trip latches, the relay remains open until an explicit reset.
 */
enum trip_reason {
	TRIP_NONE = 0,      /* Healthy operating state, no trip latched         */
	TRIP_PEAK,          /* Instantaneous over-current or ADC rail clipping  */
	TRIP_RMS,           /* Sustained RMS over-current across rms_cycles     */
	TRIP_THERMAL,       /* Long mild overload via I^2*t energy integrator   */
	TRIP_POLICY,        /* Classified appliance bit set in banned_mask      */
	TRIP_MANUAL,        /* Operator issued `grid trip` via UART shell       */
	TRIP_SENSOR,        /* DMA sample stream stalled > SENSOR_TIMEOUT_MS    */
	TRIP_VOLTAGE,       /* Over/under-voltage outside [v_low, v_high]       */
	TRIP_REASON_COUNT
};

/* Map enum codes to human-readable strings for UART shell and fault logs. */
const char *load_class_str(enum load_class c);
const char *trip_reason_str(enum trip_reason r);

/* ============================================================================
 * Per-Cycle Micro-PMU Telemetry Packet (Published over Zephyr zbus)
 * ============================================================================
 * NOTE: sizeof(struct cycle_metrics) must remain <= 64 bytes to fit inside the
 * static zbus net_buf pool (CONFIG_ZBUS_MSG_SUBSCRIBER_NET_BUF_STATIC_DATA_SIZE).
 * Enforced by BUILD_ASSERT in protect.c.
 */
struct cycle_metrics {
	uint32_t seq;        /* Monotonic cycle/no-signal sequence counter      */
	uint32_t t_ms;       /* Kernel uptime timestamp (ms) at cycle boundary  */
	bool     valid;      /* False indicates mains voltage loss (CYC_NOSIG)  */
	uint16_t n;          /* Exact sample count inside this mains cycle      */
	float    freq_hz;    /* Measured mains frequency = fs / n               */
	float    vrms, irms; /* Calibrated True RMS voltage (V) and current (A) */
	float    p, s, q;    /* Active (W), Apparent (VA), Non-active Q (var)   */
	float    pf;         /* Signed total power factor (P / S), [-1.0, 1.0]  */
	float    ipeak;      /* Maximum |i - i_mean| excursion in cycle (A)     */
	float    v_cnt_rms;  /* Unscaled voltage RMS in ADC counts (for cal v)  */
	float    i_cnt_rms;  /* Unscaled current RMS in ADC counts (for cal i)  */
	float    ofs_v, ofs_i;/* Measured DC bias midpoints (ADC counts)        */
};

/* ============================================================================
 * Spectral & Harmonic Feature Vector (Produced per 2048-pt FFT Window)
 * ============================================================================
 * Captures dimensionless power-quality ratios for 230V/50Hz and bench scaling.
 */
struct features {
	bool     valid;      /* True when V and I fundamentals exceed noise floor*/
	uint32_t t_ms;       /* Timestamp when FFT feature extraction completed */
	float    i1;         /* Fundamental (50 Hz) current magnitude, A rms    */
	float    h3, h5, h7; /* Harmonic current ratios I_n / I_1 (dimensionless)*/
	float    thd;        /* Total Harmonic Distortion ratio (1.0 = 100%)    */
	float    phi1_deg;   /* Fundamental phase lag (+ = current lags voltage)*/
	float    cosphi1;    /* Displacement power factor cos(phi1)             */
	float    q1;         /* Fundamental reactive power V1*I1*sin(phi1), var */
	float    vrms1;      /* Fundamental (50 Hz) voltage magnitude, V rms    */
	float    crest;      /* Time-domain current crest factor (Ipeak / Irms) */
	float    form;       /* Time-domain current form factor (Irms / Iavg)   */
};

/* ============================================================================
 * Non-Volatile Fault Log Entry (Stored in NVS Storage Partition)
 * ============================================================================
 * Up to 32 newest events are preserved in a circular NVS ring buffer.
 */
struct fault_event {
	uint32_t t_ms;       /* Uptime (ms) when trip occurred                  */
	uint32_t seq;        /* Zero-based monotonic flash log sequence index   */
	uint8_t  reason;     /* enum trip_reason cast to uint8_t                */
	uint8_t  load_class; /* enum load_class active at moment of trip        */
	uint16_t peak_counts;/* Raw peak excursion (ADC counts) from ISR path   */
	float    value;      /* Trip-triggering metric (A, A^2*s, V, or class)  */
	float    irms;       /* Last measured cycle RMS current (A)             */
	float    ipeak;      /* Last measured cycle peak current (A)            */
	float    vrms;       /* Last measured cycle RMS voltage (V)             */
	float    p;          /* Last measured active power (W)                  */
	float    thd;        /* Last measured current THD ratio                 */
};

/* ============================================================================
 * Persistent Runtime & Calibration Configuration (CRC-32 Protected in NVS)
 * ============================================================================
 */
#define CFG_MAGIC    0x47524944u   /* ASCII 'GRID' header validation tag        */
#define CFG_VERSION  2u            /* Bump when struct app_cfg layout changes   */

struct app_cfg {
	uint32_t magic;         /* Must equal CFG_MAGIC to be accepted from NVS */
	uint32_t version;       /* Must equal CFG_VERSION                       */
	/* ---- Sensor scaling & relay startup policy ---- */
	float    k_v;           /* Volts per ADC count (calibrated via cal v)   */
	float    k_i1;          /* Load amps per ADC count for 1 primary turn   */
	uint32_t turns;         /* Primary conductor turns looped through CT    */
	uint32_t invert_i;      /* 1 = negate current sign (CT clamped reversed)*/
	uint32_t auto_on;       /* 1 = energise relay automatically post-warmup */
	/* ---- Multi-tier protection limits ---- */
	float    i_peak_limit;  /* Instantaneous current trip threshold (A)     */
	float    i_rms_limit;   /* Sustained RMS over-current threshold (A rms) */
	uint32_t rms_cycles;    /* Consecutive over-RMS cycles before trip      */
	float    i_rated;       /* Continuous rated current for I^2*t model (A) */
	float    e_max;         /* Thermal trip energy limit (A^2 * s)          */
	float    v_high;        /* Over-voltage trip threshold (V, 0=disabled)  */
	float    v_low;         /* Under-voltage trip threshold (V, 0=disabled) */
	uint32_t banned_mask;   /* Bitmask (1 << load_class) of disallowed loads*/
	/* ---- Physics-informed NILM & transient tracker thresholds ---- */
	float    t_min_irms;    /* Current floor below which load is LOAD_NONE  */
	float    t_thd_res;     /* Max THD allowed for LOAD_RESISTIVE           */
	float    t_pf_res;      /* Min |PF| required for LOAD_RESISTIVE         */
	float    t_thd_smps;    /* Min THD required for LOAD_SMPS               */
	float    t_h3_smps;     /* Min 3rd-harmonic ratio h3 for LOAD_SMPS      */
	float    t_inrush_motor;/* Min startup inrush ratio for LOAD_MOTOR      */
	float    t_event_w;     /* Active power step (W) triggering SETTLING    */
	float    t_eps_a;       /* Steady-state cycle-to-cycle Irms tolerance   */
	uint32_t steady_cycles; /* Consecutive steady cycles before running FFT */
	uint32_t fft_interval;  /* Steady cycles between periodic FFT refreshes */
	uint32_t debounce;      /* Identical classifications needed to accept   */
	uint32_t thd_max_h;     /* Highest harmonic order included in THD (<=50)*/
	uint32_t crc;           /* IEEE CRC-32 over preceding bytes (keep last!)*/
};

/* Global active configuration instance (owned by cfg.c). */
extern struct app_cfg g_cfg;

/* Populate c with safe defaults and compute effective current scale k_i. */
void  cfg_defaults(struct app_cfg *c);
float cfg_ki(const struct app_cfg *c);   /* Load amps per ADC count */

#endif /* APP_H_ */
