# ==============================================================================
# parser.py - Regex text parsers converting raw Zephyr UART shell output
#             (`grid status`, `grid stats`, `grid cfg show`, and `grid dump`)
#             into structured Python dictionaries and numeric sample lists.
#
# Resilience Notes:
#   - All regexes are case-insensitive and tolerate missing metrics during boot
#     warmup (`mains: no usable voltage signal yet`), returning None cleanly.
#   - `dump_samples()` validates both the `DUMP BEGIN` metadata header and
#     `voltage_cnt,current_cnt` CSV pairs up to `DUMP END`.
# ==============================================================================
import re


def num(pattern, text, cast=float):
    # Search `text` case-insensitively for `pattern` and cast capture group 1.
    # Returns None cleanly when a metric is absent (e.g., before first cycle).
    m = re.search(pattern, text, re.I)
    return cast(m.group(1)) if m else None


def status(text):
    # Parse line-oriented output of `grid status` into telemetry fields.
    # Preserves raw shell text for debugging in the dashboard Raw UART expander.
    d = {"raw": text}
    for line in text.splitlines():
        lo = line.lower()
        if lo.startswith("relay"):
            # Example: `relay      : ON (load energised)` or `OFF - TRIPPED (...)`.
            d["relay"] = line.split(":", 1)[-1].strip()
            d["tripped"] = "tripped" in lo
        elif lo.startswith("mains"):
            # Example: `mains      : 230.1 V rms, 50.00 Hz` or `no usable...`.
            d["mains_text"] = line.split(":", 1)[-1].strip()
            d["voltage_v"] = num(r"([-+\d.]+)\s*v\s*rms", line)
            d["frequency_hz"] = num(r"([-+\d.]+)\s*hz", line)
        elif lo.startswith("current"):
            # Example: `current    : 0.500 A rms, 0.707 A peak`.
            d["current_rms_a"] = num(r"([-+\d.]+)\s*a\s*rms", line)
            d["current_peak_a"] = num(r"([-+\d.]+)\s*a\s*peak", line)
        elif lo.startswith("power"):
            # Example: `power      : P 115.0 W   S 115.0 VA   Q(non-active) 0.0 var   PF 1.000`.
            d["active_w"] = num(r"\bp\s+([-+\d.]+)\s*w", line)
            d["apparent_va"] = num(r"\bs\s+([-+\d.]+)\s*va", line)
            d["reactive_var"] = num(r"\bq(?:\(non-active\))?\s+([-+\d.]+)\s*var", line)
            d["pf"] = num(r"\bpf\s+([-+\d.]+)", line)
        elif lo.startswith("load class"):
            # Example: `load class : Resistive`.
            d["load_class"] = line.split(":", 1)[-1].strip()
    return d


def stats(text):
    # Parse hardware timer, DMA, and RTOS thread counters from `grid stats`.
    # Maps display keys -> (regex_pattern, Python type converter).
    patterns = {
        "timer_clock_hz": (r"timer clock\s+(\d+)\s*hz", int),
        "arr": (r"\barr\s+(\d+)", int),
        "sampling_hz": (r"sampling rate\s+([\d.]+)\s*hz", float),
        "blocks": (r"\bblocks\s+(\d+)", int),
        "adc_errors": (r"\badc_err\s+(\d+)", int),
        "dma_errors": (r"\bdma_err\s+(\d+)", int),
        "fast_trips": (r"\bfast_trips\s+(\d+)", int),
        "cycles": (r"\bcycles\s+(\d+)", int),
        "no_signal": (r"\bno-signal\s+(\d+)", int),
        "ring_overruns": (r"\bring overruns\s+(\d+)", int),
        "fft_runs": (r"\bfft runs\s+(\d+)", int),
    }
    # Preserve raw shell text alongside extracted numeric counters.
    return {k: num(p, text, c) for k, (p, c) in patterns.items()} | {"raw": text}


def config(text):
    # Parse `  field_name = value` lines from `grid cfg show` into a dictionary.
    out = {}
    for line in text.splitlines():
        # Match identifier on left of `=` and full value string on right.
        m = re.match(r"\s*([\w]+)\s*=\s*(.+)", line)
        if m:
            out[m.group(1)] = m.group(2)
    return out


def dump_samples(text):
    """Parse `grid dump`: return sample rate, calibration factors and ADC pairs."""
    # Locate `DUMP BEGIN fs=... n=... kv=... ki=...` header metadata.
    h = re.search(r"DUMP BEGIN\s+fs=([\d.]+)\s+n=(\d+)\s+kv=([\d.eE+-]+)\s+ki=([\d.eE+-]+)", text, re.I)
    if not h:
        # Raise descriptive error snippet so UI surfaces firmware response issues.
        raise ValueError("Could not parse grid dump header: " + text[:250])
    # Extract realized fs (Hz) and firmware calibration constants (kv, ki).
    fs, kv, ki = map(float, (h.group(1), h.group(3), h.group(4)))

    # Collect raw integer `(voltage_cnt, current_cnt)` pairs up to `DUMP END`.
    samples, active = [], False
    for line in text.splitlines():
        line = line.strip()
        if line.upper().startswith("DUMP BEGIN"):
            # Begin accumulating CSV pairs immediately after header line.
            active = True
        elif line.upper().startswith("DUMP END"):
            # Stop parsing at `DUMP END` sentinel.
            break
        elif active:
            # Accept strictly two comma-separated unsigned ADC integers.
            m = re.fullmatch(r"(\d+)\s*,\s*(\d+)", line)
            if m:
                samples.append((int(m.group(1)), int(m.group(2))))
    return fs, kv, ki, samples
