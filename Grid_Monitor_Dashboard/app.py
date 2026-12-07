# ==============================================================================
# app.py - Host PC Streamlit Dashboard for the Smart Grid Edge Monitor.
#
# Architecture & Polling Design:
#   - Uses `GridSerial` (thread-safe `threading.Lock` serial wrapper) over the
#     STM32 ST-LINK Virtual COM Port (`115200 baud, 8-N-1`).
#   - Splits live updates into two independent Streamlit `@st.fragment`s:
#       1. `telemetry_panel()` (every 1 s): polls `grid status`, `grid stats`,
#          and `grid feat` to refresh relay, NILM class, and power gauges.
#       2. `waveform_panel()` (every 350 ms): polls `grid dump <batch>` for live
#          oscilloscope plotting with dynamic DC-bias subtraction & V/A scaling.
#   - Provides sidebar relay controls (`Grid ON`, `Grid OFF`, `Reset`) and
#     one-click lab-bench AFG calibration (`20.00 Vpp = 7.071 Vrms`, `0.05 W`).
# ==============================================================================
import streamlit as st
from datetime import datetime
import pandas as pd
from gridmon.serial_client import GridSerial, ports
from gridmon.parser import status, stats, config, dump_samples

# Configure wide layout so telemetry cards and dual V/I charts fit side-by-side.
st.set_page_config(page_title="Grid Monitor", page_icon="⚡", layout="wide")
st.title("Grid Monitor")
st.caption("STM32 Nucleo-F446RE · Zephyr RTOS · USB UART dashboard")

# Initialize persistent Streamlit session_state keys once per browser session:
#   - client/data/error/updated : serial connection and latest parsed payloads
#   - wave_*                    : oscilloscope ADC buffers and scale factors
_defaults = {"client": None, "data": None, "error": None, "updated": None,
             "wave_v": [], "wave_i": [], "wave_fs": 10240.0,
             "wave_kv": 0.33, "wave_ki": 0.007324, "wave_count": 0,
             "wave_error": None}
for _k, _v in _defaults.items():
    if _k not in st.session_state:
        st.session_state[_k] = _v


def close_port():
    # ==========================================================================
    # Safely close the thread-locked GridSerial connection and clear cached data.
    # Calling this before `west flash` releases the ST-LINK USB VCP cleanly so
    # OpenOCD can claim the ST-LINK interface without port-busy errors.
    # ==========================================================================
    c = st.session_state.client
    if c:
        try: c.close()
        except Exception: pass
    # Reset session references so UI returns cleanly to disconnected state.
    st.session_state.client = None
    st.session_state.data = None


def refresh_measurements(quick=False):
    # ==========================================================================
    # Poll STM32 Zephyr shell commands over USB UART and parse into session_state.
    # Modes:
    #   quick=True  : 1s fragment poll (`grid status`, `grid stats`, `grid feat`)
    #   quick=False : full initial/manual poll (also reads `grid cfg show`)
    # ==========================================================================
    c = st.session_state.client
    if not c or not c.is_open:
        st.session_state.error = "Not connected."
        return
    try:
        if quick and st.session_state.data is not None:
            # Fast 1-second poll skips static `grid cfg show` to save UART bandwidth.
            # Keeps previously fetched config table intact while refreshing metrics.
            raw = dict(st.session_state.data.get("raw", {}))
            raw["status"] = c.command("grid status")
            raw["stats"] = c.command("grid stats")
            raw["features"] = c.command("grid feat")
            st.session_state.data["status"] = status(raw["status"])
            st.session_state.data["stats"] = stats(raw["stats"])
            st.session_state.data["raw"] = raw
        else:
            # Full refresh fetches status, stats, FFT features, and NVS config table.
            raw = {"status": c.command("grid status"),
                   "stats": c.command("grid stats"),
                   "features": c.command("grid feat"),
                   "config": c.command("grid cfg show")}
            st.session_state.data = {"status": status(raw["status"]),
                                     "stats": stats(raw["stats"]),
                                     "config": config(raw["config"]), "raw": raw}
        # Record timestamp of successful poll and clear transient errors.
        st.session_state.updated = datetime.now()
        st.session_state.error = None
    except Exception as e:
        st.session_state.error = str(e)


# =============================================================================
# Sidebar: Serial Port Selection, Relay Controls & Bench Calibration
# Houses connection management, manual Grid ON/OFF/Reset relay actions, and
# AFG/mains voltage & low-power bench calibration helpers persisted to NVS.
# =============================================================================
with st.sidebar:
    st.header("STM32 connection")
    # Enumerate host serial/USB ports on each rerun so newly plugged Nucleo appears.
    # macOS exposes ST-LINK VCP as `/dev/cu.usbmodem*`; Windows uses `COMx`.
    available = ports()
    choices = [p[0] for p in available]
    labels = {p[0]: f"{p[0]} — {p[1]}" for p in available}
    selected = st.selectbox("ST-LINK Virtual COM Port", choices,
                            format_func=lambda x: labels.get(x, x)) if choices else None
    st.caption("115200 baud · 8-N-1 · no flow control")
    connected = st.session_state.client is not None and st.session_state.client.is_open
    if not connected:
        # Open serial port, clear stale waveform buffers, and run initial full fetch.
        # Reruns the Streamlit script immediately so controls unlock in sidebar.
        if st.button("Connect", type="primary", disabled=selected is None, width="stretch"):
            try:
                st.session_state.client = GridSerial(selected)
                st.session_state.wave_v, st.session_state.wave_i = [], []
                st.session_state.wave_count = 0
                st.session_state.error = None
                refresh_measurements()
                st.rerun()
            except Exception as e:
                st.session_state.error = str(e)
    else:
        st.success(f"Connected: {st.session_state.client.ser.port}")
        # Always disconnect here before running `west flash` so OpenOCD owns USB.
        if st.button("Disconnect", width="stretch"):
            close_port(); st.rerun()

    # Toggle governing the 1-second automatic telemetry fragment refresh loop.
    # Disable if inspecting static Raw UART responses without live scrolling.
    auto_refresh = st.toggle("Live telemetry updates (1s)", value=True, disabled=not connected)
    if st.button("Refresh measurements", disabled=not connected, width="stretch"):
        with st.spinner("Reading STM32 shell..."): refresh_measurements()
    if st.session_state.updated:
        st.caption("Updated " + st.session_state.updated.strftime("%H:%M:%S"))
    st.divider()

    # ---- Manual Relay Actuation & Fault Trip Latch Reset ----
    # Commands operate directly on PA8 (GPIO_ACTIVE_LOW) via protect.c:
    #   - `grid on`    : energize load (rejected if a fault trip is latched)
    #   - `grid off`   : open relay gracefully without setting trip latch
    #   - `grid reset` : clear trip latch + I^2*t thermal energy & re-energize
    st.subheader("Grid control")
    g_on, g_off, g_rst = st.columns(3)
    with g_on:
        # Energize relay (`PA8 LOW`); blocked by firmware if a trip is latched.
        if st.button("Grid ON", type="primary", disabled=not connected, width="stretch"):
            try:
                resp = st.session_state.client.command("grid on")
                # Warn user if a latched fault prevents re-closing without Reset.
                if "tripped" in resp.lower():
                    st.warning(resp)
                refresh_measurements(quick=True)
                st.rerun()
            except Exception as e:
                st.error(str(e))
    with g_off:
        # Gracefully disconnect load without setting a fault trip latch.
        if st.button("Grid OFF", disabled=not connected, width="stretch"):
            try:
                st.session_state.client.command("grid off")
                refresh_measurements(quick=True)
                st.rerun()
            except Exception as e:
                st.error(str(e))
    with g_rst:
        # Clear latched trip flag + thermal accumulator and re-close relay.
        if st.button("Reset", disabled=not connected, width="stretch"):
            try:
                st.session_state.client.command("grid reset")
                refresh_measurements(quick=True)
                st.rerun()
            except Exception as e:
                st.error(str(e))
    st.divider()

    # ---- Lab Bench Calibration (20.00 Vpp AFG = 7.071 Vrms, or 230 V Mains) ----
    # Calibration constants (k_v) and low-voltage NILM thresholds are written
    # into STM32 NVS internal flash via `grid cfg save` so they survive reboots.
    with st.expander("Bench Calibration (AFG: 20.00 Vpp / 7.071 Vrms)", expanded=False):
        # For a 20.00 Vpp pure sine wave, Vrms = (20.00 / 2) / sqrt(2) = 7.071 V.
        cal_v = st.number_input("AFG AC Voltage RMS (20.00 Vpp = 7.071 Vrms)", min_value=1.0, max_value=250.0, value=7.071, step=0.001, format="%.3f")
        if st.button("Calibrate Voltage", disabled=not connected, width="stretch"):
            try:
                # Compute new k_v in firmware and persist immediately to NVS flash.
                st.session_state.client.command(f"grid cal v {cal_v}")
                st.session_state.client.command("grid cfg save")
                st.success(f"Calibrated to {cal_v}V!")
                refresh_measurements()
                st.rerun()
            except Exception as e:
                st.error(str(e))
        if st.button("Set Low-Voltage Thresholds (0.05W)", disabled=not connected, width="stretch"):
            try:
                # Lower NILM step/standby thresholds for low-voltage bench loads:
                #   - t_event_w  = 0.05 W  (step detection sensitivity)
                #   - t_min_irms = 0.005 A (standby floor for small bench loads)
                #   - t_eps_a    = 0.005 A (steady-state settling tolerance)
                # and commit updated parameters to STM32 NVS internal flash.
                st.session_state.client.command("grid cfg set t_event_w 0.05")
                st.session_state.client.command("grid cfg set t_min_irms 0.005")
                st.session_state.client.command("grid cfg set t_eps_a 0.005")
                st.session_state.client.command("grid cfg save")
                st.success("Configured for Low-Voltage Bench (0.05W event threshold)!")
                refresh_measurements()
                st.rerun()
            except Exception as e:
                st.error(str(e))
    st.info("Bench monitoring active. Live updates enabled.")

# Surface port-discovery or serial communication errors prominently at top.
if not choices:
    st.warning("No serial ports detected. Connect the Nucleo and refresh the page.")
if st.session_state.error:
    st.error(st.session_state.error)


# =============================================================================
# Live Telemetry Panel (Auto-refreshed every 1s via Streamlit @st.fragment)
# Fragment reruns independently of the full page and waveform oscilloscope,
# keeping UI controls responsive while updating relay, load class, and metrics.
# =============================================================================
@st.fragment(run_every="1s" if auto_refresh and connected else None)
def telemetry_panel():
    # Poll latest metrics on every 1-second fragment tick when connected.
    # Quick poll skips `grid cfg show` to keep total UART cycle time minimal.
    if auto_refresh and connected:
        refresh_measurements(quick=True)
    data = st.session_state.data
    if data is None:
        st.info("Connect to the Nucleo COM port, then click **Refresh measurements**.")
        return
    s, t = data["status"], data["stats"]

    # ---- High-level relay, NILM classification, and TIM2 sampling rate ----
    # Sampling rate reflects realized `tclk / period` (~10,240.0 Hz).
    st.subheader("System overview")
    a, b, c = st.columns(3)
    a.metric("Relay", s.get("relay", "Unknown"))
    b.metric("Load class", s.get("load_class", "Unknown"))
    c.metric("Sampling rate", f'{t["sampling_hz"]:.1f} Hz' if t.get("sampling_hz") is not None else "—")
    # Warn operator if voltage transformer / AFG amplitude is too weak to cross zero.
    if "no usable" in s.get("mains_text", "").lower():
        st.warning("Firmware reports no usable voltage signal yet.")

    # ---- Cycle-integrated Micro-PMU electrical quantities ----
    # All values originate from 64-bit discrete cycle sums in `cycle.c`.
    st.subheader("Electrical measurements")
    # Row 1: Voltage RMS, Current RMS, Current peak, and measured mains frequency.
    cols = st.columns(4)
    for col, (label, key, unit, digits) in zip(cols, [
        ("Voltage RMS", "voltage_v", "V", 2), ("Current RMS", "current_rms_a", "A", 3),
        ("Current peak", "current_peak_a", "A", 3), ("Frequency", "frequency_hz", "Hz", 2)]):
        value = s.get(key); col.metric(label, f"{value:.{digits}f} {unit}" if value is not None else "—")
    # Row 2: Four-quadrant active (W), apparent (VA), non-active (var), and PF.
    cols = st.columns(4)
    for col, (label, key, unit) in zip(cols, [("Active power", "active_w", "W"),
        ("Apparent power", "apparent_va", "VA"), ("Reactive power", "reactive_var", "var"),
        ("Power factor", "pf", "")]):
        value = s.get(key); col.metric(label, f"{value:.3f} {unit}".strip() if value is not None else "—")

    # ---- Expandable firmware NVS config and raw shell output diagnostics ----
    # Config table shows active RAM values; raw responses aid UART debugging.
    # Both sections default to collapsed so gauges remain prominent above fold.
    with st.expander("Firmware configuration (read-only)"):
        st.dataframe([{"Parameter": k, "Value": v} for k, v in data["config"].items()],
                     width="stretch", hide_index=True)
    with st.expander("Raw UART responses"):
        # Display raw responses for status, stats, feat, and cfg commands.
        for name, raw in data["raw"].items():
            st.markdown(f"**{name}**"); st.code(raw or "(empty)", language="text")


telemetry_panel()

# =============================================================================
# Live Oscilloscope / Waveform Snapshot Capture (350ms @st.fragment)
# Polls finite contiguous snapshots from the STM32's 4096-sample ring buffer
# via `grid dump <batch>`, removes per-window DC bias, and plots V & I.
# Note: Oscilloscope mode plots single contiguous bursts; Stitched History
#       appends bursts up to 2048 samples for multi-window trend inspection.
# =============================================================================
st.divider()
st.header("Live voltage and current waveforms")
st.write("The dashboard repeatedly requests short ADC snapshots using the existing `grid dump` shell command.")
connected = st.session_state.client is not None and st.session_state.client.is_open
live = st.toggle("Enable live waveform updates", value=True, disabled=not connected)
col_b, col_m = st.columns([1, 1])
with col_b:
    # Default 256 samples (~25 ms = 1.25 cycles @ 50 Hz) keeps UART lag low.
    batch = st.select_slider("Snapshot window (samples)", options=[128, 256, 512, 1024], value=256)
with col_m:
    # Oscilloscope mode avoids phase-jump discontinuities caused by stitching gaps.
    disp_mode = st.radio("Display style", ["Continuous Snapshot (Oscilloscope)", "Stitched History"], horizontal=True)

# Guide user cleanly when disconnected or when live capture is toggled off.
if not connected:
    st.info("Connect to the STM32 to enable waveform capture.")
elif not live:
    st.info("Enable live waveform updates to start capturing samples.")


@st.fragment(run_every="350ms" if live and connected else None)
def waveform_panel():
    # ==========================================================================
    # Periodic 350 ms waveform capture & dual-channel chart renderer.
    # Guard against closed serial port or disabled live capture toggle.
    # ==========================================================================
    c = st.session_state.client
    if not c or not c.is_open or not live:
        return
    try:
        # Request simultaneous ADC snapshot; GridSerial.lock serializes with 1s poll.
        # Timeout of 8.0 s accommodates up to 1024-sample dumps at 115200 baud.
        raw = c.command(f"grid dump {batch}", timeout=8.0)
        fs, kv, ki, samples = dump_samples(raw)
        if samples:
            # Track firmware-reported sampling rate and calibration scales from header.
            st.session_state.wave_fs = fs or st.session_state.wave_fs
            st.session_state.wave_kv = kv or st.session_state.wave_kv
            st.session_state.wave_ki = ki or st.session_state.wave_ki
            if disp_mode == "Continuous Snapshot (Oscilloscope)":
                # Replace buffer cleanly per frame for glitch-free cycle display.
                st.session_state.wave_v = [x[0] for x in samples]
                st.session_state.wave_i = [x[1] for x in samples]
            else:
                # Append into rolling 2048-sample FIFO (note: gaps occur between polls).
                st.session_state.wave_v.extend(x[0] for x in samples)
                st.session_state.wave_i.extend(x[1] for x in samples)
                st.session_state.wave_v = st.session_state.wave_v[-2048:]
                st.session_state.wave_i = st.session_state.wave_i[-2048:]
            # Increment total captured sample counter and clear previous errors.
            st.session_state.wave_count += len(samples)
            st.session_state.wave_error = None
    except Exception as e:
        st.session_state.wave_error = str(e)
    if st.session_state.wave_error:
        st.error("Waveform capture error: " + st.session_state.wave_error); return
    v, i = st.session_state.wave_v, st.session_state.wave_i
    if not v:
        st.info("Waiting for ADC samples..."); return

    # Subtract window mean (~2048 DC bias) and scale ADC counts to Volts & Amps.
    # Time axis is computed in milliseconds from realized firmware sample rate fs.
    # Mean subtraction dynamically removes the 1.65 V hardware bias without wait.
    fs = st.session_state.wave_fs
    voff, ioff = sum(v)/len(v), sum(i)/len(i)
    frame = pd.DataFrame({
        "Time (ms)": [1000*n/fs for n in range(len(v))],
        "Voltage ADC counts": v, "Current ADC counts": i,
        "Voltage (V)": [(x-voff)*st.session_state.wave_kv for x in v],
        "Current (A)": [(x-ioff)*st.session_state.wave_ki for x in i],
    }).set_index("Time (ms)")
    st.caption(f"Window: {len(v)} samples ({len(v)*1000/fs:.1f} ms) · {fs:.1f} samples/s")

    # Render synchronized side-by-side Voltage and Current time-domain charts.
    # Plotting V and I separately avoids scale mismatch between 230 V and < 1 A.
    left, right = st.columns(2)
    with left:
        st.markdown("**Voltage waveform (V)**"); st.line_chart(frame[["Voltage (V)"]], height=270)
    with right:
        st.markdown("**Current waveform (A)**"); st.line_chart(frame[["Current (A)"]], height=270)
    # Allow user to reset Stitched History FIFO or stale snapshot buffers.
    # Also resets cumulative `wave_count` counter before forcing a UI rerun.
    if st.button("Clear waveform history", key="clear_wave"):
        st.session_state.wave_v, st.session_state.wave_i = [], []
        st.session_state.wave_count = 0
        st.rerun()


waveform_panel()
# Footer reminder documenting shell-polling vs. continuous streaming tradeoffs.
st.caption("This first version polls finite snapshots; it is not gap-free ADC streaming. A dedicated firmware telemetry mode is required for truly continuous waveforms.")
