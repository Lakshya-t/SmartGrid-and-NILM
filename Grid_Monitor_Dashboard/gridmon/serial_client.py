# ==============================================================================
# serial_client.py - Thread-safe ST-LINK USB Virtual COM Port client for the
#                    Zephyr RTOS UART shell (`115200 baud, 8-N-1`).
#
# Concurrency Guarantee:
#   Streamlit executes the 1-second telemetry fragment (`grid status/stats/feat`)
#   and the 350 ms oscilloscope fragment (`grid dump`) concurrently. `self.lock`
#   serializes all serial reads/writes so shell output lines never interleave.
# ==============================================================================
import re, time, threading
import serial
from serial.tools import list_ports

# Match Zephyr's default interactive shell prompt (`uart:~$`) and strip ANSI
# VT100 color escape sequences injected by Zephyr logging/shell coloring.
PROMPT = re.compile(r"uart:~\s*\$", re.I)
ANSI = re.compile(r"\x1B(?:[@-Z\-_]|\[[0-?]*[ -/]*[@-~])")


def ports():
    # Enumerate available serial ports as (device_path, human_description) pairs.
    # On macOS ST-LINK appears as `/dev/cu.usbmodem*`; on Windows as `COMx`.
    return [(p.device, p.description or p.device) for p in list_ports.comports()]


class GridSerial:
    # Thread-safe wrapper around pyserial for line-oriented Zephyr shell I/O.

    def __init__(self, port, baud=115200):
        # Lock serializes all command(), flush, and close() accesses across threads.
        self.lock = threading.Lock()
        # Open 115200 baud 8-N-1 with zero flow control (matches Nucleo ST-LINK VCP).
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1,
                                 timeout=0.15, write_timeout=1, xonxoff=False,
                                 rtscts=False, dsrdtr=False)
        # Allow USB CDC/ST-LINK bridge to settle before discarding boot noise.
        time.sleep(1.0); self.ser.reset_input_buffer()

    @property
    def is_open(self):
        # Expose underlying pyserial port open state to Streamlit UI guards.
        return self.ser.is_open

    def close(self):
        # Safely close port under lock so in-flight commands finish cleanly.
        with self.lock:
            if self.ser.is_open: self.ser.close()

    def command(self, command, timeout=4.0):
        # Send one ASCII shell command and block until `uart:~$` returns.
        with self.lock:
            if not self.ser.is_open: raise RuntimeError("Serial port is closed.")
            # Reject embedded newlines to prevent injecting multiple shell commands.
            if "\n" in command or "\r" in command: raise ValueError("Send one shell command at a time.")
            # Clear unread bytes, transmit command + CRLF, and flush OS TX buffer.
            self.ser.reset_input_buffer(); self.ser.write((command.strip()+"\r\n").encode("ascii")); self.ser.flush()
            buf = bytearray(); deadline = time.monotonic()+timeout
            while time.monotonic() < deadline:
                # Read whatever is waiting (at least 1 byte up to timeout=0.15s).
                buf.extend(self.ser.read(max(1, self.ser.in_waiting)))
                # Exit read loop early as soon as Zephyr shell prompt reappears.
                if PROMPT.search(buf.decode("utf-8", "replace")): break
            # Strip ANSI color codes and carriage returns before prompt validation.
            raw = ANSI.sub("", buf.decode("utf-8", "replace")).replace("\r", "")
            if not PROMPT.search(raw):
                raise TimeoutError(f"No uart:~$ prompt after {command!r}. Check COM port, baud rate, firmware shell, and whether PuTTY is connected.")
            # Filter echoed command line and trailing prompt lines from response body.
            lines=[]
            for line in raw.splitlines():
                line=line.strip()
                if line and line != command.strip() and not PROMPT.fullmatch(line): lines.append(line)
            return "\n".join(lines)
