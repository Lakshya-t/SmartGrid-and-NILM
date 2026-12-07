#!/usr/bin/env python3
"""
grid_console.py - talk to the Grid Monitor over the ST-LINK serial port.

  python grid_console.py --list
  python grid_console.py --port COM5 "grid status"
  python grid_console.py --port COM5 "grid dump 2048" --out dump.txt
  python grid_console.py --port /dev/tty.usbmodem1103 "grid fault_log"
  python grid_console.py --port COM5 --interactive

Needs: pip install pyserial
"""
# ==============================================================================
# Serial Console Utility for STM32 Nucleo-F446RE Zephyr Shell (`115200 8N1`).
# Supports port enumeration, single-command capture to file, and interactive REPL.
# ==============================================================================
import argparse
import sys
import time

# Require pyserial for cross-platform ST-LINK Virtual COM Port access.
try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pip install pyserial")


def run(ser, cmd, until=None, quiet=0.8, timeout=20.0):
    # Flush stale buffered bytes before dispatching a new shell command.
    ser.reset_input_buffer()
    # Zephyr shell expects CRLF-terminated ASCII commands (`\r\n`).
    ser.write((cmd + "\r\n").encode())
    out, t0, last = bytearray(), time.time(), time.time()

    # Poll serial input up to `timeout` seconds until sentinel or quiet pause.
    while time.time() - t0 < timeout:
        chunk = ser.read(4096)
        if chunk:
            out += chunk
            last = time.time()
            # For `grid dump`, wait until explicit `DUMP END` sentinel arrives.
            if until and until.encode() in out:
                # Allow trailing `uart:~$` prompt bytes to drain cleanly.
                time.sleep(0.2)
                out += ser.read(4096)
                break
        elif time.time() - last > quiet and out:
            # No sentinel specified: stop after `quiet` seconds of serial silence.
            break
    # Decode received bytes leniently in case partial UTF-8/ANSI bytes appear.
    return out.decode(errors="ignore")


def main():
    # Define CLI flags for port discovery, one-shot execution, file save, and REPL.
    ap = argparse.ArgumentParser()
    ap.add_argument("command", nargs="?")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", help="save output to this file")
    ap.add_argument("--list", action="store_true", help="list serial ports")
    ap.add_argument("--interactive", action="store_true")
    a = ap.parse_args()

    # Enumerate available serial/USB-modem ports and exit when `--list` is set.
    if a.list:
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return
    # Require explicit `--port` for all board communication commands.
    if not a.port:
        ap.error("--port is required (see --list)")

    # Open ST-LINK Virtual COM Port at 115200 baud (8-N-1, 200 ms read timeout).
    ser = serial.Serial(a.port, a.baud, timeout=0.2)

    # Interactive REPL mode: loop on user input until Ctrl-C or EOF.
    if a.interactive:
        print("type commands, Ctrl-C to quit")
        try:
            while True:
                c = input("grid> ")
                # Wait for `DUMP END` whenever user invokes `grid dump`.
                print(run(ser, c, until="DUMP END" if "dump" in c else None))
        except (KeyboardInterrupt, EOFError):
            return

    # Single-command execution mode.
    if not a.command:
        ap.error("give a command, e.g. \"grid status\"")
    # Automatically use `DUMP END` sentinel when capturing raw ADC dumps.
    text = run(ser, a.command, until="DUMP END" if "dump" in a.command else None)
    if a.out:
        # Save captured output (e.g. `grid dump 2048`) to disk for analyze_dump.py.
        open(a.out, "w").write(text)
        print("saved", a.out, f"({len(text.splitlines())} lines)")
    else:
        print(text)


if __name__ == "__main__":
    main()
