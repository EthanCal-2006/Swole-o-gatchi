#!/usr/bin/env python3
"""Record rep data from the ESP32 to a CSV file.

    python tools/logger.py --label curl_clean
    python tools/logger.py --label curl_clean --port COM5
    python tools/logger.py --list                      # show serial ports

Protocol for every recording:
  1. Hold the weight still for 3 seconds (the logger counts down). If the weight
     moves, the countdown restarts - shaking a little in place is fine.
  2. Give 5 solid, controlled REFERENCE reps (full range, controlled negative),
     then pause 2-3 s. Every later rep is graded against the space
     these 5 reps filled.
  3. Do your working set.
  4. Hold still for 2 s at the end, then press Enter (or Ctrl+C) to stop.

Recording also stops by itself on absurd movement during the set - the weight
dropping (free fall), tumbling, or rolling over far beyond anything earlier in the
set (see swole/anomaly.py). The analyzer ignores everything from that point on.

Enter works in every terminal. Ctrl+C doesn't reach Windows Python in Git Bash
(use `winpty python ...` there) or in VS Code's Output panel.

Files go to data/<label>_NN.csv (numbered automatically). Close the PlatformIO
serial monitor first - only one program can use the port at a time.
"""
from __future__ import annotations

import argparse
import datetime as dt
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from swole.anomaly import AnomalyMonitor  # noqa: E402
from swole.tare import TareMonitor  # noqa: E402

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing:  pip install -r tools/requirements.txt")

BAUD = 921600
TARE_S = 3.0          # seconds of unbroken stillness needed before GO
DATA_DIR = Path(__file__).resolve().parents[1] / "data"
USB_HINTS = ("CP210", "CH340", "CH910", "USB-SERIAL", "USB SERIAL", "UART", "SILICON LABS", "WCH")


def find_port() -> str:
    ports = list(list_ports.comports())
    likely = [p for p in ports if any(h in f"{p.description} {p.manufacturer}".upper() for h in USB_HINTS)]
    choices = likely or ports
    if not choices:
        sys.exit("No serial ports found. Is the ESP32 plugged in with a data USB cable? "
                 "You may need the CP210x or CH340 driver.")
    if len(choices) == 1:
        return choices[0].device
    print("Several serial ports found:")
    for i, p in enumerate(choices):
        print(f"  [{i}] {p.device}  {p.description}")
    i = int(input("Which one? ") or 0)
    return choices[i].device


def next_path(label: str) -> Path:
    DATA_DIR.mkdir(exist_ok=True)
    safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in label)
    for i in range(1, 1000):
        p = DATA_DIR / f"{safe}_{i:02d}.csv"
        if not p.exists():
            return p
    raise RuntimeError("too many recordings with this label")


def read_lines(ser: serial.Serial, seconds: float) -> list[str]:
    out, end = [], time.time() + seconds
    while time.time() < end:
        line = ser.readline().decode(errors="replace").strip()
        if line:
            out.append(line)
    return out


def watch_for_enter(stop: threading.Event) -> None:
    """Set `stop` when the user presses Enter. Works even where Ctrl+C never reaches
    Python (Git Bash/mintty, some IDE consoles). Daemon thread, so it never blocks exit."""
    def run() -> None:
        try:
            if sys.stdin is None:
                return
            line = sys.stdin.readline()
            if line:                      # "" = stdin closed (no keyboard attached)
                stop.set()
        except (OSError, ValueError):
            pass
    threading.Thread(target=run, daemon=True).start()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="rec", help="name for the recording, e.g. curl_clean")
    ap.add_argument("--port", help="serial port, e.g. COM5 (auto-detected if omitted)")
    ap.add_argument("--seconds", type=float, help="stop automatically after this many seconds")
    ap.add_argument("--note", default="", help="free-text note saved in the file header")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    args = ap.parse_args(argv)

    if args.list:
        for p in list_ports.comports():
            print(f"{p.device}  {p.description}")
        return 0

    port = args.port or find_port()
    path = next_path(args.label)
    print(f"Opening {port} at {BAUD} baud...")
    ser = serial.Serial(port, BAUD, timeout=0.2)
    try:
        time.sleep(1.5)                   # opening the port resets the ESP32
        ser.reset_input_buffer()
        ser.write(b"i")
        info = [l for l in read_lines(ser, 1.0) if l.startswith("#")]
    except KeyboardInterrupt:
        ser.close()
        print("\nCancelled before recording started - nothing saved.")
        return 1
    for l in info:
        print("  " + l)
    if not any("WHO_AM_I" in l for l in info):
        print("  (no sensor info received - is the Swole-o-gatchi firmware uploaded? continuing anyway)")

    samples = 0
    with path.open("w", newline="\n") as f:
        f.write(f"# label={args.label}\n")
        f.write(f"# started={dt.datetime.now().isoformat(timespec='seconds')}\n")
        if args.note:
            f.write(f"# note={args.note}\n")
        for l in info:
            f.write(l + "\n")
        f.write("t_us,ax,ay,az,gx,gy,gz\n")

        print(f"\nRecording to {path}   (press Enter or Ctrl+C to stop)")
        print(f"HOLD THE WEIGHT STILL for {TARE_S:.0f} s...")
        stop = threading.Event()
        watch_for_enter(stop)
        ser.write(b"r")
        t0 = time.time()
        last_status = t0
        said_go = False
        tare = TareMonitor(hold_s=TARE_S)
        anomaly = AnomalyMonitor()       # stops recording on a drop / tumble / roll-over
        first_us = None
        ts = 0.0
        try:
            while not stop.is_set():
                line = ser.readline().decode(errors="replace").strip()
                now = time.time()
                if line.startswith("D,"):
                    f.write(line[2:] + "\n")
                    samples += 1
                    try:
                        v = [float(x) for x in line[2:].split(",")]
                    except ValueError:
                        v = []
                    if len(v) == 7:
                        first_us = v[0] if first_us is None else first_us
                        ts = (v[0] - first_us) * 1e-6
                        if not said_go:
                            state = tare.update(ts, v[1:4], v[4:7])
                            if state == TareMonitor.MOVED:
                                print("\n  moved - hold still, restarting the count...")
                            elif state == TareMonitor.DONE:
                                # tells the analyzer where the good starting hold began
                                f.write(f"# tare_start_s={tare.start_t:.3f}\n")
                        else:
                            reason = anomaly.update(ts, v[1:4], v[4:7])
                            if reason:
                                # tells the analyzer to ignore everything from here on
                                f.write(f"# auto_stop_s={anomaly.onset_t:.3f}\n")
                                f.write(f"# auto_stop_reason={reason}\n")
                                print(f"\n\nAUTO STOP: {reason}")
                                break
                elif line.startswith("#"):
                    f.write(line + "\n")
                    if "WARN" in line or "ERROR" in line:
                        print("  " + line)
                if not said_go and tare.done:
                    print("\nGO: give me 5 SOLID, CONTROLLED reference reps -")
                    print("    full range, controlled negative.")
                    print("    Then rest 2-3 s and do your working set. Press Enter when done.\n")
                    said_go = True
                if not said_go and now - last_status >= 0.25:
                    print(f"  holding still: {tare.elapsed(ts):3.1f} / {TARE_S:.0f} s   ", end="\r")
                    last_status = now
                elif said_go and now - last_status >= 1.0:
                    rate = samples / max(1e-6, now - t0)
                    print(f"  {now - t0:5.1f} s   {samples} samples   {rate:5.1f} Hz", end="\r")
                    last_status = now
                if args.seconds and now - t0 >= args.seconds:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            ser.write(b"s")
            time.sleep(0.2)
            ser.close()

    dur = time.time() - t0
    print(f"\n\nSaved {samples} samples ({dur:.1f} s, {samples / max(dur, 1e-6):.0f} Hz) to {path}")
    if samples < 200:
        print("Very few samples - check the wiring and that the firmware is uploaded.")
    print(f"Analyze it with:  python tools/analyze.py {path.relative_to(DATA_DIR.parent)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
