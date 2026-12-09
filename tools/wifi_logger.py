#!/usr/bin/env python3
"""Save every button session on the device to a CSV, over Wi-Fi - no cable.

    python tools/wifi_logger.py --host 172.25.221.177 --label curl

Leave it running, then use the device's buttons as usual (start -> tare -> 5 reference
reps -> sets). Each session, from the start press until it ends (start press while
ready, auto-stop or calibration hold), becomes data/<label>_NN.csv and is analyzed
right away: the grade table prints here and the plot is saved next to the CSV.
Sessions cancelled before the tare finished aren't saved. Stop with Ctrl+C.

The host is the IP the board prints at startup ("# WIFI connected, ip=..."; type `i`
in the serial monitor to see it again). The board streams to one PC at a time, on
TCP port 3333. If the connection drops, whatever arrived of that session is saved and
the logger reconnects by itself.
"""
from __future__ import annotations

import argparse
import datetime as dt
import socket
import subprocess
import sys
import time
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
DATA_DIR = TOOLS.parent / "data"
PORT = 3333
MIN_SAMPLES = 10                       # the analyzer refuses fewer


def next_path(directory: Path, label: str) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in label)
    for i in range(1, 1000):
        p = directory / f"{safe}_{i:02d}.csv"
        if not p.exists():
            return p
    raise RuntimeError("too many recordings with this label")


class SessionWriter:
    """Turns the board's stream into one CSV per session (same format as tools/logger.py).

    feed() takes one line at a time and returns the path of a CSV it just finished,
    else None. A session is written to a temporary file and only gets its numbered
    name once it ends, so dropped sessions don't use up numbers."""

    def __init__(self, directory: Path, label: str, note: str = ""):
        self.directory, self.label, self.note = Path(directory), label, note
        self._f = None
        self._tmp: Path | None = None
        self._samples = 0
        self._tared = False

    @property
    def recording(self) -> bool:
        return self._f is not None

    def feed(self, line: str) -> Path | None:
        line = line.strip()
        if line.startswith("# APP START"):
            self.close("new session started")          # an unfinished one, if any
            self._open()
        if not self._f:
            return None
        if line.startswith("D,"):
            self._f.write(line[2:] + "\n")
            self._samples += 1
        elif line.startswith("#"):
            self._f.write(line + "\n")
            if line.startswith("# tare_start_s="):
                self._tared = True
            if line.startswith("# APP END"):
                return self._finish()
        return None

    def close(self, why: str) -> Path | None:
        """End an open session early (connection lost, logger stopping)."""
        if not self._f:
            return None
        self._f.write(f"# stream_lost={why}\n")
        return self._finish()

    def _open(self) -> None:
        self.directory.mkdir(parents=True, exist_ok=True)
        self._tmp = self.directory / f".{self.label}_recording.tmp"
        self._f = self._tmp.open("w", newline="\n")
        self._samples, self._tared = 0, False
        self._f.write(f"# label={self.label}\n")
        self._f.write(f"# started={dt.datetime.now().isoformat(timespec='seconds')}\n")
        self._f.write("# source=wifi\n")
        if self.note:
            self._f.write(f"# note={self.note}\n")
        self._f.write("t_us,ax,ay,az,gx,gy,gz\n")

    def _finish(self) -> Path | None:
        self._f.close()
        self._f = None
        if not self._tared or self._samples < MIN_SAMPLES:
            self._tmp.unlink()
            return None
        path = next_path(self.directory, self.label)
        self._tmp.replace(path)
        return path


def analyze(path: Path) -> None:
    print(f"\nanalyzing {path.name} ...")
    subprocess.run([sys.executable, str(TOOLS / "analyze.py"), str(path), "--no-show"], check=False)


def run(host: str, label: str, note: str, auto_analyze: bool) -> None:
    writer = SessionWriter(DATA_DIR, label, note)
    while True:
        try:
            print(f"connecting to {host}:{PORT} ...")
            with socket.create_connection((host, PORT), timeout=5) as sock:
                sock.settimeout(30)                    # an idle board sends nothing: just wait again
                print("connected - press the start button on the device to begin a session")
                buf = b""
                while True:
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue                       # an idle board is quiet; keep waiting
                    if not chunk:
                        raise ConnectionError("board closed the connection")
                    buf += chunk
                    *lines, buf = buf.split(b"\n")
                    for raw in lines:
                        line = raw.decode(errors="replace").strip()
                        was = writer.recording
                        saved = writer.feed(line)
                        if line.startswith("# APP START"):
                            print("\nsession started - recording")
                        if line.startswith(("# REP", "# REF", "# APP", "# WARN")) and not line.startswith("# APP START"):
                            print("  " + line[2:])
                        if was and not writer.recording and not saved:
                            print("  (cancelled before the tare finished - not saved)")
                        if saved:
                            print(f"saved {saved.relative_to(DATA_DIR.parent)}")
                            if auto_analyze:
                                analyze(saved)
        except KeyboardInterrupt:
            saved = writer.close("logger stopped")
            if saved:
                print(f"\nsaved {saved.relative_to(DATA_DIR.parent)} (session was still running)")
                if auto_analyze:
                    analyze(saved)
            return
        except OSError as e:                           # refused, timed out, reset, closed
            saved = writer.close(f"connection lost ({e})")
            if saved:
                print(f"\nconnection lost - saved what arrived: {saved.relative_to(DATA_DIR.parent)}")
            print(f"can't reach the board ({e}); retrying in 3 s (Ctrl+C to quit)")
            try:
                time.sleep(3)
            except KeyboardInterrupt:
                return


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True, help="the board's IP, e.g. 172.25.221.177")
    ap.add_argument("--label", default="set", help="name for the recordings, e.g. curl")
    ap.add_argument("--note", default="", help="free-text note saved in each file's header")
    ap.add_argument("--no-analyze", action="store_true", help="only save the CSVs")
    args = ap.parse_args(argv)
    run(args.host, args.label, args.note, not args.no_analyze)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
