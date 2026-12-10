"""Live serial logger for the maze robot (Arduino Mega 2560, 500000 baud since V59f).

Opening the port resets the Mega (DTR), so the robot starts a fresh run as soon as
the logger connects: that is the intended "start" action. Every line is timestamped
and written immediately to logs/run_<date>_<time>.log, then a summary is written
next to it when the logger ends.

Usage (from the PlatformIO folder, using PlatformIO's Python which has pyserial):
    ~/.platformio/penv/Scripts/python.exe tools/robot_logger.py            # reset + log
    ... tools/robot_logger.py --no-reset   # attach to a robot that is already running
    ... tools/robot_logger.py --trace      # also enable the per-move trace (slows timed runs)
    ... tools/robot_logger.py --baud 115200  # firmware older than V59f

Stop:
    Ctrl+C            -> sends 'x' (robot EMERGENCY STOP), then closes the log
    create logs/STOP  -> same, from another terminal (the file is then deleted)
The logger also ends by itself a few seconds after the robot reports a final state
(finish, fault, hold, line stop ...) or after --max-seconds.

Caution: the firmware clears all saved maps when it is reset twice within 3 s
(double-reset). Do not start the logger within 3 s of an upload or a RESET press.
"""
import argparse
import os
import re
import sys
import time
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial missing: use ~/.platformio/penv/Scripts/python.exe")

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(os.path.dirname(HERE), "logs")
STOP_FILE = os.path.join(LOG_DIR, "STOP")

# Lines after which the run is over (the robot is stopped / waiting).
END_PATTERNS = [
    r"9x9 FINISH REACHED", r"^FAULT:", r"MOTION HOLD", r"EMERGENCY STOP",
    r"LINE STOP", r"LINE LOST", r"LINE ACQUIRE HOLD", r"LINE HANDOFF HOLD",
    r"9x9 ENTRY HOLD", r"^STOP:", r"All three attempts complete",
    r"SHORTEST ROUTE UNPROVEN", r"EXIT MARKER HOLD", r"START CANCELLED",
    # maze9.cpp
    r"^STOPPED:", r"RUN 1 DONE", r"RUN \d+ FINISH REACHED", r"DOUBLE RESET: saved map WIPED",
]
# Lines counted / listed in the summary.
EVENT_PATTERNS = {
    "banner": r"^V\d+[a-z]*:",
    "exit": r"EXIT SAVED|EXIT REJECTED|WHITE EXIT CONFIRMED|ATTEMPT COMPLETED|SHORTEST PROVEN",
    "marker": r"IR MARKER IN CELL|MARKER SEARCH|START IR MARKER|9x9 START MARKER|9x9 FINISH",
    "line": r"LINE |4x4 -> LINE|9x9 FLOOR|9x9 START|9x9 ENTRY",
    "fault": r"FAULT|HOLD|STOP|REJECT|FAILED|WARNING",
    "recovery": r"RECOVERY|RECHECK|RETRY|AUTO WAIT|FALLBACK",
    "turn": r"TURN OK|TURN STOP|CORNER|U-TURN",
    "cell": r"^CELL [-(0-9]",
}
COUNTS = {
    "cells scanned": r"^CELL \(",
    "moves ok": r"MOVE OK|WALL ARRIVAL|ARRIVAL RECOVERED|NEAR-CENTRE ARRIVAL",
    "turns ok": r"TURN OK",
    "wall recoveries": r"AUTO WALL RECOVERY",
    "close recoveries": r"AUTO CLOSE RECOVERY",
    "close fallbacks": r"CLOSE RECOVERY FALLBACK",
    "centre recoveries": r"CENTRE RECOVERY:",
    "front rechecks": r"COMP FRONT RECHECK|FRONT AUTO RETRY",
    "side rechecks": r"WALL RECHECK L/R",
    "yaw corrections": r"YAW CORRECTION: slow",
    "encoder corrections": r"ENCODER CORRECTION: slow",
    "markers seen": r"IR MARKER IN CELL",
    "exit rejected": r"EXIT REJECTED",
}


def find_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:  # Mega clones (CH340) and genuine boards
        if p.vid in (0x1A86, 0x2341, 0x2A03, 0x0403, 0x10C4):
            return p.device
    usb = [p.device for p in ports if "Bluetooth" not in (p.description or "")]
    return usb[0] if usb else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: auto-detect, e.g. COM7)")
    ap.add_argument("--baud", type=int, default=500000)
    ap.add_argument("--no-reset", action="store_true", help="attach without resetting the Mega")
    ap.add_argument("--no-go", action="store_true", help="do not send 'g' when the robot waits for GO (V59i)")
    ap.add_argument("--trace", action="store_true", help="send 'd' (motion trace) after AUTO START; slows the robot")
    ap.add_argument("--max-seconds", type=float, default=900.0, help="hard limit for one log (default 900)")
    ap.add_argument("--end-grace", type=float, default=4.0, help="seconds to keep logging after a final state")
    ap.add_argument("--label", default="", help="text added to the log file name, e.g. run1")
    ap.add_argument("--wait-before-open", type=float, default=0.0, help="delay before opening (after an upload)")
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        sys.exit("No USB serial port found. Is the robot plugged in?")
    os.makedirs(LOG_DIR, exist_ok=True)
    if os.path.exists(STOP_FILE):
        os.remove(STOP_FILE)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    name = f"run_{stamp}" + (f"_{args.label}" if args.label else "")
    log_path = os.path.join(LOG_DIR, name + ".log")
    sum_path = os.path.join(LOG_DIR, name + "_summary.txt")

    if args.wait_before_open > 0:
        print(f"[logger] waiting {args.wait_before_open:.1f} s before opening {port}", flush=True)
        time.sleep(args.wait_before_open)

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, args.baud, 0.1
    if args.no_reset:  # keep DTR/RTS low so opening the port does not reset the board
        ser.dtr = False
        ser.rts = False
    ser.open()
    t0 = time.monotonic()
    print(f"[logger] {port} @ {args.baud} -> {log_path}", flush=True)
    print("[logger] " + ("attached (no reset)" if args.no_reset else "Mega reset: robot is starting"), flush=True)

    lines = []           # (seconds, text)
    trace_sent = not args.trace
    go_sent = args.no_go
    end_at = None
    end_reason = "max time"
    buf = b""
    with open(log_path, "w", encoding="utf-8", newline="\n") as log:
        log.write(f"# robot log {stamp} port={port} reset={not args.no_reset}\n")

        def emit(text):
            t = time.monotonic() - t0
            lines.append((t, text))
            out = f"{t:8.3f} {text}"
            log.write(out + "\n")
            log.flush()
            print(out, flush=True)

        def send(cmd, why):
            ser.write(cmd.encode())
            ser.flush()
            emit(f"[logger] sent '{cmd}' ({why})")

        try:
            while True:
                now = time.monotonic() - t0
                if now > args.max_seconds:
                    emit("[logger] max time reached")
                    break
                if end_at is not None and now >= end_at:
                    break
                if os.path.exists(STOP_FILE):
                    os.remove(STOP_FILE)
                    send("x", "STOP file")
                    end_reason = "STOP file"
                    end_at = now + 1.5
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    text = raw.decode("utf-8", "replace").rstrip("\r")
                    emit(text)
                    if not go_sent and "WAITING FOR GO" in text:
                        send("g", "start the run")
                        go_sent = True
                    if not trace_sent and "AUTO START" in text:
                        send("d", "enable motion trace")
                        trace_sent = True
                    if end_at is not None and re.search(r"SB SALVAGE|SB NO ROUTE", text):
                        # section_b.cpp recovers after MOTION HOLD: the run continues.
                        end_at = None
                        end_reason = "max time"
                        emit("[logger] robot recovered (SB salvage); keep logging")
                    if end_at is None:
                        for pat in END_PATTERNS:
                            if re.search(pat, text):
                                end_reason = text.strip()
                                end_at = time.monotonic() - t0 + args.end_grace
                                emit(f"[logger] final state seen; closing in {args.end_grace:.0f} s")
                                break
        except KeyboardInterrupt:
            try:
                send("x", "Ctrl+C emergency stop")
                time.sleep(0.5)
                while ser.in_waiting:
                    for part in ser.read(ser.in_waiting).decode("utf-8", "replace").splitlines():
                        emit(part.rstrip("\r"))
            except Exception:
                pass
            end_reason = "Ctrl+C"
        finally:
            if buf:
                emit(buf.decode("utf-8", "replace").rstrip("\r"))
            ser.close()

    write_summary(sum_path, log_path, lines, end_reason)
    print(f"[logger] log:     {log_path}")
    print(f"[logger] summary: {sum_path}")


def write_summary(path, log_path, lines, end_reason):
    texts = [t for _, t in lines if not t.startswith("[logger]")]
    duration = lines[-1][0] if lines else 0.0
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"log: {log_path}\nduration s: {duration:.1f}\nended by: {end_reason}\n\n")
        f.write("COUNTS\n")
        for key, pat in COUNTS.items():
            f.write(f"  {key:22s} {sum(1 for t in texts if re.search(pat, t))}\n")
        elapsed = [t for t in texts if "elapsed ms" in t or "total run ms" in t]
        if elapsed:
            f.write("\nTIMES\n" + "".join(f"  {t}\n" for t in elapsed))
        f.write("\nKEY EVENTS (time s)\n")
        keys = ("banner", "exit", "marker", "line", "fault")
        for t, text in lines:
            if any(re.search(EVENT_PATTERNS[k], text) for k in keys) and "RECHECK" not in text:
                f.write(f"  {t:8.3f} {text}\n")
        f.write("\nLAST 40 LINES\n")
        for t, text in lines[-40:]:
            f.write(f"  {t:8.3f} {text}\n")


if __name__ == "__main__":
    main()
