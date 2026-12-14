"""Back up / restore the saved 4x4 + 9x9 maps of good.cpp over USB.

    python -I tools/map_backup.py backup  [--port COM7]            -> logs/maps_YYYYMMDD_HHMMSS.hex
    python -I tools/map_backup.py restore <file.hex> [--port COM7]
    python -I tools/map_backup.py show    <file.hex>               (no robot needed)
    python -I tools/map_backup.py wipe    [--port COM7]            (erase both maps; next run = run 1)

Opening the port resets the robot. The script answers its boot "MAINT?" prompt with 'k', so
the robot stays in maintenance mode (motors off, slow LED blink) and does NOT start a run.
Only EEPROM 0..799 (the two map records) is read or written; the event log is untouched.
After it finishes, press RESET (or power-cycle) to run normally.
"""
import argparse
import datetime
import os
import sys
import time

import serial

MAINT_END = 800
RECORDS = (("4x4 (A)", 0, 0xA4), ("9x9 (B)", 512, 0xB9))


def enter_maint(port):
    s = serial.Serial(port, 500000, timeout=0.05)
    deadline = time.time() + 8.0
    buf = ""
    while time.time() < deadline:
        d = s.read(256)
        if d:
            buf += d.decode("utf-8", "replace")
        if "MAINT?" in buf:
            for _ in range(5):
                s.write(b"k")
                time.sleep(0.02)
            break
    else:
        s.close()
        sys.exit("No 'MAINT?' prompt: is good.cpp with the maintenance window uploaded?")
    deadline = time.time() + 2.0
    while time.time() < deadline:
        d = s.read(256)
        if d:
            buf += d.decode("utf-8", "replace")
        if "MAINT MODE" in buf:
            # the extra 'k' bytes are still in the robot's line buffer: end that line, drop its ERR reply
            time.sleep(0.05)
            s.write(b"\n")
            time.sleep(0.2)
            s.reset_input_buffer()
            return s
    s.close()
    sys.exit("Robot did not enter MAINT MODE (missed the 0.4 s window?). Try again.")


def read_line(s, timeout=2.0):
    deadline = time.time() + timeout
    line = b""
    while time.time() < deadline:
        c = s.read(1)
        if not c:
            continue
        if c == b"\n":
            return line.decode("utf-8", "replace").strip()
        line += c
    return None


def dump(s):
    s.write(b"D\n")
    data = bytearray(MAINT_END)
    seen = set()
    while True:
        ln = read_line(s, 3.0)
        if ln is None:
            sys.exit("Timeout while reading the dump")
        if ln == "DUMP END":
            break
        if not ln.startswith("EE "):
            continue
        parts = ln.split()
        a = int(parts[1], 16)
        vals = [int(x, 16) for x in parts[2:]]
        data[a:a + len(vals)] = bytes(vals)
        seen.add(a)
    if len(seen) != MAINT_END // 16:
        sys.exit(f"Incomplete dump ({len(seen)} of {MAINT_END // 16} lines)")
    return data


def crc(data, base, crc_addr):
    c = 0
    for a in range(base + 1, crc_addr):
        c ^= data[a]
        c = ((c << 1) | (c >> 7)) & 0xFF
    return c


def describe(data):
    ok_any = False
    for name, base, magic in RECORDS:
        rows, cols = data[base + 8], data[base + 9]
        if data[base] != magic or rows == 0 or cols == 0:
            print(f"  {name}: no saved map")
            continue
        crc_addr = base + 10 + 3 * rows * cols
        if crc_addr >= MAINT_END or data[crc_addr] != crc(data, base, crc_addr):
            print(f"  {name}: CRC BAD")
            continue
        ok_any = True
        proven = "proven shortest path" if data[base + 2] == 1 else "NOT proven (partial)"
        print(f"  {name}: OK, {rows}x{cols} frame, {proven}, path length {data[base + 6]},"
              f" run count {data[base + 7]}")
    return ok_any


def save_hex(path, data):
    with open(path, "w", encoding="ascii") as f:
        for a in range(0, MAINT_END, 16):
            f.write(f"{a:04X} " + " ".join(f"{b:02X}" for b in data[a:a + 16]) + "\n")


def load_hex(path):
    data = bytearray(MAINT_END)
    with open(path, encoding="ascii") as f:
        for ln in f:
            parts = ln.split()
            if not parts:
                continue
            a = int(parts[0], 16)
            vals = [int(x, 16) for x in parts[1:]]
            data[a:a + len(vals)] = bytes(vals)
    return data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["backup", "restore", "show", "wipe"])
    ap.add_argument("file", nargs="?")
    ap.add_argument("--port", default="COM7")
    args = ap.parse_args()
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    if args.cmd == "show":
        describe(load_hex(args.file))
        return

    if args.cmd == "wipe":
        s = enter_maint(args.port)
        s.write(b"X\n")
        ln = read_line(s, 2.0)
        s.close()
        if ln != "MAPS WIPED":
            sys.exit(f"Wipe not confirmed: {ln!r}")
        print("Maps wiped. Next run = run 1 (explore).")

    elif args.cmd == "backup":
        s = enter_maint(args.port)
        data = dump(s)
        s.close()
        print("Robot maps:")
        if not describe(data):
            print("WARNING: no valid map on the robot - saving anyway.")
        out = args.file or os.path.join(
            root, "logs", "maps_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".hex")
        save_hex(out, data)
        print("Saved:", out)

    else:
        if not args.file:
            sys.exit("restore needs a .hex file")
        data = load_hex(args.file)
        print("File maps:")
        if not describe(data):
            sys.exit("The file has no valid map - nothing written.")
        s = enter_maint(args.port)
        for a in range(0, MAINT_END, 16):
            s.write((f"W {a:04X} " + " ".join(f"{b:02X}" for b in data[a:a + 16]) + "\n").encode())
            ln = read_line(s, 2.0)
            if ln != f"OK {a:04X}":
                s.close()
                sys.exit(f"Write failed at {a:04X}: {ln!r}")
        back = dump(s)
        s.close()
        if back != data:
            bad = [a for a in range(MAINT_END) if back[a] != data[a]]
            sys.exit(f"VERIFY FAILED at {len(bad)} bytes (first {bad[0]:04X})")
        print("Restored and verified. Robot maps now:")
        describe(back)

    print("Robot is in maintenance mode (motors off). Press RESET or power-cycle to run.")


if __name__ == "__main__":
    main()
