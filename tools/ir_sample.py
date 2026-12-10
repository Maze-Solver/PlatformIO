"""Sample the IR array of a STOPPED robot (maze9.cpp answers 'i' with an 'IR RAW:' line).

Attaches WITHOUT resetting the Mega (DTR/RTS held low), so the robot does not start a run.
Prints every reading live, then min / max / mean per sensor, and appends the result to
logs/ir_calibration.txt with the given label (e.g. white, black, finish, grey_wall).

    ~/.platformio/penv/Scripts/python.exe tools/ir_sample.py --label black --seconds 8
"""
import argparse, os, re, sys, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="COM7")
ap.add_argument("--baud", type=int, default=500000)
ap.add_argument("--label", default="sample")
ap.add_argument("--seconds", type=float, default=8.0)
args = ap.parse_args()

def open_quiet():
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = args.port, args.baud, 0.05
    s.dtr = False
    s.rts = False
    s.open()
    return s

def answers(s):
    s.reset_input_buffer()
    for _ in range(4):
        s.write(b"i")
        time.sleep(0.25)
        if b"IR RAW" in s.read(400):
            return True
    return False

ser = open_quiet()
time.sleep(0.2)
if not answers(ser):
    # Not stopped: double reset (two opens with DTR within 3 s) -> map wiped, robot STOPPED.
    print("robot not stopped: double reset (wipes the saved map, robot will not drive)")
    ser.close()
    s = serial.Serial(args.port, args.baud, timeout=0.05); time.sleep(1.2); s.close()
    ser = serial.Serial(args.port, args.baud, timeout=0.05); time.sleep(2.0)
    print("robot:", ser.read(2000).decode(errors="replace").strip().replace("\n", " | "))
ser.reset_input_buffer()

vals = [[] for _ in range(8)]
buf = b""
t0 = time.time()
next_cmd = 0.0
while time.time() - t0 < args.seconds:
    now = time.time() - t0
    if now >= next_cmd:
        ser.write(b"i")
        next_cmd = now + 0.25
    buf += ser.read(400)
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        text = line.decode(errors="replace").strip()
        if not text.startswith("IR RAW:"):
            if text:
                print("robot:", text)
            continue
        nums = [int(x) for x in re.findall(r"(\d+)\(", text)]
        if len(nums) != 8:
            continue
        for i, v in enumerate(nums):
            vals[i].append(v)
        print(f"{now:5.1f}s  " + " ".join(f"{v:4d}" for v in nums), flush=True)
ser.close()

if not vals[0]:
    sys.exit("No IR readings: the robot is not stopped (or not connected). "
             "It answers 'i' only after a run has ended / STOPPED.")
lines = [f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] {args.label}: {len(vals[0])} samples"]
for name, f in (("min ", min), ("max ", max), ("mean", lambda a: round(sum(a) / len(a)))):
    lines.append(f"  {name} " + " ".join(f"A{i}={f(vals[i]):4d}" for i in range(8)))
print("\n".join(lines))
os.makedirs(os.path.join(os.path.dirname(__file__), "..", "logs"), exist_ok=True)
with open(os.path.join(os.path.dirname(__file__), "..", "logs", "ir_calibration.txt"), "a") as fh:
    fh.write("\n".join(lines) + "\n")
