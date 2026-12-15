"""Python side of the PreludeExtraGuages emulator.

* ``run_batch()`` runs a scripted session as fast as possible and returns all
  events (used by the tests).
* ``LiveSim`` keeps the core running in real time and collects its events in
  a background thread (used by the GUI).
* Helpers decode the OLED frame, the VFD bits and the CSV log.
"""

import json
import os
import queue
import subprocess
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
CORE = os.path.join(HERE, "prelude_sim")
FIRMWARE = os.path.join(HERE, "..", ".pio", "build", "nanoatmega328", "firmware.elf")

CSV_FIELDS = ["TIME", "OIL_T", "OIL_P", "VOLT", "AFR", "EGT", "BRAKES"]


def check_files(firmware=FIRMWARE):
    missing = []
    if not os.path.exists(CORE):
        missing.append("%s (run: make -C sim)" % CORE)
    if not os.path.exists(firmware):
        missing.append("%s (run: pio run -e nanoatmega328)" % firmware)
    if missing:
        raise FileNotFoundError("missing: " + ", ".join(missing))


def parse_line(line):
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        return json.loads(line)
    except ValueError:
        return None


def run_batch(commands, firmware=FIRMWARE, timeout=120):
    """Run ``commands`` (list of str) at full speed, return the event list.
    Use "wait <ms>" commands to let sim time pass between inputs."""
    check_files(firmware)
    script = "speed 0\n" + "\n".join(commands) + "\n"
    proc = subprocess.run([CORE, firmware], input=script, capture_output=True,
                          text=True, timeout=timeout)
    events = [e for e in map(parse_line, proc.stdout.splitlines()) if e]
    if proc.returncode != 0:
        raise RuntimeError("core failed (%d): %s" % (proc.returncode, proc.stderr[-2000:]))
    return events


class LiveSim:
    """Core process running in real time; events arrive in ``self.events``."""

    def __init__(self, firmware=FIRMWARE, speed=1.0):
        check_files(firmware)
        self.events = queue.Queue()
        self.proc = subprocess.Popen(
            [CORE, "-s", str(speed), firmware], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        for line in self.proc.stdout:
            event = parse_line(line)
            if event:
                self.events.put(event)
        self.events.put({"exit": self.proc.wait()})

    def send(self, *commands):
        if self.proc.poll() is not None:
            return
        try:
            self.proc.stdin.write("".join(c + "\n" for c in commands))
            self.proc.stdin.flush()
        except (BrokenPipeError, ValueError):
            pass

    def poll(self):
        out = []
        while True:
            try:
                out.append(self.events.get_nowait())
            except queue.Empty:
                return out

    def close(self):
        try:
            self.proc.stdin.close()
        except Exception:
            pass
        try:
            self.proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.proc.kill()


# --- decoding -----------------------------------------------------------------

def csv_rows(events):
    """Data lines of the firmware's serial log as dicts of floats."""
    rows = []
    for e in events:
        line = e.get("uart")
        if not line or not line[:1].isdigit():
            continue
        parts = [p.strip() for p in line.split(",")]
        try:
            values = [float(p) for p in parts[:len(CSV_FIELDS)]]
        except ValueError:
            continue
        if len(values) == len(CSV_FIELDS):
            row = dict(zip(CSV_FIELDS, values))
            row["t"] = e["t"]
            rows.append(row)
    return rows


def oled_pixels(frame):
    """128x64 list of rows of bools, as the driver sees the mounted display.

    U8glib sets SEG remap (A1) and COM reverse (C8), which shows RAM upright on
    a standard module, and draws with setRot180() because the module sits
    upside down in the car. So the driver sees the RAM rotated by 180 deg."""
    data = bytes.fromhex(frame["oled"])
    seg_remap = frame.get("seg_remap", 1)
    com_reverse = frame.get("com_reverse", 1)
    inverted = frame.get("inverted", 0)
    pix = [[False] * 128 for _ in range(64)]
    for page in range(8):
        for col in range(128):
            byte = data[page * 128 + col]
            for bit in range(8):
                on = bool(byte >> bit & 1) != bool(inverted)
                row = page * 8 + bit
                nx = col if seg_remap else 127 - col   # standard module view
                ny = row if com_reverse else 63 - row
                pix[63 - ny][127 - nx] = on             # module mounted upside down
    return pix


def oled_lit_count(frame):
    return sum(bin(b).count("1") for b in bytes.fromhex(frame["oled"]))


# VFD bit layout. Segments come from DrawGauges() in src/Gauges.cpp and the
# look of the real Prelude IV panel:
#   left gauge (fuel gauge glass, E - 1/2 - F): 20 equal segments,
#     bits 25 (E end) .. 6 (F end); bit 25 is lit at the lowest value.
#   bits 26..28: lit while the left gauge is on (underline arc and dots).
#   right gauge (temperature glass, C - H): 7 segments of different sizes,
#     bits 38 (short one at C, always lit while the gauge is on), 37 .. 32
#     (orange one at H). Bit 31 is never lit by the firmware.
#   bit 41: lit while the right gauge is on (underline arc).
#   bits 39, 40, 42, 43: "C"/"H" letters and their dots (DRAW_RL).
# Which of the always-lit bits drives which decoration (underline, dots,
# letters) is a guess: the firmware lights them all together.
LEFT_BITS = list(range(25, 5, -1))          # E -> F
RIGHT_BITS = [38, 37, 36, 35, 34, 33, 32]   # C -> H
LEFT_FIXED = [26, 27, 28]
RIGHT_FIXED = [41]
LABEL_C = [39, 40]
LABEL_H = [42, 43]
# relative widths of the right gauge segments, C -> H (measured on the panel)
RIGHT_WIDTHS = [0.10, 0.19, 0.20, 0.18, 0.13, 0.10, 0.10]


def vfd_decode(bits):
    b = [c == "1" for c in bits]
    return {
        "left": [b[i] for i in LEFT_BITS],
        "right": [b[i] for i in RIGHT_BITS],
        "left_on": any(b[i] for i in LEFT_FIXED),
        "right_on": any(b[i] for i in RIGHT_FIXED),
        "label_c": any(b[i] for i in LABEL_C),
        "label_h": any(b[i] for i in LABEL_H),
    }


def last(events, key, before=None):
    """Last event that has ``key`` (optionally with t <= before)."""
    found = None
    for e in events:
        if key in e and (before is None or e["t"] <= before):
            found = e
    return found
