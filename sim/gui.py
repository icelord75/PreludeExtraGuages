#!/usr/bin/env python3
"""PreludeExtraGuages emulator window.

Runs the unmodified firmware.elf in the simavr-based core and shows the OLED,
the VFD gauges, the alarm output and the serial log. Sliders set the sensors.

Keys: Space = mode button (hold), D = dimmer, R = restart firmware,
      P = save a screenshot, 1/2/3 = speed x1/x4/max, Esc = quit.
"""

import argparse
import math
import os
import sys
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sensors  # noqa: E402
import simcore  # noqa: E402

W, H = 1200, 760
BG = (22, 24, 28)
PANEL = (32, 35, 41)
TEXT = (220, 224, 230)
DIM = (140, 146, 156)
ACCENT = (90, 170, 255)
OLED_ON = (110, 200, 255)
VFD_ON = (190, 255, 245)
VFD_ORANGE = (255, 165, 40)
VFD_OFF = (44, 52, 52)
VFD_GLASS = (16, 20, 20)
VFD_PRINT = (110, 116, 116)
RED = (240, 70, 60)


class Slider:
    def __init__(self, key, label, unit, lo, hi, value, fmt="%.1f", step=None):
        self.key, self.label, self.unit = key, label, unit
        self.lo, self.hi, self.value, self.fmt = lo, hi, value, fmt
        self.step = step
        self.rect = pygame.Rect(0, 0, 0, 0)
        self.drag = False

    def set_from_x(self, x):
        f = min(1.0, max(0.0, (x - self.rect.x) / self.rect.w))
        v = self.lo + f * (self.hi - self.lo)
        if self.step:
            v = round(v / self.step) * self.step
        self.value = v

    def draw(self, surf, font, small, x, y, w, fw_value=None):
        surf.blit(font.render(self.label, True, TEXT), (x, y))
        val = (self.fmt % self.value) + " " + self.unit
        vs = font.render(val, True, ACCENT)
        surf.blit(vs, (x + w - vs.get_width(), y))
        self.rect = pygame.Rect(x, y + 26, w, 8)
        pygame.draw.rect(surf, (60, 64, 72), self.rect, border_radius=4)
        f = (self.value - self.lo) / (self.hi - self.lo)
        pygame.draw.rect(surf, ACCENT, (x, y + 26, int(w * f), 8), border_radius=4)
        pygame.draw.circle(surf, TEXT, (x + int(w * f), y + 30), 8)
        if fw_value is not None:
            t = small.render("прошивка: " + fw_value, True, DIM)
            surf.blit(t, (x, y + 40))


class Toggle:
    def __init__(self, label, value=False):
        self.label, self.value = label, value
        self.rect = pygame.Rect(0, 0, 0, 0)

    def draw(self, surf, font, x, y):
        self.rect = pygame.Rect(x, y, 22, 22)
        pygame.draw.rect(surf, (60, 64, 72), self.rect, border_radius=4)
        if self.value:
            pygame.draw.rect(surf, ACCENT, self.rect.inflate(-8, -8), border_radius=2)
        surf.blit(font.render(self.label, True, TEXT), (x + 32, y))
        self.rect.w = 32 + font.size(self.label)[0]


class Button:
    def __init__(self, label, action):
        self.label, self.action = label, action
        self.rect = pygame.Rect(0, 0, 0, 0)
        self.pressed = False

    def draw(self, surf, font, x, y, w, active=False):
        self.rect = pygame.Rect(x, y, w, 30)
        col = ACCENT if (self.pressed or active) else (60, 64, 72)
        pygame.draw.rect(surf, col, self.rect, border_radius=6)
        t = font.render(self.label, True, TEXT)
        surf.blit(t, (x + (w - t.get_width()) // 2, y + 5))


PRESETS = {
    "Зажигание": dict(oil_temp=20, oil_pressure=0.0, battery=12.4, lambda_v=0.0, egt=20, brakes=20),
    "Прогретый": dict(oil_temp=95, oil_pressure=3.5, battery=14.1, lambda_v=0.45, egt=450, brakes=60),
    "Перегрев масла": dict(oil_temp=128, oil_pressure=3.0, battery=14.1, lambda_v=0.45, egt=600, brakes=80),
    "Нет зарядки": dict(oil_temp=95, oil_pressure=3.0, battery=11.8, lambda_v=0.45, egt=450, brakes=60),
    "Горячие тормоза": dict(oil_temp=95, oil_pressure=3.5, battery=14.1, lambda_v=0.45, egt=450, brakes=370),
    "Перегрев EGT": dict(oil_temp=95, oil_pressure=3.5, battery=14.1, lambda_v=0.85, egt=1050, brakes=60),
}


class App:
    def __init__(self, args):
        self.args = args
        pygame.init()
        pygame.display.set_caption("PreludeExtraGuages — эмулятор")
        self.screen = pygame.display.set_mode((W, H))
        self.font = pygame.font.SysFont("DejaVu Sans", 17)
        self.small = pygame.font.SysFont("DejaVu Sans", 14)
        self.mono = pygame.font.SysFont("DejaVu Sans Mono", 14)
        self.big = pygame.font.SysFont("DejaVu Sans", 22, bold=True)
        self.clock = pygame.time.Clock()

        wb = args.wideband
        self.sliders = [
            Slider("oil_temp", "Температура масла", "°C", -20, 160, 20, "%.0f", 1),
            Slider("oil_pressure", "Давление масла", "бар", 0, 10, 0, "%.2f", 0.05),
            Slider("battery", "Напряжение бортсети", "В", 8, 18, 12.4, "%.2f", 0.05),
            (Slider("afr", "AFR (широкополосный)", "", 10, 20, 14.7, "%.1f", 0.1) if wb else
             Slider("lambda_v", "Лямбда-зонд", "В", 0, 1.1, 0.0, "%.2f", 0.01)),
            Slider("egt", "Температура выхлопа (EGT)", "°C", 0, 1100, 20, "%.0f", 5),
            Slider("brakes", "Температура тормозов", "°C", 0, 450, 20, "%.0f", 1),
        ]
        self.tc_open = Toggle("Обрыв термопары")
        self.lambda_swing = Toggle("Колебания лямбды 0,1–0,9 В, 1 Гц")
        self.dimmer = Toggle("Димер (габариты включены)  [D]")
        self.mode_btn = Button("Кнопка режима  [Space]", None)
        self.speed_btns = [Button("×1", 1.0), Button("×4", 4.0), Button("макс.", 0.0)]
        self.preset_btns = [Button(name, name) for name in PRESETS]
        self.restart_btn = Button("Перезапуск [R]", None)
        self.speed = 1.0
        self.dragging = None
        self.sim = None
        self.start_sim()

    # --- simulation ---------------------------------------------------------

    def start_sim(self):
        if self.sim:
            self.sim.close()
        self.sim = simcore.LiveSim(self.args.firmware, self.speed)
        self.oled = None
        self.vfd = "0" * 44
        self.alarm = 0
        self.t = 0.0
        self.log = []
        self.csv = None
        self.exit_code = None
        self.sent = None
        self.send_inputs(force=True)
        self.sim.send("dim %d" % self.dimmer.value)

    def inputs(self):
        v = {s.key: s.value for s in self.sliders}
        cmds = [
            sensors.oil_temp_input(v["oil_temp"]),
            sensors.oil_pressure_input(v["oil_pressure"]),
            sensors.battery_input(v["battery"]),
            (sensors.wideband_input(v["afr"], self.args.wideband) if self.args.wideband
             else sensors.lambda_input(self.lambda_now(v["lambda_v"]))),
            sensors.egt_input(v["egt"], self.tc_open.value),
            sensors.brakes_input(v["brakes"]),
        ]
        return cmds

    def lambda_now(self, slider_value):
        """Slider value, or a 1 Hz swing like a narrowband sensor in closed loop.
        The swing follows sim time, so it stays 1 Hz at any speed."""
        if not self.lambda_swing.value:
            return slider_value
        return round(0.5 + 0.4 * math.sin(2 * math.pi * self.t / 1000.0), 2)

    def send_inputs(self, force=False):
        cmds = self.inputs()
        if force or cmds != self.sent:
            changed = cmds if force or not self.sent else [c for c, o in zip(cmds, self.sent) if c != o]
            self.sim.send(*changed)
            self.sent = cmds

    def apply_events(self):
        for e in self.sim.poll():
            if "t" in e:
                self.t = e["t"]
            if "oled" in e:
                self.oled = e
            if "vfd" in e:
                self.vfd = e["vfd"]
            if "alarm" in e:
                self.alarm = e["alarm"]
            if "uart" in e:
                self.log.append("%9.1f  %s" % (e["t"], e["uart"]))
                self.log = self.log[-12:]
                rows = simcore.csv_rows([e])
                if rows:
                    self.csv = rows[0]
            if "exit" in e:
                self.exit_code = e["exit"]

    def set_speed(self, s):
        self.speed = s
        self.sim.send("speed %g" % s)

    # --- drawing ------------------------------------------------------------

    def draw_oled(self, x, y, scale=4):
        w, h = 128 * scale, 64 * scale
        pygame.draw.rect(self.screen, (8, 8, 10), (x - 10, y - 10, w + 20, h + 20), border_radius=8)
        if not self.oled or not self.oled.get("on"):
            return
        k = 0.35 + 0.65 * self.oled.get("contrast", 255) / 255.0
        col = tuple(int(c * k) for c in OLED_ON)
        surf = pygame.Surface((128, 64))
        surf.fill((0, 0, 0))
        pix = simcore.oled_pixels(self.oled)
        for yy in range(64):
            row = pix[yy]
            for xx in range(128):
                if row[xx]:
                    surf.set_at((xx, yy), col)
        self.screen.blit(pygame.transform.scale(surf, (w, h)), (x, y))

    # --- VFD: arcs drawn after the real Prelude IV panel --------------------

    @staticmethod
    def arc_point(cx, cy, a, b, deg):
        r = math.radians(deg)
        return (cx + a * math.cos(r), cy - b * math.sin(r))

    def arc_band(self, color, cx, cy, a, b, thick, d0, d1, steps=8):
        """Filled band along an ellipse between angles d0 > d1 (degrees)."""
        outer = [self.arc_point(cx, cy, a, b, d0 + (d1 - d0) * k / steps) for k in range(steps + 1)]
        inner = [self.arc_point(cx, cy, a - thick, b - thick, d1 + (d0 - d1) * k / steps)
                 for k in range(steps + 1)]
        pygame.draw.polygon(self.screen, color, outer + inner)

    def draw_gauge(self, cx, cy, a, b, thick, segments, d_start, d_end, widths=None,
                   last_orange=False):
        """Segments from d_start (left end) to d_end (right end)."""
        n = len(segments)
        widths = widths or [1.0 / n] * n
        total = sum(widths)
        span = d_start - d_end
        d = d_start
        for i, on in enumerate(segments):
            d1 = d - span * widths[i] / total
            if on:
                col = VFD_ORANGE if (last_orange and i == n - 1) else VFD_ON
            else:
                col = VFD_OFF
            self.arc_band(col, cx, cy, a, b, thick, d - 0.6, d1 + 0.6)
            d = d1

    def draw_vfd(self, x, y, w):
        s = self.screen
        pygame.draw.rect(s, VFD_GLASS, (x - 10, y - 10, w + 20, 160), border_radius=6)
        d = simcore.vfd_decode(self.vfd)
        under = VFD_ON if d["left_on"] else VFD_OFF

        # left gauge: E - 1/2 - F, 20 equal segments
        cx, cy, a, b = x + 128, y + 112, 118, 88
        self.draw_gauge(cx, cy, a, b, 22, d["left"], 168, 12)
        self.arc_band(under, cx, cy, a - 30, b - 30, 5, 160, 94)
        self.arc_band(under, cx, cy, a - 30, b - 30, 5, 86, 20)
        pygame.draw.circle(s, VFD_ORANGE if d["left_on"] else VFD_OFF,
                           [int(v) for v in self.arc_point(cx, cy, a - 28, b - 28, 166)], 4)
        pygame.draw.circle(s, under, [int(v) for v in self.arc_point(cx, cy, a - 28, b - 28, 90)], 4)
        pygame.draw.circle(s, under, [int(v) for v in self.arc_point(cx, cy, a - 28, b - 28, 14)], 4)
        for text, px in (("E", cx - a + 4), ("½", cx - 6), ("F", cx + a - 22)):
            s.blit(self.font.render(text, True, VFD_PRINT), (px, cy - 4 if text != "½" else cy - 40))

        # right gauge: C - H, 7 segments of different sizes, orange at H
        cx, cy, a, b = x + 392, y + 112, 112, 80
        self.draw_gauge(cx, cy, a, b, 24, d["right"], 165, 15, simcore.RIGHT_WIDTHS,
                        last_orange=True)
        uc = VFD_ON if d["right_on"] else VFD_OFF
        self.arc_band(uc, cx, cy, a - 32, b - 32, 5, 156, 24)
        c_on, h_on = d["label_c"], d["label_h"]
        pygame.draw.circle(s, VFD_ON if c_on else VFD_OFF,
                           [int(v) for v in self.arc_point(cx, cy, a - 30, b - 30, 162)], 5)
        pygame.draw.circle(s, VFD_ORANGE if h_on else VFD_OFF,
                           [int(v) for v in self.arc_point(cx, cy, a - 30, b - 30, 18)], 5)
        s.blit(self.big.render("C", True, VFD_ON if c_on else VFD_OFF), (cx - a + 2, cy - 6))
        s.blit(self.big.render("H", True, VFD_ON if h_on else VFD_OFF), (cx + a - 22, cy - 6))

        s.blit(self.mono.render(self.vfd, True, (70, 90, 85)), (x, y + 128))

    def fw_text(self, key):
        r = self.csv
        if not r:
            return None
        m = {"oil_temp": ("OIL_T", "%.1f °C"), "oil_pressure": ("OIL_P", "%.2f бар"),
             "battery": ("VOLT", "%.2f В"), "lambda_v": ("AFR", "%.2f В"),
             "afr": ("AFR", "%.2f"), "egt": ("EGT", "%.1f °C"), "brakes": ("BRAKES", "%.1f °C")}
        k, f = m[key]
        return f % r[k]

    def draw(self):
        s = self.screen
        s.fill(BG)
        self.draw_oled(30, 30)
        self.draw_vfd(30, 312, 512)

        # alarm lamp and status
        pygame.draw.circle(s, RED if self.alarm else (60, 30, 30), (580, 50), 16)
        s.blit(self.font.render("тревога (D5)", True, TEXT), (604, 40))
        status = "время МК: %.1f с" % (self.t / 1000.0)
        if self.exit_code is not None:
            status += "  — ядро остановлено (%s), R — перезапуск" % self.exit_code
        s.blit(self.font.render(status, True, DIM), (30, 482))

        # serial log
        pygame.draw.rect(s, PANEL, (20, 510, 540, 235), border_radius=8)
        s.blit(self.small.render("Serial 115200", True, DIM), (32, 516))
        for i, line in enumerate(self.log[-11:]):
            s.blit(self.mono.render(line[:70], True, TEXT), (32, 538 + i * 18))

        # controls
        x, w = 780, 390
        pygame.draw.rect(s, PANEL, (x - 20, 20, w + 40, 725), border_radius=8)
        y = 32
        for sl in self.sliders:
            sl.draw(s, self.font, self.small, x, y, w, self.fw_text(sl.key))
            y += 68
        self.tc_open.draw(s, self.font, x, y)
        y += 30
        if not self.args.wideband:
            self.lambda_swing.draw(s, self.font, x, y)
            y += 30
        self.dimmer.draw(s, self.font, x, y)
        y += 40
        self.mode_btn.draw(s, self.font, x, y, w)
        y += 44
        s.blit(self.small.render("Скорость:", True, DIM), (x, y + 6))
        for i, b in enumerate(self.speed_btns):
            b.draw(s, self.font, x + 90 + i * 100, y, 90, active=(b.action == self.speed))
        y += 44
        s.blit(self.small.render("Сценарии:", True, DIM), (x, y))
        y += 22
        for i, b in enumerate(self.preset_btns):
            b.draw(s, self.small, x + (i % 2) * (w // 2 + 5), y + (i // 2) * 36, w // 2 - 5)
        y += 3 * 36 + 6
        self.restart_btn.draw(s, self.font, x, y, w)

        # left-middle help
        help_lines = ["Space — кнопка режима", "D — димер", "R — перезапуск",
                      "1/2/3 — скорость", "P — снимок экрана", "Esc — выход"]
        for i, t in enumerate(help_lines):
            s.blit(self.small.render(t, True, DIM), (572, 96 + i * 20))
        pygame.display.flip()

    # --- events -------------------------------------------------------------

    def press_mode(self, down):
        self.mode_btn.pressed = down
        self.sim.send("btn %d" % (1 if down else 0))

    def screenshot(self):
        name = time.strftime("sim-%Y%m%d-%H%M%S.png")
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name)
        pygame.image.save(self.screen, path)
        self.log.append("снимок: " + path)

    def handle(self, ev):
        if ev.type == pygame.QUIT:
            return False
        if ev.type == pygame.KEYDOWN:
            if ev.key == pygame.K_ESCAPE:
                return False
            if ev.key == pygame.K_SPACE:
                self.press_mode(True)
            elif ev.key == pygame.K_d:
                self.dimmer.value = not self.dimmer.value
                self.sim.send("dim %d" % self.dimmer.value)
            elif ev.key == pygame.K_r:
                self.start_sim()
            elif ev.key == pygame.K_p:
                self.screenshot()
            elif ev.key in (pygame.K_1, pygame.K_2, pygame.K_3):
                self.set_speed({pygame.K_1: 1.0, pygame.K_2: 4.0, pygame.K_3: 0.0}[ev.key])
        if ev.type == pygame.KEYUP and ev.key == pygame.K_SPACE:
            self.press_mode(False)
        if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
            for sl in self.sliders:
                if sl.rect.inflate(16, 24).collidepoint(ev.pos):
                    self.dragging = sl
                    sl.set_from_x(ev.pos[0])
            for t in (self.tc_open, self.lambda_swing):
                if t.rect.collidepoint(ev.pos):
                    t.value = not t.value
            if self.dimmer.rect.collidepoint(ev.pos):
                self.dimmer.value = not self.dimmer.value
                self.sim.send("dim %d" % self.dimmer.value)
            if self.mode_btn.rect.collidepoint(ev.pos):
                self.press_mode(True)
            for b in self.speed_btns:
                if b.rect.collidepoint(ev.pos):
                    self.set_speed(b.action)
            for b in self.preset_btns:
                if b.rect.collidepoint(ev.pos):
                    for sl in self.sliders:
                        if sl.key in PRESETS[b.action]:
                            sl.value = PRESETS[b.action][sl.key]
            if self.restart_btn.rect.collidepoint(ev.pos):
                self.start_sim()
        if ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
            self.dragging = None
            if self.mode_btn.pressed:
                self.press_mode(False)
        if ev.type == pygame.MOUSEMOTION and self.dragging:
            self.dragging.set_from_x(ev.pos[0])
        return True

    def run(self):
        running = True
        while running:
            for ev in pygame.event.get():
                if not self.handle(ev):
                    running = False
            self.send_inputs()
            self.apply_events()
            self.draw()
            self.clock.tick(30)
        self.sim.close()
        pygame.quit()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--firmware", default=simcore.FIRMWARE, help="path to firmware.elf")
    ap.add_argument("--wideband", choices=sorted(sensors.WIDEBAND), default=None,
                    help="firmware built with AFR_WIDEBAND: preset of the controller")
    args = ap.parse_args()
    try:
        simcore.check_files(args.firmware)
    except FileNotFoundError as e:
        sys.exit(str(e))
    App(args).run()


if __name__ == "__main__":
    main()
