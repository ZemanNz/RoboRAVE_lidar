#!/usr/bin/env python3
"""
test_svicka.py — Živý radar a ovládání pro větev test_svicka_1m
Zobrazuje výsek 90° (-45° až +45°) do vzdálenosti 1 m, detekovanou svíčku,
cílový kruh 28 cm a umožňuje spustit uzavřenou smyčku dojezdu ke svíčce.

Spuštění:
    python3 test_svicka.py                      # autodetekce portu, 921600 Bd
    python3 test_svicka.py /dev/ttyUSB0 921600  # explicitní port a rychlost
"""

import glob
import json
import math
import sys
import time
from collections import deque

import pygame
import serial


def find_port():
    for a in sys.argv[1:]:
        if not a.startswith("-"):
            return a
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else "/dev/ttyUSB0"


def get_baud():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    return int(args[1]) if len(args) > 1 else 921600


BG       = (18, 24, 30)
PANEL_BG = (26, 33, 41)
GRID     = (44, 58, 70)
CONE_BG  = (22, 38, 34)
TEXT     = (228, 236, 242)
MUTED    = (140, 158, 174)
CYAN     = (70, 215, 240)
ORANGE   = (255, 148, 48)
GREEN    = (75, 215, 125)
YELLOW   = (245, 208, 70)
RED      = (235, 85, 85)
BLUE     = (75, 150, 240)
BTN_BG   = (52, 64, 78)
BTN_HOV  = (68, 84, 102)


class TestSvickaApp:
    def __init__(self, port, baud):
        pygame.init()
        pygame.display.set_caption("TEST SVÍČKA 1 m / 90° (-45° až +45°)")
        self.W, self.H = 1120, 740
        self.screen = pygame.display.set_mode((self.W, self.H))
        self.clock = pygame.time.Clock()

        self.font_lg = pygame.font.SysFont("DejaVu Sans", 22, bold=True)
        self.font_md = pygame.font.SysFont("DejaVu Sans", 16, bold=True)
        self.font_sm = pygame.font.SysFont("DejaVu Sans", 14)
        self.font_xs = pygame.font.SysFont("DejaVu Sans", 13)

        self.port = port
        self.baud = baud
        self.ser = None
        self.rx_buf = b""
        self.logs = deque(maxlen=16)

        self.state = {
            "fov": 90,
            "range": 1000,
            "offset": 183.0,
            "target_mm": 280,
            "busy": 0,
            "fps": 0.0,
            "found": 0,
            "cx": 0.0,
            "cy": 0.0,
            "dist": 0.0,
            "surf": 0.0,
            "ang": 0.0,
            "cpts": 0,
            "cw": 0.0,
            "rbcx": 0,
            "gyro_ok": 0,
            "gyro": 0.0,
            "ujeto": 0.0,
            "pts": [],
        }

        self.connect()
        self.buttons = self._make_buttons()

    def _make_buttons(self):
        x, w = 20, 380
        half = (w - 10) // 2
        return [
            (pygame.Rect(x, 60,  w, 52),    "DOJET NA 28 cm (SPACE)",  BLUE,   lambda: self.send("GO")),
            (pygame.Rect(x, 122, half, 40), "JEN OTOČIT (T)",          BTN_BG, lambda: self.send("TURN")),
            (pygame.Rect(x + half + 10, 122, half, 40), "JEN DOJET (D)", BTN_BG, lambda: self.send("DRIVE")),
            (pygame.Rect(x, 172, half, 40), "ZMĚŘIT (M)",              BTN_BG, lambda: self.send("MEASURE")),
            (pygame.Rect(x + half + 10, 172, half, 40), "NULUJ GYRO (Z)", BTN_BG, lambda: self.send("ZERO")),
            (pygame.Rect(x, 222, half, 40), "OFFSET -1° (Q)",          BTN_BG, lambda: self.adjust_offset(-1.0)),
            (pygame.Rect(x + half + 10, 222, half, 40), "OFFSET +1° (E)", BTN_BG, lambda: self.adjust_offset(+1.0)),
            (pygame.Rect(x, 272, half, 42), "KALIBR. GYRO (C)",        BTN_BG, lambda: self.send("CAL")),
            (pygame.Rect(x + half + 10, 272, half, 42), "STOP (X)",    RED,    lambda: self.send("STOP")),
        ]

    def log(self, text, color=TEXT):
        ts = time.strftime("%H:%M:%S")
        line = f"{ts}  {text}"
        print(line, flush=True)
        self.logs.append((line, color))

    def connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            self.log(f"Připojeno k {self.port} @ {self.baud} Bd", GREEN)
            time.sleep(0.1)
            self.send("PING")
        except Exception as e:
            self.ser = None
            self.log(f"Nelze otevřít {self.port}: {e}", RED)

    def send(self, cmd):
        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode("ascii"))
            except Exception as e:
                self.log(f"Chyba zápisu: {e}", RED)

    def adjust_offset(self, delta):
        new_off = (self.state["offset"] + delta) % 360.0
        self.send(f"OFFSET {new_off:.1f}")

    def read_serial(self):
        if not self.ser:
            return
        try:
            data = self.ser.read(8192)
        except Exception as e:
            self.log(f"Serial odpojen: {e}", RED)
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            return

        if not data:
            return
        self.rx_buf += data
        while b"\n" in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b"\n", 1)
            text = line.decode("utf-8", errors="ignore").strip()
            if not text.startswith("{"):
                continue
            try:
                obj = json.loads(text)
            except Exception:
                continue
            if "log" in obj:
                msg = obj["log"]
                col = RED if ("CHYBA" in msg or "STOP" in msg) else (
                      YELLOW if "POZOR" in msg else (
                      GREEN if ("HOTOVO" in msg or "OTOC" in msg or "JED" in msg) else TEXT))
                self.log(msg, col)
            elif obj.get("test") == 1:
                self.state.update(obj)

    def draw_radar(self):
        panel_x = 430
        rect = pygame.Rect(panel_x, 15, self.W - panel_x - 15, self.H - 30)
        pygame.draw.rect(self.screen, (14, 20, 26), rect, border_radius=10)
        pygame.draw.rect(self.screen, GRID, rect, width=1, border_radius=10)

        max_r_mm = max(400.0, float(self.state["range"]))
        fov_deg = float(self.state["fov"])
        half_fov = fov_deg * 0.5
        target_mm = float(self.state["target_mm"])

        ox = rect.centerx
        oy = rect.bottom - 75
        scale = min((rect.height - 130) / max_r_mm, (rect.width - 80) / (2.0 * max_r_mm * math.sin(math.radians(max(half_fov, 30.0))) + 120.0))

        def to_px(x_mm, y_mm):
            return int(ox + x_mm * scale), int(oy - y_mm * scale)

        # Výsek -half_fov .. +half_fov
        poly = [(ox, oy)]
        steps = 40
        for i in range(steps + 1):
            a = math.radians(-half_fov + fov_deg * i / steps)
            poly.append(to_px(max_r_mm * math.sin(a), max_r_mm * math.cos(a)))
        pygame.draw.polygon(self.screen, CONE_BG, poly)
        pygame.draw.polygon(self.screen, (55, 115, 95), poly, width=2)

        # Kružnice vzdáleností (po 200 mm)
        r_step = 200
        r = r_step
        while r <= max_r_mm + 1:
            pts = []
            for i in range(steps + 1):
                a = math.radians(-half_fov + fov_deg * i / steps)
                pts.append(to_px(r * math.sin(a), r * math.cos(a)))
            if len(pts) > 1:
                pygame.draw.lines(self.screen, GRID, False, pts, 1)
            lx, ly = to_px(r * math.sin(math.radians(half_fov)), r * math.cos(math.radians(half_fov)))
            lbl = self.font_xs.render(f"{r} mm", True, MUTED)
            self.screen.blit(lbl, (lx + 6, ly - 8))
            r += r_step

        # Cílový oblouk (280 mm)
        tpts = []
        for i in range(steps + 1):
            a = math.radians(-half_fov + fov_deg * i / steps)
            tpts.append(to_px(target_mm * math.sin(a), target_mm * math.cos(a)))
        if len(tpts) > 1:
            pygame.draw.lines(self.screen, GREEN, False, tpts, 2)
        tx, ty = to_px(-target_mm * math.sin(math.radians(half_fov)), target_mm * math.cos(math.radians(half_fov)))
        self.screen.blit(self.font_xs.render(f"CÍL {int(target_mm)} mm", True, GREEN), (tx - 78, ty - 14))

        # Úhlové paprsky
        for deg in (-45, -30, -15, 0, 15, 30, 45):
            if abs(deg) > half_fov + 0.1:
                continue
            a = math.radians(deg)
            p2 = to_px(max_r_mm * math.sin(a), max_r_mm * math.cos(a))
            col = (95, 130, 150) if deg == 0 else GRID
            pygame.draw.line(self.screen, col, (ox, oy), p2, 2 if deg == 0 else 1)
            lp = to_px((max_r_mm + 45) * math.sin(a), (max_r_mm + 45) * math.cos(a))
            lbl = self.font_xs.render(f"{deg:+d}°" if deg != 0 else "0°", True, TEXT if deg == 0 else MUTED)
            self.screen.blit(lbl, (lp[0] - lbl.get_width() // 2, lp[1] - lbl.get_height() // 2))

        # Surové body v kuželu
        raw = self.state["pts"]
        for i in range(0, len(raw) - 1, 2):
            px, py = to_px(raw[i], raw[i + 1])
            pygame.draw.circle(self.screen, CYAN, (px, py), 3)

        # Robot ve středu (0,0)
        rob_r = max(16, int(110 * scale))
        pygame.draw.circle(self.screen, BLUE, (ox, oy), rob_r, 2)
        pygame.draw.polygon(self.screen, YELLOW, [
            (ox, oy - rob_r - 8),
            (ox - 8, oy - rob_r + 10),
            (ox + 8, oy - rob_r + 10),
        ])
        self.screen.blit(self.font_xs.render("ROBOT (0,0)", True, MUTED), (ox - 36, oy + rob_r + 8))

        # Detekovaná svíčka
        if self.state["found"]:
            cx, cy = self.state["cx"], self.state["cy"]
            sx, sy = to_px(cx, cy)
            ang = self.state["ang"]
            dist = self.state["dist"]
            err = dist - target_mm

            ok_aim = abs(ang) <= 2.5 and abs(err) <= 20.0
            col = GREEN if ok_aim else ORANGE

            pygame.draw.line(self.screen, col, (ox, oy), (sx, sy), 2)
            cr = max(8, int(25 * scale))
            pygame.draw.circle(self.screen, col, (sx, sy), cr)
            pygame.draw.circle(self.screen, (255, 240, 180), (sx, sy), max(3, cr // 3))

            tag = self.font_md.render(f"{dist:.0f} mm  |  {ang:+.1f}°", True, col)
            self.screen.blit(tag, (sx + cr + 8, sy - 10))
        else:
            lbl = self.font_md.render("V kuželu není žádná svíčka", True, MUTED)
            self.screen.blit(lbl, (rect.centerx - lbl.get_width() // 2, rect.top + 32))

        title = self.font_sm.render(
            f"Výsek: -{int(half_fov)}° až +{int(half_fov)}°  |  Dosah: {int(max_r_mm)} mm  |  Offset: {self.state['offset']:.1f}°  |  LiDAR: {self.state['fps']:.1f} Hz",
            True, TEXT,
        )
        self.screen.blit(title, (rect.left + 16, rect.top + 10))

    def draw_panel(self):
        pygame.draw.rect(self.screen, PANEL_BG, (0, 0, 420, self.H))
        hdr = self.font_lg.render("TEST SVÍČKA (1 m / 90°)", True, TEXT)
        self.screen.blit(hdr, (20, 18))

        mouse = pygame.mouse.get_pos()
        for rect, label, base_col, _ in self.buttons:
            col = tuple(min(255, c + 18) for c in base_col) if rect.collidepoint(mouse) else base_col
            pygame.draw.rect(self.screen, col, rect, border_radius=8)
            txt = self.font_md.render(label, True, (255, 255, 255))
            self.screen.blit(txt, (rect.centerx - txt.get_width() // 2, rect.centery - txt.get_height() // 2))

        # Status blok
        y = 330
        pygame.draw.rect(self.screen, (18, 24, 30), (20, y, 380, 145), border_radius=8)
        s = self.state
        rbcx_ok = bool(s["rbcx"])
        lines = [
            (f"Stav:   {'PRACUJI...' if s['busy'] else 'PŘIPRAVEN'}", YELLOW if s["busy"] else GREEN),
            (f"RBCX:   {'OK' if rbcx_ok else 'ODPOJENO'} | gyro={s['gyro']:.1f}° ({'OK' if s['gyro_ok'] else '?'}) | ujeto={s['ujeto']:.0f} mm",
             GREEN if rbcx_ok else RED),
            (f"Svíčka: {'VIDÍM' if s['found'] else 'nevidím'}  ({s['cpts']} bodů, šířka {s['cw']:.0f} mm)",
             ORANGE if s["found"] else MUTED),
            (f"Úhel:   {s['ang']:+.2f}°   (+ doprava, - doleva)",
             GREEN if (s["found"] and abs(s["ang"]) <= 2.5) else TEXT),
            (f"Vzdál.: {s['dist']:.0f} mm střed  |  {s['surf']:.0f} mm povrch  (cíl {int(s['target_mm'])})",
             GREEN if (s["found"] and abs(s["dist"] - s["target_mm"]) <= 20.0) else TEXT),
            (f"Offset: {s['offset']:.1f}°   (Q = -1°, E = +1°)", MUTED),
        ]
        ly = y + 10
        for txt, col in lines:
            self.screen.blit(self.font_sm.render(txt, True, col), (30, ly))
            ly += 22

        # Log (zalamování dlouhých řádků, aby bylo vidět každé číslo)
        self.screen.blit(self.font_sm.render("Log měření a pohybů:", True, MUTED), (20, 488))
        pygame.draw.rect(self.screen, (14, 19, 24), (20, 510, 380, 215), border_radius=8)
        wrapped = []
        for msg, col in list(self.logs):
            while len(msg) > 50:
                cut = msg.rfind(" ", 0, 50)
                if cut <= 10:
                    cut = 50
                wrapped.append((msg[:cut], col))
                msg = "  " + msg[cut:].lstrip()
            wrapped.append((msg, col))
        ly = 516
        for line, col in wrapped[-11:]:
            self.screen.blit(self.font_xs.render(line, True, col), (28, ly))
            ly += 18

    def run(self):
        running = True
        while running:
            self.read_serial()
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    running = False
                elif ev.type == pygame.KEYDOWN:
                    if ev.key == pygame.K_ESCAPE:
                        running = False
                    elif ev.key == pygame.K_SPACE:
                        self.send("GO")
                    elif ev.key == pygame.K_t:
                        self.send("TURN")
                    elif ev.key == pygame.K_d:
                        self.send("DRIVE")
                    elif ev.key == pygame.K_m:
                        self.send("MEASURE")
                    elif ev.key == pygame.K_z:
                        self.send("ZERO")
                    elif ev.key == pygame.K_c:
                        self.send("CAL")
                    elif ev.key == pygame.K_q:
                        self.adjust_offset(-1.0)
                    elif ev.key == pygame.K_e:
                        self.adjust_offset(+1.0)
                    elif ev.key == pygame.K_x:
                        self.send("STOP")
                elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                    for rect, _, _, fn in self.buttons:
                        if rect.collidepoint(ev.pos):
                            fn()

            self.screen.fill(BG)
            self.draw_panel()
            self.draw_radar()
            pygame.display.flip()
            self.clock.tick(30)

        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        pygame.quit()


if __name__ == "__main__":
    app = TestSvickaApp(find_port(), get_baud())
    app.run()
