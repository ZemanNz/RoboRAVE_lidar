#!/usr/bin/env python3
"""
blbot_viz.py — Vizualizér a interaktivní simulátor pro režim "Blbot" (větev mod_blby_robot).

Žádné hledání hřiště, žádné bounding boxy, žádná mapa ani paměť enkodérů:
  - Hledá krátké rovné stěny svíček (170–470 mm) s dělením L-rohů a U-boxů v 90° zlomu
  - Ignoruje dlouhé zdi místnosti i jejich kolineární úlomky
  - Najde i izolované volné svíčky
  - U stěny dojede na ~46 cm, otočí se o 90° a OBJÍŽDÍ JI DO KRUHU (s boční P-korekcí)
  - Jakmile na boku uvidí nezakrytou svíčku, zastaví, otočí se, zhasne a odjede pryč!

Režimy:
  python3 blbot_viz.py --demo                  # živá 2D simulace celé herní smyčky (výchozí)
  python3 blbot_viz.py --load scans/xxx.json   # offline test detektoru na reálném skenu D200
  python3 blbot_viz.py --wifi [192.168.4.1]    # živě přes Wi-Fi UDP z ESP32 (ovládání + telemetrie)
"""

import argparse
import glob
import math
import os
import random
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import pygame

import field_viz as fv


# ============================================================================
#  Konstanty vzhledu a protokolu (odpovídají src/wifi_protocol.h)
# ============================================================================
WIN_W, WIN_H = 1360, 860
PANEL_W = 315

BG = (11, 15, 20)
CARD_BG = (16, 22, 29)
CARD_BORDER = (52, 68, 84)
GRID_C = (28, 38, 49)
TXT = (228, 236, 244)
DIM = (128, 146, 166)
GREEN = (72, 222, 138)
CYAN = (72, 205, 250)
YELLOW = (248, 212, 74)
ORANGE = (255, 146, 48)
RED = (242, 92, 92)
WHITE = (246, 248, 250)
MAGENTA = (226, 86, 186)
ROBOT_C = (52, 148, 248)
BTN_BG = (30, 42, 56)
BTN_HI = (42, 64, 90)

BLBOT_WIFI_MAGIC = 0x424C
BLBOT_MAX_WALLS = 10
BLBOT_MAX_ROOM_WALLS = 8
BLBOT_MAX_CANDLES = 6
BLBOT_MAX_RAW_PREVIEW = 144

STATE_NAMES = {
    0: "ČEKÁM",
    1: "HLEDÁM STĚNU",
    2: "OTÁČÍM NA CÍL",
    3: "JEDU K CÍLI",
    4: "KONTROLA PŘED STĚNOU",
    5: "OTOČENÍ 90° NA KRUH",
    6: "OBJÍŽDÍM DO KRUHU",
    7: "OTÁČÍM NA SVÍČKU",
    8: "DOJEZD & HAŠENÍ",
    9: "ODJEZD PRYČ",
}

WHEEL_BASE_MM = 225.0
ORBIT_RADIUS_MM = 470.0
ORBIT_BASE_SPEED = 58.0
ORBIT_IDEAL_SIDE_MM = 420.0
WALL_STOP_MM = 465.0
SOLO_STOP_MM = 420.0
EXTINGUISH_DIST_MM = 280.0


def wrap180(a: float) -> float:
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def norm360(a: float) -> float:
    a = a % 360.0
    if a < 0.0:
        a += 360.0
    return a


# ============================================================================
#  Python replika src/blbot_detector.h (pro --demo a offline test na scans/*.json)
# ============================================================================
@dataclass
class WallSeg:
    x1: float = 0.0
    y1: float = 0.0
    x2: float = 0.0
    y2: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    dx: float = 0.0
    dy: float = 0.0
    len_mm: float = 0.0
    dist_mm: float = 0.0
    ang_deg: float = 0.0
    max_err_mm: float = 0.0
    pts: int = 0
    has_corner: bool = False
    is_room_wall: bool = False
    score: float = 0.0


@dataclass
class CandleCand:
    x: float = 0.0
    y: float = 0.0
    dist_mm: float = 0.0
    ang_deg: float = 0.0
    width_mm: float = 0.0
    pts: int = 0
    isolated: bool = False


@dataclass
class SideCheck:
    candle_found: bool = False
    wall_blocked: bool = False
    side_dist_mm: float = 9999.0
    wall_edge_clear_deg: float = 0.0
    candle_x: float = 0.0
    candle_y: float = 0.0
    candle_dist_mm: float = 9999.0
    candle_ang_deg: float = 0.0
    candle_pts: int = 0


@dataclass
class WallCorner:
    valid: bool = False
    is_u: bool = False
    on_open_side: bool = False
    vx: float = 0.0
    vy: float = 0.0
    candle_x: float = 0.0
    candle_y: float = 0.0
    wp_x: float = 0.0
    wp_y: float = 0.0
    dir_x: float = 0.0
    dir_y: float = 0.0
    dist_mm: float = 0.0
    ang_deg: float = 0.0
    wall_a: int = -1
    wall_b: int = -1


@dataclass
class DetResult:
    walls: List[WallSeg] = field(default_factory=list)
    room_walls: List[WallSeg] = field(default_factory=list)
    candles: List[CandleCand] = field(default_factory=list)
    corner: WallCorner = field(default_factory=WallCorner)
    best_type: int = 0  # 0=NONE, 1=WALL, 2=SOLO, 3=CORNER (L/U)
    best_idx: int = -1
    target_x: float = 0.0
    target_y: float = 0.0
    target_dist_mm: float = 0.0
    target_ang_deg: float = 0.0


class BlbotDetector:
    def __init__(self, max_range_mm: float = 2200.0):
        self.min_range_mm = 130.0
        self.max_range_mm = max_range_mm
        self.min_intensity = 15
        self.min_wall_len_mm = 170.0
        self.max_wall_len_mm = 470.0
        self.max_wall_flat_err_mm = 26.0
        self.split_dist_mm = 28.0
        self.solo_max_range_mm = 1650.0
        self.min_candle_w_mm = 14.0
        self.max_candle_w_mm = 90.0
        self.candle_center_off = 20.0

    @staticmethod
    def _pt_to_seg(px: float, py: float, s: WallSeg) -> float:
        vx, vy = s.x2 - s.x1, s.y2 - s.y1
        l2 = vx * vx + vy * vy
        if l2 < 1e-4:
            return math.hypot(px - s.x1, py - s.y1)
        t = max(0.0, min(1.0, ((px - s.x1) * vx + (py - s.y1) * vy) / l2))
        return math.hypot(px - (s.x1 + t * vx), py - (s.y1 + t * vy))

    @staticmethod
    def _min_end_dist(a: WallSeg, b: WallSeg) -> float:
        return min(
            math.hypot(a.x1 - b.x1, a.y1 - b.y1),
            math.hypot(a.x1 - b.x2, a.y1 - b.y2),
            math.hypot(a.x2 - b.x1, a.y2 - b.y1),
            math.hypot(a.x2 - b.x2, a.y2 - b.y2),
        )

    @staticmethod
    def _fit_seg(arr: List[Tuple[float, float, float, float]]) -> WallSeg:
        n = len(arr)
        mx = sum(p[1] for p in arr) / n
        my = sum(p[2] for p in arr) / n
        cxx = sum((p[1] - mx) ** 2 for p in arr)
        cyy = sum((p[2] - my) ** 2 for p in arr)
        cxy = sum((p[1] - mx) * (p[2] - my) for p in arr)
        theta = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)
        ux, uy = math.cos(theta), math.sin(theta)
        min_t, max_t, max_e = 1e9, -1e9, 0.0
        for _, x, y, _ in arr:
            dx, dy = x - mx, y - my
            t = dx * ux + dy * uy
            e = abs(-dx * uy + dy * ux)
            if t < min_t:
                min_t = t
            if t > max_t:
                max_t = t
            if e > max_e:
                max_e = e
        x1, y1 = mx + min_t * ux, my + min_t * uy
        x2, y2 = mx + max_t * ux, my + max_t * uy
        cx, cy = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
        return WallSeg(
            x1=x1, y1=y1, x2=x2, y2=y2, cx=cx, cy=cy, dx=ux, dy=uy,
            len_mm=max_t - min_t, dist_mm=math.hypot(cx, cy),
            ang_deg=math.degrees(math.atan2(cx, cy)), max_err_mm=max_e, pts=n,
        )

    def _split_and_classify(self, arr, segs: List[WallSeg], cands: List[CandleCand], depth: int = 0):
        n = len(arr)
        if n < 2:
            return
        chord = math.hypot(arr[-1][1] - arr[0][1], arr[-1][2] - arr[0][2])
        if n <= 40 and self.min_candle_w_mm <= chord <= self.max_candle_w_mm:
            mx = sum(p[1] for p in arr) / n
            my = sum(p[2] for p in arr) / n
            dp = math.hypot(mx, my)
            if n >= 3 or (dp > 700.0 and n >= 2):
                cx = mx + (mx / dp * self.candle_center_off if dp > 1.0 else 0.0)
                cy = my + (my / dp * self.candle_center_off if dp > 1.0 else 0.0)
                cands.append(CandleCand(
                    x=cx, y=cy, dist_mm=dp + self.candle_center_off,
                    ang_deg=math.degrees(math.atan2(cx, cy)), width_mm=chord, pts=n,
                ))
                return
        if n < 4 or depth > 5:
            return

        vx, vy = arr[-1][1] - arr[0][1], arr[-1][2] - arr[0][2]
        vlen = math.hypot(vx, vy)
        max_d, split_i = 0.0, -1
        if vlen > 1.0:
            nx, ny = -vy / vlen, vx / vlen
            for i in range(1, n - 1):
                d = abs((arr[i][1] - arr[0][1]) * nx + (arr[i][2] - arr[0][2]) * ny)
                if d > max_d:
                    max_d, split_i = d, i
        else:
            for i in range(1, n - 1):
                d = math.hypot(arr[i][1] - arr[0][1], arr[i][2] - arr[0][2])
                if d > max_d:
                    max_d, split_i = d, i

        if max_d > self.split_dist_mm and 0 < split_i < n - 1:
            self._split_and_classify(arr[: split_i + 1], segs, cands, depth + 1)
            self._split_and_classify(arr[split_i:], segs, cands, depth + 1)
            return

        seg = self._fit_seg(arr)
        if seg.len_mm >= 90.0:
            segs.append(seg)

    def process_xy(self, pts: List[Tuple[float, float, float, float]], prefer_forward_only: bool = False) -> DetResult:
        """pts: list of (angle_deg, x_mm, y_mm, dist_mm)"""
        res = DetResult()
        filt = [
            (norm360(a), x, y, d)
            for (a, x, y, d) in pts
            if self.min_range_mm <= d <= self.max_range_mm
        ]
        if len(filt) < 3:
            return res
        filt.sort(key=lambda p: p[0])

        clusters = []
        s = 0
        for i in range(1, len(filt) + 1):
            cont = False
            if i < len(filt):
                d = math.hypot(filt[i][1] - filt[i - 1][1], filt[i][2] - filt[i - 1][2])
                thr = 52.0 + 0.012 * 0.5 * (filt[i][3] + filt[i - 1][3])
                cont = d <= thr
            if not cont:
                clusters.append(filt[s:i])
                s = i

        if len(clusters) >= 2:
            p_last = clusters[-1][-1]
            p_first = clusters[0][0]
            if math.hypot(p_last[1] - p_first[1], p_last[2] - p_first[2]) <= 52.0 + 0.012 * 0.5 * (p_last[3] + p_first[3]):
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()

        segs: List[WallSeg] = []
        cands: List[CandleCand] = []
        for cl in clusters:
            self._split_and_classify(cl, segs, cands, 0)

        for i, a in enumerate(segs):
            if a.len_mm > self.max_wall_len_mm:
                a.is_room_wall = True
                continue
            if a.len_mm < self.min_wall_len_mm or a.max_err_mm > self.max_wall_flat_err_mm or a.pts < 4:
                continue
            for j, b in enumerate(segs):
                if i == j or b.len_mm < 95.0 or b.pts < 3:
                    continue
                gap = self._min_end_dist(a, b)
                if gap > 280.0:
                    continue
                dot = abs(a.dx * b.dx + a.dy * b.dy)
                if dot >= 0.90:
                    perp = abs(-(b.cx - a.cx) * a.dy + (b.cy - a.cy) * a.dx)
                    if perp <= 42.0:
                        t1 = (b.x1 - a.cx) * a.dx + (b.y1 - a.cy) * a.dy
                        t2 = (b.x2 - a.cx) * a.dx + (b.y2 - a.cy) * a.dy
                        span = max(0.5 * a.len_mm, t1, t2) - min(-0.5 * a.len_mm, t1, t2)
                        if span > 520.0:
                            a.is_room_wall = True
                            break
                elif dot <= 0.55 and gap <= 135.0:
                    a.has_corner = True

        for s in segs:
            if s.is_room_wall:
                res.room_walls.append(s)
            elif (self.min_wall_len_mm <= s.len_mm <= self.max_wall_len_mm and
                  s.max_err_mm <= self.max_wall_flat_err_mm and s.pts >= 4):
                res.walls.append(s)

        for c in cands:
            if c.dist_mm > self.solo_max_range_mm:
                continue
            near = any(s.len_mm >= 120.0 and self._pt_to_seg(c.x, c.y, s) < 170.0 for s in segs)
            if not near:
                c.isolated = True
                res.candles.append(c)

        res.corner = self._detect_best_corner(res, prefer_forward_only)

        best_w_sc, best_w_i = 1e9, -1
        for i, w in enumerate(res.walls):
            if prefer_forward_only and abs(w.ang_deg) > 90.0:
                continue
            back_p = 650.0 if abs(w.ang_deg) > 135.0 else 0.0
            corner_b = -140.0 if w.has_corner else 0.0
            w.score = w.dist_mm + abs(w.ang_deg) * 2.2 + back_p + abs(w.len_mm - 300.0) * 0.4 + corner_b
            if w.score < best_w_sc:
                best_w_sc, best_w_i = w.score, i

        best_c_sc, best_c_i = 1e9, -1
        for i, c in enumerate(res.candles):
            if prefer_forward_only and abs(c.ang_deg) > 90.0:
                continue
            back_p = 650.0 if abs(c.ang_deg) > 135.0 else 0.0
            sc = c.dist_mm + abs(c.ang_deg) * 2.0 + back_p
            if sc < best_c_sc:
                best_c_sc, best_c_i = sc, i

        use_corner = res.corner.valid and (not prefer_forward_only or abs(res.corner.ang_deg) <= 90.0)
        take_solo = (best_c_i >= 0) and (
            (best_w_i < 0 and not use_corner) or (
                res.candles[best_c_i].dist_mm < 1100.0
                and res.candles[best_c_i].pts >= 3
                and abs(res.candles[best_c_i].ang_deg) <= 90.0
            )
        )
        if take_solo:
            c = res.candles[best_c_i]
            res.best_type, res.best_idx = 2, best_c_i
            res.target_x, res.target_y = c.x, c.y
            res.target_dist_mm, res.target_ang_deg = c.dist_mm, c.ang_deg
        elif use_corner:
            lc = res.corner
            res.best_type, res.best_idx = 3, lc.wall_a
            res.target_x = lc.wp_x if lc.on_open_side else lc.vx
            res.target_y = lc.wp_y if lc.on_open_side else lc.vy
            res.target_dist_mm = math.hypot(res.target_x, res.target_y)
            res.target_ang_deg = math.degrees(math.atan2(res.target_x, res.target_y))
        elif best_w_i >= 0:
            w = res.walls[best_w_i]
            res.best_type, res.best_idx = 1, best_w_i
            res.target_x, res.target_y = w.cx, w.cy
            res.target_dist_mm, res.target_ang_deg = w.dist_mm, w.ang_deg
        return res

    def _detect_best_corner(self, res: DetResult, prefer_forward_only: bool) -> WallCorner:
        best = WallCorner()
        best_sc = 1e9
        for i in range(len(res.walls)):
            for j in range(i + 1, len(res.walls)):
                a, b = res.walls[i], res.walls[j]
                if abs(a.dx * b.dx + a.dy * b.dy) > 0.55:
                    continue
                ae = [(a.x1, a.y1), (a.x2, a.y2)]
                be = [(b.x1, b.y1), (b.x2, b.y2)]
                min_d, ai, bi = 1e9, 0, 0
                for p in range(2):
                    for q in range(2):
                        d = math.hypot(ae[p][0] - be[q][0], ae[p][1] - be[q][1])
                        if d < min_d:
                            min_d, ai, bi = d, p, q
                if min_d > 140.0:
                    continue
                vx = 0.5 * (ae[ai][0] + be[bi][0])
                vy = 0.5 * (ae[ai][1] + be[bi][1])
                dist_v = math.hypot(vx, vy)
                ang_v = math.degrees(math.atan2(vx, vy))
                if prefer_forward_only and abs(ang_v) > 90.0:
                    continue
                uax, uay = ae[1 - ai][0] - vx, ae[1 - ai][1] - vy
                ubx, uby = be[1 - bi][0] - vx, be[1 - bi][1] - vy
                la, lb = math.hypot(uax, uay), math.hypot(ubx, uby)
                if la < 90.0 or lb < 90.0:
                    continue
                uax, uay = uax / la, uay / la
                ubx, uby = ubx / lb, uby / lb
                sx, sy = uax + ubx, uay + uby
                sl = math.hypot(sx, sy)
                if sl < 0.25:
                    continue
                dx, dy = sx / sl, sy / sl
                c = WallCorner(
                    valid=True, is_u=False, vx=vx, vy=vy, dir_x=dx, dir_y=dy,
                    candle_x=vx + dx * 215.0, candle_y=vy + dy * 215.0,
                    wp_x=vx + dx * 580.0, wp_y=vy + dy * 580.0,
                    wall_a=i, wall_b=j, dist_mm=dist_v, ang_deg=ang_v,
                )
                for k, w3 in enumerate(res.walls):
                    if k in (i, j):
                        continue
                    touch_a = self._min_end_dist(a, w3) <= 140.0 and abs(a.dx * w3.dx + a.dy * w3.dy) <= 0.55
                    touch_b = self._min_end_dist(b, w3) <= 140.0 and abs(b.dx * w3.dx + b.dy * w3.dy) <= 0.55
                    if touch_a or touch_b:
                        mid = a if touch_a else b
                        s1 = b if touch_a else a
                        ox, oy = s1.cx - mid.cx, s1.cy - mid.cy
                        ux, uy = (s1.dx, s1.dy) if (ox * s1.dx + oy * s1.dy) >= 0 else (-s1.dx, -s1.dy)
                        c.is_u = True
                        c.vx, c.vy, c.dir_x, c.dir_y = mid.cx, mid.cy, ux, uy
                        c.candle_x, c.candle_y = mid.cx + ux * 155.0, mid.cy + uy * 155.0
                        c.wp_x, c.wp_y = mid.cx + ux * 540.0, mid.cy + uy * 540.0
                        break
                c.on_open_side = ((-vx) * c.dir_x + (-vy) * c.dir_y) > (120.0 if c.is_u else 40.0)
                sc = dist_v + abs(ang_v) * 2.0 + (650.0 if abs(ang_v) > 135.0 else 0.0) + (-180.0 if c.on_open_side else 0.0) + (-120.0 if c.is_u else 0.0)
                if sc < best_sc:
                    best_sc, best = sc, c
        return best

    def check_side(self, pts: List[Tuple[float, float, float, float]], orbit_side: int, max_r: float = 900.0) -> SideCheck:
        out = SideCheck()
        sign = 1.0 if orbit_side >= 0 else -1.0
        side_pts = []
        for a, x, y, d in pts:
            if not (self.min_range_mm <= d <= max_r):
                continue
            rel = wrap180(a)
            sa = rel * sign
            if 40.0 <= sa <= 140.0:
                side_pts.append((sa, x, y, d))
                if 60.0 <= sa <= 122.0 and d < out.side_dist_mm:
                    out.side_dist_mm = d
        if len(side_pts) < 3:
            return out
        side_pts.sort(key=lambda p: p[0])

        clusters = []
        st = 0
        for i in range(1, len(side_pts) + 1):
            cont = i < len(side_pts) and math.hypot(side_pts[i][1] - side_pts[i - 1][1],
                                                    side_pts[i][2] - side_pts[i - 1][2]) <= 55.0
            if not cont:
                clusters.append(side_pts[st:i])
                st = i

        w_spans = []
        best_c = None
        for cl in clusters:
            n = len(cl)
            if n < 2:
                continue
            w = math.hypot(cl[-1][1] - cl[0][1], cl[-1][2] - cl[0][2])
            min_d = min(p[3] for p in cl)
            if w > 90.0 and n >= 4:
                w_spans.append((cl[0][0], cl[-1][0], min_d))
            elif 10.0 <= w <= 85.0 and (n >= 3 or (min_d > 650.0 and n >= 2)):
                mx = sum(p[1] for p in cl) / n
                my = sum(p[2] for p in cl) / n
                dp = math.hypot(mx, my)
                cx = mx + (mx / dp * self.candle_center_off if dp > 1.0 else 0.0)
                cy = my + (my / dp * self.candle_center_off if dp > 1.0 else 0.0)
                dc = dp + self.candle_center_off
                ang = math.degrees(math.atan2(cx, cy))
                sa_c = ang * sign
                if 62.0 <= sa_c <= 118.0 and dc <= 820.0:
                    if best_c is None or dc < best_c[2]:
                        best_c = (cx, cy, dc, ang, n)

        if w_spans and best_c is None:
            out.wall_blocked = True
        if best_c is not None:
            cx, cy, dc, ang, n = best_c
            sa_c = ang * sign
            occ = False
            min_gap = 90.0
            for ws in w_spans:
                if ws[2] < dc + 50.0:
                    if ws[0] - 10.0 <= sa_c <= ws[1] + 10.0 and ws[2] < dc + 25.0:
                        occ = True
                        min_gap = 0.0
                        break
                    min_gap = min(min_gap, abs(sa_c - ws[0]), abs(sa_c - ws[1]))
            out.wall_blocked = occ
            out.wall_edge_clear_deg = min_gap
            if not occ:
                out.candle_found = True
                out.candle_x, out.candle_y = cx, cy
                out.candle_dist_mm, out.candle_ang_deg, out.candle_pts = dc, ang, n
        return out


def compute_orbit_speeds(orbit_side: int, side_dist_mm: float) -> Tuple[float, float]:
    r_in = max(0.25, (ORBIT_RADIUS_MM - 0.5 * WHEEL_BASE_MM) / ORBIT_RADIUS_MM)
    r_out = (ORBIT_RADIUS_MM + 0.5 * WHEEL_BASE_MM) / ORBIT_RADIUS_MM
    v_in = ORBIT_BASE_SPEED * r_in
    v_out = ORBIT_BASE_SPEED * r_out
    corr = 0.0
    if 130.0 < side_dist_mm < 850.0:
        corr = max(-22.0, min(16.0, (side_dist_mm - ORBIT_IDEAL_SIDE_MM) * 0.085))
    v_out = max(20.0, min(88.0, v_out + corr))
    v_in = max(18.0, min(88.0, v_in - corr))
    return (v_in, v_out) if orbit_side < 0 else (v_out, v_in)


# ============================================================================
#  UDP klient pro živé spojení s ESP32 (BLBOT paket + volitelně RAW 360°)
# ============================================================================
class BlbotWifiClient:
    def __init__(self, ip: str, port: int = 3334):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
        except Exception:
            pass
        self.sock.settimeout(0.05)
        self.running = False
        self.lock = threading.Lock()
        self.latest_pkt: Optional[dict] = None
        self.latest_raw: List[Tuple[float, float, float, float]] = []
        self.raw_fps = 0.0
        self.rx_count = 0
        self.last_rx_ts = 0.0
        self.last_raw_ts = 0.0
        self._chunks = {}
        self._chunk_seq = -1

    def start(self):
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()
        self.send("BL PING")
        self.send("RAW PING")

    def stop(self):
        self.running = False
        try:
            self.send("RAW STOP")
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass

    def send(self, text: str):
        try:
            self.sock.sendto(text.encode("ascii"), (self.ip, self.port))
        except Exception:
            pass

    def _parse_blbot(self, data: bytes) -> Optional[dict]:
        hdr_fmt = "<HBBBBbBBBBBBBHHHffffffffffffBhhhhhh"
        hdr_sz = struct.calcsize(hdr_fmt)
        wall_fmt = "<hhhhHBB"
        wall_sz = struct.calcsize(wall_fmt)
        cand_fmt = "<hhHBB"
        cand_sz = struct.calcsize(cand_fmt)
        raw_bytes = BLBOT_MAX_RAW_PREVIEW * 4
        total_sz = hdr_sz + BLBOT_MAX_WALLS * wall_sz + BLBOT_MAX_ROOM_WALLS * wall_sz + BLBOT_MAX_CANDLES * cand_sz + raw_bytes + 96
        if len(data) < total_sz:
            return None
        vals = struct.unpack_from(hdr_fmt, data, 0)
        if vals[0] != BLBOT_WIFI_MAGIC:
            return None
        off = hdr_sz
        walls = []
        for i in range(BLBOT_MAX_WALLS):
            w = struct.unpack_from(wall_fmt, data, off + i * wall_sz)
            if i < vals[9]:
                walls.append(WallSeg(
                    x1=w[0], y1=w[1], x2=w[2], y2=w[3],
                    cx=0.5 * (w[0] + w[2]), cy=0.5 * (w[1] + w[3]),
                    len_mm=w[4], pts=w[5], has_corner=bool(w[6] & 1),
                    is_room_wall=False, score=1.0 if (w[6] & 2) else 0.0,
                ))
        off += BLBOT_MAX_WALLS * wall_sz
        room_walls = []
        for i in range(BLBOT_MAX_ROOM_WALLS):
            w = struct.unpack_from(wall_fmt, data, off + i * wall_sz)
            if i < vals[10]:
                room_walls.append(WallSeg(
                    x1=w[0], y1=w[1], x2=w[2], y2=w[3],
                    cx=0.5 * (w[0] + w[2]), cy=0.5 * (w[1] + w[3]),
                    len_mm=w[4], pts=w[5], is_room_wall=True,
                ))
        off += BLBOT_MAX_ROOM_WALLS * wall_sz
        candles = []
        for i in range(BLBOT_MAX_CANDLES):
            c = struct.unpack_from(cand_fmt, data, off + i * cand_sz)
            if i < vals[11]:
                candles.append(CandleCand(
                    x=c[0], y=c[1], dist_mm=c[2], pts=c[3],
                    isolated=bool(c[4] & 2), width_mm=1.0 if (c[4] & 1) else 0.0,
                ))
        off += BLBOT_MAX_CANDLES * cand_sz
        raw_cnt = vals[12]
        raw_xy = []
        for i in range(min(raw_cnt, BLBOT_MAX_RAW_PREVIEW)):
            rx, ry = struct.unpack_from("<hh", data, off + i * 4)
            ang = math.degrees(math.atan2(rx, ry))
            raw_xy.append((norm360(ang), float(rx), float(ry), math.hypot(rx, ry)))
        off += raw_bytes
        log_txt = data[off:off + 96].split(b"\x00", 1)[0].decode("utf-8", errors="ignore")
        cflag = vals[28]
        corner = WallCorner(
            valid=bool(cflag & 1), is_u=bool(cflag & 2), on_open_side=bool(cflag & 4),
            vx=vals[29], vy=vals[30], candle_x=vals[31], candle_y=vals[32],
            wp_x=vals[33], wp_y=vals[34],
        )
        return {
            "state": vals[1], "target_type": vals[2], "rbcx_ok": bool(vals[3]),
            "gyro_ok": bool(vals[4]), "orbit_side": vals[5], "side_candle_found": bool(vals[6]),
            "side_wall_blocked": bool(vals[7]), "ext_cnt": vals[8], "scans": vals[13],
            "log_seq": vals[14], "max_range_mm": vals[15], "fps": vals[16],
            "gyro_deg": vals[17], "vl": vals[18], "vr": vals[19],
            "orbit_deg": vals[20], "side_dist_mm": vals[21],
            "side_c_ang": vals[22], "side_c_dist": vals[23],
            "tx": vals[24], "ty": vals[25], "tdist": vals[26], "tang": vals[27],
            "corner": corner, "walls": walls, "room_walls": room_walls, "candles": candles,
            "raw_preview": raw_xy, "log": log_txt,
        }

    def _parse_raw_chunk(self, data: bytes):
        if len(data) < 16:
            return
        magic, seq, cidx, ctot, tot_pts, pcnt, off_cdeg, fps = struct.unpack_from("<HHBBHHHf", data, 0)
        if magic != 0x5257:
            return
        if seq != self._chunk_seq:
            self._chunk_seq = seq
            self._chunks = {}
        pts = []
        off = 16
        for i in range(pcnt):
            if off + 5 > len(data):
                break
            a_cd, d_mm, inten = struct.unpack_from("<HHB", data, off)
            off += 5
            if d_mm > 0 and inten >= 15:
                ang = a_cd * 0.01
                rad = math.radians(ang)
                pts.append((ang, d_mm * math.sin(rad), d_mm * math.cos(rad), float(d_mm)))
        self._chunks[cidx] = pts
        if len(self._chunks) >= ctot:
            merged = []
            for k in range(ctot):
                merged.extend(self._chunks.get(k, []))
            with self.lock:
                self.latest_raw = merged
                self.raw_fps = fps
                self.last_raw_ts = time.time()

    def _loop(self):
        last_ping = time.time()
        while self.running:
            now = time.time()
            if now - last_ping >= 0.8:
                last_ping = now
                self.send("BL PING")
                self.send("RAW PING")
            try:
                data, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except Exception:
                break
            # Vyčisti případnou frontu starých paketů, ať vždy kreslíme jen ten NEJNOVĚJŠÍ stav!
            latest_bl = None
            while True:
                if len(data) >= 4:
                    magic = struct.unpack_from("<H", data, 0)[0]
                    if magic == BLBOT_WIFI_MAGIC:
                        latest_bl = data
                    elif magic == 0x5257:
                        self._parse_raw_chunk(data)
                try:
                    self.sock.setblocking(False)
                    data, _ = self.sock.recvfrom(2048)
                except (BlockingIOError, socket.timeout):
                    break
                except Exception:
                    break
                finally:
                    self.sock.setblocking(True)
                    self.sock.settimeout(0.05)
            if latest_bl is not None:
                pkt = self._parse_blbot(latest_bl)
                if pkt is not None:
                    with self.lock:
                        self.latest_pkt = pkt
                        self.rx_count += 1
                        self.last_rx_ts = time.time()


# ============================================================================
#  2D Demo simulátor arény (1 volná + 1 stěna + L-roh + U-box)
# ============================================================================
def ray_seg_hit(ox, oy, dx, dy, x1, y1, x2, y2) -> Optional[float]:
    vx, vy = x2 - x1, y2 - y1
    denom = dx * vy - dy * vx
    if abs(denom) < 1e-6:
        return None
    wx, wy = x1 - ox, y1 - oy
    t = (wx * vy - wy * vx) / denom
    u = (wx * dy - wy * dx) / denom
    if t > 0.0 and 0.0 <= u <= 1.0:
        return t
    return None


def ray_circle_hit(ox, oy, dx, dy, cx, cy, r) -> Optional[float]:
    fx, fy = ox - cx, oy - cy
    b = 2.0 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - r * r
    disc = b * b - 4.0 * c
    if disc < 0.0:
        return None
    sd = math.sqrt(disc)
    t1 = (-b - sd) * 0.5
    if t1 > 0.0:
        return t1
    return None


class DemoArena:
    """Interaktivní simulace celé bezpaměťové smyčky Blbota v aréně 3.5 × 2.4 m."""

    def __init__(self, detector: BlbotDetector):
        self.det = detector
        self.w = 3500.0
        self.h = 2400.0
        self.reset()

    def _add_candle_walls(self, cx, cy, angle_deg, wtype):
        rad = math.radians(angle_deg)
        # wtype: 0=solo, 1=1wall, 2=L, 3=U
        sides = []
        if wtype >= 1:
            sides.append(0.0)
        if wtype >= 2:
            sides.append(90.0)
        if wtype >= 3:
            sides.append(-90.0)
        d = 155.0
        half = 150.0
        for s_off in sides:
            a = rad + math.radians(s_off)
            nx, ny = math.cos(a), math.sin(a)
            tx, ty = -ny, nx
            wx, wy = cx + nx * d, cy + ny * d
            self.world_walls.append((wx - tx * half, wy - ty * half, wx + tx * half, wy + ty * half, False))

    def reset(self):
        self.world_walls = [
            (0, 0, self.w, 0, True), (self.w, 0, self.w, self.h, True),
            (self.w, self.h, 0, self.h, True), (0, self.h, 0, 0, True),
        ]
        # 4 svíčky podle RoboRAVE: volná, 1 stěna, L-roh, U-box
        self.candles = [
            {"x": 1150.0, "y": 1350.0, "type": 0, "ext": False},
            {"x": 2050.0, "y": 720.0,  "type": 1, "ext": False},
            {"x": 2700.0, "y": 1750.0, "type": 2, "ext": False},
            {"x": 850.0,  "y": 1820.0, "type": 3, "ext": False},
        ]
        self._add_candle_walls(2050.0, 720.0, 145.0, 1)
        self._add_candle_walls(2700.0, 1750.0, -35.0, 2)
        self._add_candle_walls(850.0, 1820.0, -145.0, 3)

        # Robot startuje u spodní stěny čelem dovnitř
        self.rx, self.ry, self.rh = 1500.0, 240.0, 12.0  # 0° = +Y, +90° = +X
        self.trail: List[Tuple[float, float]] = [(self.rx, self.ry)]
        self.state = 0
        self.running = False
        self.ext_cnt = 0
        self.orbit_side = -1
        self.orbit_accum = 0.0
        self.orbit_streak = 0
        self.orbit_candle_seen = False
        self.orbit_candle_seen_deg = 0.0
        self.orbit_flipped = False
        self.just_escaped = True
        self.last_c_ang = 0.0
        self.escape_cnt = 0
        self.spin_cnt = 0
        self.target_type = 0
        self.target_ang = 0.0
        self.target_dist = 0.0
        self.turn_rem = 0.0
        self.drive_rem = 0.0
        self.drive_dir = 1.0
        self.esc_phase = 0
        self.vl = self.vr = 0.0
        self.side_dist = 9999.0
        self.side_found = False
        self.side_blocked = False
        self.side_c_ang = 0.0
        self.side_c_dist = 0.0
        self.last_scan: List[Tuple[float, float, float, float]] = []
        self.last_det = DetResult()
        self.log = "DEMO připraveno — stiskni START [SPACE]!"
        self.scans = 0
        self.scan()

    def scan(self, prefer_forward_only: bool = False):
        pts = []
        num = 360
        hr = math.radians(self.rh)
        for i in range(num):
            rel = i * (360.0 / num)
            ang = hr + math.radians(rel)
            dx, dy = math.sin(ang), math.cos(ang)
            best = 4200.0
            for x1, y1, x2, y2, _ in self.world_walls:
                t = ray_seg_hit(self.rx, self.ry, dx, dy, x1, y1, x2, y2)
                if t is not None and 130.0 <= t < best:
                    best = t
            for c in self.candles:
                t = ray_circle_hit(self.rx, self.ry, dx, dy, c["x"], c["y"], 25.0)
                if t is not None and 130.0 <= t < best:
                    best = t
            if best < 4100.0:
                d = best + random.uniform(-3.0, 3.0)
                rr = math.radians(rel)
                pts.append((norm360(rel), d * math.sin(rr), d * math.cos(rr), d))
        self.last_scan = pts
        self.last_det = self.det.process_xy(pts, prefer_forward_only=prefer_forward_only)
        self.scans += 1

    def _move_robot(self, dist_mm: float):
        hr = math.radians(self.rh)
        nx = self.rx + math.sin(hr) * dist_mm
        ny = self.ry + math.cos(hr) * dist_mm
        # Jednoduchá kolize s hranicemi arény
        nx = max(140.0, min(self.w - 140.0, nx))
        ny = max(140.0, min(self.h - 140.0, ny))
        self.rx, self.ry = nx, ny
        if math.hypot(self.trail[-1][0] - nx, self.trail[-1][1] - ny) > 20.0:
            self.trail.append((nx, ny))
            if len(self.trail) > 900:
                self.trail.pop(0)

    def _front_blocked(self, stop_mm: float) -> bool:
        hits = sum(1 for _, x, y, d in self.last_scan if 130 <= y <= stop_mm and abs(x) <= 145)
        return hits >= 3

    def _rear_blocked(self, stop_mm: float) -> bool:
        hits = sum(1 for _, x, y, d in self.last_scan if -stop_mm <= y <= -130 and abs(x) <= 145)
        return hits >= 3

    def step(self, dt: float):
        if not self.running:
            return
        max_lin = 360.0 * dt
        max_turn = 140.0 * dt

        if self.state == 1:  # SEARCH
            self.scan(prefer_forward_only=(self.just_escaped and self.spin_cnt == 0))
            if self.last_det.best_type != 0:
                self.target_type = self.last_det.best_type
                self.target_ang = self.last_det.target_ang_deg
                self.target_dist = self.last_det.target_dist_mm
                self.target_open_corner = (self.target_type == 3 and self.last_det.corner.on_open_side)
                self.turn_rem = self.target_ang
                self.spin_cnt = 0
                self.just_escaped = False
                lbl = {1: "STĚNU", 2: "VOLNOU SVÍČKU", 3: "L/U ROH"}.get(self.target_type, "CÍL")
                self.log = f"Cíl: {lbl} ({self.target_dist:.0f} mm, {self.target_ang:+.0f}°)"
                self.state = 2
            else:
                self.spin_cnt += 1
                self.turn_rem = 70.0
                self.log = "Nevidím stěnu → otáčím se +70°"
                self.state = 2
                self.target_type = 0

        elif self.state == 2:  # TURN_TARGET
            step_a = max(-max_turn, min(max_turn, self.turn_rem))
            self.rh = norm360(self.rh + step_a)
            self.turn_rem -= step_a
            self.vl, self.vr = (50.0, -50.0) if step_a > 0 else (-50.0, 50.0)
            if abs(self.turn_rem) < 0.8:
                self.vl = self.vr = 0.0
                self.scan()
                if self.target_type == 0:
                    self.state = 1
                else:
                    stop = SOLO_STOP_MM if self.target_type == 2 else (0.0 if (self.target_type == 3 and getattr(self, "target_open_corner", False)) else WALL_STOP_MM)
                    self.drive_rem = max(0.0, self.target_dist - stop)
                    self.drive_dir = 1.0
                    self.state = 3

        elif self.state == 3:  # DRIVE_TARGET
            self.scan()
            # Blízký jasný kulatý shluk přímo před robotem -> hned sfouknout!
            if self.target_type == 1:
                sc_f = self._front_candle_clear()
                if sc_f is not None and sc_f[1] <= 700.0 and abs(sc_f[0]) <= 38.0:
                    self.vl = self.vr = 0.0
                    self.log = "Blízká volná svíčka v cestě → rovnou hasím!"
                    self.state = 8
                    return
            guard = 220.0 if self.target_type == 2 else 260.0
            if self.drive_rem > 10.0 and not self._front_blocked(guard):
                mv = min(max_lin, self.drive_rem)
                self._move_robot(mv)
                self.drive_rem -= mv
                self.vl = self.vr = 82.0
            else:
                self.vl = self.vr = 0.0
                if self.target_type == 2:
                    self.state = 8
                elif self.target_type == 3 and getattr(self, "target_open_corner", False):
                    lc = self.last_det.corner
                    self.turn_rem = math.degrees(math.atan2(lc.candle_x, lc.candle_y)) if lc.valid else 0.0
                    self.target_type = 2
                    self.log = "V 45° bodě L/U rohu → otáčím přímo na svíčku!"
                    self.state = 7
                else:
                    self.state = 4

        elif self.state == 4:  # INSPECT
            self.scan()
            sc_f = self._front_candle_clear()
            if sc_f is not None:
                self.target_ang = sc_f[0]
                self.target_dist = sc_f[1]
                self.log = "Svíčka přímo před stěnou → rovnou hasím!"
                self.state = 8
            else:
                self.orbit_side = -1 if (self.escape_cnt % 2 == 0) else 1
                self.orbit_flipped = False
                self.turn_rem = 90.0 if self.orbit_side < 0 else -90.0
                self.log = f"Kryto stěnou → otáčím 90° a objíždím {'CCW' if self.orbit_side < 0 else 'CW'}"
                self.state = 5

        elif self.state == 5:  # ORBIT_ALIGN
            step_a = max(-max_turn, min(max_turn, self.turn_rem))
            self.rh = norm360(self.rh + step_a)
            self.turn_rem -= step_a
            self.vl, self.vr = (50.0, -50.0) if step_a > 0 else (-50.0, 50.0)
            if abs(self.turn_rem) < 0.8:
                self.orbit_accum = 0.0
                self.orbit_streak = 0
                self.orbit_candle_seen = False
                self.orbit_candle_seen_deg = 0.0
                self.state = 6
                self.log = "Objíždím stěnu do kruhu..."

        elif self.state == 6:  # ORBIT_CIRCLE
            self.scan()
            if self._front_blocked(240.0):
                if not self.orbit_flipped:
                    self.orbit_flipped = True
                    self.orbit_side = -self.orbit_side
                    self.turn_rem = 180.0
                    self.log = "Překážka na kružnici → otáčím 180° a jedu druhou stranou!"
                    self.state = 5
                    return
                self.log = "Překážka na obou stranách → odjezd pryč"
                self._start_escape()
                return
            sc = self.det.check_side(self.last_scan, self.orbit_side, 900.0)
            self.side_dist = sc.side_dist_mm
            self.side_found = sc.candle_found
            self.side_blocked = sc.wall_blocked
            self.side_c_ang = sc.candle_ang_deg
            self.side_c_dist = sc.candle_dist_mm
            self.vl, self.vr = compute_orbit_speeds(self.orbit_side, sc.side_dist_mm)

            # Kinematika diferenciálního podvozku
            v_l = self.vl * 4.5
            v_r = self.vr * 4.5
            v_lin = 0.5 * (v_l + v_r)
            omega = (v_l - v_r) / WHEEL_BASE_MM  # + = CW (vpravo)
            d_deg = math.degrees(omega * dt)
            self.rh = norm360(self.rh + d_deg)
            self.orbit_accum += d_deg
            self._move_robot(v_lin * dt)

            if sc.candle_found:
                self.orbit_streak += 1
                self.last_c_ang = sc.candle_ang_deg
                self.target_dist = sc.candle_dist_mm
                if self.orbit_streak >= 2 and not self.orbit_candle_seen:
                    self.orbit_candle_seen = True
                    self.orbit_candle_seen_deg = self.orbit_accum
                    self.log = "Svíčka zahlédnuta → přetáčím +32° pro lepší úhel!"
                if self.orbit_candle_seen:
                    passed = abs(self.orbit_accum - self.orbit_candle_seen_deg)
                    if passed >= 32.0:
                        self.turn_rem = sc.candle_ang_deg
                        self.log = f"Dobrý úhel (+{passed:.0f}°, mezera {sc.wall_edge_clear_deg:.0f}°) → otáčím na svíčku"
                        self.state = 7
            else:
                if self.orbit_candle_seen:
                    self.turn_rem = self.last_c_ang
                    self.log = "Konec průzoru (druhá stěna) → zastavuji a otáčím na svíčku!"
                    self.state = 7
                    return
                self.orbit_streak = 0
            if abs(self.orbit_accum) > 395.0:
                self.log = "Celý kruh bez svíčky → jedu pryč"
                self._start_escape()

        elif self.state == 7:  # TURN_CANDLE
            step_a = max(-max_turn, min(max_turn, self.turn_rem))
            self.rh = norm360(self.rh + step_a)
            self.turn_rem -= step_a
            self.vl, self.vr = (50.0, -50.0) if step_a > 0 else (-50.0, 50.0)
            if abs(self.turn_rem) < 0.8:
                self.vl = self.vr = 0.0
                self.state = 8

        elif self.state == 8:  # EXTINGUISH
            self.scan()
            # Označ nejbližší svíčku před robotem jako zhašenou
            best_c, best_d = None, 900.0
            hr = math.radians(self.rh)
            for c in self.candles:
                d = math.hypot(c["x"] - self.rx, c["y"] - self.ry)
                if d < best_d:
                    # Uhel k ni
                    ang_w = math.degrees(math.atan2(c["x"] - self.rx, c["y"] - self.ry))
                    if abs(wrap180(ang_w - self.rh)) < 50.0:
                        best_c, best_d = c, d
            if best_c is not None:
                best_c["ext"] = True
                self.ext_cnt += 1
                self.log = f"SVÍČKA ZHASNUTA (#{self.ext_cnt})! Odjíždím bez paměti."
            else:
                self.log = "Dojezd hotov → odjíždím dál."
            self._start_escape()

        elif self.state == 9:  # ESCAPE
            self.scan()
            if self.esc_phase == 0:
                if self.drive_rem > 10.0 and not self._rear_blocked(175.0):
                    mv = min(max_lin, self.drive_rem)
                    self._move_robot(-mv)
                    self.drive_rem -= mv
                    self.vl = self.vr = -70.0
                else:
                    sign = 1.0 if (self.escape_cnt % 2 == 0) else -1.0
                    self.turn_rem = sign * (135.0 + (self.escape_cnt % 3) * 15.0)
                    self.esc_phase = 1
            elif self.esc_phase == 1:
                step_a = max(-max_turn, min(max_turn, self.turn_rem))
                self.rh = norm360(self.rh + step_a)
                self.turn_rem -= step_a
                self.vl, self.vr = (50.0, -50.0) if step_a > 0 else (-50.0, 50.0)
                if abs(self.turn_rem) < 0.8:
                    self.drive_rem = 450.0
                    self.esc_phase = 2
            else:
                if self.drive_rem > 10.0 and not self._front_blocked(260.0):
                    mv = min(max_lin, self.drive_rem)
                    self._move_robot(mv)
                    self.drive_rem -= mv
                    self.vl = self.vr = 82.0
                else:
                    self.escape_cnt += 1
                    self.spin_cnt = 0
                    self.just_escaped = True
                    self.vl = self.vr = 0.0
                    self.state = 1

    def _front_candle_clear(self) -> Optional[Tuple[float, float]]:
        # Zkontroluje, zda je před robotem (< 750 mm, ±30°) malý shluk bez bližší stěny
        front = [(wrap180(a), x, y, d) for a, x, y, d in self.last_scan if abs(wrap180(a)) <= 35.0 and 130 <= d <= 800]
        front.sort(key=lambda p: p[0])
        if len(front) < 2:
            return None
        clusters, st = [], 0
        for i in range(1, len(front) + 1):
            cont = i < len(front) and math.hypot(front[i][1] - front[i - 1][1], front[i][2] - front[i - 1][2]) <= 55.0
            if not cont:
                clusters.append(front[st:i])
                st = i
        min_wall_y = 9999.0
        best_c = None
        for cl in clusters:
            if len(cl) < 2:
                continue
            w = math.hypot(cl[-1][1] - cl[0][1], cl[-1][2] - cl[0][2])
            if w > 90.0 and len(cl) >= 4:
                for _, x, y, _ in cl:
                    if abs(x) <= 150.0 and y > 130.0:
                        min_wall_y = min(min_wall_y, y)
            elif 10.0 <= w <= 85.0 and len(cl) >= 3:
                mx = sum(p[1] for p in cl) / len(cl)
                my = sum(p[2] for p in cl) / len(cl)
                d = math.hypot(mx, my) + 20.0
                if best_c is None or d < best_c[1]:
                    best_c = (math.degrees(math.atan2(mx, my)), d, my)
        if best_c is not None and best_c[2] + 30.0 < min_wall_y:
            return (best_c[0], best_c[1])
        return None

    def _start_escape(self):
        self.drive_rem = 240.0
        self.esc_phase = 0
        self.side_found = False
        self.vl = self.vr = 0.0
        self.state = 9


# ============================================================================
#  Vykreslování
# ============================================================================
def draw_robot_arrow(scr, cx, cy, heading_rad=0.0, r=16):
    pygame.draw.circle(scr, ROBOT_C, (int(cx), int(cy)), r)
    pygame.draw.circle(scr, WHITE, (int(cx), int(cy)), r, 2)
    tip = (int(cx + math.sin(heading_rad) * (r + 12)), int(cy - math.cos(heading_rad) * (r + 12)))
    pygame.draw.line(scr, YELLOW, (int(cx), int(cy)), tip, 3)


def draw_radar_view(scr, rect: pygame.Rect, pts, det: DetResult, max_range_mm: float,
                    f_hdr, f_sm, orbit_side: int = 0, side_dist: float = 0.0,
                    side_found: bool = False, side_c_ang: float = 0.0, side_c_dist: float = 0.0,
                    state: int = 0):
    pygame.draw.rect(scr, CARD_BG, rect, border_radius=8)
    pygame.draw.rect(scr, CARD_BORDER, rect, 1, border_radius=8)
    scr.blit(f_hdr.render("1. RADAR ROBOTA (stěny 17–47 cm + volné svíčky)", True, CYAN), (rect.x + 12, rect.y + 8))

    inner = rect.inflate(-16, -38)
    inner.y += 14
    cx, cy = inner.centerx, inner.centery
    view_r = max(1800.0, max_range_mm * 1.08)
    sc = min(inner.width, inner.height) * 0.48 / view_r
    to_s = lambda x, y: (int(cx + x * sc), int(cy - y * sc))

    # Kružnice vzdáleností po 0.5 m + limit detekce
    for rm in range(500, int(view_r) + 500, 500):
        px = int(rm * sc)
        if px > 8:
            pygame.draw.circle(scr, GRID_C, (cx, cy), px, 1)
            scr.blit(f_sm.render(f"{rm/1000:.1f}m", True, (68, 86, 106)), (cx + 4, cy - px + 2))
    pygame.draw.circle(scr, (72, 118, 86), (cx, cy), int(max_range_mm * sc), 1)
    pygame.draw.line(scr, GRID_C, (cx - int(view_r * sc), cy), (cx + int(view_r * sc), cy), 1)
    pygame.draw.line(scr, GRID_C, (cx, cy - int(view_r * sc)), (cx, cy + int(view_r * sc)), 1)

    # Boční sektor kontroly při objíždění kružnice
    if state == 6 and orbit_side != 0:
        sign = 1.0 if orbit_side > 0 else -1.0
        for deg in (55, 125):
            ang = math.radians(deg * sign)
            end = (int(cx + math.sin(ang) * 900 * sc), int(cy - math.cos(ang) * 900 * sc))
            pygame.draw.line(scr, ORANGE if side_found else (90, 120, 145), (cx, cy), end, 1)

    # Surové body
    for _, x, y, d in pts:
        col = (198, 212, 224) if d <= max_range_mm else (70, 82, 96)
        px, py = to_s(x, y)
        if inner.collidepoint(px, py):
            scr.fill(col, (px - 1, py - 1, 2, 2))

    # Dlouhé zdi místnosti (ignorovane — šedofialové)
    for w in det.room_walls:
        pygame.draw.line(scr, (130, 86, 145), to_s(w.x1, w.y1), to_s(w.x2, w.y2), 2)

    # Krátké stěny svíček (17–47 cm) — zelené / azurové pro L-roh / silně žluté pro vybraný cíl
    for i, w in enumerate(det.walls):
        is_tgt = (det.best_type == 1 and det.best_idx == i) or (w.score == 1.0 and det.best_type == 1 and det.best_idx == -1)
        col = YELLOW if is_tgt else (CYAN if w.has_corner else GREEN)
        pygame.draw.line(scr, col, to_s(w.x1, w.y1), to_s(w.x2, w.y2), 5 if is_tgt else 3)
        mp = to_s(w.cx, w.cy)
        tag = f"{w.len_mm/10:.0f}cm" + (" L/U" if w.has_corner else "")
        scr.blit(f_sm.render(tag, True, col), (mp[0] + 5, mp[1] - 12))
        if is_tgt:
            pygame.draw.line(scr, (180, 165, 65), (cx, cy), mp, 1)
            pygame.draw.circle(scr, YELLOW, mp, 6, 2)

    # Volné izolované svíčky
    for i, c in enumerate(det.candles):
        is_tgt = (det.best_type == 2 and det.best_idx == i) or (c.width_mm == 1.0 and det.best_type == 2 and det.best_idx == -1)
        cp = to_s(c.x, c.y)
        pygame.draw.circle(scr, YELLOW if is_tgt else ORANGE, cp, 8 if is_tgt else 6, 2)
        scr.blit(f_sm.render(f"VOLNÁ {c.dist_mm/1000:.2f}m", True, ORANGE), (cp[0] + 9, cp[1] - 6))
        if is_tgt:
            pygame.draw.line(scr, (200, 130, 50), (cx, cy), cp, 1)

    # Spojený L-roh / U-box se spočítaným nájezdovým úhlem (tyrkysová šipka 45° / 0°!)
    if det.corner.valid:
        lc = det.corner
        vp = to_s(lc.vx, lc.vy)
        cp = to_s(lc.candle_x, lc.candle_y)
        wp = to_s(lc.wp_x, lc.wp_y)
        c_col = CYAN if lc.on_open_side else YELLOW
        pygame.draw.circle(scr, c_col, vp, 5)
        pygame.draw.circle(scr, ORANGE, cp, 6, 2)
        fv.draw_arrow(pygame, scr, c_col, wp, cp, width=3, head=9)
        clbl = ("U 0°" if lc.is_u else "L 45°") + (" OTEVŘ" if lc.on_open_side else " ZADU")
        scr.blit(f_sm.render(clbl, True, c_col), (wp[0] + 6, wp[1] - 14))

    # Boční svíčka nalezená při objíždění
    if side_found and side_c_dist > 10.0:
        ang = math.radians(side_c_ang)
        sp = to_s(side_c_dist * math.sin(ang), side_c_dist * math.cos(ang))
        pygame.draw.circle(scr, MAGENTA, sp, 9, 2)
        scr.blit(f_sm.render("SVÍČKA!", True, MAGENTA), (sp[0] + 10, sp[1] - 8))

    # Náznak ideálního poloměru kruhu R=47 cm kolem středu robota
    pygame.draw.circle(scr, (48, 86, 110), (cx, cy), int(ORBIT_RADIUS_MM * sc), 1)
    draw_robot_arrow(scr, cx, cy, 0.0, r=14)


def draw_demo_arena(scr, rect: pygame.Rect, arena: DemoArena, f_hdr, f_sm):
    pygame.draw.rect(scr, CARD_BG, rect, border_radius=8)
    pygame.draw.rect(scr, CARD_BORDER, rect, 1, border_radius=8)
    scr.blit(f_hdr.render("2. ARÉNA DEMO (skutečná dráha + 4 svíčky: volná, 1 stěna, L, U)", True, GREEN),
             (rect.x + 12, rect.y + 8))
    inner = rect.inflate(-22, -46)
    inner.y += 18
    sc = min(inner.width / arena.w, inner.height / arena.h)
    ox = inner.centerx - 0.5 * arena.w * sc
    oy = inner.centery - 0.5 * arena.h * sc
    w2s = lambda x, y: (int(ox + x * sc), int(oy + (arena.h - y) * sc))

    pygame.draw.rect(scr, (18, 32, 24), (int(ox), int(oy), int(arena.w * sc), int(arena.h * sc)))
    for x1, y1, x2, y2, is_room in arena.world_walls:
        pygame.draw.line(scr, (72, 148, 100) if is_room else WHITE, w2s(x1, y1), w2s(x2, y2), 2 if is_room else 4)

    if len(arena.trail) > 1:
        pygame.draw.lines(scr, (92, 162, 250), False, [w2s(x, y) for x, y in arena.trail], 2)

    names = {0: "volná", 1: "1 stěna", 2: "L-roh", 3: "U-box"}
    for c in arena.candles:
        cp = w2s(c["x"], c["y"])
        col = GREEN if c["ext"] else ORANGE
        pygame.draw.circle(scr, col, cp, max(6, int(25 * sc)))
        lbl = f"{names[c['type']]}" + (" ✓" if c["ext"] else "")
        scr.blit(f_sm.render(lbl, True, col), (cp[0] + 8, cp[1] - 7))

    draw_robot_arrow(scr, *w2s(arena.rx, arena.ry), math.radians(arena.rh), r=max(8, int(110 * sc)))


def main():
    ap = argparse.ArgumentParser(description="Kybernoid 27 — Vizualizér a simulátor Blbota")
    ap.add_argument("--demo", action="store_true", help="Interaktivní 2D simulace celé herní smyčky")
    ap.add_argument("--load", help="Offline test detektoru na uloženém skenu scans/*.json")
    ap.add_argument("--wifi", nargs="?", const="192.168.4.1", help="Živý UDP stream z ESP32")
    args = ap.parse_args()

    mode = "WIFI" if args.wifi else ("FILE" if args.load else "DEMO")
    if not args.wifi and not args.load and not args.demo:
        mode = "DEMO"

    pygame.init()
    scr = pygame.display.set_mode((WIN_W, WIN_H), pygame.RESIZABLE)
    pygame.display.set_caption("Kybernoid 27 — BLBOT (stěny 17–47 cm + objíždění do kruhu)")
    f_title = pygame.font.SysFont("dejavusans", 19, bold=True)
    f_hdr = pygame.font.SysFont("dejavusans", 13, bold=True)
    f_sm = pygame.font.SysFont("dejavusans", 12)
    f_big = pygame.font.SysFont("dejavusans", 14, bold=True)
    clock = pygame.time.Clock()

    det = BlbotDetector(max_range_mm=2200.0)
    arena = DemoArena(det)
    wifi: Optional[BlbotWifiClient] = None
    scan_files = sorted(glob.glob("scans/scan_*.json"))
    file_idx = len(scan_files) - 1 if scan_files else -1
    file_pts: List[Tuple[float, float, float, float]] = []
    file_det = DetResult()
    hz_val = 3

    def load_file(idx: int):
        nonlocal file_idx, file_pts, file_det
        if not scan_files:
            return
        file_idx = idx % len(scan_files)
        raw, _ = fv.load_scan_json(scan_files[file_idx])
        file_pts = []
        for p in raw:
            if p.dist_mm > 0 and p.intensity >= 15:
                rad = math.radians(p.angle_deg)
                file_pts.append((norm360(p.angle_deg), p.dist_mm * math.sin(rad), p.dist_mm * math.cos(rad), p.dist_mm))
        file_det = det.process_xy(file_pts)

    if mode == "WIFI":
        wifi = BlbotWifiClient(args.wifi, 3334)
        wifi.start()
    elif mode == "FILE":
        if args.load in scan_files:
            load_file(scan_files.index(args.load))
        else:
            raw, _ = fv.load_scan_json(args.load)
            file_pts = [
                (norm360(p.angle_deg), p.dist_mm * math.sin(math.radians(p.angle_deg)),
                 p.dist_mm * math.cos(math.radians(p.angle_deg)), p.dist_mm)
                for p in raw if p.dist_mm > 0 and p.intensity >= 15
            ]
            file_det = det.process_xy(file_pts)

    buttons = {}

    def make_btn(x, y, w, h, key, label, active=False, col=CYAN):
        r = pygame.Rect(x, y, w, h)
        buttons[key] = r
        pygame.draw.rect(scr, BTN_HI if active else BTN_BG, r, border_radius=6)
        pygame.draw.rect(scr, col if active else CARD_BORDER, r, 1, border_radius=6)
        ts = f_sm.render(label, True, col if active else TXT)
        scr.blit(ts, (r.centerx - ts.get_width() // 2, r.centery - ts.get_height() // 2))

    running = True
    while running:
        dt = min(0.05, clock.tick(60) / 1000.0)
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_ESCAPE:
                    running = False
                elif ev.key == pygame.K_SPACE:
                    if mode == "DEMO":
                        arena.running = not arena.running
                        if arena.running and arena.state == 0:
                            arena.state = 1
                    elif mode == "WIFI" and wifi:
                        wifi.send("BL START")
                elif ev.key == pygame.K_x:
                    if mode == "DEMO":
                        arena.running = False
                    elif mode == "WIFI" and wifi:
                        wifi.send("BL STOP")
                elif ev.key == pygame.K_r and mode == "DEMO":
                    arena.reset()
                elif ev.key == pygame.K_LEFT and scan_files:
                    mode = "FILE"
                    load_file(file_idx - 1)
                elif ev.key == pygame.K_RIGHT and scan_files:
                    mode = "FILE"
                    load_file(file_idx + 1)
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                for key, r in buttons.items():
                    if not r.collidepoint(ev.pos):
                        continue
                    if key == "start":
                        if mode == "DEMO":
                            arena.running = not arena.running
                            if arena.running and arena.state == 0:
                                arena.state = 1
                        elif mode == "WIFI" and wifi:
                            wifi.send("BL START")
                    elif key == "stop":
                        if mode == "DEMO":
                            arena.running = False
                        elif mode == "WIFI" and wifi:
                            wifi.send("BL STOP")
                    elif key == "reset":
                        arena.reset()
                        mode = "DEMO"
                    elif key == "orbit_test" and mode == "WIFI" and wifi:
                        wifi.send("BL TEST_ORBIT")
                    elif key == "range_dn":
                        det.max_range_mm = max(1200.0, det.max_range_mm - 200.0)
                        if mode == "WIFI" and wifi:
                            wifi.send(f"BL RANGE {int(det.max_range_mm)}")
                        elif mode == "FILE":
                            file_det = det.process_xy(file_pts)
                    elif key == "range_up":
                        det.max_range_mm = min(3800.0, det.max_range_mm + 200.0)
                        if mode == "WIFI" and wifi:
                            wifi.send(f"BL RANGE {int(det.max_range_mm)}")
                        elif mode == "FILE":
                            file_det = det.process_xy(file_pts)
                    elif key == "hz" and mode == "WIFI" and wifi:
                        hz_val = 6 if hz_val == 3 else 3
                        wifi.send(f"BL HZ {hz_val}")

        if mode == "DEMO":
            arena.step(dt)

        W, H = scr.get_size()
        scr.fill(BG)
        buttons.clear()

        # Levý ovládací panel
        pygame.draw.rect(scr, CARD_BG, (10, 10, PANEL_W - 10, H - 20), border_radius=8)
        pygame.draw.rect(scr, CARD_BORDER, (10, 10, PANEL_W - 10, H - 20), 1, border_radius=8)
        scr.blit(f_title.render("BLBOT REŽIM", True, YELLOW), (24, 22))
        src_txt = f"Wi-Fi: {args.wifi}" if mode == "WIFI" else (f"SOUBOR: {os.path.basename(scan_files[file_idx])}" if mode == "FILE" and scan_files else "DEMO ARÉNA 3.5×2.4m")
        scr.blit(f_sm.render(src_txt, True, GREEN if mode == "WIFI" else DIM), (24, 48))

        make_btn(24, 78, 130, 34, "start", "START [SPC]" if mode != "DEMO" or not arena.running else "PAUZA [SPC]", active=True, col=GREEN)
        make_btn(164, 78, 130, 34, "stop", "STOP [X]", active=False, col=RED)
        make_btn(24, 120, 130, 30, "reset", "RESET DEMO [R]")
        make_btn(164, 120, 130, 30, "orbit_test", "TEST KRUHU")
        make_btn(24, 158, 86, 28, "range_dn", "-0.2m")
        make_btn(116, 158, 86, 28, "range_up", "+0.2m")
        make_btn(208, 158, 86, 28, "hz", f"{hz_val} Hz", active=(hz_val == 3), col=CYAN)

        # Příprava dat pro zobrazení
        if mode == "WIFI" and wifi:
            with wifi.lock:
                pkt = wifi.latest_pkt
                raw_pts = list(wifi.latest_raw)
                now_t = time.time()
                online = (now_t - wifi.last_rx_ts) < 1.5
                raw_fresh = (now_t - wifi.last_raw_ts) < 0.55 and abs(wifi.last_raw_ts - wifi.last_rx_ts) < 0.25
            if pkt:
                # Pokud RAW trochu zaostává nebo vypadl paket, radši ukážeme 144 atomických bodů přímo z BlbotWifiPacket!
                pts_show = raw_pts if (raw_fresh and len(raw_pts) >= 80) else pkt["raw_preview"]
                det_show = DetResult(
                    walls=pkt["walls"], room_walls=pkt["room_walls"], candles=pkt["candles"],
                    corner=pkt["corner"],
                    best_type=pkt["target_type"], best_idx=-1,
                    target_x=pkt["tx"], target_y=pkt["ty"],
                    target_dist_mm=pkt["tdist"], target_ang_deg=pkt["tang"],
                )
                st_code = pkt["state"]
                info_lines = [
                    (f"Spojení: {'ONLINE' if online else 'ČEKÁM...'} | {pkt['fps']:.1f} Hz", GREEN if online else RED),
                    (f"Stav: {STATE_NAMES.get(st_code, '?')}", YELLOW),
                    (f"RBCX: {'OK' if pkt['rbcx_ok'] else 'OFF'} | Gyro: {pkt['gyro_deg']:.1f}°", GREEN if pkt["rbcx_ok"] else RED),
                    (f"Dosah detekce: {pkt['max_range_mm']/1000:.2f} m", CYAN),
                    (f"Stěny 17–47 cm: {len(pkt['walls'])}", GREEN),
                    (f"Zdi místnosti: {len(pkt['room_walls'])}", MAGENTA),
                    (f"Volné svíčky: {len(pkt['candles'])}", ORANGE),
                    (f"Zhasnuto: {pkt['ext_cnt']}", GREEN),
                    (f"Kola L/R: {pkt['vl']:.0f}% / {pkt['vr']:.0f}%", TXT),
                    (f"Kruh: {pkt['orbit_deg']:+.0f}° | bok: {pkt['side_dist_mm']:.0f} mm", CYAN),
                    (f"Boční svíčka: {'ANO!' if pkt['side_candle_found'] else ('KRYTO' if pkt['side_wall_blocked'] else '-')}",
                     MAGENTA if pkt["side_candle_found"] else DIM),
                ]
                log_txt = pkt["log"]
                o_side, s_dist, s_found, s_cang, s_cdist = (
                    pkt["orbit_side"], pkt["side_dist_mm"], pkt["side_candle_found"],
                    pkt["side_c_ang"], pkt["side_c_dist"],
                )
                rng_mm = float(pkt["max_range_mm"])
            else:
                pts_show, det_show, st_code = [], DetResult(), 0
                info_lines = [("Čekám na UDP paket z ESP32...", YELLOW), ("Připoj se k Wi-Fi Kybernoid27", DIM)]
                log_txt = ""
                o_side, s_dist, s_found, s_cang, s_cdist = 0, 0.0, False, 0.0, 0.0
                rng_mm = det.max_range_mm
        elif mode == "FILE":
            pts_show, det_show, st_code = file_pts, file_det, 0
            info_lines = [
                (f"Sken [{file_idx+1}/{len(scan_files)}] (←/→)", CYAN),
                (f"Bodů: {len(file_pts)}", TXT),
                (f"Dosah detekce: {det.max_range_mm/1000:.2f} m", CYAN),
                (f"Stěny 17–47 cm: {len(file_det.walls)}", GREEN),
                (f"Zdi místnosti (igno): {len(file_det.room_walls)}", MAGENTA),
                (f"Volné svíčky: {len(file_det.candles)}", ORANGE),
                (f"Cíl: {['ŽÁDNÝ','STĚNA','VOLNÁ','L/U ROH'][file_det.best_type]} {file_det.target_dist_mm:.0f} mm", YELLOW),
            ]
            log_txt = "Offline test nad reálným skenem D200."
            o_side, s_dist, s_found, s_cang, s_cdist = 0, 0.0, False, 0.0, 0.0
            rng_mm = det.max_range_mm
        else:
            pts_show, det_show, st_code = arena.last_scan, arena.last_det, arena.state
            info_lines = [
                (f"Stav: {STATE_NAMES.get(st_code, '?')}", YELLOW),
                (f"Zhasnuto: {arena.ext_cnt} / {len(arena.candles)}", GREEN),
                (f"Dosah: {det.max_range_mm/1000:.2f} m", CYAN),
                (f"Stěny 17–47 cm: {len(det_show.walls)}", GREEN),
                (f"Zdi místnosti: {len(det_show.room_walls)}", MAGENTA),
                (f"Volné svíčky: {len(det_show.candles)}", ORANGE),
                (f"Kola L/R: {arena.vl:.0f}% / {arena.vr:.0f}%", TXT),
                (f"Kruh: {arena.orbit_accum:+.0f}° | bok: {arena.side_dist if arena.side_dist < 9000 else 0:.0f} mm", CYAN),
                (f"Boční svíčka: {'ANO!' if arena.side_found else ('KRYTO' if arena.side_blocked else '-')}",
                 MAGENTA if arena.side_found else DIM),
                (f"Odskoků: {arena.escape_cnt} (0 paměti!)", DIM),
            ]
            log_txt = arena.log
            o_side, s_dist, s_found, s_cang, s_cdist = (
                arena.orbit_side, arena.side_dist, arena.side_found, arena.side_c_ang, arena.side_c_dist
            )
            rng_mm = det.max_range_mm

        y_info = 205
        for line, col in info_lines:
            scr.blit(f_sm.render(line, True, col), (24, y_info))
            y_info += 24

        scr.blit(f_big.render("LOG:", True, CYAN), (24, y_info + 16))
        # Zalamování logu
        words = log_txt.split()
        cur = ""
        yl = y_info + 40
        for w in words:
            if f_sm.size(cur + " " + w)[0] > PANEL_W - 42:
                scr.blit(f_sm.render(cur, True, TXT), (24, yl))
                yl += 18
                cur = w
            else:
                cur = (cur + " " + w).strip()
        if cur:
            scr.blit(f_sm.render(cur, True, TXT), (24, yl))

        # Legenda dole
        leg_y = H - 140
        for ltxt, lcol in [
            ("■ Zelená = stěna 17–47 cm", GREEN),
            ("■ Azurová = L-roh / U-box", CYAN),
            ("■ Žlutá = vybraný cíl", YELLOW),
            ("■ Fialová = zeď místnosti (igno)", (170, 110, 190)),
            ("■ Oranžová = volná svíčka", ORANGE),
        ]:
            scr.blit(f_sm.render(ltxt, True, lcol), (24, leg_y))
            leg_y += 21

        # Pravá část: radar (+ v režimu DEMO i aréna!)
        main_x = PANEL_W + 10
        main_w = W - main_x - 10
        if mode == "DEMO":
            rw = int(main_w * 0.50)
            radar_rect = pygame.Rect(main_x, 10, rw - 5, H - 20)
            arena_rect = pygame.Rect(main_x + rw + 5, 10, main_w - rw - 5, H - 20)
            draw_radar_view(scr, radar_rect, pts_show, det_show, rng_mm, f_hdr, f_sm,
                            o_side, s_dist, s_found, s_cang, s_cdist, st_code)
            draw_demo_arena(scr, arena_rect, arena, f_hdr, f_sm)
        else:
            radar_rect = pygame.Rect(main_x, 10, main_w, H - 20)
            draw_radar_view(scr, radar_rect, pts_show, det_show, rng_mm, f_hdr, f_sm,
                            o_side, s_dist, s_found, s_cang, s_cdist, st_code)

        pygame.display.flip()

    if wifi:
        wifi.stop()
    pygame.quit()


if __name__ == "__main__":
    main()
