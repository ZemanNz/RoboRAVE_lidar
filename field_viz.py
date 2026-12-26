#!/usr/bin/env python3
"""
field_viz.py — Prototyp detekce hrací plochy + čisté detekce svíček a stěn (D200)
=================================================================================
Dva samostatné pohledy vedle sebe:
  1) SUROVÝ LIDAR (všechny body jak je D200 bere — barva podle intenzity + dist==0)
  2) STABILIZOVANÉ POLE + SVÍČKY A STĚNY (časová paměť 10 skenů, protažené zdi,
     automatické pole max 3.5×2.4 m, čisté boxy, 0/1/2/3 stěny a nájezdové šipky 38 cm)

Režimy rozměru pole [D]:
  - AUTO POLE (max 3.5×2.4 m): samo pozná menší pokoj ze zdí, větší prostor omezí na 3.5×2.4 m
  - DOMA 3.0×2.0 m: pevný obdélník 3.0×2.0 m
  - SOUTĚŽ 3.5×2.4 m: pevný soutěžní obdélník 3.5×2.4 m

Spuštění:
  python3 field_viz.py                      # živě přes Wi-Fi (Kybernoid27)
  python3 field_viz.py --demo pokoj         # offline demo: pokoj se stíny od svíček
  python3 field_viz.py --demo telocvicna    # offline demo: 3.5×2.4 m + lavička + nohy
  python3 field_viz.py --demo volno         # offline demo: prázdný prostor bez zdí
  python3 field_viz.py --load scans/...json # načtení uloženého reálného skenu
"""

import argparse
import collections
import glob
import json
import math
import os
import random
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Tuple

# =============================================================================
#  KONSTANTY PROTOKOLU (musí sedět s src/wifi_protocol.h)
# =============================================================================
WIFI_DEFAULT_IP = "192.168.4.1"
WIFI_UDP_PORT = 3334
RAW_WIFI_MAGIC = 0x5257  # "RW"
RAW_HDR_FMT = "<HHBBHHHf"  # 16 bajtů
RAW_HDR_SIZE = struct.calcsize(RAW_HDR_FMT)
RAW_PT_FMT = "<HHB"  # 5 bajtů: angle_cdeg, dist_mm, intensity
RAW_PT_SIZE = struct.calcsize(RAW_PT_FMT)

MAX_COMP_LONG_MM = 3500.0
MAX_COMP_SHORT_MM = 2400.0
WAYPOINT_DIST_MM = 380.0
APPROACH_END_MM = 200.0
FIELD_WALL_MARGIN_MM = 140.0   # body blíž než 14 cm ke zdi/okraji pole jsou zdi/sokly, ne svíčky
CANDLE_EDGE_MIN_MM = 210.0     # střed svíčky musí být aspoň 21 cm od okraje pole (aby se k ní dalo dojet)
MIN_CANDLE_SEP_MM = 560.0      # dvě svíčky nemůžou být blíž než 56 cm (pravidla soutěže = 80 cm)

TARGET_SOLO = 0
TARGET_WALL = 1
TARGET_CORNER = 2
TARGET_UBOX = 3

TARGET_NAMES = {
    TARGET_SOLO: "volná",
    TARGET_WALL: "1 stěna",
    TARGET_CORNER: "L-roh",
    TARGET_UBOX: "U-box",
}


# =============================================================================
#  DATOVÉ STRUKTURY
# =============================================================================
@dataclass
class RawPoint:
    angle_deg: float  # [0, 360), 0° = dopředu (+Y), 90° = doprava (+X)
    dist_mm: float    # 0 = mimo dosah / bez odrazu
    intensity: int
    x: float = 0.0
    y: float = 0.0
    jitter_mm: float = 0.0  # rozptyl vzdálenosti v čase (pohyb člověka vs. pevná svíčka)

    def __post_init__(self):
        if self.dist_mm > 0.0:
            rad = math.radians(self.angle_deg)
            self.x = self.dist_mm * math.sin(rad)
            self.y = self.dist_mm * math.cos(rad)


@dataclass
class LineSegment:
    x1: float
    y1: float
    x2: float
    y2: float
    length_mm: float
    angle_deg: float   # orientace úsečky v [0, 180)
    point_count: int
    rmse_mm: float
    is_room_wall: bool
    indices: List[int] = field(default_factory=list)


@dataclass
class ExtendedWall:
    """Sloučená a přes stíny protažená vnější zeď (z 1 nebo více kolineárních úseků)."""
    x1: float
    y1: float
    x2: float
    y2: float
    span_len_mm: float
    visible_len_mm: float
    angle_deg: float
    piece_count: int
    pieces: List[LineSegment] = field(default_factory=list)
    indices: List[int] = field(default_factory=list)


@dataclass
class PointCluster:
    cx: float
    cy: float
    min_x: float
    max_x: float
    min_y: float
    max_y: float
    span_mm: float
    point_count: int
    is_large_obstacle: bool
    indices: List[int] = field(default_factory=list)
    avg_jitter_mm: float = 0.0
    is_clutter: bool = False       # True = noha / batoh / vlnovka / pohybující se divák / hustý dav
    clutter_reason: str = ""       # "VELKÝ", "POHYB", "NEPRAV.", "DAV/NOHY"


@dataclass
class DetectedTarget:
    """Kompletní detekovaná svíčka uvnitř vyčištěného pole (souřadnice robota i pole)."""
    id: int
    target_type: int              # 0=volná, 1=1 stěna, 2=L-roh, 3=U-box
    candle_x: float               # souřadnice robota (mm)
    candle_y: float
    field_x: float                # souřadnice uvnitř hřiště (mm)
    field_y: float
    candle_seen: bool             # True = přímo viditelný shluk, False = geometrický odhad za stěnou
    walls: List[Tuple[float, float, float, float]] = field(default_factory=list)  # (x1,y1,x2,y2) v souř. robota
    wp_x: float = 0.0             # nájezdový bod 38 cm od svíčky
    wp_y: float = 0.0
    end_x: float = 0.0            # konec dojezdu 20 cm od svíčky
    end_y: float = 0.0
    box_min_x: float = 0.0
    box_max_x: float = 0.0
    box_min_y: float = 0.0
    box_max_y: float = 0.0
    point_count: int = 0
    hits: int = 1


@dataclass
class FieldFit:
    valid: bool = False
    field_w_mm: float = 2000.0
    field_h_mm: float = 3000.0
    long_wall_start: bool = False
    capped_to_max: bool = False   # True pokud byl větší prostor oříznut na 3.5×2.4 m
    robot_x_mm: float = 1000.0
    robot_y_mm: float = 150.0
    field_theta_deg: float = 0.0
    score: float = -1e9
    wall_intrusions: int = 0
    occluded_checks: int = 0
    wall_align_score: float = 0.0
    inside_objects: int = 0
    confidence: float = 0.0
    stable_hits: int = 0
    corners_robot: List[Tuple[float, float]] = field(default_factory=list)


@dataclass
class DetectionResult:
    raw_count: int = 0
    zero_count: int = 0
    valid_count: int = 0
    filtered_count: int = 0
    memory_scans: int = 0
    max_dist_mm: float = 0.0
    zero_angles: List[float] = field(default_factory=list)
    raw_pts: List[RawPoint] = field(default_factory=list)
    valid_pts: List[RawPoint] = field(default_factory=list)
    segments: List[LineSegment] = field(default_factory=list)
    extended_walls: List[ExtendedWall] = field(default_factory=list)
    clusters: List[PointCluster] = field(default_factory=list)
    dominant_angles: List[float] = field(default_factory=list)
    fit: FieldFit = field(default_factory=FieldFit)
    pt_class: List[int] = field(default_factory=list)   # 0=vně, 1=uvnitř, 2=vnější zeď/překážka
    clutter_clusters: List[PointCluster] = field(default_factory=list)  # nohy / batohy / vlnovky / pohyb
    inside_clusters: List[PointCluster] = field(default_factory=list)
    targets: List[DetectedTarget] = field(default_factory=list)
    env_label: str = ""                                 # MÍSTNOST / ČÁSTEČNÉ ZDI / VOLNÝ PROSTOR
    active_wall_margin_mm: float = FIELD_WALL_MARGIN_MM
    sim_range_mm: float = 0.0                           # 0 = plný dosah, jinak simulované omezení (např. 1000 mm)
    calc_ms: float = 0.0


# =============================================================================
#  GEOMETRICKÉ POMOCNÉ FUNKCE
# =============================================================================
def norm_angle_180(deg: float) -> float:
    a = deg % 180.0
    return a if a >= 0.0 else a + 180.0


def angle_diff_180(a: float, b: float) -> float:
    d = abs(norm_angle_180(a) - norm_angle_180(b))
    return min(d, 180.0 - d)


def angle_diff_90(a: float, b: float) -> float:
    d = abs((a % 90.0) - (b % 90.0))
    return min(d, 90.0 - d)


def angle_diff_signed(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def point_to_line_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    ln = math.hypot(dx, dy)
    if ln < 1e-6:
        return math.hypot(px - x1, py - y1)
    return abs(dy * px - dx * py + x2 * y1 - y2 * x1) / ln


def point_to_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-6:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def line_intersection(x1, y1, x2, y2, x3, y3, x4, y4) -> Optional[Tuple[float, float]]:
    denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if abs(denom) < 1e-6:
        return None
    px = ((x1 * y2 - y1 * x2) * (x3 - x4) - (x1 - x2) * (x3 * y4 - y3 * x4)) / denom
    py = ((x1 * y2 - y1 * x2) * (y3 - y4) - (y1 - y2) * (x3 * y4 - y3 * x4)) / denom
    return px, py


def seg_intersect(ax: float, ay: float, bx: float, by: float,
                  cx: float, cy: float, dx: float, dy: float) -> bool:
    def ccw(p1x, p1y, p2x, p2y, p3x, p3y):
        return (p3y - p1y) * (p2x - p1x) - (p2y - p1y) * (p3x - p1x)

    d1 = ccw(ax, ay, bx, by, cx, cy)
    d2 = ccw(ax, ay, bx, by, dx, dy)
    d3 = ccw(cx, cy, dx, dy, ax, ay)
    d4 = ccw(cx, cy, dx, dy, bx, by)
    return ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0))


def robot_to_field(fit: FieldFit, rx: float, ry: float) -> Tuple[float, float]:
    rad = math.radians(fit.field_theta_deg)
    ux_x, ux_y = math.cos(rad), -math.sin(rad)
    uy_x, uy_y = math.sin(rad), math.cos(rad)
    fx = fit.robot_x_mm + rx * ux_x + ry * ux_y
    fy = fit.robot_y_mm + rx * uy_x + ry * uy_y
    return fx, fy


def compute_corners_robot(fit: FieldFit) -> List[Tuple[float, float]]:
    rad = math.radians(fit.field_theta_deg)
    ux_x, ux_y = math.cos(rad), -math.sin(rad)
    uy_x, uy_y = math.sin(rad), math.cos(rad)
    out = []
    for fx, fy in (
        (0.0, 0.0),
        (fit.field_w_mm, 0.0),
        (fit.field_w_mm, fit.field_h_mm),
        (0.0, fit.field_h_mm),
    ):
        dx = fx - fit.robot_x_mm
        dy = fy - fit.robot_y_mm
        out.append((dx * ux_x + dy * uy_x, dx * ux_y + dy * uy_y))
    return out


def pca_fit_segment(pts: List[RawPoint], indices: List[int]) -> Optional[LineSegment]:
    n = len(indices)
    if n < 3:
        return None
    mx = sum(pts[i].x for i in indices) / n
    my = sum(pts[i].y for i in indices) / n
    sxx = sxy = syy = 0.0
    for i in indices:
        dx = pts[i].x - mx
        dy = pts[i].y - my
        sxx += dx * dx
        sxy += dx * dy
        syy += dy * dy
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    ux, uy = math.cos(theta), math.sin(theta)
    nx, ny = -uy, ux

    min_t = 1e9
    max_t = -1e9
    err_sq = 0.0
    for i in indices:
        dx = pts[i].x - mx
        dy = pts[i].y - my
        t = dx * ux + dy * uy
        e = dx * nx + dy * ny
        if t < min_t:
            min_t = t
        if t > max_t:
            max_t = t
        err_sq += e * e

    length = max_t - min_t
    rmse = math.sqrt(err_sq / n)
    x1, y1 = mx + min_t * ux, my + min_t * uy
    x2, y2 = mx + max_t * ux, my + max_t * uy
    ang_deg = norm_angle_180(math.degrees(math.atan2(y2 - y1, x2 - x1)))
    return LineSegment(
        x1=x1, y1=y1, x2=x2, y2=y2,
        length_mm=length, angle_deg=ang_deg,
        point_count=n, rmse_mm=rmse,
        is_room_wall=False, indices=list(indices),
    )


def pca_merge_extended(pts: List[RawPoint], pieces: List[LineSegment]) -> ExtendedWall:
    all_idx: List[int] = []
    for p in pieces:
        all_idx.extend(p.indices)
    seg = pca_fit_segment(pts, all_idx)
    vis_len = sum(p.length_mm for p in pieces)
    if seg is None:
        p0 = pieces[0]
        return ExtendedWall(
            x1=p0.x1, y1=p0.y1, x2=p0.x2, y2=p0.y2,
            span_len_mm=p0.length_mm, visible_len_mm=vis_len,
            angle_deg=p0.angle_deg, piece_count=len(pieces),
            pieces=list(pieces), indices=all_idx,
        )
    return ExtendedWall(
        x1=seg.x1, y1=seg.y1, x2=seg.x2, y2=seg.y2,
        span_len_mm=seg.length_mm, visible_len_mm=vis_len,
        angle_deg=seg.angle_deg, piece_count=len(pieces),
        pieces=list(pieces), indices=all_idx,
    )


# =============================================================================
#  VRSTVA 1 PAMĚTI: ÚHLOVÝ MEDIÁNOVÝ AKUMULÁTOR SKENŮ
# =============================================================================
class ScanAccumulator:
    def __init__(self, bins: int = 720, window: int = 10, min_range_mm: float = 130.0, min_intensity: int = 15):
        self.bins = bins
        self.window = window
        self.min_range_mm = min_range_mm
        self.min_intensity = min_intensity
        self.history: Deque[List[RawPoint]] = collections.deque(maxlen=window)

    def reset(self):
        self.history.clear()

    def push(self, raw_pts: List[RawPoint]):
        if raw_pts:
            self.history.append(raw_pts)

    @property
    def scan_count(self) -> int:
        return len(self.history)

    def get_stabilized(self) -> Tuple[List[RawPoint], List[float]]:
        if not self.history:
            return [], []

        n_scans = len(self.history)
        if n_scans == 1:
            valid, zeros = [], []
            for p in self.history[0]:
                if p.dist_mm <= 0.0:
                    zeros.append(p.angle_deg)
                elif p.dist_mm >= self.min_range_mm and p.intensity >= self.min_intensity:
                    valid.append(p)
            valid.sort(key=lambda p: p.angle_deg)
            return valid, zeros

        bin_dists: List[List[float]] = [[] for _ in range(self.bins)]
        bin_intens: List[List[int]] = [[] for _ in range(self.bins)]
        bin_zeros = [0] * self.bins
        bin_scale = self.bins / 360.0

        for scan in self.history:
            for p in scan:
                b = int(p.angle_deg * bin_scale) % self.bins
                if p.dist_mm <= 0.0:
                    bin_zeros[b] += 1
                elif p.dist_mm >= self.min_range_mm and p.intensity >= self.min_intensity:
                    bin_dists[b].append(p.dist_mm)
                    bin_intens[b].append(p.intensity)

        min_hits = max(2, int(math.ceil(n_scans * 0.38)))
        valid_out: List[RawPoint] = []
        zero_out: List[float] = []
        step_deg = 360.0 / self.bins

        for b in range(self.bins):
            ang = (b + 0.5) * step_deg
            ds = bin_dists[b]
            if len(ds) >= min_hits:
                ds.sort()
                med_d = ds[len(ds) // 2]
                # IQR (75. - 25. percentil) ignoruje ojedinělé okrajové přeskoky na hraně svíčky,
                # ale spolehlivě zachytí skutečně přešlapujícího člověka!
                p25 = ds[len(ds) // 4]
                p75 = ds[(len(ds) * 3) // 4]
                spread = p75 - p25
                inliers = [d for d in ds if abs(d - med_d) <= max(60.0, 0.028 * med_d)]
                if len(inliers) >= min_hits:
                    avg_d = sum(inliers) / len(inliers)
                    med_i = sorted(bin_intens[b])[len(bin_intens[b]) // 2]
                    valid_out.append(RawPoint(angle_deg=ang, dist_mm=avg_d, intensity=med_i, jitter_mm=spread))
                elif spread > 45.0:
                    med_i = sorted(bin_intens[b])[len(bin_intens[b]) // 2]
                    valid_out.append(RawPoint(angle_deg=ang, dist_mm=med_d, intensity=med_i, jitter_mm=spread))
            elif bin_zeros[b] >= min_hits:
                zero_out.append(ang)

        return valid_out, zero_out


# =============================================================================
#  VRSTVA 2 PAMĚTI: STABILIZÁTOR NAPASOVANÉHO POLE (EMA + hystereze)
# =============================================================================
class FieldStabilizer:
    def __init__(self):
        self.stable: Optional[FieldFit] = None
        self.pending: Optional[FieldFit] = None
        self.pending_count: int = 0

    def reset(self):
        self.stable = None
        self.pending = None
        self.pending_count = 0

    @staticmethod
    def _is_close(a: FieldFit, b: FieldFit) -> bool:
        if a.long_wall_start != b.long_wall_start:
            return False
        if abs(angle_diff_signed(a.field_theta_deg, b.field_theta_deg)) > 10.0:
            return False
        if math.hypot(a.robot_x_mm - b.robot_x_mm, a.robot_y_mm - b.robot_y_mm) > 280.0:
            return False
        if abs(a.field_w_mm - b.field_w_mm) > 220.0 or abs(a.field_h_mm - b.field_h_mm) > 220.0:
            return False
        return True

    def update(self, cand: FieldFit) -> FieldFit:
        if not cand.valid:
            return self.stable if self.stable is not None else cand

        if self.stable is None:
            cand.stable_hits = 1
            cand.confidence = 0.25
            cand.corners_robot = compute_corners_robot(cand)
            self.stable = cand
            return cand

        if self._is_close(self.stable, cand):
            alpha = 0.16 if self.stable.stable_hits >= 5 else 0.30
            s = self.stable
            s.field_w_mm = s.field_w_mm * (1.0 - alpha) + cand.field_w_mm * alpha
            s.field_h_mm = s.field_h_mm * (1.0 - alpha) + cand.field_h_mm * alpha
            s.robot_x_mm = s.robot_x_mm * (1.0 - alpha) + cand.robot_x_mm * alpha
            s.robot_y_mm = s.robot_y_mm * (1.0 - alpha) + cand.robot_y_mm * alpha
            s.capped_to_max = cand.capped_to_max
            dth = angle_diff_signed(cand.field_theta_deg, s.field_theta_deg)
            s.field_theta_deg = angle_diff_signed(s.field_theta_deg + alpha * dth, 0.0)
            s.score = s.score * (1.0 - alpha) + cand.score * alpha
            s.wall_intrusions = cand.wall_intrusions
            s.occluded_checks = cand.occluded_checks
            s.wall_align_score = cand.wall_align_score
            s.inside_objects = cand.inside_objects
            s.stable_hits = min(100, s.stable_hits + 1)
            s.confidence = min(1.0, s.stable_hits / 7.0)
            s.corners_robot = compute_corners_robot(s)
            self.pending = None
            self.pending_count = 0
            return s

        much_better = (cand.score > self.stable.score + 240.0) or (
            cand.wall_intrusions + 3 < self.stable.wall_intrusions
        )
        if much_better:
            if self.pending is not None and self._is_close(self.pending, cand):
                self.pending_count += 1
                self.pending = cand
            else:
                self.pending = cand
                self.pending_count = 1
            if self.pending_count >= 5:
                cand.stable_hits = 3
                cand.confidence = 0.5
                cand.corners_robot = compute_corners_robot(cand)
                self.stable = cand
                self.pending = None
                self.pending_count = 0
                return self.stable
        else:
            self.pending = None
            self.pending_count = 0

        self.stable.confidence = max(0.35, self.stable.confidence - 0.03)
        return self.stable


# =============================================================================
#  ČISTÁ DETEKCE SVÍČEK, STĚN (0/1/2/3) A NÁJEZDOVÝCH ŠIPEK UVNITŘ POLE
# =============================================================================
class InsideCandleExtractor:
    """
    Pracuje VÝHRADNĚ nad body uvnitř vyčištěného pole (bez zdí místnosti a nábytku).
    1. Slučuje body uvnitř pole do max 4 čistých bounding boxů (poloměr 235 mm +
       dopárování osamocené svíčky k její 30 cm stěně do 320 mm).
    2. V každém boxu hledá až 3 kolmé 30 cm stěny (0=volná, 1=1 stěna, 2=L-roh, 3=U-box).
    3. Ze zbylých bodů najde přesný střed svíčky (nebo geometrický odhad, je-li za stěnou)
       a spočítá bezpečnou nájezdovou šipku (38 cm -> 20 cm).
    """

    @staticmethod
    def _fit_best_wall(
        pts: List[RawPoint],
        idxs: List[int],
        ref_angle: Optional[float] = None,
        want_perp: bool = True,
        min_len: float = 110.0,
        max_len: float = 490.0,
        min_pts: int = 4,
        max_gap: float = 150.0,
        max_rmse: float = 24.0,
    ) -> Optional[Tuple[LineSegment, List[int]]]:
        """Najde nejlepší souvislou rovnou stěnu v sadě bodů (RANSAC přes páry + PCA refit)."""
        n = len(idxs)
        if n < min_pts:
            return None

        best_inliers: List[int] = []
        best_score = -1.0
        step = 2 if n > 45 else 1

        for a_i in range(0, n, step):
            pa = pts[idxs[a_i]]
            for b_i in range(a_i + 1, n, step):
                pb = pts[idxs[b_i]]
                dx, dy = pb.x - pa.x, pb.y - pa.y
                dist_ab = math.hypot(dx, dy)
                if dist_ab < 55.0 or dist_ab > max_len + 40.0:
                    continue
                ang = norm_angle_180(math.degrees(math.atan2(dy, dx)))
                if ref_angle is not None:
                    d_ang = angle_diff_180(ang, ref_angle)
                    if want_perp:
                        if abs(d_ang - 90.0) > 22.0:
                            continue
                    else:
                        if d_ang > 22.0:
                            continue

                ux, uy = dx / dist_ab, dy / dist_ab
                nx, ny = -uy, ux
                # Sesbírej inliery do 22 mm od přímky a seřaď je podél přímky (t)
                proj = []
                for idx in idxs:
                    p = pts[idx]
                    vx, vy = p.x - pa.x, p.y - pa.y
                    if abs(vx * nx + vy * ny) <= 22.0:
                        proj.append((vx * ux + vy * uy, idx))
                if len(proj) < min_pts:
                    continue
                proj.sort(key=lambda item: item[0])

                # Najdi nejdelší souvislý souřadnicový blok bez prázdné díry > max_gap
                run_start = 0
                for k in range(1, len(proj) + 1):
                    is_break = (k == len(proj)) or (proj[k][0] - proj[k - 1][0] > max_gap)
                    if is_break:
                        sub = proj[run_start:k]
                        run_start = k
                        if len(sub) < min_pts:
                            continue
                        span = sub[-1][0] - sub[0][0]
                        if min_len <= span <= max_len:
                            # Preferuj délku blízkou 300–380 mm a co nejvíc bodů
                            len_bonus = 1.0 - min(1.0, abs(span - 320.0) / 300.0)
                            sc = len(sub) * 12.0 + span * 0.14 + len_bonus * 35.0
                            if sc > best_score:
                                best_score = sc
                                best_inliers = [item[1] for item in sub]

        if not best_inliers:
            return None
        seg = pca_fit_segment(pts, best_inliers)
        if seg is None or seg.rmse_mm > max_rmse or seg.length_mm < min_len or seg.length_mm > max_len + 25.0:
            return None
        return seg, best_inliers

    def extract(
        self,
        pts: List[RawPoint],
        pt_class: List[int],
        fit: FieldFit,
        edge_min_mm: float = CANDLE_EDGE_MIN_MM,
        min_sep_mm: float = MIN_CANDLE_SEP_MM,
        cluster_r_mm: float = 245.0,
    ) -> Tuple[List[PointCluster], List[DetectedTarget]]:
        # Body s velkým rozptylem v paměti (přeskok hrana svíčky/zeď za ní) do tvaru svíčky nepouštíme!
        inside_idxs = [i for i, c in enumerate(pt_class) if c == 1 and pts[i].jitter_mm <= 120.0]
        if not inside_idxs or not fit.valid:
            return [], []

        # 1. Shlukování čistých vnitřních bodů (v poli nejsou zdi místnosti!)
        visited = [False] * len(inside_idxs)
        raw_boxes: List[PointCluster] = []
        r2 = cluster_r_mm * cluster_r_mm

        for a in range(len(inside_idxs)):
            if visited[a]:
                continue
            q = [a]
            visited[a] = True
            comp: List[int] = []
            while q:
                cur = q.pop()
                pidx = inside_idxs[cur]
                comp.append(pidx)
                px, py = pts[pidx].x, pts[pidx].y
                for b in range(len(inside_idxs)):
                    if visited[b]:
                        continue
                    qidx = inside_idxs[b]
                    dx, dy = pts[qidx].x - px, pts[qidx].y - py
                    if dx * dx + dy * dy <= r2:
                        visited[b] = True
                        q.append(b)
            if len(comp) < 2:
                continue
            xs = [pts[i].x for i in comp]
            ys = [pts[i].y for i in comp]
            span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            # L-roh i U-box mají rozměr ~300x300 (úhlopříčka ~430 mm, s rezervou do 680 mm)
            if span > 680.0:
                continue
            raw_boxes.append(PointCluster(
                cx=sum(xs) / len(comp), cy=sum(ys) / len(comp),
                min_x=min(xs), max_x=max(xs), min_y=min(ys), max_y=max(ys),
                span_mm=span, point_count=len(comp), is_large_obstacle=False,
                indices=comp,
            ))

        # 2. Dopárování: rozdělené části téhož cíle (svíčka + stěna nebo 2 stěny L-rohu)
        pair_max_d = min(350.0, min_sep_mm * 0.78)
        merged = [False] * len(raw_boxes)
        boxes: List[PointCluster] = []
        for i in range(len(raw_boxes)):
            if merged[i]:
                continue
            bi = raw_boxes[i]
            comb_idx = list(bi.indices)
            for j in range(i + 1, len(raw_boxes)):
                if merged[j]:
                    continue
                bj = raw_boxes[j]
                d_centers = math.hypot(bi.cx - bj.cx, bi.cy - bj.cy)
                if d_centers <= pair_max_d:
                    all_xs = [pts[k].x for k in comb_idx + bj.indices]
                    all_ys = [pts[k].y for k in comb_idx + bj.indices]
                    if math.hypot(max(all_xs) - min(all_xs), max(all_ys) - min(all_ys)) <= 620.0:
                        comb_idx.extend(bj.indices)
                        merged[j] = True
            xs = [pts[k].x for k in comb_idx]
            ys = [pts[k].y for k in comb_idx]
            boxes.append(PointCluster(
                cx=sum(xs) / len(comb_idx), cy=sum(ys) / len(comb_idx),
                min_x=min(xs), max_x=max(xs), min_y=min(ys), max_y=max(ys),
                span_mm=math.hypot(max(xs) - min(xs), max(ys) - min(ys)),
                point_count=len(comb_idx), is_large_obstacle=False,
                indices=comb_idx,
            ))

        # Odfiltrujeme boxy příliš blízko okraje pole (k takové svíčce se robot fyzicky nevejde)
        valid_boxes: List[PointCluster] = []
        for b in boxes:
            if b.point_count < 2:
                continue
            bfx, bfy = robot_to_field(fit, b.cx, b.cy)
            # Dvoubodový vzdálený odraz pustíme jen hluboko uvnitř pole (ne šum u okraje z bot!)
            req_margin = edge_min_mm if b.point_count >= 3 else (edge_min_mm + 90.0)
            if (req_margin <= bfx <= fit.field_w_mm - req_margin
                    and req_margin <= bfy <= fit.field_h_mm - req_margin):
                valid_boxes.append(b)

        # Seřadíme boxy podle bodů + blízkosti a vezmeme max 4 s rozestupem >= min_sep_mm
        valid_boxes.sort(key=lambda b: (b.point_count >= 3, b.point_count, -math.hypot(b.cx, b.cy)), reverse=True)
        selected_boxes: List[PointCluster] = []
        for b in valid_boxes:
            if all(math.hypot(b.cx - s.cx, b.cy - s.cy) >= min_sep_mm for s in selected_boxes):
                selected_boxes.append(b)
                if len(selected_boxes) >= 4:
                    break

        # 3. Extrakce stěn (0/1/2/3) a přesné svíčky uvnitř každého boxu
        targets: List[DetectedTarget] = []
        for b in selected_boxes:
            tgt = self._extract_one_target(pts, b, fit)
            if tgt is not None:
                c_lim = 110.0 if not tgt.candle_seen else max(40.0, edge_min_mm - 30.0)
                if (c_lim <= tgt.field_x <= fit.field_w_mm - c_lim
                        and c_lim <= tgt.field_y <= fit.field_h_mm - c_lim):
                    targets.append(tgt)

        # Číslování zleva/zdola od robota (přehledné stabilní pořadí)
        targets.sort(key=lambda t: math.hypot(t.candle_x, t.candle_y))
        for idx, t in enumerate(targets, 1):
            t.id = idx
        return selected_boxes, targets

    @staticmethod
    def _strip_wall_pts(pts: List[RawPoint], idxs: List[int], seg: LineSegment, perp_tol: float = 30.0, end_pad: float = 65.0) -> List[int]:
        """Odebere všechny body patřící ke stěně včetně jejího těsného prodloužení (aby špička stěny nikdy nebyla svíčka)."""
        dx, dy = seg.x2 - seg.x1, seg.y2 - seg.y1
        ln = max(1.0, math.hypot(dx, dy))
        ux, uy = dx / ln, dy / ln
        out = []
        for i in idxs:
            vx, vy = pts[i].x - seg.x1, pts[i].y - seg.y1
            t = vx * ux + vy * uy
            d_perp = abs(vx * (-uy) + vy * ux)
            if d_perp <= perp_tol and -end_pad <= t <= ln + end_pad:
                continue
            out.append(i)
        return out

    def _extract_one_target(self, pts: List[RawPoint], box: PointCluster, fit: FieldFit) -> Optional[DetectedTarget]:
        rem = list(box.indices)
        found_walls: List[LineSegment] = []

        # 1. stěna (povolíme až 490 mm pro delší testovací desky i odrazy na rozích!)
        w1 = self._fit_best_wall(pts, rem, ref_angle=None, min_len=115.0, max_len=490.0, min_pts=4)
        if w1 is not None:
            seg1, _ = w1
            found_walls.append(seg1)
            rem = self._strip_wall_pts(pts, rem, seg1, perp_tol=28.0, end_pad=55.0)

            # 2. stěna (kolmá k 1. stěně -> L-roh; min_pts=4 brání falešné stěně ze svíčky + 1 bodu!)
            w2 = self._fit_best_wall(pts, rem, ref_angle=seg1.angle_deg, want_perp=True,
                                     min_len=110.0, max_len=490.0, min_pts=4)
            if w2 is not None:
                seg2, _ = w2
                # Musí se dotýkat rohu (aspoň jeden konec do 190 mm od 1. stěny)
                d_corner = min(
                    point_to_seg_dist(seg2.x1, seg2.y1, seg1.x1, seg1.y1, seg1.x2, seg1.y2),
                    point_to_seg_dist(seg2.x2, seg2.y2, seg1.x1, seg1.y1, seg1.x2, seg1.y2),
                    point_to_seg_dist(seg1.x1, seg1.y1, seg2.x1, seg2.y1, seg2.x2, seg2.y2),
                    point_to_seg_dist(seg1.x2, seg1.y2, seg2.x1, seg2.y1, seg2.x2, seg2.y2),
                )
                if d_corner <= 190.0:
                    # Přicvakni oba blízké konce k přesnému průsečíku L-rohu, ať stěny hezky navazují
                    inter = line_intersection(seg1.x1, seg1.y1, seg1.x2, seg1.y2,
                                              seg2.x1, seg2.y1, seg2.x2, seg2.y2)
                    if inter is not None:
                        ix, iy = inter
                        for s_cur in (seg1, seg2):
                            d1 = math.hypot(s_cur.x1 - ix, s_cur.y1 - iy)
                            d2 = math.hypot(s_cur.x2 - ix, s_cur.y2 - iy)
                            if min(d1, d2) <= 150.0:
                                if d1 <= d2:
                                    s_cur.x1, s_cur.y1 = ix, iy
                                else:
                                    s_cur.x2, s_cur.y2 = ix, iy
                                s_cur.length_mm = math.hypot(s_cur.x2 - s_cur.x1, s_cur.y2 - s_cur.y1)
                    found_walls.append(seg2)
                    rem = self._strip_wall_pts(pts, rem, seg2, perp_tol=28.0, end_pad=55.0)

                    # 3. stěna (rovnoběžná s 1. nebo 2. stěnou ve vzdálenosti 210..420 mm -> U-box!)
                    for base_idx, mid_idx in ((0, 1), (1, 0)):
                        w3 = self._fit_best_wall(
                            pts, rem, ref_angle=found_walls[base_idx].angle_deg,
                            want_perp=False, min_len=95.0, max_len=490.0, min_pts=3,
                        )
                        if w3 is not None:
                            seg3, _ = w3
                            sb = found_walls[base_idx]
                            sm = found_walls[mid_idx]
                            mx3, my3 = 0.5 * (seg3.x1 + seg3.x2), 0.5 * (seg3.y1 + seg3.y2)
                            d_par = point_to_line_dist(mx3, my3, sb.x1, sb.y1, sb.x2, sb.y2)
                            d_mid = min(
                                point_to_seg_dist(seg3.x1, seg3.y1, sm.x1, sm.y1, sm.x2, sm.y2),
                                point_to_seg_dist(seg3.x2, seg3.y2, sm.x1, sm.y1, sm.x2, sm.y2),
                            )
                            if 210.0 <= d_par <= 420.0 and d_mid <= 190.0:
                                found_walls.append(seg3)
                                rem = self._strip_wall_pts(pts, rem, seg3, perp_tol=28.0, end_pad=55.0)
                                break

        # Najdi nejhustší KOMPAKTNÍ a IZOLOVANÝ shluk svíčky ve zbylých bodech `rem`
        candle_seen = False
        cx, cy = box.cx, box.cy
        if not found_walls:
            # SOLO svíčka (bez stěn)
            cx = sum(pts[i].x for i in box.indices) / len(box.indices)
            cy = sum(pts[i].y for i in box.indices) / len(box.indices)
            candle_seen = True
        else:
            # Pro L-roh si předem spočteme vnitřní půlící vektor z průsečíku
            l_corner_info = None
            if len(found_walls) >= 2:
                w0, w1s = found_walls[0], found_walls[1]
                inter = line_intersection(w0.x1, w0.y1, w0.x2, w0.y2, w1s.x1, w1s.y1, w1s.x2, w1s.y2)
                if inter is not None:
                    ix, iy = inter
                    mx0, my0 = 0.5 * (w0.x1 + w0.x2), 0.5 * (w0.y1 + w0.y2)
                    mx1, my1 = 0.5 * (w1s.x1 + w1s.x2), 0.5 * (w1s.y1 + w1s.y2)
                    v0x, v0y = mx0 - ix, my0 - iy
                    v1x, v1y = mx1 - ix, my1 - iy
                    l0, l1 = max(1.0, math.hypot(v0x, v0y)), max(1.0, math.hypot(v1x, v1y))
                    bx, by = v0x / l0 + v1x / l1, v0y / l0 + v1y / l1
                    bl = max(1.0, math.hypot(bx, by))
                    l_corner_info = (ix, iy, bx / bl, by / bl)

            best_sub: List[int] = []
            for idx in rem:
                p = pts[idx]
                near = [j for j in rem if math.hypot(pts[j].x - p.x, pts[j].y - p.y) <= 60.0]
                if len(near) <= len(best_sub):
                    continue
                nx = sum(pts[j].x for j in near) / len(near)
                ny = sum(pts[j].y for j in near) / len(near)
                # Ochrana proti zbytkům nezdetekované stěny: skutečná svíčka má průměr ~50 mm,
                # takže její 120mm okolí v `rem` nesmí tvořit protáhlou čáru (> 120 mm)!
                wide = [j for j in rem if math.hypot(pts[j].x - nx, pts[j].y - ny) <= 120.0]
                wxs = [pts[j].x for j in wide]
                wys = [pts[j].y for j in wide]
                if math.hypot(max(wxs) - min(wxs), max(wys) - min(wys)) > 125.0:
                    continue
                # Svíčka nesmí sedět na stěně (min 72 mm od všech stěn a ne na prodloužení přímky stěny!)
                min_dw = min(point_to_seg_dist(nx, ny, w.x1, w.y1, w.x2, w.y2) for w in found_walls)
                if not (72.0 <= min_dw <= 265.0):
                    continue
                on_line_ext = False
                for w in found_walls:
                    if point_to_line_dist(nx, ny, w.x1, w.y1, w.x2, w.y2) < 42.0:
                        on_line_ext = True
                        break
                if on_line_ext:
                    continue
                if l_corner_info is not None:
                    ix, iy, bdx, bdy = l_corner_info
                    if (nx - ix) * bdx + (ny - iy) * bdy < 40.0:
                        continue
                best_sub = near

            if len(best_sub) >= 2:
                cx = sum(pts[j].x for j in best_sub) / len(best_sub)
                cy = sum(pts[j].y for j in best_sub) / len(best_sub)
                candle_seen = True
            else:
                # Svíčka je zastíněná za stěnou -> geometrický odhad 150 mm za stěnou / v rohu
                w0 = found_walls[0]
                mx0, my0 = 0.5 * (w0.x1 + w0.x2), 0.5 * (w0.y1 + w0.y2)
                if len(found_walls) == 1:
                    dx, dy = w0.x2 - w0.x1, w0.y2 - w0.y1
                    ln = max(1.0, math.hypot(dx, dy))
                    nx, ny = -dy / ln, dx / ln
                    # Strana směrem od robota (pokud robot vidí líc desky, svíčka je za ní)
                    if nx * mx0 + ny * my0 < 0.0:
                        nx, ny = -nx, -ny
                    cx_a, cy_a = mx0 + nx * 150.0, my0 + ny * 150.0
                    cx_b, cy_b = mx0 - nx * 150.0, my0 - ny * 150.0
                    fx_a, fy_a = robot_to_field(fit, cx_a, cy_a)
                    fx_b, fy_b = robot_to_field(fit, cx_b, cy_b)
                    m_a = min(fx_a, fit.field_w_mm - fx_a, fy_a, fit.field_h_mm - fy_a)
                    m_b = min(fx_b, fit.field_w_mm - fx_b, fy_b, fit.field_h_mm - fy_b)
                    # Pokud by odhad za stěnou vylezl z pole (a nájezdová šipka by byla mimo pole),
                    # ale opačná strana je hluboko uvnitř pole, zvol vnitřní stranu!
                    if m_a < 180.0 and m_b > m_a + 120.0:
                        cx, cy = cx_b, cy_b
                    else:
                        cx, cy = cx_a, cy_a
                elif l_corner_info is not None:
                    ix, iy, bdx, bdy = l_corner_info
                    cx, cy = ix + bdx * 210.0, iy + bdy * 210.0

        # Výpočet bezpečného směru nájezdu (od svíčky ven k waypointu 38 cm)
        ax, ay = self._compute_open_dir(cx, cy, found_walls)
        wp_x, wp_y = cx + ax * WAYPOINT_DIST_MM, cy + ay * WAYPOINT_DIST_MM
        end_x, end_y = cx + ax * APPROACH_END_MM, cy + ay * APPROACH_END_MM

        fx, fy = robot_to_field(fit, cx, cy)
        t_type = min(TARGET_UBOX, len(found_walls))
        return DetectedTarget(
            id=0,
            target_type=t_type,
            candle_x=cx, candle_y=cy,
            field_x=fx, field_y=fy,
            candle_seen=candle_seen,
            walls=[(w.x1, w.y1, w.x2, w.y2) for w in found_walls],
            wp_x=wp_x, wp_y=wp_y,
            end_x=end_x, end_y=end_y,
            box_min_x=box.min_x, box_max_x=box.max_x,
            box_min_y=box.min_y, box_max_y=box.max_y,
            point_count=box.point_count,
        )

    @staticmethod
    def _compute_open_dir(cx: float, cy: float, walls: List[LineSegment]) -> Tuple[float, float]:
        if not walls:
            # SOLO: přímo zpět k robotovi (0, 0)
            ln = max(1.0, math.hypot(cx, cy))
            return -cx / ln, -cy / ln

        if len(walls) == 1:
            w = walls[0]
            dx, dy = w.x2 - w.x1, w.y2 - w.y1
            ln = max(1.0, math.hypot(dx, dy))
            nx, ny = -dy / ln, dx / ln
            mx, my = 0.5 * (w.x1 + w.x2), 0.5 * (w.y1 + w.y2)
            # Normála na tu stranu stěny, kde leží svíčka!
            if (cx - mx) * nx + (cy - my) * ny < 0.0:
                nx, ny = -nx, -ny
            return nx, ny

        if len(walls) == 2:
            w0, w1 = walls[0], walls[1]
            inter = line_intersection(w0.x1, w0.y1, w0.x2, w0.y2, w1.x1, w1.y1, w1.x2, w1.y2)
            if inter is not None:
                ix, iy = inter
                vx, vy = cx - ix, cy - iy
                ln = max(1.0, math.hypot(vx, vy))
                return vx / ln, vy / ln

        # U-box (3 stěny): najdi prostřední (zadní) stěnu (ta, která je kolmá na zbylé 2)
        if len(walls) >= 3:
            back_idx = 0
            for i in range(3):
                j, k = (i + 1) % 3, (i + 2) % 3
                if angle_diff_180(walls[j].angle_deg, walls[k].angle_deg) < 25.0:
                    back_idx = i
                    break
            wb = walls[back_idx]
            dx, dy = wb.x2 - wb.x1, wb.y2 - wb.y1
            ln = max(1.0, math.hypot(dx, dy))
            nx, ny = -dy / ln, dx / ln
            mx, my = 0.5 * (wb.x1 + wb.x2), 0.5 * (wb.y1 + wb.y2)
            if (cx - mx) * nx + (cy - my) * ny < 0.0:
                nx, ny = -nx, -ny
            return nx, ny

        ln = max(1.0, math.hypot(cx, cy))
        return -cx / ln, -cy / ln


# =============================================================================
#  HLAVNÍ DETEKTOR POLE + PROTAŽENÉ ZDI + ČISTÁ DETEKCE SVÍČEK UVNITŘ
# =============================================================================
class FieldDetector:
    def __init__(self):
        self.min_range_mm = 130.0
        self.min_intensity = 15
        self.room_wall_min_len_mm = 500.0
        self.cluster_merge_mm = 185.0
        self.large_obs_span_mm = 540.0
        self.accumulator = ScanAccumulator(bins=720, window=10)
        self.stabilizer = FieldStabilizer()
        self.candle_extractor = InsideCandleExtractor()

    def reset_memory(self):
        self.accumulator.reset()
        self.stabilizer.reset()

    def analyze(
        self,
        raw_pts: List[RawPoint],
        preset_mode: str = "AUTO_ROOM",
        edge_mode: str = "AUTO",
        locked_fit: Optional[FieldFit] = None,
        push_memory: bool = True,
        sim_range_mm: float = 0.0,
        sim_front_only: bool = True,
        ignore_walls_for_fit: bool = False,
    ) -> DetectionResult:
        t0 = time.perf_counter()

        # Simulace prázdné haly v malém pokoji ("NAPRÁZDNO 1.5m"):
        # vše za kruhem sim_range_mm (a v režimu 180° i zeď pokoje za zády y < -40 mm) se bere jako dist==0!
        if sim_range_mm > 0.0:
            eff_raw = [
                (RawPoint(angle_deg=p.angle_deg, dist_mm=0.0, intensity=0)
                 if (p.dist_mm > sim_range_mm or (sim_front_only and p.y < -40.0)) else p)
                for p in raw_pts
            ]
        else:
            eff_raw = raw_pts

        if push_memory and eff_raw:
            self.accumulator.push(eff_raw)

        # Adaptivní měřítko podle režimu (1.5 m naprázdno / 2.0×1.5 m test nohou / plné soutěžní)
        if sim_range_mm > 0.0 and sim_range_mm <= 1800.0:
            wall_margin = 70.0
            edge_min = 100.0
            min_sep = 300.0
            cluster_r = 195.0
            open_w, open_h = 1350.0, 1850.0
            robot_sy_open = 100.0
        elif preset_mode == "TEST_25x18":
            wall_margin = 105.0
            edge_min = 155.0
            min_sep = 450.0
            cluster_r = 220.0
            open_w, open_h = 1800.0, 2500.0
            robot_sy_open = 130.0
        else:
            wall_margin = FIELD_WALL_MARGIN_MM
            edge_min = CANDLE_EDGE_MIN_MM
            min_sep = MIN_CANDLE_SEP_MM
            cluster_r = 245.0
            open_w, open_h = MAX_COMP_SHORT_MM, MAX_COMP_LONG_MM
            robot_sy_open = 150.0

        res = DetectionResult(
            raw_count=len(eff_raw),
            raw_pts=eff_raw,
            memory_scans=self.accumulator.scan_count,
            active_wall_margin_mm=wall_margin,
            sim_range_mm=sim_range_mm,
        )
        for p in eff_raw:
            if p.dist_mm <= 0.0:
                res.zero_count += 1
            elif p.dist_mm >= self.min_range_mm and p.intensity >= self.min_intensity:
                res.valid_count += 1
                if p.dist_mm > res.max_dist_mm:
                    res.max_dist_mm = p.dist_mm

        stab_pts, stab_zeros = self.accumulator.get_stabilized()
        res.valid_pts = stab_pts
        res.filtered_count = len(stab_pts)
        res.zero_angles = stab_zeros
        res.pt_class = [0] * len(stab_pts)

        if len(stab_pts) < 4:
            res.env_label = "PRÁZDNÝ SKEN"
            res.calc_ms = (time.perf_counter() - t0) * 1000.0
            return res

        # 1. Rovné úseky + dominantní osa místnosti + protažené vnější zdi přes stíny
        segments = self._extract_segments(stab_pts)
        res.segments = segments
        dom_angles = self._find_dominant_angles(segments)
        res.dominant_angles = dom_angles
        ext_walls = self._build_extended_walls(stab_pts, segments, dom_angles)
        res.extended_walls = ext_walls

        # POZOR: Když je zapnuto ZDI: IGNOROVAT (test s botami v pokoji), body nikam nemažeme!
        # Všechny body (boty, krabice i stěny) zůstanou fyzickými překážkami v mračnu bodů,
        # pouze se nezamykáme na dlouhé stěny pokoje za botami!
        wall_pt_mask = [False] * len(stab_pts)
        if not ignore_walls_for_fit:
            for ew in ext_walls:
                for idx in ew.indices:
                    wall_pt_mask[idx] = True
                    res.pt_class[idx] = 2

        # 2. Před-shlukování (205 mm spojí svíčku s její 30cm stěnou 150 mm od ní do 1 objektu!)
        pre_r = min(205.0, cluster_r * 0.92)
        res.clusters = self._extract_clusters(stab_pts, wall_pt_mask, merge_mm=pre_r)

        # 3. SJEDNOCENÉ ELASTICKÉ NAPASOVÁNÍ POLE DO OBÁLKY VOLNÉHO PROSTORU
        #    (funguje stejně pro zdi pokoje, rozházené boty/nohy, kombinaci i prázdný prostor!)
        if locked_fit is not None and locked_fit.valid:
            res.fit = locked_fit
            res.env_label = "ZAMČENO"
        elif (len(ext_walls) == 0 and len(stab_pts) < 110
              and len(res.clusters) <= 4 and not any(c.is_large_obstacle for c in res.clusters)):
            # Čistý volný prostor (žádné stěny ani boty/diváci kolem — jen samotné <= 4 svíčky!)
            res.env_label = "VOLNÝ PROSTOR (0 zdí)"
            if preset_mode == "TEST_25x18":
                fw_u, fh_u = 1800.0, 2500.0
            elif preset_mode == "HOME_3x2":
                fw_u, fh_u = 2000.0, 3000.0
            else:
                fw_u, fh_u = open_w, open_h
            cand = self._fit_open_space(res.clusters, fw_u, fh_u, edge_mode, edge_min, robot_sy_open)
            res.fit = self.stabilizer.update(cand)
        else:
            if preset_mode == "TEST_25x18":
                cand = self._fit_envelope_field(
                    stab_pts, [] if ignore_walls_for_fit else ext_walls, res.clusters,
                    [] if ignore_walls_for_fit else dom_angles,
                    nominal_short=1800.0, nominal_long=2500.0,
                    min_short=1420.0, max_short=2180.0,
                    min_long=1950.0, max_long=2720.0,
                    edge_mode=edge_mode, edge_min_mm=edge_min, min_sep_mm=min_sep,
                    robot_sy=robot_sy_open,
                )
                tag_w = "JEN BOTY" if ignore_walls_for_fit else f"{len(ext_walls)}z+boty"
                res.env_label = f"POLE BOTY ({tag_w})"
            elif preset_mode == "AUTO_ROOM":
                cand = (self._fit_auto_room(ext_walls, res.clusters, dom_angles)
                        if (ext_walls and not ignore_walls_for_fit) else FieldFit(valid=False))
                if cand.valid:
                    res.env_label = f"MÍSTNOST ({len(ext_walls)} zdí)"
                else:
                    cand = self._fit_envelope_field(
                        stab_pts, [] if ignore_walls_for_fit else ext_walls, res.clusters,
                        [] if ignore_walls_for_fit else dom_angles,
                        nominal_short=open_w, nominal_long=open_h,
                        min_short=1400.0, max_short=open_w + 80.0,
                        min_long=1800.0, max_long=open_h + 80.0,
                        edge_mode=edge_mode, edge_min_mm=edge_min, min_sep_mm=min_sep,
                        robot_sy=robot_sy_open,
                    )
                    res.env_label = ("VOLNÝ PROSTOR" if len(stab_pts) < 60
                                     else f"OBÁLKA OKOLÍ ({len(res.clusters)} shl.)")
            elif preset_mode == "HOME_3x2":
                cand = self._fit_envelope_field(
                    stab_pts, [] if ignore_walls_for_fit else ext_walls, res.clusters,
                    [] if ignore_walls_for_fit else dom_angles,
                    nominal_short=2000.0, nominal_long=3000.0,
                    min_short=1820.0, max_short=2180.0,
                    min_long=2820.0, max_long=3180.0,
                    edge_mode=edge_mode, edge_min_mm=edge_min, min_sep_mm=min_sep,
                    robot_sy=robot_sy_open,
                )
                res.env_label = "PEVNÉ 3.0×2.0 m"
            else:
                cand = self._fit_envelope_field(
                    stab_pts, [] if ignore_walls_for_fit else ext_walls, res.clusters,
                    [] if ignore_walls_for_fit else dom_angles,
                    nominal_short=MAX_COMP_SHORT_MM, nominal_long=MAX_COMP_LONG_MM,
                    min_short=2250.0, max_short=2520.0,
                    min_long=3320.0, max_long=3620.0,
                    edge_mode=edge_mode, edge_min_mm=edge_min, min_sep_mm=min_sep,
                    robot_sy=robot_sy_open,
                )
                res.env_label = "SOUTĚŽ 3.5×2.4 m"

            res.fit = self.stabilizer.update(cand)

        # 4. Po napasování pole označíme všechny vnější shluky (boty/nohy/batohy za čárou) pro vizualizaci
        #    a pustíme čistou detekci svíček UVNITŘ bezpečné zóny pole!
        res.clutter_clusters = []
        if res.fit.valid:
            for cl in res.clusters:
                fx, fy = robot_to_field(res.fit, cl.cx, cl.cy)
                in_safe = (wall_margin <= fx <= res.fit.field_w_mm - wall_margin
                           and wall_margin <= fy <= res.fit.field_h_mm - wall_margin)
                if cl.avg_jitter_mm > 38.0:
                    cl.is_clutter = True
                    cl.clutter_reason = "POHYB"
                    res.clutter_clusters.append(cl)
                elif not in_safe:
                    d_out_x = max(-fx, fx - res.fit.field_w_mm, 0.0)
                    d_out_y = max(-fy, fy - res.fit.field_h_mm, 0.0)
                    if math.hypot(d_out_x, d_out_y) <= 650.0:
                        cl.is_clutter = True
                        cl.clutter_reason = "BOTA/OKRAJ"
                        res.clutter_clusters.append(cl)

            self._apply_field_mask(res, margin_mm=wall_margin, ignore_walls=ignore_walls_for_fit)
            res.inside_clusters, res.targets = self.candle_extractor.extract(
                res.valid_pts, res.pt_class, res.fit,
                edge_min_mm=edge_min, min_sep_mm=min_sep, cluster_r_mm=cluster_r,
            )

        res.calc_ms = (time.perf_counter() - t0) * 1000.0
        return res

    # ---- Krok 1: Split-and-Merge ----
    def _extract_segments(self, pts: List[RawPoint]) -> List[LineSegment]:
        n = len(pts)
        chains: List[List[int]] = []
        cur = [0]
        for i in range(1, n):
            p0, p1 = pts[i - 1], pts[i]
            da = p1.angle_deg - p0.angle_deg
            d = math.hypot(p1.x - p0.x, p1.y - p0.y)
            max_gap = max(115.0, 0.055 * min(p0.dist_mm, p1.dist_mm))
            if da > 7.0 or d > max_gap:
                if len(cur) >= 4:
                    chains.append(cur)
                cur = [i]
            else:
                cur.append(i)
        if len(cur) >= 4:
            chains.append(cur)

        if len(chains) >= 2 and chains[0][0] == 0 and chains[-1][-1] == n - 1:
            p0, p1 = pts[n - 1], pts[0]
            da = (360.0 - p0.angle_deg) + p1.angle_deg
            d = math.hypot(p1.x - p0.x, p1.y - p0.y)
            max_gap = max(115.0, 0.055 * min(p0.dist_mm, p1.dist_mm))
            if da <= 7.0 and d <= max_gap:
                chains[0] = chains[-1] + chains[0]
                chains.pop()

        segments: List[LineSegment] = []

        def split_chain(idxs: List[int]):
            if len(idxs) < 4:
                return
            a, b = pts[idxs[0]], pts[idxs[-1]]
            max_d = -1.0
            split_k = -1
            for k in range(1, len(idxs) - 1):
                p = pts[idxs[k]]
                dist = point_to_line_dist(p.x, p.y, a.x, a.y, b.x, b.y)
                if dist > max_d:
                    max_d = dist
                    split_k = k
            avg_r = 0.5 * (a.dist_mm + b.dist_mm)
            thresh = max(38.0, min(80.0, 0.013 * avg_r + 20.0))
            if max_d > thresh and split_k > 0:
                split_chain(idxs[: split_k + 1])
                split_chain(idxs[split_k:])
            else:
                seg = pca_fit_segment(pts, idxs)
                if seg is not None and seg.length_mm >= 120.0 and seg.rmse_mm <= 40.0:
                    segments.append(seg)

        for ch in chains:
            split_chain(ch)
        return segments

    def _find_dominant_angles(self, segments: List[LineSegment]) -> List[float]:
        cands = [s for s in segments if s.length_mm >= 220.0]
        if not cands:
            return []
        bins = [0.0] * 45
        for s in cands:
            a90 = s.angle_deg % 90.0
            b = int(round(a90 / 2.0)) % 45
            bins[b] += (s.length_mm / 1000.0) ** 2

        peaks = []
        for b in range(45):
            val = bins[b] + 0.5 * bins[(b - 1) % 45] + 0.5 * bins[(b + 1) % 45]
            if val > 0.28:
                peaks.append((val, b * 2.0))
        peaks.sort(reverse=True)

        dom: List[float] = []
        for _, ang in peaks:
            if all(angle_diff_90(ang, d) > 10.0 for d in dom):
                sin_s = cos_s = 0.0
                for s in cands:
                    a90 = s.angle_deg % 90.0
                    if angle_diff_90(a90, ang) <= 8.0:
                        w = (s.length_mm / 1000.0) ** 2
                        rad4 = math.radians(a90 * 4.0)
                        sin_s += w * math.sin(rad4)
                        cos_s += w * math.cos(rad4)
                refined = (math.degrees(math.atan2(sin_s, cos_s)) / 4.0) % 90.0
                dom.append(refined)
                if len(dom) >= 2:
                    break
        return dom

    def _build_extended_walls(
        self,
        pts: List[RawPoint],
        segments: List[LineSegment],
        dom_angles: List[float],
    ) -> List[ExtendedWall]:
        m = len(segments)
        if m == 0:
            return []

        parent = list(range(m))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        main_dom = dom_angles[0] if dom_angles else None
        for i in range(m):
            for j in range(i + 1, m):
                si, sj = segments[i], segments[j]
                aligned_room = (
                    main_dom is not None
                    and angle_diff_90(si.angle_deg, main_dom) <= 10.0
                    and angle_diff_90(sj.angle_deg, main_dom) <= 10.0
                )
                if angle_diff_180(si.angle_deg, sj.angle_deg) > 9.0:
                    continue
                longer, shorter = (si, sj) if si.length_mm >= sj.length_mm else (sj, si)
                d_end1 = point_to_line_dist(shorter.x1, shorter.y1, longer.x1, longer.y1, longer.x2, longer.y2)
                d_end2 = point_to_line_dist(shorter.x2, shorter.y2, longer.x1, longer.y1, longer.x2, longer.y2)
                if max(d_end1, d_end2) > (105.0 if aligned_room else 80.0):
                    continue
                gap = min(
                    math.hypot(si.x1 - sj.x1, si.y1 - sj.y1),
                    math.hypot(si.x1 - sj.x2, si.y1 - sj.y2),
                    math.hypot(si.x2 - sj.x1, si.y2 - sj.y1),
                    math.hypot(si.x2 - sj.x2, si.y2 - sj.y2),
                )
                if gap <= (2400.0 if aligned_room else 1500.0):
                    ri, rj = find(i), find(j)
                    if ri != rj:
                        parent[ri] = rj

        groups = {}
        for i in range(m):
            groups.setdefault(find(i), []).append(segments[i])

        ext_walls: List[ExtendedWall] = []
        for pieces in groups.values():
            ew = pca_merge_extended(pts, pieces)
            aligned_room = (main_dom is not None and angle_diff_90(ew.angle_deg, main_dom) <= 10.0)
            is_single_wall = (ew.piece_count == 1 and ew.visible_len_mm >= self.room_wall_min_len_mm)
            is_extended_aligned = (
                aligned_room and ew.piece_count >= 2
                and ew.visible_len_mm >= 360.0 and ew.span_len_mm >= 850.0
            )
            is_extended_other = (
                ew.piece_count >= 2 and ew.visible_len_mm >= 520.0 and ew.span_len_mm >= 950.0
            )
            if is_single_wall or is_extended_aligned or is_extended_other:
                if ew.piece_count >= 2:
                    max_p_err = max(
                        max(point_to_line_dist(p.x1, p.y1, ew.x1, ew.y1, ew.x2, ew.y2),
                            point_to_line_dist(p.x2, p.y2, ew.x1, ew.y1, ew.x2, ew.y2))
                        for p in pieces
                    )
                    if max_p_err > 110.0:
                        continue
                for p in pieces:
                    p.is_room_wall = True
                ext_walls.append(ew)

        ext_walls.sort(key=lambda w: w.span_len_mm, reverse=True)
        return ext_walls

    def _extract_clusters(self, pts: List[RawPoint], wall_mask: List[bool], merge_mm: Optional[float] = None) -> List[PointCluster]:
        free_idxs = [i for i in range(len(pts)) if not wall_mask[i]]
        if not free_idxs:
            return []
        visited = [False] * len(free_idxs)
        clusters: List[PointCluster] = []
        m_mm = self.cluster_merge_mm if merge_mm is None else merge_mm
        r2 = m_mm * m_mm

        for a in range(len(free_idxs)):
            if visited[a]:
                continue
            queue = [a]
            visited[a] = True
            comp: List[int] = []
            while queue:
                cur = queue.pop()
                pidx = free_idxs[cur]
                comp.append(pidx)
                px, py = pts[pidx].x, pts[pidx].y
                for b in range(len(free_idxs)):
                    if visited[b]:
                        continue
                    qidx = free_idxs[b]
                    dx = pts[qidx].x - px
                    dy = pts[qidx].y - py
                    if dx * dx + dy * dy <= r2:
                        visited[b] = True
                        queue.append(b)
            if len(comp) < 3:
                continue
            xs = [pts[i].x for i in comp]
            ys = [pts[i].y for i in comp]
            span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            # Medián jitteru celého shluku (1–2 okrajové body na hraně svíčky už nikdy nezpůsobí falešný POHYB!)
            jits = sorted(pts[i].jitter_mm for i in comp)
            med_jit = jits[len(jits) // 2]
            clusters.append(PointCluster(
                cx=sum(xs) / len(comp), cy=sum(ys) / len(comp),
                min_x=min(xs), max_x=max(xs), min_y=min(ys), max_y=max(ys),
                span_mm=span, point_count=len(comp),
                is_large_obstacle=(span > self.large_obs_span_mm),
                indices=comp, avg_jitter_mm=med_jit,
            ))
        return clusters

    # ---- Klasifikace: NOHY / BATOHY / VLNOVKY / POHYBUJÍCÍ SE DIVÁCI vs. ČISTÉ SVÍČKY ----
    def _classify_clutter_clusters(self, pts: List[RawPoint], clusters: List[PointCluster], min_sep_mm: float):
        """
        Rozliší skutečné kandidáty na svíčku (5 cm válec nebo 30 cm rovná deska/L-roh)
        od nerovného pozadí (nohy diváků, batohy, vlnovky, pohybující se osoby, hustý dav).
        """
        for cl in clusters:
            # 1) Příliš velký rozměr (skupina lidí, stůl, gauč)
            if cl.is_large_obstacle or cl.span_mm > 560.0:
                cl.is_clutter = True
                cl.clutter_reason = "VELKÝ"
                continue

            # 2) Pohybující se objekt v čase (přešlapující člověk — medián IQR přes celý shluk!)
            if cl.avg_jitter_mm > 36.0:
                cl.is_clutter = True
                cl.clutter_reason = "POHYB"
                continue

            # 3) Tvarový test: objekt širší než sólo svíčka (> 120 mm) MUSÍ obsahovat
            #    SOUVISLOU rovnou 30 cm desku (max_gap <= 65 mm, rmse <= 16 mm),
            #    jinak jde o pár nohou (mezera uprostřed!), batoh nebo vlnovku!
            if cl.span_mm > 120.0 and cl.point_count >= 5:
                wall_hit = InsideCandleExtractor._fit_best_wall(
                    pts, cl.indices, ref_angle=None,
                    min_len=120.0, max_len=365.0, min_pts=4,
                    max_gap=105.0, max_rmse=13.5,
                )
                if wall_hit is None:
                    cl.is_clutter = True
                    cl.clutter_reason = "NEPRAV."
                    continue
                seg1, inl1 = wall_hit
                rem = [i for i in cl.indices if point_to_seg_dist(pts[i].x, pts[i].y, seg1.x1, seg1.y1, seg1.x2, seg1.y2) > 26.0]
                # Kontrola "pár nohou se vzduchem uprostřed" vs "30 cm deska se stínem svíčky":
                # Pokud uvnitř přímky je prázdná díra > 65 mm A přitom nikde před ní nestojí svíčka (len(rem) < 2),
                # jde o dvě oddělené nohy, ne o souvislou 30 cm desku!
                dx1, dy1 = seg1.x2 - seg1.x1, seg1.y2 - seg1.y1
                l1 = max(1.0, math.hypot(dx1, dy1))
                ts = sorted(((pts[i].x - seg1.x1) * dx1 + (pts[i].y - seg1.y1) * dy1) / l1 for i in inl1)
                biggest_hole = max((ts[k] - ts[k - 1] for k in range(1, len(ts))), default=0.0)
                if biggest_hole > 65.0 and len(rem) < 2:
                    cl.is_clutter = True
                    cl.clutter_reason = "NOHY"
                    continue
                if len(rem) >= 5:
                    wall_hit2 = InsideCandleExtractor._fit_best_wall(
                        pts, rem, ref_angle=seg1.angle_deg, want_perp=True,
                        min_len=110.0, max_len=365.0, min_pts=3,
                        max_gap=105.0, max_rmse=14.5,
                    )
                    if wall_hit2 is not None:
                        seg2, _ = wall_hit2
                        rem = [i for i in rem if point_to_seg_dist(pts[i].x, pts[i].y, seg2.x1, seg2.y1, seg2.x2, seg2.y2) > 26.0]
                if len(rem) >= 4:
                    rxs = [pts[i].x for i in rem]
                    rys = [pts[i].y for i in rem]
                    rem_span = math.hypot(max(rxs) - min(rxs), max(rys) - min(rys))
                    if rem_span > 125.0 and len(rem) > len(cl.indices) * 0.40:
                        cl.is_clutter = True
                        cl.clutter_reason = "NEPRAV."

        # 4) Hustota / "korálek" nohou diváků: svíčky jsou izolované, nohy stojí v těsných řadách/párech!
        crowd_r = min(460.0, max(280.0, min_sep_mm * 0.85))
        n = len(clusters)
        adj = [[] for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                if math.hypot(clusters[i].cx - clusters[j].cx, clusters[i].cy - clusters[j].cy) <= crowd_r:
                    adj[i].append(j)
                    adj[j].append(i)

        visited = [False] * n
        for i in range(n):
            if visited[i]:
                continue
            comp = []
            q = [i]
            visited[i] = True
            while q:
                u = q.pop()
                comp.append(u)
                for v in adj[u]:
                    if not visited[v]:
                        visited[v] = True
                        q.append(v)
            # 3+ objekty blízko u sebe = řada diváků; nebo 2 objekty blízko u sebe, z nichž jeden je batoh/noha!
            has_non_candle = any(clusters[k].is_clutter for k in comp)
            if len(comp) >= 3 or (len(comp) == 2 and has_non_candle):
                for k in comp:
                    if not clusters[k].is_clutter:
                        clusters[k].is_clutter = True
                        clusters[k].clutter_reason = "DAV/NOHY"

    @staticmethod
    def _find_crowd_angles(clutter: List[PointCluster]) -> List[float]:
        """Najde dominantní osu (mod 90°) řad bot / nohou / batohů kolem pole (histogram párů)."""
        if len(clutter) < 2:
            return []
        bins = [0.0] * 45
        n = len(clutter)
        for i in range(n):
            for j in range(i + 1, n):
                dx = clutter[j].cx - clutter[i].cx
                dy = clutter[j].cy - clutter[i].cy
                d = math.hypot(dx, dy)
                if 500.0 <= d <= 3600.0:
                    a90 = (norm_angle_180(math.degrees(math.atan2(dy, dx)))) % 90.0
                    b = int(round(a90 / 2.0)) % 45
                    # Páry na zhruba stejné vzdálenosti od pole dávají silný hlas ose hřiště
                    bins[b] += min(d, 2200.0) / 1000.0

        best_b, best_v = -1, 0.85
        for b in range(45):
            v = bins[b] + 0.5 * bins[(b - 1) % 45] + 0.5 * bins[(b + 1) % 45]
            if v > best_v:
                best_v = v
                best_b = b
        return [best_b * 2.0] if best_b >= 0 else []

    # ---- Krok 5A: AUTO POLE — samo změří pokoj a případně omezí na MAX 3.5×2.4 m ----
    def _fit_auto_room(
        self,
        ext_walls: List[ExtendedWall],
        clusters: List[PointCluster],
        dom_angles: List[float],
    ) -> FieldFit:
        if len(ext_walls) < 2 or not dom_angles:
            return FieldFit(valid=False)

        best = FieldFit(valid=False)
        # Povolíme i větší L-rohy/U-boxy (span až 650 mm, např. 551×265), které jen těsně překročí 540 mm
        compact = [cl for cl in clusters if (not cl.is_large_obstacle) or (cl.span_mm <= 660.0 and cl.point_count >= 9)]

        cand_thetas: List[float] = []
        for da in dom_angles:
            base = (90.0 - da) % 90.0
            for k in (-1, 0, 1):
                th = angle_diff_signed(base + k * 90.0, 0.0)
                if -52.0 <= th <= 52.0 and all(abs(th - t) > 2.0 for t in cand_thetas):
                    cand_thetas.append(th)

        for theta_deg in cand_thetas:
            rad = math.radians(theta_deg)
            ux_x, ux_y = math.cos(rad), -math.sin(rad)
            uy_x, uy_y = math.sin(rad), math.cos(rad)

            left_cands: List[Tuple[float, float]] = []
            right_cands: List[Tuple[float, float]] = []
            bot_cands: List[Tuple[float, float]] = []
            top_cands: List[Tuple[float, float]] = []

            for w in ext_walls:
                x1 = w.x1 * ux_x + w.y1 * ux_y
                y1 = w.x1 * uy_x + w.y1 * uy_y
                x2 = w.x2 * ux_x + w.y2 * ux_y
                y2 = w.x2 * uy_x + w.y2 * uy_y
                dx, dy = abs(x2 - x1), abs(y2 - y1)
                weight = w.visible_len_mm + 0.40 * w.span_len_mm
                if dx < dy * 0.22:
                    xm = 0.5 * (x1 + x2)
                    if max(y1, y2) > -350.0 and min(y1, y2) < 4200.0:
                        if xm < -150.0:
                            left_cands.append((xm, weight))
                        elif xm > 150.0:
                            right_cands.append((xm, weight))
                elif dy < dx * 0.22:
                    ym = 0.5 * (y1 + y2)
                    if -600.0 <= ym <= 120.0:
                        bot_cands.append((ym, weight))
                    elif 950.0 <= ym <= 4800.0:
                        top_cands.append((ym, weight))

            sides_found = int(bool(left_cands)) + int(bool(right_cands)) + int(bool(bot_cands)) + int(bool(top_cands))
            if sides_found < 3:
                continue

            def pick_wall_coord(cands: List[Tuple[float, float]]) -> Tuple[float, float]:
                best_val, best_sc, best_w = 0.0, -1e9, 0.0
                for c_pos, _ in cands:
                    grp = [(p, l) for p, l in cands if abs(p - c_pos) <= 170.0]
                    w_sum = sum(l for _, l in grp)
                    avg_p = sum(p * l for p, l in grp) / max(1.0, w_sum)
                    sc = w_sum - 0.12 * abs(avg_p)
                    if sc > best_sc:
                        best_sc = sc
                        best_val = avg_p
                        best_w = w_sum
                return best_val, best_w

            y_bot, wb = pick_wall_coord(bot_cands) if bot_cands else (-150.0, 0.0)
            y_top, wt = pick_wall_coord(top_cands) if top_cands else (y_bot + MAX_COMP_SHORT_MM, 0.0)
            x_left, wl = pick_wall_coord(left_cands) if left_cands else (-1500.0, 0.0)
            x_right, wr = pick_wall_coord(right_cands) if right_cands else (x_left + MAX_COMP_LONG_MM, 0.0)

            pad = 35.0
            x_min, x_max = x_left + pad, x_right - pad
            y_min, y_max = y_bot + pad, y_top - pad
            raw_w, raw_h = x_max - x_min, y_max - y_min
            if raw_w < 1100.0 or raw_h < 1100.0:
                continue

            # Automatické zastropování na max soutěžní rozměr 3.5 × 2.4 m!
            # Menší pokoj zůstane přesně jak je; větší místnost se ořízne na max 3.5×2.4 m,
            # přičemž okno posuneme tak, aby přednostně zahrnulo čisté L/U a stěnové svíčky
            # a nechalo venku případný bordel na kraji!
            long_start = (raw_w >= raw_h)
            max_w = MAX_COMP_LONG_MM if long_start else MAX_COMP_SHORT_MM
            max_h = MAX_COMP_SHORT_MM if long_start else MAX_COMP_LONG_MM
            capped = False

            # Předpočítáme rotované boxy kompaktních shluků a jejich "kvalitu" (L/U > 1-stěna > sólo/bordel)
            cl_info = []
            for cl in compact:
                corners_uv = [
                    (px * ux_x + py * ux_y, px * uy_x + py * uy_y)
                    for px in (cl.min_x, cl.max_x) for py in (cl.min_y, cl.max_y)
                ]
                cu_min = min(p[0] for p in corners_uv)
                cu_max = max(p[0] for p in corners_uv)
                cv_min = min(p[1] for p in corners_uv)
                cv_max = max(p[1] for p in corners_uv)
                ccu = cl.cx * ux_x + cl.cy * ux_y
                ccv = cl.cx * uy_x + cl.cy * uy_y
                bw_c, bh_c = cu_max - cu_min, cv_max - cv_min
                span_c = max(cl.span_mm, math.hypot(bw_c, bh_c))
                if 240.0 <= span_c <= 650.0 and min(bw_c, bh_c) >= 130.0 and cl.point_count >= 9:
                    q_w = 5.0  # L-roh / U-box (silná kotva pole!)
                elif 165.0 <= span_c <= 520.0 and cl.point_count >= 6:
                    q_w = 2.8  # 1-stěnová svíčka
                else:
                    q_w = 1.0  # sólo svíčka nebo drobný bordel
                cl_info.append((ccu, ccv, cu_min, cu_max, cv_min, cv_max, q_w))

            if raw_h > max_h:
                y_max = y_min + max_h
                capped = True
            if raw_w > max_w:
                base_l, base_r = x_min, x_max
                lo_xl = base_l
                hi_xl = base_r - max_w
                mid_walls_xl = 0.5 * (lo_xl + hi_xl)
                cand_xls = [lo_xl, hi_xl, mid_walls_xl, max(lo_xl, min(hi_xl, -0.5 * max_w))]
                pad_c = 170.0
                w_umin, w_umax = 1e9, -1e9
                for _, ccv, cu_min, cu_max, _, _, q_w in cl_info:
                    if q_w >= 2.5 and y_min - 40.0 <= ccv <= y_max + 40.0:
                        cand_xls.append(max(lo_xl, min(hi_xl, cu_min - pad_c)))
                        cand_xls.append(max(lo_xl, min(hi_xl, cu_max + pad_c - max_w)))
                        w_umin = min(w_umin, cu_min)
                        w_umax = max(w_umax, cu_max)
                # Přidej přesně vycentrované okno mezi zjištěnými stěnovými/L svíčkami (i jemně kolem všech svíček)
                if w_umax > w_umin:
                    cand_xls.append(max(lo_xl, min(hi_xl, 0.5 * (w_umin + w_umax) - 0.5 * max_w)))
                all_in_y = [(cu_min, cu_max) for _, ccv, cu_min, cu_max, _, _, _ in cl_info
                            if y_min + 30.0 <= ccv <= y_max - 30.0]
                if all_in_y:
                    au_min = min(a[0] for a in all_in_y)
                    au_max = max(a[1] for a in all_in_y)
                    cand_xls.append(max(lo_xl, min(hi_xl, 0.5 * (au_min + au_max) - 0.5 * max_w)))

                # Dedup + výběr nejlepšího okna: L/stěnové svíčky celé uvnitř + maximálně vyvážené okraje (uprostřed!)
                full_m = FIELD_WALL_MARGIN_MM + 25.0  # 165 mm, aby stěna svíčky neskončila v ořezové zóně zdi!
                best_xl = mid_walls_xl
                best_wsc = -1e12
                seen_xl: List[float] = []
                for xl in cand_xls:
                    if any(abs(xl - s) < 25.0 for s in seen_xl):
                        continue
                    seen_xl.append(xl)
                    xr = xl + max_w
                    rx_c = -xl
                    if not (40.0 <= rx_c <= max_w - 40.0):
                        continue
                    full_ws: List[float] = []
                    part_ws: List[float] = []
                    clip_pen = 0.0
                    min_lr_clear = 1e9
                    inc_umin, inc_umax = 1e9, -1e9
                    for ccu, ccv, cu_min, cu_max, cv_min, cv_max, q_w in cl_info:
                        if not (y_min + 30.0 <= ccv <= y_max - 30.0):
                            continue
                        if cu_min >= xl + full_m and cu_max <= xr - full_m and cv_min >= y_min + 30.0 and cv_max <= y_max - 30.0:
                            full_ws.append(q_w)
                            c_clr = min(cu_min - xl, xr - cu_max)
                            if c_clr < min_lr_clear:
                                min_lr_clear = c_clr
                            inc_umin = min(inc_umin, cu_min)
                            inc_umax = max(inc_umax, cu_max)
                        elif xl + 50.0 <= ccu <= xr - 50.0:
                            part_ws.append(q_w)
                            clip_pen += (520.0 if q_w >= 2.5 else 120.0)
                    full_ws.sort(reverse=True)
                    part_ws.sort(reverse=True)
                    clr_bonus = (min(min_lr_clear, 600.0) * 1.8) if full_ws else 0.0
                    # Preferuj vycentrovanou polohu mezi zahrnutými svíčkami i mezi zdmi (bez lepení na kraj!)
                    cand_mid_pen = (0.35 * abs(0.5 * (inc_umin + inc_umax) - 0.5 * (xl + xr))) if full_ws else 0.0
                    wall_mid_pen = 0.18 * abs(xl - mid_walls_xl)
                    rob_mid_pen = 0.10 * abs(rx_c - 0.5 * max_w)
                    wsc = (sum(full_ws[:4]) * 900.0 + sum(part_ws[:4]) * 260.0 + clr_bonus
                           - clip_pen - cand_mid_pen - wall_mid_pen - rob_mid_pen)
                    if wsc > best_wsc:
                        best_wsc = wsc
                        best_xl = xl

                x_min = best_xl
                x_max = best_xl + max_w
                capped = True

            w_mm, h_mm = x_max - x_min, y_max - y_min
            rx, sy = -x_min, -y_min
            if not (40.0 <= rx <= w_mm - 40.0 and 40.0 <= sy <= min(650.0, h_mm - 40.0)):
                continue

            in_objs = 0
            in_q_ws: List[float] = []
            clip_pen_all = 0.0
            for ccu, ccv, cu_min, cu_max, cv_min, cv_max, q_w in cl_info:
                if x_min + 45.0 <= ccu <= x_max - 45.0 and y_min + 45.0 <= ccv <= y_max - 45.0:
                    in_objs += 1
                    full_in = (cu_min >= x_min + 35.0 and cu_max <= x_max - 35.0 and
                               cv_min >= y_min + 30.0 and cv_max <= y_max - 30.0)
                    in_q_ws.append(q_w if full_in else q_w * 0.45)
                    if not full_in and q_w >= 2.5:
                        clip_pen_all += 260.0
            in_q_ws.sort(reverse=True)

            wall_support = wb + wt + wl + wr
            score = wall_support + sides_found * 700.0 + sum(in_q_ws[:4]) * 260.0 - clip_pen_all - abs(theta_deg) * 6.0

            if score > best.score:
                best = FieldFit(
                    valid=True,
                    field_w_mm=w_mm,
                    field_h_mm=h_mm,
                    long_wall_start=long_start,
                    capped_to_max=capped,
                    robot_x_mm=rx,
                    robot_y_mm=sy,
                    field_theta_deg=theta_deg,
                    score=score,
                    wall_intrusions=0,
                    occluded_checks=0,
                    wall_align_score=wall_support,
                    inside_objects=in_objs,
                )

        if best.valid:
            best.corners_robot = compute_corners_robot(best)
        return best

    # ---- Krok 5B: OBÁLKA VOLNÉHO PROSTORU (zdi, rozházené boty, nohy diváků i prázdný prostor!) ----
    def _fit_envelope_field(
        self,
        pts: List[RawPoint],
        ext_walls: List[ExtendedWall],
        clusters: List[PointCluster],
        dom_angles: List[float],
        nominal_short: float,
        nominal_long: float,
        min_short: float,
        max_short: float,
        min_long: float,
        max_long: float,
        edge_mode: str,
        edge_min_mm: float = CANDLE_EDGE_MIN_MM,
        min_sep_mm: float = MIN_CANDLE_SEP_MM,
        robot_sy: float = 140.0,
    ) -> FieldFit:
        n_pts = len(pts)
        candle_cands = [
            cl for cl in clusters
            if (not cl.is_large_obstacle and cl.span_mm <= 530.0 and cl.avg_jitter_mm <= 40.0)
        ]

        total_wall_len = sum(ew.visible_len_mm for ew in ext_walls)
        # Pokud máme skutečnou dlouhou rovnou zeď / lavičku (>= 1.5 m) a zdi se neignorují,
        # pole je s ní zarovnané (±3°); jinak (jen boty / diváci / volný prostor) prohledáme celé [-44°, +44°]!
        theta_set: List[float] = []
        for da in dom_angles:
            base = (90.0 - da) % 90.0
            for k in (-1, 0, 1):
                cand = angle_diff_signed(base + k * 90.0, 0.0)
                if -50.0 <= cand <= 50.0:
                    for jit in (0.0, -1.5, 1.5, -3.0, 3.0):
                        c2 = cand + jit
                        if all(abs(c2 - t) > 0.7 for t in theta_set):
                            theta_set.append(c2)
        if not theta_set or total_wall_len < 1500.0:
            for d in range(-44, 45, 4):
                if all(abs(float(d) - t) > 0.7 for t in theta_set):
                    theta_set.append(float(d))

        orientations = []
        if edge_mode in ("AUTO", "SHORT"):
            orientations.append((False, nominal_short, nominal_long, min_short, max_short, min_long, max_long))
        if edge_mode in ("AUTO", "LONG"):
            orientations.append((True, nominal_long, nominal_short, min_long, max_long, min_short, max_short))

        def find_1d_peaks(coords: List[float], lo: float, hi: float, min_cnt: int, max_peaks: int) -> List[float]:
            if hi <= lo:
                return []
            bin_w = 90.0
            nb = max(1, int((hi - lo) / bin_w) + 1)
            hist = [0] * nb
            sums = [0.0] * nb
            for val in coords:
                if lo <= val <= hi:
                    b = int((val - lo) / bin_w)
                    if 0 <= b < nb:
                        hist[b] += 1
                        sums[b] += val
            scored = []
            for b in range(nb):
                cnt = hist[b] + (hist[b - 1] if b > 0 else 0) + (hist[b + 1] if b + 1 < nb else 0)
                if cnt >= min_cnt and hist[b] > 0:
                    tot_n = hist[b]
                    tot_s = sums[b]
                    if b > 0 and hist[b - 1] > 0:
                        tot_n += hist[b - 1]
                        tot_s += sums[b - 1]
                    if b + 1 < nb and hist[b + 1] > 0:
                        tot_n += hist[b + 1]
                        tot_s += sums[b + 1]
                    mean_v = tot_s / tot_n
                    scored.append((cnt - 0.0015 * abs(mean_v), mean_v))
            scored.sort(reverse=True)
            peaks: List[float] = []
            for _, mv in scored:
                if all(abs(mv - p) > 190.0 for p in peaks):
                    peaks.append(mv)
                    if len(peaks) >= max_peaks:
                        break
            return peaks

        best = FieldFit(field_w_mm=nominal_short, field_h_mm=nominal_long)
        total_wall_len = sum(ew.visible_len_mm for ew in ext_walls)

        # Podvzorkování bodů na max ~180 pro bleskové vyhodnocení (< 30 ms) se zachováním všech shluků
        eval_step = max(1, n_pts // 180)
        eval_idxs = list(range(0, n_pts, eval_step))
        n_eval = len(eval_idxs)
        px_arr = [pts[i].x for i in eval_idxs]
        py_arr = [pts[i].y for i in eval_idxs]
        pdist_arr = [pts[i].dist_mm for i in eval_idxs]
        psec_arr = [int(pts[i].angle_deg / 3.0) % 120 for i in eval_idxs]

        # Namapuj indexy kandidátních svíček na eval_idxs
        orig_to_eval = {orig_i: ev_i for ev_i, orig_i in enumerate(eval_idxs)}
        candle_eval = []
        for c in candle_cands:
            ev_list = [orig_to_eval[i] for i in c.indices if i in orig_to_eval]
            candle_eval.append((c.cx, c.cy, c.point_count, ev_list))

        def eval_for_theta(theta_deg: float):
            nonlocal best
            rad = math.radians(theta_deg)
            ux_x, ux_y = math.cos(rad), -math.sin(rad)
            uy_x, uy_y = math.sin(rad), math.cos(rad)

            u_pts = [px_arr[i] * ux_x + py_arr[i] * ux_y for i in range(n_eval)]
            v_pts = [px_arr[i] * uy_x + py_arr[i] * uy_y for i in range(n_eval)]
            cands_rot = [
                (cx * ux_x + cy * ux_y, cx * uy_x + cy * uy_y, pcnt, ev_l)
                for cx, cy, pcnt, ev_l in candle_eval
            ]
            cands_rot.sort(key=lambda item: item[2], reverse=True)

            min_pk = max(2, 4 // eval_step)
            u_near = [u_pts[i] for i in range(n_eval) if -250.0 <= v_pts[i] <= max_long + 100.0]
            v_near = [v_pts[i] for i in range(n_eval) if -(max_long) <= u_pts[i] <= max_long]

            bot_peaks = find_1d_peaks(v_near, -480.0, -55.0, min_cnt=min_pk, max_peaks=2)
            top_peaks = find_1d_peaks(v_near, 1050.0, max_long + 250.0, min_cnt=min_pk, max_peaks=3)
            left_peaks = find_1d_peaks(u_near, -(max_long + 150.0), -130.0, min_cnt=min_pk, max_peaks=3)
            right_peaks = find_1d_peaks(u_near, 130.0, max_long + 150.0, min_cnt=min_pk, max_peaks=3)

            ymin_cands = [-robot_sy]
            for bp in bot_peaks:
                ym = bp + 30.0
                if -420.0 <= ym <= -55.0 and all(abs(ym - y0) > 35.0 for y0 in ymin_cands):
                    ymin_cands.append(ym)

            dom_bonus = 650.0 if (
                dom_angles and total_wall_len >= 1200.0
                and angle_diff_90((90.0 - dom_angles[0]) % 90.0, theta_deg) < 1.6
            ) else 0.0

            for long_start, nom_w, nom_h, w_lo, w_hi, h_lo, h_hi in orientations:
                x_intervals: List[Tuple[float, float]] = []
                for lp in left_peaks:
                    xm_l = lp + 35.0
                    for rp in right_peaks:
                        xm_r = rp - 35.0
                        w = xm_r - xm_l
                        if w_lo <= w <= w_hi and xm_l <= -80.0 and xm_r >= 80.0:
                            x_intervals.append((xm_l, xm_r))
                for lp in left_peaks:
                    xm_l = lp + 35.0
                    xm_r = xm_l + nom_w
                    if xm_l <= -80.0 and xm_r >= 80.0:
                        x_intervals.append((xm_l, xm_r))
                for rp in right_peaks:
                    xm_r = rp - 35.0
                    xm_l = xm_r - nom_w
                    if xm_l <= -80.0 and xm_r >= 80.0:
                        x_intervals.append((xm_l, xm_r))
                front_u = [cu for cu, cv, _, _ in cands_rot if cv >= -40.0 and abs(cu) <= nom_w]
                if front_u:
                    mid_u = 0.5 * (min(front_u) + max(front_u))
                    xm_l = min(-100.0, max(-(nom_w - 100.0), mid_u - 0.5 * nom_w))
                    x_intervals.append((xm_l, xm_l + nom_w))
                for step_k in (0.18, 0.38, 0.58, 0.80):
                    xm_l = -step_k * nom_w
                    x_intervals.append((xm_l, xm_l + nom_w))

                dedup_x: List[Tuple[float, float]] = []
                for xl, xr in x_intervals:
                    if all(abs(xl - a) > 65.0 or abs(xr - b) > 65.0 for a, b in dedup_x):
                        dedup_x.append((xl, xr))
                        if len(dedup_x) >= 8:
                            break

                y_intervals: List[Tuple[float, float]] = []
                for ym in ymin_cands:
                    for tp in top_peaks:
                        yx = tp - 35.0
                        h = yx - ym
                        if h_lo <= h <= h_hi:
                            y_intervals.append((ym, yx))
                    y_intervals.append((ym, ym + nom_h))

                dedup_y: List[Tuple[float, float]] = []
                for yb, yt in y_intervals:
                    if all(abs(yb - a) > 50.0 or abs(yt - b) > 65.0 for a, b in dedup_y):
                        dedup_y.append((yb, yt))
                        if len(dedup_y) >= 5:
                            break

                for x_min, x_max in dedup_x:
                    eff_w = x_max - x_min
                    ix_lo, ix_hi = x_min + 45.0, x_max - 45.0
                    dx_lo, dx_hi = x_min + 135.0, x_max - 135.0
                    in_x_lo, in_x_hi = x_min + edge_min_mm, x_max - edge_min_mm
                    for y_min, y_max in dedup_y:
                        eff_h = y_max - y_min
                        iy_lo, iy_hi = y_min + 45.0, y_max - 45.0
                        dy_lo, dy_hi = y_min + 135.0, y_max - 135.0
                        in_y_lo, in_y_hi = y_min + edge_min_mm, y_max - edge_min_mm

                        valid_candles: List[Tuple[float, float]] = []
                        exempt_pts = [False] * n_eval
                        min_c_margin = 350.0

                        for cu, cv, _, ev_l in cands_rot:
                            if in_x_lo <= cu <= in_x_hi and in_y_lo <= cv <= in_y_hi:
                                if all(math.hypot(cu - vx, cv - vy) >= min_sep_mm for vx, vy in valid_candles):
                                    valid_candles.append((cu, cv))
                                    m = min(cu - x_min, x_max - cu, cv - y_min, y_max - cv)
                                    if m < min_c_margin:
                                        min_c_margin = m
                                    for p_i in ev_l:
                                        exempt_pts[p_i] = True
                                    if len(valid_candles) >= 4:
                                        break

                        deep_bad = 0
                        edge_bump = 0
                        bot_bins = set()
                        top_bins = set()
                        left_bins = set()
                        right_bins = set()
                        halo_top_bins = set()
                        halo_left_bins = set()
                        halo_right_bins = set()
                        tight_bins = set()
                        use_comp_halo = (
                            (max(eff_w, eff_h) >= MAX_COMP_LONG_MM - 120.0)
                            and (min(eff_w, eff_h) >= MAX_COMP_SHORT_MM - 120.0)
                        )
                        sector_min_r = [99999.0] * 120

                        for i in range(n_eval):
                            if exempt_pts[i]:
                                continue
                            pu, pv = u_pts[i], v_pts[i]
                            r_pt = pdist_arr[i]
                            if r_pt > 220.0:
                                sec = psec_arr[i]
                                if r_pt < sector_min_r[sec]:
                                    sector_min_r[sec] = r_pt

                            if dx_lo < pu < dx_hi and dy_lo < pv < dy_hi:
                                deep_bad += eval_step
                                continue
                            if ix_lo < pu < ix_hi and iy_lo < pv < iy_hi:
                                edge_bump += eval_step
                                continue

                            if x_min - 60.0 <= pu <= x_max + 60.0:
                                if y_min - 160.0 <= pv <= y_min + 38.0:
                                    b_i = int((pu - x_min) // 200.0)
                                    bot_bins.add(b_i)
                                    if y_min - 85.0 <= pv <= y_min + 28.0:
                                        tight_bins.add((0, b_i))
                                elif y_max - 38.0 <= pv <= y_max + 160.0:
                                    b_i = int((pu - x_min) // 200.0)
                                    top_bins.add(b_i)
                                    if y_max - 28.0 <= pv <= y_max + 85.0:
                                        tight_bins.add((1, b_i))
                                elif use_comp_halo and y_max + 160.0 < pv <= y_max + 460.0:
                                    halo_top_bins.add(int((pu - x_min) // 200.0))
                            if y_min - 60.0 <= pv <= y_max + 60.0:
                                if x_min - 160.0 <= pu <= x_min + 38.0:
                                    b_i = int((pv - y_min) // 200.0)
                                    left_bins.add(b_i)
                                    if x_min - 85.0 <= pu <= x_min + 28.0:
                                        tight_bins.add((2, b_i))
                                elif use_comp_halo and x_min - 460.0 <= pu < x_min - 160.0:
                                    halo_left_bins.add(int((pv - y_min) // 200.0))
                                elif x_max - 38.0 <= pu <= x_max + 160.0:
                                    b_i = int((pv - y_min) // 200.0)
                                    right_bins.add(b_i)
                                    if x_max - 28.0 <= pu <= x_max + 85.0:
                                        tight_bins.add((3, b_i))
                                elif use_comp_halo and x_max + 160.0 < pu <= x_max + 460.0:
                                    halo_right_bins.add(int((pv - y_min) // 200.0))

                        occluded = 0
                        for cu, cv in (
                            (x_min + 210.0, y_max - 180.0),
                            (x_max - 210.0, y_max - 180.0),
                            (0.5 * (x_min + x_max), y_max - 160.0),
                            (x_min + 200.0, 0.55 * (y_min + y_max)),
                            (x_max - 200.0, 0.55 * (y_min + y_max)),
                        ):
                            r_chk = math.hypot(cu, cv)
                            if r_chk < 280.0:
                                continue
                            rx_pt = cu * ux_x + cv * uy_x
                            ry_pt = cu * ux_y + cv * uy_y
                            ang = math.degrees(math.atan2(rx_pt, ry_pt)) % 360.0
                            if r_chk > sector_min_r[int(ang / 3.0) % 120] + 190.0:
                                occluded += 1

                        active_bins = len(bot_bins) + len(top_bins) + len(left_bins) + len(right_bins)
                        halo_bins = len(halo_top_bins) + len(halo_left_bins) + len(halo_right_bins)
                        # Jedna 30cm stěna svíčky zabere max 2 biny po 20 cm -> skutečná strana (boty/zeď) má >= 3 biny!
                        sides_sup = (
                            int(len(bot_bins) >= 3)
                            + int(len(top_bins) >= 3 or len(halo_top_bins) >= 3)
                            + int(len(left_bins) >= 3 or len(halo_left_bins) >= 3)
                            + int(len(right_bins) >= 3 or len(halo_right_bins) >= 3)
                        )
                        # Dlouhá souvislá řada bot/zdí (>= 5 binů = 1 m+) výrazně převáží náhodné zarovnání na svíčku.
                        long_sides = (
                            int(len(bot_bins) >= 5)
                            + int(len(top_bins) >= 5)
                            + int(len(left_bins) >= 5)
                            + int(len(right_bins) >= 5)
                        )
                        # Těsné přilehnutí (do 85 mm od hrany) silně odmění rovnoběžné zarovnání s řadou bot/zdí!
                        # Pro plné soutěžní pole 3.5×2.4 m započítáme i diváky stojící 16–46 cm za čárou (nižší vahou).
                        perim_score = (
                            active_bins * 95.0
                            + len(tight_bins) * 85.0
                            + halo_bins * 55.0
                            + sides_sup * 560.0
                            + long_sides * 240.0
                        )
                        candle_score = len(valid_candles) * 760.0 + (min_c_margin * 0.70 if valid_candles else 0.0)
                        area_m2 = (eff_w * eff_h) * 1e-6
                        ratio = max(eff_w, eff_h) / max(1.0, min(eff_w, eff_h))
                        ratio_pen = abs(ratio - (MAX_COMP_LONG_MM / MAX_COMP_SHORT_MM)) * 140.0
                        dw_ex = max(0.0, abs(eff_w - nom_w) - 180.0)
                        dh_ex = max(0.0, abs(eff_h - nom_h) - 180.0)
                        size_pen = 0.24 * (dw_ex + dh_ex) + ratio_pen

                        sy_rob = -y_min
                        rx_rob = -x_min
                        center_pen = (0.15 * abs(rx_rob - 0.5 * eff_w)) if (not left_bins and not right_bins and not valid_candles) else 0.0
                        theta_pen = abs(theta_deg) * (0.6 if sides_sup >= 2 else 5.0)

                        score = (
                            perim_score
                            + candle_score
                            + dom_bonus
                            + area_m2 * 60.0
                            - deep_bad * 72.0
                            - edge_bump * 44.0
                            - occluded * 850.0
                            - size_pen
                            - center_pen
                            - theta_pen
                            - abs(sy_rob - robot_sy) * 0.45
                            - (20.0 if long_start and sides_sup == 0 else 0.0)
                        )

                        if score > best.score:
                            best = FieldFit(
                                valid=True,
                                field_w_mm=eff_w,
                                field_h_mm=eff_h,
                                long_wall_start=(eff_w >= eff_h),
                                capped_to_max=(max(eff_w, eff_h) >= MAX_COMP_LONG_MM - 40.0),
                                robot_x_mm=rx_rob,
                                robot_y_mm=sy_rob,
                                field_theta_deg=theta_deg,
                                score=score,
                                wall_intrusions=deep_bad,
                                occluded_checks=occluded,
                                wall_align_score=perim_score,
                                inside_objects=len(valid_candles),
                            )

        for th in theta_set:
            eval_for_theta(th)
        # Jemné doladění ±2°, ±1° kolem nejlepšího hrubého úhlu!
        if best.valid:
            base_th = best.field_theta_deg
            for dth in (-2.0, -1.0, 1.0, 2.0):
                eval_for_theta(base_th + dth)

        if best.valid:
            best.corners_robot = compute_corners_robot(best)
        return best

    def _fit_open_space(
        self,
        clusters: List[Cluster],
        field_w_mm: float,
        field_h_mm: float,
        edge_mode: str,
        edge_min_mm: float = CANDLE_EDGE_MIN_MM,
        robot_sy: float = 150.0,
    ) -> FieldFit:
        """Čistý volný prostor (žádné stěny ani boty/diváci kolem — jen samotné <= 4 svíčky)."""
        front_objs = [cl for cl in clusters if not cl.is_large_obstacle and cl.cy >= -40.0]
        if not front_objs:
            fit = FieldFit(
                valid=True,
                field_w_mm=field_w_mm,
                field_h_mm=field_h_mm,
                long_wall_start=(field_w_mm > field_h_mm),
                robot_x_mm=field_w_mm * 0.5,
                robot_y_mm=robot_sy,
                field_theta_deg=0.0,
                score=100.0,
                inside_objects=0,
            )
            fit.corners_robot = compute_corners_robot(fit)
            return fit

        edges_to_try = [False, True]
        if edge_mode == "SHORT":
            edges_to_try = [False]
        elif edge_mode == "LONG":
            edges_to_try = [True]

        short_side = min(field_w_mm, field_h_mm)
        long_side = max(field_w_mm, field_h_mm)
        best = FieldFit(valid=False, score=-1e18)

        for long_start in edges_to_try:
            eff_w = long_side if long_start else short_side
            eff_h = short_side if long_start else long_side

            for deg in range(-36, 37, 2):
                theta_deg = float(deg)
                rad = math.radians(theta_deg)
                ux_x, ux_y = math.cos(rad), -math.sin(rad)
                uy_x, uy_y = math.sin(rad), math.cos(rad)

                proj = [(cl.cx * ux_x + cl.cy * ux_y, robot_sy + cl.cx * uy_x + cl.cy * uy_y) for cl in front_objs]
                min_x = min(p[0] for p in proj)
                max_x = max(p[0] for p in proj)
                rx = max(robot_sy, min(eff_w - robot_sy, 0.5 * (eff_w - (min_x + max_x))))

                in_cnt = 0
                min_margin = 1e9
                for px, fy in proj:
                    fx = rx + px
                    m = min(fx, eff_w - fx, fy, eff_h - fy)
                    if m >= edge_min_mm:
                        in_cnt += 1
                        min_margin = min(min_margin, m)

                all_fit_bonus = 2000.0 if in_cnt == len(front_objs) else 0.0
                margin_bonus = min(min_margin, 450.0) * 2.2 if in_cnt > 0 else 0.0
                score = (
                    all_fit_bonus
                    + min(in_cnt, 4) * 500.0
                    + margin_bonus
                    - abs(theta_deg) * 18.0
                    - (25.0 if long_start else 0.0)
                )

                if score > best.score:
                    best = FieldFit(
                        valid=True,
                        field_w_mm=eff_w,
                        field_h_mm=eff_h,
                        long_wall_start=long_start,
                        robot_x_mm=rx,
                        robot_y_mm=robot_sy,
                        field_theta_deg=theta_deg,
                        score=score,
                        inside_objects=in_cnt,
                    )

        if best.valid:
            best.corners_robot = compute_corners_robot(best)
        return best

    @staticmethod
    def _apply_field_mask(res: DetectionResult, margin_mm: float = FIELD_WALL_MARGIN_MM, ignore_walls: bool = False):
        fit = res.fit
        rad = math.radians(fit.field_theta_deg)
        ux_x, ux_y = math.cos(rad), -math.sin(rad)
        uy_x, uy_y = math.sin(rad), math.cos(rad)
        margin = margin_mm

        real_long_wall_pts = set()
        if not ignore_walls:
            for ew in res.extended_walls:
                for piece in ew.pieces:
                    if piece.length_mm >= 700.0:
                        real_long_wall_pts.update(piece.indices)
        # Pohybující se objekty (člověk, který šlápl do pole) zůstanou vyřazené i uvnitř zóny!
        for cl in res.clutter_clusters:
            if cl.clutter_reason == "POHYB":
                real_long_wall_pts.update(cl.indices)

        for i, p in enumerate(res.valid_pts):
            fx = fit.robot_x_mm + p.x * ux_x + p.y * ux_y
            fy = fit.robot_y_mm + p.x * uy_x + p.y * uy_y
            in_safe_zone = (margin <= fx <= fit.field_w_mm - margin
                            and margin <= fy <= fit.field_h_mm - margin)
            if in_safe_zone and (i not in real_long_wall_pts):
                res.pt_class[i] = 1
            elif res.pt_class[i] != 2:
                res.pt_class[i] = 0


# =============================================================================
#  SYNTHETICKÁ DEMA
# =============================================================================
def _raycast_scene(segments, circles, angle_deg: float, max_range_mm: float = 10000.0) -> Tuple[float, int]:
    rad = math.radians(angle_deg)
    dx, dy = math.sin(rad), math.cos(rad)
    best_t = max_range_mm + 1.0

    for x1, y1, x2, y2 in segments:
        sx, sy = x2 - x1, y2 - y1
        denom = dx * sy - dy * sx
        if abs(denom) < 1e-6:
            continue
        t = (x1 * sy - y1 * sx) / denom
        u = (x1 * dy - y1 * dx) / denom
        if t > 80.0 and 0.0 <= u <= 1.0 and t < best_t:
            best_t = t

    for cx, cy, cr in circles:
        b = -(cx * dx + cy * dy)
        c = cx * cx + cy * cy - cr * cr
        disc = b * b - c
        if disc >= 0.0:
            t = -b - math.sqrt(disc)
            if t > 80.0 and t < best_t:
                best_t = t

    if best_t > max_range_mm:
        return 0.0, 0
    noisy = best_t + random.gauss(0.0, 8.0)
    inten = max(40, min(255, int(230 - best_t * 0.015 + random.gauss(0, 12))))
    return max(100.0, noisy), inten


def generate_demo_scan(kind: str = "pokoj", seed: int = 42) -> List[RawPoint]:
    rng_state = random.getstate()
    random.seed(seed)
    segs = []
    circles = []

    if kind == "pokoj":
        theta = math.radians(17.0)
        rx, ry = 1400.0, 150.0

        def to_rob(fx, fy):
            ux_x, ux_y = math.cos(theta), -math.sin(theta)
            uy_x, uy_y = math.sin(theta), math.cos(theta)
            dx, dy = fx - rx, fy - ry
            return dx * ux_x + dy * uy_x, dx * ux_y + dy * uy_y

        def add_seg_f(ax, ay, bx, by):
            p1, p2 = to_rob(ax, ay), to_rob(bx, by)
            segs.append((p1[0], p1[1], p2[0], p2[1]))

        def add_circ_f(cx, cy, r):
            p = to_rob(cx, cy)
            circles.append((p[0], p[1], r))

        add_seg_f(0, 0, 3450, 0)
        add_seg_f(0, 0, 0, 2350)
        add_seg_f(0, 2350, 3450, 2350)
        add_seg_f(3450, 0, 3450, 2350)

        # 4 svíčky: 1 stěna, 1 stěna, volná, L-roh
        add_circ_f(500, 650, 28)
        add_seg_f(350, 500, 350, 800)
        add_circ_f(550, 1750, 28)
        add_seg_f(400, 1600, 400, 1900)
        add_circ_f(1650, 1100, 28)
        add_circ_f(2350, 650, 28)
        add_seg_f(2200, 500, 2500, 500)
        add_seg_f(2500, 500, 2500, 800)

    elif kind == "telocvicna":
        theta = math.radians(-6.0)
        rx, ry = 1150.0, 150.0

        def to_rob(fx, fy):
            ux_x, ux_y = math.cos(theta), -math.sin(theta)
            uy_x, uy_y = math.sin(theta), math.cos(theta)
            dx, dy = fx - rx, fy - ry
            return dx * ux_x + dy * uy_x, dx * ux_y + dy * uy_y

        def add_seg_f(ax, ay, bx, by):
            p1, p2 = to_rob(ax, ay), to_rob(bx, by)
            segs.append((p1[0], p1[1], p2[0], p2[1]))

        def add_circ_f(cx, cy, r):
            p = to_rob(cx, cy)
            circles.append((p[0], p[1], r))

        add_seg_f(-120, 600, -120, 2900)
        for fy in (700, 920, 1450, 1680, 2300, 2520, 3100):
            add_circ_f(2650, fy, 70)
        for fx in (350, 580, 1100, 1340, 1950, 2180):
            add_circ_f(fx, 3780, 70)
        add_seg_f(-4000, 8500, 6000, 8500)

        add_circ_f(600, 1100, 28)
        add_circ_f(1750, 1300, 28)
        add_seg_f(1600, 1450, 1900, 1450)
        add_circ_f(700, 2600, 28)
        add_seg_f(550, 2750, 850, 2750)
        add_seg_f(550, 2450, 550, 2750)
        add_circ_f(1800, 2900, 28)
        add_seg_f(1650, 3050, 1950, 3050)

    elif kind == "divaci":
        # Testovací pole 2.5 × 1.8 m (bez jediné rovné zdi!) obklopené botami/nohami diváků,
        # zaoblenými batohy/aktovkami a přešlapujícím divákem!
        theta = math.radians(10.0)
        rx, ry = 1200.0, 140.0

        def to_rob(fx, fy):
            ux_x, ux_y = math.cos(theta), -math.sin(theta)
            uy_x, uy_y = math.sin(theta), math.cos(theta)
            dx, dy = fx - rx, fy - ry
            return dx * ux_x + dy * uy_x, dx * ux_y + dy * uy_y

        def add_seg_f(ax, ay, bx, by):
            p1, p2 = to_rob(ax, ay), to_rob(bx, by)
            segs.append((p1[0], p1[1], p2[0], p2[1]))

        def add_circ_f(cx, cy, r):
            p = to_rob(cx, cy)
            circles.append((p[0], p[1], r))

        # Řada bot/nohou vlevo (za x = 0) a vpravo (za x = 2500)
        for fy in (380, 580, 960, 1180, 1620):
            add_circ_f(-160, fy, 70)
        for fy in (340, 560, 980, 1200, 1580):
            wobble = (45.0 * math.sin(seed * 1.1)) if fy == 980 else 0.0
            add_circ_f(2660 + wobble, fy, 70)
        # Batohy / boty za horní hranou (y > 1800)
        add_circ_f(480, 2020, 145)
        add_circ_f(1250, 2000, 135)
        add_circ_f(2020, 2030, 150)

        # 4 svíčky uvnitř 2500 × 1800 mm (volná, 1 stěna, L-roh, 1 stěna)
        add_circ_f(560, 620, 28)
        add_circ_f(1780, 620, 28)
        add_seg_f(1630, 770, 1930, 770)
        add_circ_f(680, 1320, 28)
        add_seg_f(530, 1470, 830, 1470)
        add_seg_f(530, 1170, 530, 1470)
        add_circ_f(1880, 1360, 28)
        add_seg_f(1730, 1510, 2030, 1510)

    else:
        for cx, cy in ((-550, 950), (650, 1200), (-400, 1950), (500, 1800)):
            circles.append((cx, cy, 30))
        segs.append((500, 1350, 800, 1350))
        segs.append((-550, 2100, -250, 2100))
        segs.append((350, 1950, 650, 1950))

    pts = []
    for k in range(580):
        ang = (k * (360.0 / 580.0) + random.uniform(-0.1, 0.1)) % 360.0
        dist, inten = _raycast_scene(segs, circles, ang, max_range_mm=10000.0)
        pts.append(RawPoint(angle_deg=ang, dist_mm=dist, intensity=inten))

    random.setstate(rng_state)
    return pts


# =============================================================================
#  UDP PŘIJÍMAČ PLNÝCH SKENŮ Z ESP32
# =============================================================================
class RawWifiReceiver:
    def __init__(self, host: str = WIFI_DEFAULT_IP, port: int = WIFI_UDP_PORT):
        self.host = host
        self.port = port
        self.sock: Optional[socket.socket] = None
        self.running = False
        self.lock = threading.Lock()
        self.latest_scan: List[RawPoint] = []
        self.latest_fps: float = 0.0
        self.latest_offset: float = 183.0
        self.scan_count: int = 0
        self.last_rx_time: float = 0.0
        self._buf_seq: int = -1
        self._buf_chunks = {}
        self._buf_total = 0

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
        self.sock.settimeout(0.15)
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self.running = False
        if self.sock:
            try:
                self.sock.sendto(b"RAW STOP", (self.host, self.port))
            except OSError:
                pass
            try:
                self.sock.close()
            except OSError:
                pass

    def send_cmd(self, cmd: str):
        if self.sock:
            try:
                self.sock.sendto(cmd.encode("ascii"), (self.host, self.port))
            except OSError:
                pass

    def is_online(self) -> bool:
        return (time.time() - self.last_rx_time) < 2.0

    def get_latest(self) -> Tuple[List[RawPoint], float, float, int]:
        with self.lock:
            return list(self.latest_scan), self.latest_fps, self.latest_offset, self.scan_count

    def _loop(self):
        last_ping = 0.0
        while self.running:
            now = time.time()
            if now - last_ping >= 0.8:
                self.send_cmd("RAW PING")
                last_ping = now
            try:
                data, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) < RAW_HDR_SIZE:
                continue
            magic, seq, c_idx, c_tot, total_pts, pt_cnt, off_cdeg, fps = struct.unpack_from(
                RAW_HDR_FMT, data, 0
            )
            if magic != RAW_WIFI_MAGIC:
                continue
            if len(data) < RAW_HDR_SIZE + pt_cnt * RAW_PT_SIZE:
                continue

            chunk_pts: List[RawPoint] = []
            pos = RAW_HDR_SIZE
            for _ in range(pt_cnt):
                a_cdeg, d_mm, inten = struct.unpack_from(RAW_PT_FMT, data, pos)
                pos += RAW_PT_SIZE
                chunk_pts.append(RawPoint(angle_deg=a_cdeg * 0.01, dist_mm=float(d_mm), intensity=inten))

            if seq != self._buf_seq:
                self._buf_seq = seq
                self._buf_chunks = {}
                self._buf_total = c_tot
            self._buf_chunks[c_idx] = chunk_pts

            if len(self._buf_chunks) == self._buf_total:
                full: List[RawPoint] = []
                for idx in range(self._buf_total):
                    full.extend(self._buf_chunks.get(idx, ()))
                with self.lock:
                    self.latest_scan = full
                    self.latest_fps = fps
                    self.latest_offset = off_cdeg * 0.01
                    self.scan_count += 1
                    self.last_rx_time = time.time()


# =============================================================================
#  ULOŽENÍ / NAČTENÍ REÁLNÝCH SKENŮ (.json)
# =============================================================================
def save_scan_json(pts: List[RawPoint], meta: dict) -> str:
    os.makedirs("scans", exist_ok=True)
    fname = time.strftime("scans/scan_%Y%m%d_%H%M%S.json")
    payload = {
        "meta": meta,
        "points": [[round(p.angle_deg, 2), round(p.dist_mm, 1), int(p.intensity)] for p in pts],
    }
    with open(fname, "w", encoding="utf-8") as f:
        json.dump(payload, f)
    return fname


def load_scan_json(path: str) -> Tuple[List[RawPoint], dict]:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    pts = [RawPoint(angle_deg=float(a), dist_mm=float(d), intensity=int(i)) for a, d, i in data["points"]]
    return pts, data.get("meta", {})


# =============================================================================
#  PYGAME VIZUALIZACE — SUROVÝ LIDAR + POLE + SVÍČKY, STĚNY A NÁJEZDY
# =============================================================================
def intensity_color(inten: int) -> Tuple[int, int, int]:
    t = max(0.0, min(1.0, inten / 255.0))
    if t < 0.35:
        u = t / 0.35
        return (int(40 + 20 * u), int(90 + 110 * u), int(160 + 80 * u))
    if t < 0.75:
        u = (t - 0.35) / 0.40
        return (int(60 + 190 * u), int(200 + 45 * u), int(240 - 140 * u))
    u = (t - 0.75) / 0.25
    return (255, int(245 + 10 * u), int(100 + 155 * u))


def draw_dashed_line(pygame, surf, col, p1, p2, width=2, dash=8, gap=6):
    x1, y1 = p1
    x2, y2 = p2
    dist = math.hypot(x2 - x1, y2 - y1)
    if dist < 1.0:
        return
    dx, dy = (x2 - x1) / dist, (y2 - y1) / dist
    pos = 0.0
    while pos < dist:
        end = min(dist, pos + dash)
        pygame.draw.line(surf, col, (int(x1 + dx * pos), int(y1 + dy * pos)),
                         (int(x1 + dx * end), int(y1 + dy * end)), width)
        pos += dash + gap


def draw_arrow(pygame, surf, col, p1, p2, width=2, head=7):
    pygame.draw.line(surf, col, p1, p2, width)
    ang = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
    for side in (-2.55, 2.55):
        hx = int(p2[0] + math.cos(ang + side) * head)
        hy = int(p2[1] + math.sin(ang + side) * head)
        pygame.draw.line(surf, col, p2, (hx, hy), width)


def run_gui(args):
    import pygame

    pygame.init()
    W, H = 1540, 880
    scr = pygame.display.set_mode((W, H), pygame.RESIZABLE)
    pygame.display.set_caption("Kybernoid 27 — Surový LiDAR + Pole (max 3.5×2.4 m) + Svíčky & Stěny")
    clock = pygame.time.Clock()

    f_title = pygame.font.SysFont("dejavusans", 18, bold=True)
    f_hdr = pygame.font.SysFont("dejavusans", 14, bold=True)
    f_btn = pygame.font.SysFont("dejavusans", 12, bold=True)
    f_txt = pygame.font.SysFont("dejavusansmono", 12)
    f_sm = pygame.font.SysFont("dejavusans", 11)

    BG = (14, 19, 25)
    PANEL = (21, 28, 37)
    BORDER = (48, 62, 78)
    BTN = (37, 48, 63)
    BTN_ON = (34, 118, 172)
    BTN_WARN = (178, 110, 26)
    TXT = (232, 238, 244)
    WHITE = (255, 255, 255)
    DIM = (145, 160, 175)
    GREEN = (60, 225, 125)
    RED = (240, 88, 96)
    PINK = (255, 120, 185)
    PURPLE = (210, 100, 255)
    ORANGE = (255, 172, 48)
    CYAN = (56, 200, 235)
    YELLOW = (255, 230, 80)

    detector = FieldDetector()
    wifi: Optional[RawWifiReceiver] = None

    source_mode = "WIFI"
    demo_kind = args.demo or ""
    demo_seed = 42
    demo_scan: List[RawPoint] = []
    status_msg = "Připoj se na Wi-Fi Kybernoid27 (192.168.4.1)."

    PRESETS = [
        ("AUTO POLE (max 3.5×2.4)", "AUTO_ROOM"),
        ("TEST 2.5×1.8 m (BOTY)", "TEST_25x18"),
        ("DOMA 3.0×2.0 m", "HOME_3x2"),
        ("SOUTĚŽ 3.5×2.4 m", "COMP_35x24"),
    ]
    preset_idx = 1 if args.demo == "divaci" else 0
    ignore_walls_for_fit = (preset_idx == 1)

    if args.load:
        demo_scan, _ = load_scan_json(args.load)
        source_mode = f"SOUBOR: {os.path.basename(args.load)}"
        status_msg = f"Načten sken ({len(demo_scan)} bodů) z {args.load}"
    elif args.demo:
        demo_scan = generate_demo_scan(args.demo, seed=demo_seed)
        source_mode = f"DEMO: {args.demo}"
        status_msg = f"Offline demo '{args.demo}' (živý šum)."
    else:
        wifi = RawWifiReceiver(args.host, WIFI_UDP_PORT)
        wifi.start()

    edge_modes = ["AUTO", "SHORT", "LONG"]
    edge_idx = 0
    RANGE_MODES = [
        ("PLNÝ (12 m)", 0.0, 4200.0, False),
        ("NAPRÁZDNO 1.5 m (180°)", 1500.0, 2200.0, True),
        ("NAPRÁZDNO 1.5 m (360°)", 1500.0, 2200.0, False),
        ("TEST 2.5 m (ořez zdí)", 2500.0, 3200.0, True),
    ]
    range_idx = 0
    paused = False
    show_zero_rays = True
    locked_fit: Optional[FieldFit] = None
    view_range_mm = 4200.0
    cached_pts: List[RawPoint] = []
    cached_res = DetectionResult()
    last_rx_seq = -1
    last_eval_t = 0.0

    def get_buttons(pw: int):
        bw = (pw - 26) // 2
        bh = 28
        y0 = 48
        g = 5
        return [
            ("preset", pygame.Rect(10, y0, pw - 20, bh),
             f"POLE: {PRESETS[preset_idx][0]} [D]", True),
            ("sim_range", pygame.Rect(10, y0 + (bh + g), bw, bh),
             f"DOSAH: {RANGE_MODES[range_idx][0][:12]} [M]", range_idx > 0),
            ("ign_walls", pygame.Rect(16 + bw, y0 + (bh + g), bw, bh),
             "ZDI: IGNOROVAT [I]" if ignore_walls_for_fit else "ZDI: POUŽÍT [I]", ignore_walls_for_fit),
            ("edge", pygame.Rect(10, y0 + 2 * (bh + g), bw, bh),
             f"HRANA: {edge_modes[edge_idx]} [E]", False),
            ("lock", pygame.Rect(16 + bw, y0 + 2 * (bh + g), bw, bh),
             "ZAMČENO [L]" if locked_fit else "ZAMKNOUT [L]", locked_fit is not None),
            ("reset", pygame.Rect(10, y0 + 3 * (bh + g), bw, bh),
             "RESET PAMĚTI [R]", False),
            ("pause", pygame.Rect(16 + bw, y0 + 3 * (bh + g), bw, bh),
             "POZASTAVENO [SPC]" if paused else "PAUZA [SPC]", paused),
            ("zeros", pygame.Rect(10, y0 + 4 * (bh + g), bw, bh),
             "dist==0: ZAP [Z]" if show_zero_rays else "dist==0: VYP [Z]", show_zero_rays),
            ("save", pygame.Rect(16 + bw, y0 + 4 * (bh + g), bw, bh),
             "ULOŽIT SKEN [S]", False),
            ("wifi", pygame.Rect(10, y0 + 5 * (bh + g), bw, bh),
             "ŽIVĚ Wi-Fi [W]", source_mode == "WIFI"),
            ("load_last", pygame.Rect(16 + bw, y0 + 5 * (bh + g), bw, bh),
             "NAČÍST POSLED. [O]", False),
            ("d_room", pygame.Rect(10, y0 + 6 * (bh + g), bw, bh),
             "DEMO Pokoj [1]", source_mode == "DEMO: pokoj"),
            ("d_gym", pygame.Rect(16 + bw, y0 + 6 * (bh + g), bw, bh),
             "DEMO Tělocv. [2]", source_mode == "DEMO: telocvicna"),
            ("d_open", pygame.Rect(10, y0 + 7 * (bh + g), bw, bh),
             "DEMO Volno [3]", source_mode == "DEMO: volno"),
            ("d_crowd", pygame.Rect(16 + bw, y0 + 7 * (bh + g), bw, bh),
             "DEMO Boty 2.5×1.8 [4]", source_mode == "DEMO: divaci"),
        ]

    def handle_action(act: str):
        nonlocal preset_idx, edge_idx, range_idx, ignore_walls_for_fit, locked_fit, paused, show_zero_rays, view_range_mm
        nonlocal source_mode, demo_kind, demo_scan, wifi, status_msg, last_eval_t
        if act == "preset":
            preset_idx = (preset_idx + 1) % len(PRESETS)
            ignore_walls_for_fit = (PRESETS[preset_idx][1] == "TEST_25x18")
            locked_fit = None
            detector.stabilizer.reset()
            status_msg = f"Pole: {PRESETS[preset_idx][0]} ({'zdi ignorovány' if ignore_walls_for_fit else 'zdi zapnuty'})"
            last_eval_t = 0.0
        elif act == "ign_walls":
            ignore_walls_for_fit = not ignore_walls_for_fit
            locked_fit = None
            detector.stabilizer.reset()
            status_msg = "Zdi pokoje IGNOROVÁNY — pole se řídí jen botami/svíčkami!" if ignore_walls_for_fit else "Zdi pokoje znovu zapnuty pro fit pole."
            last_eval_t = 0.0
        elif act == "sim_range":
            range_idx = (range_idx + 1) % len(RANGE_MODES)
            locked_fit = None
            detector.reset_memory()
            view_range_mm = RANGE_MODES[range_idx][2]
            status_msg = f"Dosah přepnut na: {RANGE_MODES[range_idx][0]}"
            last_eval_t = 0.0
        elif act == "edge":
            edge_idx = (edge_idx + 1) % len(edge_modes)
            locked_fit = None
            detector.stabilizer.reset()
            last_eval_t = 0.0
        elif act == "lock":
            if locked_fit is not None:
                locked_fit = None
                status_msg = "Pole odemčeno."
            elif cached_res.fit.valid:
                locked_fit = cached_res.fit
                status_msg = "Pole ZAMČENO!"
            last_eval_t = 0.0
        elif act == "reset":
            detector.reset_memory()
            locked_fit = None
            status_msg = "Paměť (10 skenů + pole) vyčištěna."
            last_eval_t = 0.0
        elif act == "pause":
            paused = not paused
        elif act == "zeros":
            show_zero_rays = not show_zero_rays
        elif act == "save":
            if cached_pts:
                fn = save_scan_json(cached_pts, {
                    "source": source_mode,
                    "preset": PRESETS[preset_idx][0],
                    "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                })
                status_msg = f"Uloženo: {fn}"
            else:
                status_msg = "Není co uložit."
        elif act == "wifi":
            source_mode = "WIFI"
            demo_kind = ""
            locked_fit = None
            detector.reset_memory()
            if wifi is None:
                wifi = RawWifiReceiver(args.host, WIFI_UDP_PORT)
                wifi.start()
            status_msg = f"Živě přes Wi-Fi ({args.host}:{WIFI_UDP_PORT})."
            last_eval_t = 0.0
        elif act == "d_room":
            demo_kind = "pokoj"
            source_mode = "DEMO: pokoj"
            preset_idx = 0
            locked_fit = None
            detector.reset_memory()
            status_msg = "Demo: Pokoj 3.45×2.35 m (AUTO POLE)."
            last_eval_t = 0.0
        elif act == "d_gym":
            demo_kind = "telocvicna"
            source_mode = "DEMO: telocvicna"
            preset_idx = 0
            locked_fit = None
            detector.reset_memory()
            status_msg = "Demo: Tělocvična (AUTO -> 3.5×2.4 m)."
            last_eval_t = 0.0
        elif act == "d_open":
            demo_kind = "volno"
            source_mode = "DEMO: volno"
            preset_idx = 0
            locked_fit = None
            detector.reset_memory()
            status_msg = "Demo: Volný prostor bez zdí."
            last_eval_t = 0.0
        elif act == "d_crowd":
            demo_kind = "divaci"
            source_mode = "DEMO: divaci"
            preset_idx = 1
            ignore_walls_for_fit = True
            locked_fit = None
            detector.reset_memory()
            view_range_mm = 3200.0
            status_msg = "Demo: Pole 2.5×1.8 m mezi botami a batohy."
            last_eval_t = 0.0
        elif act == "load_last":
            files = sorted(glob.glob("scans/scan_*.json"))
            if files:
                demo_scan, _ = load_scan_json(files[-1])
                demo_kind = ""
                source_mode = f"SOUBOR: {os.path.basename(files[-1])}"
                locked_fit = None
                detector.reset_memory()
                status_msg = f"Načteno: {files[-1]}"
                last_eval_t = 0.0
            else:
                status_msg = "Ve složce scans/ není žádný sken."

    def draw_radar_grid(rect: pygame.Rect, title: str, title_col):
        pygame.draw.rect(scr, (17, 23, 30), rect)
        pygame.draw.rect(scr, BORDER, rect, 2)
        cx = rect.centerx
        cy = rect.centery + 8
        sc = min(rect.width - 20, rect.height - 44) / (2.0 * view_range_mm)
        max_ring = int(view_range_mm // 1000) + 1
        for m in range(1, max_ring + 1):
            rp = int(m * 1000.0 * sc)
            if rp < 8:
                continue
            pygame.draw.circle(scr, (28, 38, 49), (cx, cy), rp, 1)
            if m <= 6 or m % 2 == 0:
                scr.blit(f_sm.render(f"{m}m", True, (80, 102, 122)), (cx + 4, cy - rp + 2))
        pygame.draw.line(scr, (28, 38, 49), (rect.left + 2, cy), (rect.right - 2, cy), 1)
        pygame.draw.line(scr, (28, 38, 49), (cx, rect.top + 26), (cx, rect.bottom - 2), 1)
        pygame.draw.rect(scr, (24, 32, 43), (rect.left + 2, rect.top + 2, rect.width - 4, 24))
        scr.blit(f_hdr.render(title, True, title_col), (rect.left + 10, rect.top + 5))
        return cx, cy, sc

    running = True
    while running:
        W, H = scr.get_size()
        panel_w = 325
        btns = get_buttons(panel_w)

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.MOUSEWHEEL:
                if ev.y > 0:
                    view_range_mm = max(1100.0, view_range_mm * 0.85)
                elif ev.y < 0:
                    view_range_mm = min(12000.0, view_range_mm * 1.18)
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                for act, rect, _, _ in btns:
                    if rect.collidepoint(ev.pos):
                        handle_action(act)
                        break
            elif ev.type == pygame.KEYDOWN:
                k = ev.key
                if k == pygame.K_ESCAPE:
                    running = False
                elif k == pygame.K_d:
                    handle_action("preset")
                elif k == pygame.K_m:
                    handle_action("sim_range")
                elif k == pygame.K_i:
                    handle_action("ign_walls")
                elif k == pygame.K_e:
                    handle_action("edge")
                elif k == pygame.K_l:
                    handle_action("lock")
                elif k == pygame.K_r:
                    handle_action("reset")
                elif k == pygame.K_SPACE:
                    handle_action("pause")
                elif k == pygame.K_z:
                    handle_action("zeros")
                elif k == pygame.K_s:
                    handle_action("save")
                elif k == pygame.K_w:
                    handle_action("wifi")
                elif k == pygame.K_1:
                    handle_action("d_room")
                elif k == pygame.K_2:
                    handle_action("d_gym")
                elif k == pygame.K_3:
                    handle_action("d_open")
                elif k == pygame.K_4:
                    handle_action("d_crowd")
                elif k == pygame.K_o:
                    handle_action("load_last")
                elif k in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                    view_range_mm = max(1800.0, view_range_mm * 0.85)
                elif k in (pygame.K_MINUS, pygame.K_KP_MINUS):
                    view_range_mm = min(12000.0, view_range_mm * 1.18)

        fps_lidar = 0.0
        online = False
        new_scan_arrived = False
        now = time.time()

        if not paused:
            if source_mode == "WIFI" and wifi is not None:
                pts, fps_lidar, _, seq = wifi.get_latest()
                online = wifi.is_online()
                if pts and seq != last_rx_seq:
                    cached_pts = pts
                    last_rx_seq = seq
                    new_scan_arrived = True
            elif demo_kind and (now - last_eval_t >= 0.16):
                demo_seed += 1
                cached_pts = generate_demo_scan(demo_kind, seed=demo_seed)
                new_scan_arrived = True
            elif demo_scan and not cached_pts:
                cached_pts = demo_scan
                new_scan_arrived = True

        if cached_pts and (new_scan_arrived or now - last_eval_t >= 0.25):
            cached_res = detector.analyze(
                cached_pts,
                preset_mode=PRESETS[preset_idx][1],
                edge_mode=edge_modes[edge_idx],
                locked_fit=locked_fit,
                push_memory=new_scan_arrived,
                sim_range_mm=RANGE_MODES[range_idx][1],
                sim_front_only=RANGE_MODES[range_idx][3],
                ignore_walls_for_fit=ignore_walls_for_fit,
            )
            last_eval_t = now

        # ---- VYKRESLENÍ ----
        scr.fill(BG)
        pygame.draw.rect(scr, PANEL, (0, 0, panel_w, H))
        pygame.draw.line(scr, BORDER, (panel_w, 0), (panel_w, H), 2)

        scr.blit(f_title.render("DETEKCE POLE + SVÍČEK", True, TXT), (10, 10))
        if source_mode == "WIFI":
            st_col = GREEN if online else RED
            st_lbl = f"Wi-Fi ONLINE ({fps_lidar:.1f} Hz)" if online else "Wi-Fi OFFLINE (čekám na ESP32)"
        else:
            st_col = CYAN
            st_lbl = source_mode
        scr.blit(f_sm.render(st_lbl, True, st_col), (10, 31))

        for act, rect, label, active in btns:
            col = BTN_WARN if (act == "lock" and active) else (BTN_ON if active else BTN)
            pygame.draw.rect(scr, col, rect, border_radius=5)
            pygame.draw.rect(scr, BORDER, rect, 1, border_radius=5)
            surf = f_btn.render(label, True, TXT)
            scr.blit(surf, (rect.centerx - surf.get_width() // 2, rect.centery - surf.get_height() // 2))

        y = 322
        fit = cached_res.fit
        conf_pct = int(round(fit.confidence * 100)) if fit.valid else 0
        stab_txt = "USTÁLENO" if (fit.valid and fit.confidence >= 0.75) else ("USTALUJI..." if fit.valid else "-")
        stab_col = GREEN if conf_pct >= 75 else (YELLOW if conf_pct >= 35 else RED)

        lines = [
            ("--- SUROVÁ DATA D200 ---", CYAN),
            (f"Bodů: {cached_res.raw_count} | dist==0: {cached_res.zero_count} ({100*cached_res.zero_count/max(1,cached_res.raw_count):.0f}%)", TXT),
            (f"Dosah: {cached_res.max_dist_mm/1000.0:.2f}m | paměť {cached_res.memory_scans}/10 | {cached_res.calc_ms:.0f}ms", DIM),
            ("", TXT),
            (f"--- {cached_res.env_label or 'NAPASOVANÉ POLE'} ---", GREEN),
            (f"Jistota: {conf_pct}% ({stab_txt})", stab_col),
        ]
        if fit.valid:
            hrana = "DELŠÍ" if fit.long_wall_start else "KRATŠÍ"
            cap = " [MAX]" if fit.capped_to_max else ""
            lines.extend([
                (f"Rozměr:  {fit.field_w_mm/1000:.2f} × {fit.field_h_mm/1000:.2f} m ({hrana}){cap}", GREEN),
                (f"Robot:   x={fit.robot_x_mm:.0f} y={fit.robot_y_mm:.0f} | θ={fit.field_theta_deg:+.1f}°", TXT),
                (f"Zdi/Div: {len(cached_res.extended_walls)} zdí | {len(cached_res.clutter_clusters)} noh/bat. | průn={fit.wall_intrusions}",
                 PINK if fit.wall_intrusions == 0 else RED),
            ])

        lines.append(("", TXT))
        lines.append((f"--- SVÍČKY UVNITŘ POLE ({len(cached_res.targets)}/4) ---", ORANGE))
        if not cached_res.targets:
            lines.append(("Žádné svíčky uvnitř pole.", DIM))
        for t in cached_res.targets:
            tname = TARGET_NAMES.get(t.target_type, "?")
            d_rob = math.hypot(t.candle_x, t.candle_y)
            vis = "" if t.candle_seen else " [stín]"
            col_t = ORANGE if t.candle_seen else YELLOW
            lines.append((f"#{t.id} {tname:7s} {d_rob/1000:.2f}m ({t.field_x:.0f},{t.field_y:.0f}){vis}", col_t))

        lines.extend([
            ("", TXT),
            ("--- LEGENDA (VPRAVO) ---", DIM),
            ("Zelený rám   = pole (tyrkys = start)", GREEN),
            ("Červená/růž. = zdi místnosti (protaž.)", PINK),
            ("Fialový ×    = nohy/batoh/pohyb (vně)", PURPLE),
            ("Bílé úsečky  = 30 cm stěny svíček", WHITE),
            ("Oranž. bod   = střed svíčky", ORANGE),
            ("Tyrkys šipka = nájezd 38 -> 20 cm", CYAN),
        ])
        for text, col in lines:
            if text:
                scr.blit(f_txt.render(text, True, col), (10, y))
            y += 17

        pygame.draw.rect(scr, (18, 24, 32), (8, H - 34, panel_w - 16, 26), border_radius=4)
        scr.blit(f_sm.render(status_msg[:44], True, CYAN), (14, H - 27))

        # ---- DVA SAMOSTATNÉ PANELY VEDLE SEBE ----
        avail_w = W - panel_w - 24
        half_w = avail_w // 2
        r_left = pygame.Rect(panel_w + 8, 8, half_w, H - 16)
        r_right = pygame.Rect(panel_w + 16 + half_w, 8, avail_w - half_w, H - 16)

        # PANEL 1: SUROVÝ LIDAR
        cx1, cy1, sc1 = draw_radar_grid(
            r_left,
            f"1. SUROVÝ LIDAR (všechny body D200 | barva = intenzita | {cached_res.raw_count} b.)",
            CYAN,
        )
        scr.set_clip(r_left.inflate(-4, -28).move(0, 12))
        if show_zero_rays:
            zeros_raw = [p.angle_deg for p in cached_res.raw_pts if p.dist_mm <= 0.0]
            step = max(1, len(zeros_raw) // 120)
            for ang in zeros_raw[::step]:
                rad = math.radians(ang)
                ex = int(cx1 + view_range_mm * 0.96 * math.sin(rad) * sc1)
                ey = int(cy1 - view_range_mm * 0.96 * math.cos(rad) * sc1)
                pygame.draw.line(scr, (24, 42, 54), (cx1, cy1), (ex, ey), 1)
        for p in cached_res.raw_pts:
            if p.dist_mm <= 0.0:
                continue
            pygame.draw.circle(scr, intensity_color(p.intensity),
                               (int(cx1 + p.x * sc1), int(cy1 - p.y * sc1)), 2)
        if cached_res.sim_range_mm > 0.0:
            pygame.draw.circle(scr, CYAN, (cx1, cy1), int(cached_res.sim_range_mm * sc1), 2)
        pygame.draw.circle(scr, (45, 145, 245), (cx1, cy1), 8)
        pygame.draw.line(scr, YELLOW, (cx1, cy1), (cx1, cy1 - 18), 2)
        scr.set_clip(None)

        # PANEL 2: STABILIZOVANÉ POLE + PROTAŽENÉ ZDI + SVÍČKY, STĚNY A NÁJEZDY
        cx2, cy2, sc2 = draw_radar_grid(
            r_right,
            f"2. POLE & SVÍČKY ({cached_res.memory_scans}/10 skenů | jistota {conf_pct}% | {len(cached_res.targets)} cílů)",
            GREEN if conf_pct >= 75 else YELLOW,
        )
        scr.set_clip(r_right.inflate(-4, -28).move(0, 12))

        def r2s2(rx_mm: float, ry_mm: float) -> Tuple[int, int]:
            return int(cx2 + rx_mm * sc2), int(cy2 - ry_mm * sc2)

        if fit.valid and len(fit.corners_robot) == 4:
            poly = [r2s2(x, y) for x, y in fit.corners_robot]
            surf = pygame.Surface((r_right.width, r_right.height), pygame.SRCALPHA)
            rel_poly = [(px - r_right.left, py - r_right.top) for px, py in poly]
            pygame.draw.polygon(surf, (40, 195, 105, 30), rel_poly)
            scr.blit(surf, (r_right.left, r_right.top))
            pygame.draw.polygon(scr, GREEN, poly, 3)
            pygame.draw.line(scr, CYAN, poly[0], poly[1], 5)

            # Vnitřní bezpečnostní zóna (jen uvnitř se hledají boxy svíček!)
            rad_f = math.radians(fit.field_theta_deg)
            ux_x, ux_y = math.cos(rad_f), -math.sin(rad_f)
            uy_x, uy_y = math.sin(rad_f), math.cos(rad_f)
            m_in = cached_res.active_wall_margin_mm
            inner_poly = []
            for fx, fy in (
                (m_in, m_in),
                (fit.field_w_mm - m_in, m_in),
                (fit.field_w_mm - m_in, fit.field_h_mm - m_in),
                (m_in, fit.field_h_mm - m_in),
            ):
                dx, dy = fx - fit.robot_x_mm, fy - fit.robot_y_mm
                inner_poly.append(r2s2(dx * ux_x + dy * uy_x, dx * ux_y + dy * uy_y))
            for k in range(4):
                draw_dashed_line(pygame, scr, (60, 130, 90), inner_poly[k], inner_poly[(k + 1) % 4],
                                 width=1, dash=6, gap=6)

        if cached_res.sim_range_mm > 0.0:
            pygame.draw.circle(scr, CYAN, (cx2, cy2), int(cached_res.sim_range_mm * sc2), 1)

        # Body (šedé vně, fialové zdi, oranžové uvnitř)
        for p, cls in zip(cached_res.valid_pts, cached_res.pt_class):
            sx, sy = r2s2(p.x, p.y)
            if cls == 1:
                pygame.draw.circle(scr, (235, 155, 55), (sx, sy), 2)
            elif cls == 2:
                pygame.draw.circle(scr, (150, 75, 190), (sx, sy), 2)
            else:
                pygame.draw.circle(scr, (72, 84, 98), (sx, sy), 2)

        # Protažené zdi místnosti (pokud jsou ignorovány pro fit, kreslíme je tlumeně šedočerveně)
        for ew in cached_res.extended_walls:
            ep1, ep2 = r2s2(ew.x1, ew.y1), r2s2(ew.x2, ew.y2)
            c_dash = (95, 60, 75) if ignore_walls_for_fit else PINK
            c_line = (110, 55, 60) if ignore_walls_for_fit else RED
            if ew.piece_count >= 2:
                draw_dashed_line(pygame, scr, c_dash, ep1, ep2, width=1 if ignore_walls_for_fit else 2, dash=8, gap=6)
            for piece in ew.pieces:
                pygame.draw.line(scr, c_line, r2s2(piece.x1, piece.y1), r2s2(piece.x2, piece.y2), 2 if ignore_walls_for_fit else 3)
            if not ignore_walls_for_fit:
                mx, my = (ep1[0] + ep2[0]) // 2, (ep1[1] + ep2[1]) // 2
                lbl = (f"EXT {ew.span_len_mm/1000:.2f}m"
                       if ew.piece_count >= 2 else f"{ew.visible_len_mm/1000:.2f}m")
                scr.blit(f_sm.render(lbl, True, PINK if ew.piece_count >= 2 else (255, 165, 175)), (mx + 4, my - 13))

        # Rozpoznané nohy diváků / batohy / vlnovky / pohybující se překážky (fialově přeškrtnuté!)
        for cl in cached_res.clutter_clusters:
            cp1 = r2s2(cl.min_x, cl.max_y)
            cp2 = r2s2(cl.max_x, cl.min_y)
            crect = pygame.Rect(min(cp1[0], cp2[0]) - 4, min(cp1[1], cp2[1]) - 4,
                                max(12, abs(cp2[0] - cp1[0]) + 8), max(12, abs(cp2[1] - cp1[1]) + 8))
            col_cl = RED if cl.clutter_reason == "POHYB" else PURPLE
            pygame.draw.rect(scr, col_cl, crect, 1)
            pygame.draw.line(scr, col_cl, crect.topleft, crect.bottomright, 1)
            pygame.draw.line(scr, col_cl, crect.topright, crect.bottomleft, 1)
            scr.blit(f_sm.render(cl.clutter_reason, True, col_cl), (crect.x, crect.y - 12))

        # Detekované svíčky, jasné ŽLUTÉ bounding boxy, 30 cm stěny a nájezdové šipky (38 cm -> 20 cm)
        for t in cached_res.targets:
            # Jasný viditelný ŽLUTÝ bounding box + rozměr boxu
            bp1 = r2s2(t.box_min_x, t.box_max_y)
            bp2 = r2s2(t.box_max_x, t.box_min_y)
            brect = pygame.Rect(min(bp1[0], bp2[0]) - 6, min(bp1[1], bp2[1]) - 6,
                                abs(bp2[0] - bp1[0]) + 12, abs(bp2[1] - bp1[1]) + 12)
            pygame.draw.rect(scr, YELLOW, brect, 2)
            bw_mm = t.box_max_x - t.box_min_x
            bh_mm = t.box_max_y - t.box_min_y
            scr.blit(f_sm.render(f"BOX #{t.id} ({bw_mm:.0f}×{bh_mm:.0f}mm)", True, YELLOW),
                     (brect.x, brect.y - 14))

            # Kruh 38 cm (nájezdová zóna)
            cp = r2s2(t.candle_x, t.candle_y)
            r38 = max(8, int(WAYPOINT_DIST_MM * sc2))
            pygame.draw.circle(scr, (48, 76, 66), cp, r38, 1)

            # Detekované 30 cm stěny u svíčky (jasně bílé!)
            for wx1, wy1, wx2, wy2 in t.walls:
                pygame.draw.line(scr, WHITE, r2s2(wx1, wy1), r2s2(wx2, wy2), 4)

            # Nájezdová šipka: 38 cm -> 20 cm
            wp = r2s2(t.wp_x, t.wp_y)
            ep = r2s2(t.end_x, t.end_y)
            pygame.draw.circle(scr, CYAN, wp, 4, 2)
            draw_arrow(pygame, scr, CYAN, wp, ep, width=2, head=7)

            # Střed svíčky (plamínek)
            pygame.draw.circle(scr, ORANGE if t.candle_seen else YELLOW, cp, 6)
            pygame.draw.circle(scr, WHITE, cp, 2)
            tname = TARGET_NAMES.get(t.target_type, "?")
            tag = f"#{t.id} {tname}" + ("" if t.candle_seen else "?")
            scr.blit(f_sm.render(tag, True, WHITE), (cp[0] + 9, cp[1] - 8))

        # Robot
        pygame.draw.circle(scr, (45, 145, 245), (cx2, cy2), 8)
        pygame.draw.circle(scr, TXT, (cx2, cy2), 8, 2)
        pygame.draw.line(scr, YELLOW, (cx2, cy2), (cx2, cy2 - 18), 3)
        scr.set_clip(None)

        pygame.display.flip()
        clock.tick(30)

    if wifi:
        wifi.stop()
    pygame.quit()


def run_selftest():
    # 1. Demo scény (pokoj, tělocvična, volno) — všechny v jednotném režimu AUTO_ROOM!
    cases = [
        ("pokoj", "AUTO_ROOM", 17.0, False),
        ("telocvicna", "AUTO_ROOM", -6.0, False),
        ("volno", "AUTO_ROOM", 0.0, False),
        ("divaci", "TEST_25x18", 10.0, True),
    ]
    for name, preset, expected_theta, ign_w in cases:
        det = FieldDetector()
        thetas = []
        r = None
        for k in range(10):
            pts = generate_demo_scan(name, seed=200 + k)
            r = det.analyze(pts, preset_mode=preset, edge_mode="AUTO", ignore_walls_for_fit=ign_w)
            if r.fit.valid:
                thetas.append(r.fit.field_theta_deg)
        f = r.fit
        jitter = max(thetas[-4:]) - min(thetas[-4:])
        types_str = ", ".join(f"#{t.id}:{TARGET_NAMES[t.target_type]}" for t in r.targets)
        print(
            f"[{name:10s}|{preset}] fit={f.field_w_mm:.0f}x{f.field_h_mm:.0f} "
            f"cap={f.capped_to_max} theta={f.field_theta_deg:+.1f}° (jitter={jitter:.2f}°) "
            f"conf={int(f.confidence*100)}% targets={len(r.targets)} [{types_str}] ({r.calc_ms:.1f}ms)"
        )
        assert f.valid
        assert max(f.field_w_mm, f.field_h_mm) <= MAX_COMP_LONG_MM + 5.0
        assert min(f.field_w_mm, f.field_h_mm) <= MAX_COMP_SHORT_MM + 5.0
        ang_tol = 6.0 if name == "divaci" else 2.0
        assert abs(f.field_theta_deg - expected_theta) <= ang_tol
        assert f.confidence >= 0.8 and jitter <= 2.0
        assert len(r.targets) == 4, f"Očekávány 4 svíčky u {name}, nalezeno {len(r.targets)}"

    # 2. Test přímo na reálných uložených skenech uživatele (odděleně pokoj vs boty!)
    room_files = sorted(glob.glob("scans/scan_20261223_1733*.json"))
    boot_files = sorted(f for f in glob.glob("scans/scan_20261223_19*.json") if "194213" not in f)
    if room_files:
        det = FieldDetector()
        r = None
        for fn in room_files:
            pts, _ = load_scan_json(fn)
            r = det.analyze(pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
        f = r.fit
        types_str = ", ".join(
            f"#{t.id}:{TARGET_NAMES[t.target_type]}({len(t.walls)}w,seen={t.candle_seen})"
            for t in r.targets
        )
        print(
            f"[REAL POKOJ {len(room_files)}] fit={f.field_w_mm:.0f}x{f.field_h_mm:.0f} "
            f"theta={f.field_theta_deg:+.1f}° conf={int(f.confidence*100)}% "
            f"walls={len(r.extended_walls)} targets={len(r.targets)} [{types_str}] ({r.calc_ms:.1f}ms)"
        )
    if boot_files:
        # Každý kompletní reálný sken bot zvlášť + souvislý stream (nesmí uskočit z levé stěny!)
        for fn in boot_files:
            pts, _ = load_scan_json(fn)
            det = FieldDetector()
            for _ in range(10):
                r = det.analyze(pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
            f = r.fit
            print(
                f"[BOTY {os.path.basename(fn)[-11:-5]}] fit={f.field_w_mm:.0f}x{f.field_h_mm:.0f} "
                f"theta={f.field_theta_deg:+.1f}° rob=({f.robot_x_mm:.0f},{f.robot_y_mm:.0f}) "
                f"conf={int(f.confidence*100)}% intr={f.wall_intrusions} tg={len(r.targets)}"
            )
            assert f.robot_x_mm >= 900.0 and len(r.targets) == 3, f"Uskočilo na {fn}: rob_x={f.robot_x_mm:.0f} tg={len(r.targets)}"
        det_s = FieldDetector()
        for fn in boot_files:
            pts, _ = load_scan_json(fn)
            r = det_s.analyze(pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
        f = r.fit
        types_str = ", ".join(
            f"#{t.id}:{TARGET_NAMES[t.target_type]}({len(t.walls)}w,seen={t.candle_seen})"
            for t in r.targets
        )
        print(
            f"[BOTY STREAM {len(boot_files)} ] fit={f.field_w_mm:.0f}x{f.field_h_mm:.0f} "
            f"theta={f.field_theta_deg:+.1f}° rob=({f.robot_x_mm:.0f},{f.robot_y_mm:.0f}) "
            f"conf={int(f.confidence*100)}% intr={f.wall_intrusions} targets={len(r.targets)} [{types_str}] ({r.calc_ms:.1f}ms)"
        )
    print("SELFTEST OK!")


def main():
    ap = argparse.ArgumentParser(description="Kybernoid 27 — Surový LiDAR + Pole + Svíčky & Stěny")
    ap.add_argument("--host", default=WIFI_DEFAULT_IP, help="IP adresa ESP32 AP (výchozí 192.168.4.1)")
    ap.add_argument("--demo", choices=["pokoj", "telocvicna", "volno", "divaci"], help="Offline demo scéna")
    ap.add_argument("--load", help="Načte uložený sken z JSON souboru")
    ap.add_argument("--selftest", action="store_true", help="Ověřovací test nad demy i reálnými skeny")
    args = ap.parse_args()

    if args.selftest:
        run_selftest()
        return
    run_gui(args)


if __name__ == "__main__":
    main()
