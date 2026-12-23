#!/usr/bin/env python3
"""
field_viz.py — Prototyp detekce hrací plochy (pole) na plný dosah LiDARu D200
=============================================================================
Dva samostatné pohledy vedle sebe:
  1) SUROVÝ LIDAR (všechny body jak je D200 bere — barva podle intenzity + dist==0)
  2) STABILIZOVANÉ POLE (časová paměť 10 skenů, protažené zdi přes stíny svíček,
     stabilní obdélník hřiště a čisté vnitřní objekty)

Režimy rozměru pole [D]:
  - AUTO MÍSTNOST: změří volný obdélník přímo podle protažených stěn pokoje
  - DOMA 3.0×2.0 m: pevný obdélník 3.0×2.0 m napasovaný k protaženým zdem
  - SOUTĚŽ 3.5×2.4 m: pevný soutěžní obdélník 3.5×2.4 m

Spuštění:
  python3 field_viz.py                      # živě přes Wi-Fi (Kybernoid27)
  python3 field_viz.py --demo pokoj         # offline demo: pokoj se stíny od svíček
  python3 field_viz.py --demo telocvicna    # offline demo: 3.5×2.4 m + lavička + nohy
  python3 field_viz.py --demo volno         # offline demo: prázdný prostor bez zdí
  python3 field_viz.py --load soubor.json   # načtení dříve uloženého skenu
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
    span_len_mm: float     # celková protažená délka od prvního po poslední konec
    visible_len_mm: float  # součet délek skutečně viditelných úseků
    angle_deg: float       # orientace v [0, 180)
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


@dataclass
class FieldFit:
    valid: bool = False
    field_w_mm: float = 2000.0
    field_h_mm: float = 3000.0
    long_wall_start: bool = False
    robot_x_mm: float = 1000.0
    robot_y_mm: float = 150.0
    field_theta_deg: float = 0.0   # úhel osy +Y pole v souřadnicích robota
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
    inside_clusters: List[PointCluster] = field(default_factory=list)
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


def seg_intersect(ax: float, ay: float, bx: float, by: float,
                  cx: float, cy: float, dx: float, dy: float) -> bool:
    def ccw(p1x, p1y, p2x, p2y, p3x, p3y):
        return (p3y - p1y) * (p2x - p1x) - (p2y - p1y) * (p3x - p1x)

    d1 = ccw(ax, ay, bx, by, cx, cy)
    d2 = ccw(ax, ay, bx, by, dx, dy)
    d3 = ccw(cx, cy, dx, dy, ax, ay)
    d4 = ccw(cx, cy, dx, dy, bx, by)
    return ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0))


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
    if n < 4:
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
    """Proloží jednu společnou přesnou přímku přes všechny body kolineárních kousků zdi."""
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
                inliers = [d for d in ds if abs(d - med_d) <= max(60.0, 0.028 * med_d)]
                if len(inliers) >= min_hits:
                    avg_d = sum(inliers) / len(inliers)
                    med_i = sorted(bin_intens[b])[len(bin_intens[b]) // 2]
                    valid_out.append(RawPoint(angle_deg=ang, dist_mm=avg_d, intensity=med_i))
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
        if abs(angle_diff_signed(a.field_theta_deg, b.field_theta_deg)) > 7.0:
            return False
        if math.hypot(a.robot_x_mm - b.robot_x_mm, a.robot_y_mm - b.robot_y_mm) > 220.0:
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
#  DETEKTOR POLE S PROTAHOVÁNÍM KOLINEÁRNÍCH ZDÍ PŘES STÍNY SVÍČEK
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
    ) -> DetectionResult:
        t0 = time.perf_counter()
        if push_memory and raw_pts:
            self.accumulator.push(raw_pts)

        res = DetectionResult(
            raw_count=len(raw_pts),
            raw_pts=raw_pts,
            memory_scans=self.accumulator.scan_count,
        )
        for p in raw_pts:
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

        if len(stab_pts) < 8:
            res.calc_ms = (time.perf_counter() - t0) * 1000.0
            return res

        # 1. Extrakce VŠECH rovných úseků (i krátkých kousků zdi vykukujících mezi stíny svíček!)
        segments = self._extract_segments(stab_pts)
        res.segments = segments

        # 2. Dominantní orientace místnosti (váženo délkou^2 -> nejdelší 3m zeď spolehlivě vyhraje!)
        dom_angles = self._find_dominant_angles(segments)
        res.dominant_angles = dom_angles

        # 3. Sloučení a PROTAŽENÍ kolineárních úseků přes stíny svíček -> ExtendedWall[]
        ext_walls = self._build_extended_walls(stab_pts, segments, dom_angles)
        res.extended_walls = ext_walls

        wall_pt_mask = [False] * len(stab_pts)
        for ew in ext_walls:
            for idx in ew.indices:
                wall_pt_mask[idx] = True
                res.pt_class[idx] = 2

        # 4. Shluky zbylých bodů (svíčky vs. velké nepravidelné překážky)
        res.clusters = self._extract_clusters(stab_pts, wall_pt_mask)
        for cl in res.clusters:
            if cl.is_large_obstacle:
                for idx in cl.indices:
                    res.pt_class[idx] = 2

        # 5. Napasování pole na protažené zdi + časová stabilizace
        if locked_fit is not None and locked_fit.valid:
            res.fit = locked_fit
        else:
            if preset_mode == "AUTO_ROOM":
                cand = self._fit_auto_room(ext_walls, res.clusters, dom_angles)
                if not cand.valid:
                    cand = self._fit_fixed_rect(
                        stab_pts, ext_walls, res.clusters, dom_angles,
                        2000.0, 3000.0, edge_mode,
                    )
            elif preset_mode == "HOME_3x2":
                cand = self._fit_fixed_rect(
                    stab_pts, ext_walls, res.clusters, dom_angles,
                    2000.0, 3000.0, edge_mode,
                )
            else:
                cand = self._fit_fixed_rect(
                    stab_pts, ext_walls, res.clusters, dom_angles,
                    2400.0, 3500.0, edge_mode,
                )
            res.fit = self.stabilizer.update(cand)

        # 6. Maska bodů a objektů uvnitř pole
        if res.fit.valid:
            self._apply_field_mask(res)

        res.calc_ms = (time.perf_counter() - t0) * 1000.0
        return res

    # ---- Krok 1: Přísnější Split-and-Merge (neslepuje dvě oddělené svíčky přes velkou mezeru!) ----
    def _extract_segments(self, pts: List[RawPoint]) -> List[LineSegment]:
        n = len(pts)
        chains: List[List[int]] = []
        cur = [0]
        for i in range(1, n):
            p0, p1 = pts[i - 1], pts[i]
            da = p1.angle_deg - p0.angle_deg
            d = math.hypot(p1.x - p0.x, p1.y - p0.y)
            # Přísnější mezera: dvě svíčky 18 cm od sebe už neslepí do falešné 1m zdi!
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
                # Zachováme i kratší rovné útržky zdi (>= 120 mm) pro následné protažení přes stíny!
                if seg is not None and seg.length_mm >= 120.0 and seg.rmse_mm <= 40.0:
                    segments.append(seg)

        for ch in chains:
            split_chain(ch)
        return segments

    # ---- Krok 2: Dominantní orientace místnosti vážená délkou^2 ----
    def _find_dominant_angles(self, segments: List[LineSegment]) -> List[float]:
        # Kvalitní segmenty pro odhad orientace (>= 220 mm; dlouhé zdi dominují díky L^2)
        cands = [s for s in segments if s.length_mm >= 220.0]
        if not cands:
            return []

        bins = [0.0] * 45
        for s in cands:
            a90 = s.angle_deg % 90.0
            b = int(round(a90 / 2.0)) % 45
            # Váha délka^2: zeď 1.86 m má ~38× větší váhu než 30 cm stěna svíčky!
            w = (s.length_mm / 1000.0) ** 2
            bins[b] += w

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

    # ---- Krok 3: Sloučení a PROTAŽENÍ kolineárních úseků přes stíny svíček ----
    def _build_extended_walls(
        self,
        pts: List[RawPoint],
        segments: List[LineSegment],
        dom_angles: List[float],
    ) -> List[ExtendedWall]:
        m = len(segments)
        if m == 0:
            return []

        # Union-Find nad všemi kolineárními segmenty (i krátkými 12-45 cm kousky rozbitými svíčkou!)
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
                ang_tol = 9.0
                # Ještě vstřícnější spojování pro segmenty zarovnané s hlavní osou místnosti (±10°)
                aligned_room = (
                    main_dom is not None
                    and angle_diff_90(si.angle_deg, main_dom) <= 10.0
                    and angle_diff_90(sj.angle_deg, main_dom) <= 10.0
                )
                if angle_diff_180(si.angle_deg, sj.angle_deg) > ang_tol:
                    continue

                # Kolmá odchylka obou středů i konců k nosné přímce delšího segmentu
                longer, shorter = (si, sj) if si.length_mm >= sj.length_mm else (sj, si)
                d_end1 = point_to_line_dist(shorter.x1, shorter.y1, longer.x1, longer.y1, longer.x2, longer.y2)
                d_end2 = point_to_line_dist(shorter.x2, shorter.y2, longer.x1, longer.y1, longer.x2, longer.y2)
                perp_tol = 105.0 if aligned_room else 80.0
                if max(d_end1, d_end2) > perp_tol:
                    continue

                # Mezera mezi kousky (při stínu od svíčky může být i 1.8 - 2.2 m!)
                gap = min(
                    math.hypot(si.x1 - sj.x1, si.y1 - sj.y1),
                    math.hypot(si.x1 - sj.x2, si.y1 - sj.y2),
                    math.hypot(si.x2 - sj.x1, si.y2 - sj.y1),
                    math.hypot(si.x2 - sj.x2, si.y2 - sj.y2),
                )
                max_gap = 2400.0 if aligned_room else 1500.0
                if gap <= max_gap:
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

            # Kdy je protažená přímka skutečnou vnější zdí místnosti / lavičkou?
            # 1) Sama o sobě souvislá zeď >= 50 cm
            # 2) Nebo >= 2 kolineární kousky (rozdělené stínem svíčky!), které po protažení dávají dlouhou zeď:
            #    - zarovnané s místností: stačí visible >= 380 mm a span >= 850 mm (např. pravá zeď na screenshotu!)
            #    - ostatní směry: visible >= 520 mm a span >= 950 mm
            is_single_wall = (ew.piece_count == 1 and ew.visible_len_mm >= self.room_wall_min_len_mm)
            is_extended_aligned = (
                aligned_room and ew.piece_count >= 2
                and ew.visible_len_mm >= 360.0 and ew.span_len_mm >= 850.0
            )
            is_extended_other = (
                ew.piece_count >= 2 and ew.visible_len_mm >= 520.0 and ew.span_len_mm >= 950.0
            )

            if is_single_wall or is_extended_aligned or is_extended_other:
                # Ještě ověříme, že nejde o dvě svíčky uvnitř místnosti (zkontrolujeme, zda za touto čárou
                # ještě neleží výrazně delší rovnoběžná vnější zeď o kus dál — to vyřešíme i při fitu,
                # ale pro 2 krátké kusy < 45 cm v jednom sloupci si pohlídáme průměrnou kolmou přesnost!)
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

        # Filtr: pokud uvnitř pole omylem vznikla krátká zeď (např. < 1.1 m), za kterou o 20–90 cm dál
        # ve stejném směru leží výrazně delší vnější zeď (např. dvě svíčky před skutečnou zdí),
        # necháme ji jen pokud je opravdu velká. Hlavní výběr vnější obálky dělá fit.
        ext_walls.sort(key=lambda w: w.span_len_mm, reverse=True)
        return ext_walls

    # ---- Krok 4: Shluky zbylých bodů ----
    def _extract_clusters(self, pts: List[RawPoint], wall_mask: List[bool]) -> List[PointCluster]:
        free_idxs = [i for i in range(len(pts)) if not wall_mask[i]]
        if not free_idxs:
            return []
        visited = [False] * len(free_idxs)
        clusters: List[PointCluster] = []
        r2 = self.cluster_merge_mm * self.cluster_merge_mm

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
            min_x, max_x = min(xs), max(xs)
            min_y, max_y = min(ys), max(ys)
            span = math.hypot(max_x - min_x, max_y - min_y)
            clusters.append(PointCluster(
                cx=sum(xs) / len(comp),
                cy=sum(ys) / len(comp),
                min_x=min_x, max_x=max_x,
                min_y=min_y, max_y=max_y,
                span_mm=span,
                point_count=len(comp),
                is_large_obstacle=(span > self.large_obs_span_mm),
                indices=comp,
            ))
        return clusters

    # ---- Krok 5A: AUTO MÍSTNOST — obdélník přímo ze 4 protažených zdí ----
    def _fit_auto_room(
        self,
        ext_walls: List[ExtendedWall],
        clusters: List[PointCluster],
        dom_angles: List[float],
    ) -> FieldFit:
        if len(ext_walls) < 2 or not dom_angles:
            return FieldFit(valid=False)

        best = FieldFit(valid=False)
        compact = [cl for cl in clusters if not cl.is_large_obstacle]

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
                # Váha protažené zdi kombinuje skutečnou délku i celkové rozpětí přes stíny
                weight = w.visible_len_mm + 0.40 * w.span_len_mm
                if dx < dy * 0.22:
                    xm = 0.5 * (x1 + x2)
                    if max(y1, y2) > -350.0 and min(y1, y2) < 4000.0:
                        if xm < -150.0:
                            left_cands.append((xm, weight))
                        elif xm > 150.0:
                            right_cands.append((xm, weight))
                elif dy < dx * 0.22:
                    ym = 0.5 * (y1 + y2)
                    if -600.0 <= ym <= 120.0:
                        bot_cands.append((ym, weight))
                    elif 950.0 <= ym <= 4300.0:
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
                    # Mírně penalizuj zeď daleko v chodbě za dveřmi, ale silná protažená zeď vždy vyhraje
                    sc = w_sum - 0.12 * abs(avg_p)
                    if sc > best_sc:
                        best_sc = sc
                        best_val = avg_p
                        best_w = w_sum
                return best_val, best_w

            y_bot, wb = pick_wall_coord(bot_cands) if bot_cands else (-150.0, 0.0)
            y_top, wt = pick_wall_coord(top_cands) if top_cands else (y_bot + 2400.0, 0.0)
            x_left, wl = pick_wall_coord(left_cands) if left_cands else (-1500.0, 0.0)
            x_right, wr = pick_wall_coord(right_cands) if right_cands else (x_left + 3000.0, 0.0)

            pad = 35.0
            x_min, x_max = x_left + pad, x_right - pad
            y_min, y_max = y_bot + pad, y_top - pad
            w_mm, h_mm = x_max - x_min, y_max - y_min
            if w_mm < 1100.0 or h_mm < 1100.0:
                continue
            if max(w_mm, h_mm) > 4200.0 or min(w_mm, h_mm) > 3000.0:
                continue

            rx, sy = -x_min, -y_min
            if not (40.0 <= rx <= w_mm - 40.0 and 40.0 <= sy <= min(650.0, h_mm - 40.0)):
                continue

            in_objs = 0
            for cl in compact:
                fx = rx + cl.cx * ux_x + cl.cy * ux_y
                fy = sy + cl.cx * uy_x + cl.cy * uy_y
                if 50.0 <= fx <= w_mm - 50.0 and 50.0 <= fy <= h_mm - 50.0:
                    in_objs += 1

            wall_support = wb + wt + wl + wr
            score = wall_support + sides_found * 700.0 + min(in_objs, 4) * 320.0 - abs(theta_deg) * 6.0

            if score > best.score:
                best = FieldFit(
                    valid=True,
                    field_w_mm=w_mm,
                    field_h_mm=h_mm,
                    long_wall_start=(w_mm >= h_mm),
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

    # ---- Krok 5B: Pevný obdélník W×H (3.0×2.0 / 3.5×2.4) zarovnaný s protaženými zdmi ----
    def _fit_fixed_rect(
        self,
        pts: List[RawPoint],
        ext_walls: List[ExtendedWall],
        clusters: List[PointCluster],
        dom_angles: List[float],
        field_w_mm: float,
        field_h_mm: float,
        edge_mode: str,
    ) -> FieldFit:
        # Vzorkujeme skutečné viditelné úseky protažených zdí + velké nepravidelné překážky
        obs_pts: List[Tuple[float, float]] = []
        for ew in ext_walls:
            for p in ew.pieces:
                steps = max(2, int(p.length_mm / 140.0))
                for k in range(steps + 1):
                    t = k / steps
                    obs_pts.append((p.x1 + t * (p.x2 - p.x1), p.y1 + t * (p.y2 - p.y1)))
        for cl in clusters:
            if cl.is_large_obstacle:
                step = max(1, len(cl.indices) // 12)
                for i in cl.indices[::step]:
                    obs_pts.append((pts[i].x, pts[i].y))

        compact = [cl for cl in clusters if not cl.is_large_obstacle]

        # Pokud máme silné protažené zdi místnosti (> 1.5 m celkem), prioritně držíme jejich přesnou orientaci!
        total_wall_len = sum(ew.visible_len_mm for ew in ext_walls)
        theta_set: List[float] = []
        for da in dom_angles:
            base = (90.0 - da) % 90.0
            for k in (-1, 0, 1):
                cand = angle_diff_signed(base + k * 90.0, 0.0)
                if -50.0 <= cand <= 50.0:
                    for jitter in (0.0, -1.5, 1.5):
                        c2 = cand + jitter
                        if -52.0 <= c2 <= 52.0 and all(abs(c2 - t) > 0.8 for t in theta_set):
                            theta_set.append(c2)

        # Fallback grid jen když nemáme jasnou dominantní zeď (třeba volný prostor)
        if total_wall_len < 1400.0:
            for deg in range(-44, 45, 4):
                if all(abs(deg - t) > 2.5 for t in theta_set):
                    theta_set.append(float(deg))

        edges_to_try = []
        if edge_mode in ("AUTO", "SHORT"):
            edges_to_try.append((False, field_w_mm, field_h_mm))
        if edge_mode in ("AUTO", "LONG"):
            edges_to_try.append((True, field_h_mm, field_w_mm))

        best = FieldFit(field_w_mm=field_w_mm, field_h_mm=field_h_mm)
        sy_base = (140.0, 210.0) if ext_walls else (150.0,)

        def _dedup(vals, tol=30.0):
            out = []
            for v in sorted(vals):
                if not out or abs(v - out[-1]) > tol:
                    out.append(v)
            return out

        for long_start, eff_w, eff_h in edges_to_try:
            for theta_deg in theta_set:
                rad = math.radians(theta_deg)
                ux_x, ux_y = math.cos(rad), -math.sin(rad)
                uy_x, uy_y = math.sin(rad), math.cos(rad)

                obs_rot = [(ox * ux_x + oy * ux_y, ox * uy_x + oy * uy_y) for ox, oy in obs_pts]
                comp_rot = [(c.cx * ux_x + c.cy * ux_y, c.cx * uy_x + c.cy * uy_y, c) for c in compact]

                # Protažené zdi otočené do souřadnic pole
                walls_rot = []
                for ew in ext_walls:
                    x1 = ew.x1 * ux_x + ew.y1 * ux_y
                    y1 = ew.x1 * uy_x + ew.y1 * uy_y
                    x2 = ew.x2 * ux_x + ew.y2 * ux_y
                    y2 = ew.x2 * uy_x + ew.y2 * uy_y
                    dx, dy = abs(x2 - x1), abs(y2 - y1)
                    walls_rot.append((
                        x1, y1, x2, y2, ew.visible_len_mm, ew.span_len_mm,
                        dy < dx * 0.20, dx < dy * 0.20,
                    ))

                rx_list = [140.0 + k * 140.0 for k in range(int((eff_w - 280.0) / 140.0) + 1)]
                rx_list.append(eff_w - 140.0)
                for x1, y1, x2, y2, _, _, _, is_vert in walls_rot:
                    if not is_vert:
                        continue
                    wx_mid = 0.5 * (x1 + x2)
                    for snap_rx in (-wx_mid - 35.0, eff_w - wx_mid + 35.0):
                        if 80.0 <= snap_rx <= eff_w - 80.0:
                            rx_list.append(snap_rx)

                sy_list = list(sy_base)
                for x1, y1, x2, y2, _, _, is_horiz, _ in walls_rot:
                    if is_horiz:
                        wy_mid = 0.5 * (y1 + y2)
                        if -450.0 <= wy_mid <= -70.0:
                            sy_list.append(min(360.0, max(90.0, -wy_mid - 30.0)))

                rx_list = _dedup(rx_list, 35.0)
                sy_list = _dedup(sy_list, 25.0)

                for sy in sy_list:
                    for rx in rx_list:
                        intrusions = 0
                        for ox, oy in obs_rot:
                            fx, fy = rx + ox, sy + oy
                            if 75.0 < fx < eff_w - 75.0 and 75.0 < fy < eff_h - 75.0:
                                intrusions += 1

                        occluded = 0
                        if walls_rot:
                            for cfx, cfy in (
                                (140.0, 140.0), (eff_w - 140.0, 140.0),
                                (140.0, eff_h - 140.0), (eff_w - 140.0, eff_h - 140.0),
                                (0.5 * eff_w, eff_h - 140.0),
                            ):
                                tx, ty = cfx - rx, cfy - sy
                                for x1, y1, x2, y2, _, _, _, _ in walls_rot:
                                    if seg_intersect(0.0, 0.0, tx, ty, x1, y1, x2, y2):
                                        occluded += 1
                                        break

                        # Přilnutí k protaženým zdem (širší dosah 550 mm pro případ pokoje o kus většího než 3×2 m!)
                        side_best = [0.0, 0.0, 0.0, 0.0]
                        for x1, y1, x2, y2, vlen, slen, is_horiz, is_vert in walls_rot:
                            fx1, fy1 = rx + x1, sy + y1
                            fx2, fy2 = rx + x2, sy + y2
                            eff_wgt = min(2400.0, vlen + 0.35 * slen)
                            if is_vert:
                                ov = min(eff_h + 200.0, max(fy1, fy2)) - max(-200.0, min(fy1, fy2))
                                if ov > 350.0:
                                    fxm = 0.5 * (fx1 + fx2)
                                    if -550.0 <= fxm <= 75.0:
                                        prox = 1.0 - abs(fxm + 30.0) / 620.0
                                        side_best[0] = max(side_best[0], eff_wgt * 0.50 * max(0.15, prox))
                                    if eff_w - 75.0 <= fxm <= eff_w + 550.0:
                                        prox = 1.0 - abs(fxm - (eff_w + 30.0)) / 620.0
                                        side_best[1] = max(side_best[1], eff_wgt * 0.50 * max(0.15, prox))
                            if is_horiz:
                                ov = min(eff_w + 200.0, max(fx1, fx2)) - max(-200.0, min(fx1, fx2))
                                if ov > 350.0:
                                    fym = 0.5 * (fy1 + fy2)
                                    if -450.0 <= fym <= 75.0:
                                        prox = 1.0 - abs(fym + 30.0) / 520.0
                                        side_best[2] = max(side_best[2], eff_wgt * 0.55 * max(0.15, prox))
                                    if eff_h - 75.0 <= fym <= eff_h + 650.0:
                                        prox = 1.0 - abs(fym - (eff_h + 30.0)) / 720.0
                                        side_best[3] = max(side_best[3], eff_wgt * 0.50 * max(0.15, prox))
                        align_bonus = sum(side_best)

                        in_objs: List[Tuple[float, float]] = []
                        edge_cut_pen = 0.0
                        for cxr, cyr, _ in comp_rot:
                            fx, fy = rx + cxr, sy + cyr
                            if 70.0 <= fx <= eff_w - 70.0 and 70.0 <= fy <= eff_h - 70.0:
                                in_objs.append((fx, fy))
                            elif -80.0 <= fx <= eff_w + 80.0 and -80.0 <= fy <= eff_h + 80.0:
                                edge_cut_pen += 110.0

                        well_sep = 0
                        crowded = 0
                        for i, (ax, ay) in enumerate(in_objs):
                            min_d = 9999.0
                            for j, (bx, by) in enumerate(in_objs):
                                if i != j:
                                    d = math.hypot(ax - bx, ay - by)
                                    if d < min_d:
                                        min_d = d
                            if min_d >= 420.0:
                                well_sep += 1
                            else:
                                crowded += 1

                        obj_bonus = min(well_sep, 4) * 340.0
                        if len(in_objs) > 4:
                            obj_bonus -= (len(in_objs) - 4) * 280.0
                        obj_bonus -= crowded * 160.0

                        # Silný bonus za přesné zarovnání s hlavní dominantní zdí místnosti
                        dom_bonus = 350.0 if (
                            dom_angles and angle_diff_90((90.0 - dom_angles[0]) % 90.0, theta_deg) < 1.2
                        ) else 0.0

                        score = (
                            -intrusions * 240.0
                            - occluded * 1800.0
                            + align_bonus
                            + obj_bonus
                            - edge_cut_pen
                            + dom_bonus
                            - abs(theta_deg) * 4.0
                            - abs(sy - 150.0) * 0.4
                        )

                        if score > best.score:
                            best = FieldFit(
                                valid=True,
                                field_w_mm=eff_w,
                                field_h_mm=eff_h,
                                long_wall_start=long_start,
                                robot_x_mm=rx,
                                robot_y_mm=sy,
                                field_theta_deg=theta_deg,
                                score=score,
                                wall_intrusions=intrusions,
                                occluded_checks=occluded,
                                wall_align_score=align_bonus,
                                inside_objects=len(in_objs),
                            )

        if best.valid:
            best.corners_robot = compute_corners_robot(best)
        return best

    @staticmethod
    def _apply_field_mask(res: DetectionResult):
        fit = res.fit
        rad = math.radians(fit.field_theta_deg)
        ux_x, ux_y = math.cos(rad), -math.sin(rad)
        uy_x, uy_y = math.sin(rad), math.cos(rad)
        margin = 55.0

        for i, p in enumerate(res.valid_pts):
            if res.pt_class[i] == 2:
                continue
            fx = fit.robot_x_mm + p.x * ux_x + p.y * ux_y
            fy = fit.robot_y_mm + p.x * uy_x + p.y * uy_y
            if margin <= fx <= fit.field_w_mm - margin and margin <= fy <= fit.field_h_mm - margin:
                res.pt_class[i] = 1
            else:
                res.pt_class[i] = 0

        res.inside_clusters = []
        for cl in res.clusters:
            if cl.is_large_obstacle:
                continue
            fx = fit.robot_x_mm + cl.cx * ux_x + cl.cy * ux_y
            fy = fit.robot_y_mm + cl.cx * uy_x + cl.cy * uy_y
            if margin <= fx <= fit.field_w_mm - margin and margin <= fy <= fit.field_h_mm - margin:
                res.inside_clusters.append(cl)


# =============================================================================
#  SYNTHETICKÁ DEMA (včetně věrné repliky uživatelova pokoje se stíny svíček!)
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
        # Věrná replika uživatelova pokoje (~3.45 × 2.35 m, θ = +17°),
        # kde svíčky vrhají stíny a rozbíjejí horní i pravou zeď na 3 krátké kousky!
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

        # Obvod pokoje 3450 × 2350 mm
        add_seg_f(0, 0, 3450, 0)         # spodní zeď za robotem
        add_seg_f(0, 0, 0, 2350)         # levá zeď
        add_seg_f(0, 2350, 3450, 2350)   # horní dlouhá zeď (stíny svíček ji rozbijí na ~1.8 + 1.0 + 0.5 m)
        add_seg_f(3450, 0, 3450, 2350)   # pravá zeď (stíny svíček ji rozbijí na 3 krátké kousky!)

        # 4 svíčky uvnitř (úmyslně tak, aby zakrývaly kusy pravé, levé i horní zdi!)
        add_circ_f(500, 650, 28)         # vlevo dole (1 stěna)
        add_seg_f(350, 500, 350, 800)
        add_circ_f(550, 1750, 28)        # vlevo nahoře (1 stěna)
        add_seg_f(400, 1600, 400, 1900)
        add_circ_f(1650, 1100, 28)       # uprostřed volná
        add_circ_f(2350, 650, 28)        # vpravo dole L-roh (vrhá stín na pravou stěnu!)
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
#  PYGAME VIZUALIZACE — 2 SAMOSTATNÉ PANELY + PROTAŽENÉ ZDI (ČÁRKOVANĚ)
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


def draw_dashed_line(surf, col, p1, p2, width=2, dash=8, gap=6):
    x1, y1 = p1
    x2, y2 = p2
    dist = math.hypot(x2 - x1, y2 - y1)
    if dist < 1.0:
        return
    dx, dy = (x2 - x1) / dist, (y2 - y1) / dist
    pos = 0.0
    while pos < dist:
        end = min(dist, pos + dash)
        a = (int(x1 + dx * pos), int(y1 + dy * pos))
        b = (int(x1 + dx * end), int(y1 + dy * end))
        import pygame
        pygame.draw.line(surf, col, a, b, width)
        pos += dash + gap


def run_gui(args):
    import pygame

    pygame.init()
    W, H = 1520, 860
    scr = pygame.display.set_mode((W, H), pygame.RESIZABLE)
    pygame.display.set_caption("Kybernoid 27 — Surový LiDAR + Stabilizovaná detekce pole (protažené zdi)")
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
        ("AUTO MÍSTNOST (ze zdí)", "AUTO_ROOM"),
        ("DOMA 3.0×2.0 m", "HOME_3x2"),
        ("SOUTĚŽ 3.5×2.4 m", "COMP_35x24"),
    ]
    preset_idx = 0
    if args.demo == "telocvicna":
        preset_idx = 2
    elif args.demo == "volno":
        preset_idx = 1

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
        bh = 31
        y0 = 52
        g = 6
        return [
            ("preset", pygame.Rect(10, y0, pw - 20, bh),
             f"POLE: {PRESETS[preset_idx][0]} [D]", True),
            ("edge", pygame.Rect(10, y0 + (bh + g), bw, bh),
             f"HRANA: {edge_modes[edge_idx]} [E]", False),
            ("lock", pygame.Rect(16 + bw, y0 + (bh + g), bw, bh),
             "ZAMČENO [L]" if locked_fit else "ZAMKNOUT [L]", locked_fit is not None),
            ("reset", pygame.Rect(10, y0 + 2 * (bh + g), bw, bh),
             "RESET PAMĚTI [R]", False),
            ("pause", pygame.Rect(16 + bw, y0 + 2 * (bh + g), bw, bh),
             "POZASTAVENO [SPC]" if paused else "PAUZA [SPC]", paused),
            ("zeros", pygame.Rect(10, y0 + 3 * (bh + g), bw, bh),
             "dist==0: ZAP [Z]" if show_zero_rays else "dist==0: VYP [Z]", show_zero_rays),
            ("save", pygame.Rect(16 + bw, y0 + 3 * (bh + g), bw, bh),
             "ULOŽIT SKEN [S]", False),
            ("wifi", pygame.Rect(10, y0 + 4 * (bh + g), bw, bh),
             "ŽIVĚ Wi-Fi [W]", source_mode == "WIFI"),
            ("load_last", pygame.Rect(16 + bw, y0 + 4 * (bh + g), bw, bh),
             "NAČÍST POSLED. [O]", False),
            ("d_room", pygame.Rect(10, y0 + 5 * (bh + g), bw, bh),
             "DEMO Pokoj [1]", source_mode == "DEMO: pokoj"),
            ("d_gym", pygame.Rect(16 + bw, y0 + 5 * (bh + g), bw, bh),
             "DEMO Tělocv. [2]", source_mode == "DEMO: telocvicna"),
            ("d_open", pygame.Rect(10, y0 + 6 * (bh + g), pw - 20, bh),
             "DEMO Volný prostor [3]", source_mode == "DEMO: volno"),
        ]

    def handle_action(act: str):
        nonlocal preset_idx, edge_idx, locked_fit, paused, show_zero_rays
        nonlocal source_mode, demo_kind, demo_scan, wifi, status_msg, last_eval_t
        if act == "preset":
            preset_idx = (preset_idx + 1) % len(PRESETS)
            locked_fit = None
            detector.stabilizer.reset()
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
                status_msg = "Není co uložit (prázdný sken)."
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
            status_msg = "Demo: Pokoj 3.45×2.35 m se stíny od svíček."
            last_eval_t = 0.0
        elif act == "d_gym":
            demo_kind = "telocvicna"
            source_mode = "DEMO: telocvicna"
            preset_idx = 2
            locked_fit = None
            detector.reset_memory()
            status_msg = "Demo: Tělocvična 3.5×2.4 m (lavička + diváci)."
            last_eval_t = 0.0
        elif act == "d_open":
            demo_kind = "volno"
            source_mode = "DEMO: volno"
            preset_idx = 1
            locked_fit = None
            detector.reset_memory()
            status_msg = "Demo: Volný prostor bez zdí."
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
        panel_w = 315
        btns = get_buttons(panel_w)

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.MOUSEWHEEL:
                if ev.y > 0:
                    view_range_mm = max(1800.0, view_range_mm * 0.85)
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
            )
            last_eval_t = now

        # ---- VYKRESLENÍ ----
        scr.fill(BG)
        pygame.draw.rect(scr, PANEL, (0, 0, panel_w, H))
        pygame.draw.line(scr, BORDER, (panel_w, 0), (panel_w, H), 2)

        scr.blit(f_title.render("DETEKCE POLE (D200)", True, TXT), (10, 10))
        if source_mode == "WIFI":
            st_col = GREEN if online else RED
            st_lbl = f"Wi-Fi ONLINE ({fps_lidar:.1f} Hz)" if online else "Wi-Fi OFFLINE (čekám na ESP32)"
        else:
            st_col = CYAN
            st_lbl = source_mode
        scr.blit(f_sm.render(st_lbl, True, st_col), (10, 32))

        for act, rect, label, active in btns:
            col = BTN_WARN if (act == "lock" and active) else (BTN_ON if active else BTN)
            pygame.draw.rect(scr, col, rect, border_radius=5)
            pygame.draw.rect(scr, BORDER, rect, 1, border_radius=5)
            surf = f_btn.render(label, True, TXT)
            scr.blit(surf, (rect.centerx - surf.get_width() // 2, rect.centery - surf.get_height() // 2))

        y = 320
        fit = cached_res.fit
        conf_pct = int(round(fit.confidence * 100)) if fit.valid else 0
        stab_txt = "USTÁLENO" if (fit.valid and fit.confidence >= 0.75) else ("USTALUJI..." if fit.valid else "-")
        stab_col = GREEN if conf_pct >= 75 else (YELLOW if conf_pct >= 35 else RED)

        lines = [
            ("--- SUROVÁ DATA D200 ---", CYAN),
            (f"Bodů (sken):  {cached_res.raw_count} (platných {cached_res.valid_count})", TXT),
            (f"dist == 0:    {cached_res.zero_count} ({100*cached_res.zero_count/max(1,cached_res.raw_count):.0f} %)", YELLOW),
            (f"Max dosah:    {cached_res.max_dist_mm/1000.0:.2f} m | zoom ±{view_range_mm/1000:.1f}m", TXT),
            (f"Paměť:        {cached_res.memory_scans}/10 skenů ({cached_res.filtered_count} b.)", GREEN),
            (f"Výpočet:      {cached_res.calc_ms:.1f} ms", DIM),
            ("", TXT),
            ("--- DETEKOVANÉ POLE ---", GREEN),
            (f"Jistota:      {conf_pct}% ({stab_txt})", stab_col),
            (f"Protaž. zdi:  {len(cached_res.extended_walls)} | osa {', '.join(f'{a:.1f}°' for a in cached_res.dominant_angles) or '-'}", PINK),
            (f"Objekty uvn.: {len(cached_res.inside_clusters)} (shluků {len(cached_res.clusters)})", ORANGE),
        ]
        if fit.valid:
            hrana = "DELŠÍ" if fit.long_wall_start else "KRATŠÍ"
            lines.extend([
                (f"Rozměr:       {fit.field_w_mm/1000:.2f} × {fit.field_h_mm/1000:.2f} m ({hrana})", GREEN),
                (f"Robot v poli: x={fit.robot_x_mm:.0f}  y={fit.robot_y_mm:.0f} mm", TXT),
                (f"Úhel θ:       {fit.field_theta_deg:+.1f}°", TXT),
                (f"Průniky:      zdi={fit.wall_intrusions}  stín={fit.occluded_checks}",
                 GREEN if (fit.wall_intrusions == 0 and fit.occluded_checks == 0) else RED),
            ])
        lines.extend([
            ("", TXT),
            ("--- BARVY (VPRAVO) ---", DIM),
            ("Zelený rám   = stabilní pole", GREEN),
            ("Červená plná = viditelná zeď", RED),
            ("Růžová čárk. = protažená přes stín", PINK),
            ("Oranžová/box = objekty UVNITŘ pole", ORANGE),
        ])
        for text, col in lines:
            if text:
                scr.blit(f_txt.render(text, True, col), (10, y))
            y += 18

        pygame.draw.rect(scr, (18, 24, 32), (8, H - 34, panel_w - 16, 26), border_radius=4)
        scr.blit(f_sm.render(status_msg[:42], True, CYAN), (14, H - 27))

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
            sx = int(cx1 + p.x * sc1)
            sy = int(cy1 - p.y * sc1)
            pygame.draw.circle(scr, intensity_color(p.intensity), (sx, sy), 2)
        pygame.draw.circle(scr, (45, 145, 245), (cx1, cy1), 8)
        pygame.draw.line(scr, YELLOW, (cx1, cy1), (cx1, cy1 - 18), 2)
        scr.set_clip(None)

        # PANEL 2: STABILIZOVANÉ HŘIŠTĚ + PROTAŽENÉ ZDI
        cx2, cy2, sc2 = draw_radar_grid(
            r_right,
            f"2. STABILIZOVANÉ POLE ({cached_res.memory_scans}/10 skenů | jistota {conf_pct}% | {stab_txt})",
            GREEN if conf_pct >= 75 else YELLOW,
        )
        scr.set_clip(r_right.inflate(-4, -28).move(0, 12))

        def r2s2(rx_mm: float, ry_mm: float) -> Tuple[int, int]:
            return int(cx2 + rx_mm * sc2), int(cy2 - ry_mm * sc2)

        if fit.valid and len(fit.corners_robot) == 4:
            poly = [r2s2(x, y) for x, y in fit.corners_robot]
            surf = pygame.Surface((r_right.width, r_right.height), pygame.SRCALPHA)
            rel_poly = [(px - r_right.left, py - r_right.top) for px, py in poly]
            pygame.draw.polygon(surf, (40, 195, 105, 34), rel_poly)
            scr.blit(surf, (r_right.left, r_right.top))
            pygame.draw.polygon(scr, GREEN, poly, 3)
            pygame.draw.line(scr, CYAN, poly[0], poly[1], 5)

        for p, cls in zip(cached_res.valid_pts, cached_res.pt_class):
            sx, sy = r2s2(p.x, p.y)
            if cls == 1:
                pygame.draw.circle(scr, ORANGE, (sx, sy), 3)
            elif cls == 2:
                pygame.draw.circle(scr, PURPLE, (sx, sy), 3)
            else:
                pygame.draw.circle(scr, (78, 92, 106), (sx, sy), 2)

        # Protažené zdi: čárkovaně celá přímka přes stíny + plně viditelné kusy
        for ew in cached_res.extended_walls:
            ep1, ep2 = r2s2(ew.x1, ew.y1), r2s2(ew.x2, ew.y2)
            if ew.piece_count >= 2:
                draw_dashed_line(scr, PINK, ep1, ep2, width=2, dash=8, gap=6)
            for piece in ew.pieces:
                p1, p2 = r2s2(piece.x1, piece.y1), r2s2(piece.x2, piece.y2)
                pygame.draw.line(scr, RED, p1, p2, 3)
            mx, my = (ep1[0] + ep2[0]) // 2, (ep1[1] + ep2[1]) // 2
            lbl = (f"EXT {ew.span_len_mm/1000:.2f}m ({ew.piece_count}ks)"
                   if ew.piece_count >= 2 else f"{ew.visible_len_mm/1000:.2f}m")
            scr.blit(f_sm.render(lbl, True, PINK if ew.piece_count >= 2 else (255, 165, 175)), (mx + 4, my - 13))

        for idx, cl in enumerate(cached_res.inside_clusters, 1):
            p1 = r2s2(cl.min_x, cl.max_y)
            p2 = r2s2(cl.max_x, cl.min_y)
            rect = pygame.Rect(min(p1[0], p2[0]) - 5, min(p1[1], p2[1]) - 5,
                               abs(p2[0] - p1[0]) + 10, abs(p2[1] - p1[1]) + 10)
            pygame.draw.rect(scr, YELLOW, rect, 2)
            scr.blit(f_sm.render(f"#{idx} ({cl.span_mm:.0f}mm)", True, YELLOW), (rect.x, rect.y - 14))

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
    cases = [
        ("pokoj", "AUTO_ROOM", 17.0),
        ("pokoj", "HOME_3x2", 17.0),
        ("telocvicna", "COMP_35x24", -6.0),
        ("volno", "HOME_3x2", 0.0),
    ]
    for name, preset, expected_theta in cases:
        det = FieldDetector()
        thetas = []
        r = None
        for k in range(8):
            pts = generate_demo_scan(name, seed=200 + k)
            r = det.analyze(pts, preset_mode=preset, edge_mode="AUTO")
            if r.fit.valid:
                thetas.append(r.fit.field_theta_deg)
        f = r.fit
        jitter = max(thetas[-4:]) - min(thetas[-4:])
        ext_multi = sum(1 for w in r.extended_walls if w.piece_count >= 2)
        print(
            f"[{name:10s}|{preset:10s}] ext_walls={len(r.extended_walls)} (protažené={ext_multi}) "
            f"inside={len(r.inside_clusters)} fit={f.field_w_mm:.0f}x{f.field_h_mm:.0f} "
            f"robot=({f.robot_x_mm:.0f},{f.robot_y_mm:.0f}) theta={f.field_theta_deg:+.1f}° "
            f"(cílová {expected_theta:+.1f}°, jitter={jitter:.2f}°) conf={int(f.confidence*100)}% "
            f"intr={f.wall_intrusions} occl={f.occluded_checks} ({r.calc_ms:.1f}ms)"
        )
        assert f.valid, f"Fit selhal pro {name}/{preset}"
        assert abs(f.field_theta_deg - expected_theta) <= 2.0, f"Špatný úhel {f.field_theta_deg} vs {expected_theta}"
        assert f.confidence >= 0.8 and jitter <= 1.0
        assert f.wall_intrusions == 0 and f.occluded_checks == 0
        assert len(r.inside_clusters) == 4, f"Očekávány 4 svíčky uvnitř, nalezeno {len(r.inside_clusters)}"
    print("SELFTEST OK!")


def main():
    ap = argparse.ArgumentParser(description="Kybernoid 27 — Surový LiDAR + stabilizovaná detekce pole")
    ap.add_argument("--host", default=WIFI_DEFAULT_IP, help="IP adresa ESP32 AP (výchozí 192.168.4.1)")
    ap.add_argument("--demo", choices=["pokoj", "telocvicna", "volno"], help="Offline demo scéna")
    ap.add_argument("--load", help="Načte uložený sken z JSON souboru")
    ap.add_argument("--selftest", action="store_true", help="Bezhlavý test přes 8 zašuměných skenů")
    args = ap.parse_args()

    if args.selftest:
        run_selftest()
        return
    run_gui(args)


if __name__ == "__main__":
    main()
