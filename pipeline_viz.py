#!/usr/bin/env python3
"""
pipeline_viz.py — 6-panelový (2×3) krokový debug vizualizér celé detekce Kybernoid 27.
Nic nepřepisuje ani nerozbíjí v lidar_viz.py ani field_viz.py (čistě importuje moduly).

Zobrazuje celý průchod dat krok za krokem:
  1. SUROVÝ LIDAR (360°)      — všechna měření + intenzita + paprsky dist==0
  2. DETEKCE POLE             — protažené zdi, shluky bot/diváků, zelený rám pole
  3. OŘEZ + BOUNDING BOXY     — jen body uvnitř pole + žluté bounding boxy (#1..#4)
  4. STĚNY & SVÍČKY           — extrahované 30cm stěny, středy svíček, nájezdové šipky
  5. KOTVY & MAPA             — zlatá síť kotev mezi boxy, počty potvrzení (hits)
  6. POZICE ROBOTA (SVĚT)     — finální obdélník pole (w×h), robot, svíčky, trasa

Použití:
  python3 pipeline_viz.py                         # načte poslední sken ze scans/ (←/→ přepíná)
  python3 pipeline_viz.py --load scans/xxx.json   # konkrétní uložený sken
  python3 pipeline_viz.py --demo pokoj            # offline demo (pokoj|telocvicna|volno|divaci)
  python3 pipeline_viz.py --wifi [192.168.4.1]    # živě přes Wi-Fi UDP z ESP32
"""

import argparse
import glob
import math
import os
import time
from typing import Dict, List, Tuple

import pygame

import field_viz as fv


WIN_W, WIN_H = 1480, 920
HDR_H = 44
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
MAGENTA = (226, 86, 186)
PURPLE = (158, 108, 198)
WHITE = (246, 248, 250)
RED = (242, 92, 92)
ROBOT_C = (52, 148, 248)


class AnchorTracker:
    """Sledování kotev (středů potvrzených boxů), 2D lokalizace [L] a průběžné zpřesňování mapy."""

    def __init__(self):
        self.items: List[Dict] = []
        self.locked: bool = False
        self.locked_anchors: List[Tuple[float, float]] = []
        self.trail: List[Tuple[float, float]] = []
        self.last_k: int = 0
        self.last_err_mm: float = 0.0
        self.loc_ok: bool = False

    def reset(self):
        self.items.clear()
        self.locked = False
        self.locked_anchors.clear()
        self.trail.clear()
        self.last_k = 0
        self.last_err_mm = 0.0
        self.loc_ok = False

    def lock(self) -> bool:
        # Vyber max 4 nejpotvrzenější kotvy (odstraní případné slabé falešné K5/K6!)
        strong = sorted(self.items, key=lambda it: it["hits"], reverse=True)[:4]
        if len(strong) < 2:
            return False
        self.items = strong
        self.locked_anchors = [(it["fx"], it["fy"]) for it in self.items]
        self.locked = True
        self.trail.clear()
        return True

    def unlock(self):
        self.locked = False
        self.locked_anchors.clear()
        self.last_k = 0
        self.last_err_mm = 0.0
        self.loc_ok = False

    def update(self, targets: List[fv.DetectedTarget], fit: fv.FieldFit):
        if not fit.valid:
            return
        matched = set()
        for t in targets:
            bcx = 0.5 * (t.box_min_x + t.box_max_x)
            bcy = 0.5 * (t.box_min_y + t.box_max_y)
            bfx, bfy = fv.robot_to_field(fit, bcx, bcy)
            best_i = -1
            best_d = 320.0
            for i, it in enumerate(self.items):
                if i in matched:
                    continue
                d = math.hypot(it["fx"] - bfx, it["fy"] - bfy)
                if d < best_d:
                    best_d = d
                    best_i = i
            if best_i >= 0:
                it = self.items[best_i]
                matched.add(best_i)
                # Pravidlo "ZBLÍZKA VIDÍME LÍP": pamatujeme si nejbližší vzdálenost pohledu
                d_curr = math.hypot(t.candle_x, t.candle_y)
                best_d_view = it.get("best_view_mm", 9999.0)
                is_close = (d_curr <= 1450.0) or (d_curr <= best_d_view + 220.0)
                if d_curr < best_d_view:
                    it["best_view_mm"] = d_curr

                alpha = 0.25 if (self.locked and is_close) else (0.12 if self.locked else 0.22)
                if not self.locked:
                    it["fx"] = (1.0 - alpha) * it["fx"] + alpha * bfx
                    it["fy"] = (1.0 - alpha) * it["fy"] + alpha * bfy
                if (t.candle_seen and is_close) or not it["seen"]:
                    it["cx"] = (1.0 - alpha) * it["cx"] + alpha * t.field_x
                    it["cy"] = (1.0 - alpha) * it["cy"] + alpha * t.field_y
                it["hits"] += 1
                it["seen"] = it["seen"] or t.candle_seen

                # Přepočet nových stěn do světa + tvrdé pravidlo: žádná stěna NESMÍ protínat svíčku (< 68 mm)!
                cand_world_walls = [
                    (*fv.robot_to_field(fit, wx1, wy1), *fv.robot_to_field(fit, wx2, wy2))
                    for wx1, wy1, wx2, wy2 in t.walls
                ]
                walls_clear = all(
                    fv.point_to_seg_dist(it["cx"], it["cy"], *ww) >= 68.0
                    for ww in cand_world_walls
                )
                old_walls = it.get("world_walls", [])
                old_bad = any(
                    fv.point_to_seg_dist(it["cx"], it["cy"], *ww) < 68.0
                    for ww in old_walls
                )

                cur_w = min(3, len(t.walls))
                # Počet čistých potvrzení L-rohu (>= 2 stěny bez kolize se svíčkou)
                if walls_clear and cur_w >= 2:
                    it["l_confirm_hits"] = it.get("l_confirm_hits", 0) + (2 if is_close else 1)

                # Exponenciální hlasování o počtu stěn (zblízka <= 1.15 m výrazně přebijí starý pohled z dálky!)
                is_very_close = d_curr <= 1150.0
                votes = it.setdefault("wall_votes", {0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0})
                if is_close or not it.get("confirmed_l", False):
                    decay = 0.72 if is_very_close else 0.90
                    for k_v in votes:
                        votes[k_v] *= decay
                    w_gain = (2.8 if is_very_close else (1.6 if is_close else 0.75)) * (1.2 if t.candle_seen else 0.85)
                    votes[cur_w] = votes.get(cur_w, 0.0) + w_gain
                best_w = max(votes, key=lambda k_v: votes[k_v])

                # Jakmile byl L-roh alespoň 3× čistě potvrzen (zblízka nebo bez kolize),
                # z dálky už ho NIKDY neshodíme zpět na 1 stěnu!
                if it.get("l_confirm_hits", 0) >= 3 and cur_w >= 2 and walls_clear:
                    it["confirmed_l"] = True

                # Povol přepsání stěn:
                #  - vždy při upgradu na potvrzený L-roh (walls_clear)
                #  - nebo při stejném počtu stěn zblízka (zpřesnění geometrie)
                #  - nikdy nedowngraduj potvrzený L-roh jen kvůli oddálení robota!
                allow_update = False
                if walls_clear:
                    if cur_w >= 2 and it.get("l_confirm_hits", 0) >= 3:
                        allow_update = True
                    elif it.get("confirmed_l", False):
                        allow_update = (cur_w >= it["walls"] and is_close)
                    elif cur_w == best_w or old_bad or not old_walls:
                        allow_update = True

                if allow_update:
                    it["type"] = min(fv.TARGET_UBOX, cur_w)
                    it["walls"] = cur_w
                    it["world_walls"] = cand_world_walls
                elif old_bad:
                    clean_old = [
                        ww for ww in old_walls
                        if fv.point_to_seg_dist(it["cx"], it["cy"], *ww) >= 68.0
                    ]
                    it["world_walls"] = clean_old
                    it["walls"] = len(clean_old)
                    it["type"] = min(fv.TARGET_UBOX, len(clean_old))
                    if len(clean_old) < 2:
                        it["confirmed_l"] = False
                        it["l_confirm_hits"] = 0

                # VŽDY přepočítej nájezdovou šipku přímo ze skutečné polohy svíčky a jejích světových stěn
                # (nikdy nemůže zůstat zamrzlá na opačné straně stěny mimo pole!)
                wws = it.get("world_walls", [])
                wcx, wcy = it["cx"], it["cy"]
                ax, ay = 0.0, -1.0
                if len(wws) == 1:
                    x1, y1, x2, y2 = wws[0]
                    dx, dy = x2 - x1, y2 - y1
                    ln = max(1.0, math.hypot(dx, dy))
                    nx, ny = -dy / ln, dx / ln
                    mx, my = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
                    if (wcx - mx) * nx + (wcy - my) * ny < 0.0:
                        nx, ny = -nx, -ny
                    ax, ay = nx, ny
                elif len(wws) >= 2:
                    inter = fv.line_intersection(*wws[0], *wws[1])
                    if inter is not None:
                        vx, vy = wcx - inter[0], wcy - inter[1]
                        ln = max(1.0, math.hypot(vx, vy))
                        ax, ay = vx / ln, vy / ln
                else:
                    vx, vy = fit.robot_x_mm - wcx, fit.robot_y_mm - wcy
                    ln = max(1.0, math.hypot(vx, vy))
                    ax, ay = vx / ln, vy / ln
                it["world_wp"] = (wcx + ax * fv.WAYPOINT_DIST_MM, wcy + ay * fv.WAYPOINT_DIST_MM)
                it["world_end"] = (wcx + ax * fv.APPROACH_END_MM, wcy + ay * fv.APPROACH_END_MM)
            elif (not self.locked and len(self.items) < 4) or (self.locked and len(self.items) < 4):
                world_walls = [
                    (*fv.robot_to_field(fit, wx1, wy1), *fv.robot_to_field(fit, wx2, wy2))
                    for wx1, wy1, wx2, wy2 in t.walls
                ]
                wfx, wfy = fv.robot_to_field(fit, t.wp_x, t.wp_y)
                efx, efy = fv.robot_to_field(fit, t.end_x, t.end_y)
                self.items.append({
                    "fx": bfx, "fy": bfy,
                    "cx": t.field_x, "cy": t.field_y,
                    "hits": 1,
                    "type": t.target_type,
                    "walls": len(t.walls),
                    "world_walls": world_walls,
                    "world_wp": (wfx, wfy),
                    "world_end": (efx, efy),
                    "seen": t.candle_seen,
                    "best_view_mm": math.hypot(t.candle_x, t.candle_y),
                    "l_confirm_hits": 1 if len(t.walls) >= 2 else 0,
                    "confirmed_l": False,
                })

    def estimate_pose_from_boxes(
        self,
        obs_boxes: List[Tuple[float, float]],
        field_w: float,
        field_h: float,
        prev_pose: Tuple[float, float, float],
        wall_pts: List[fv.RawPoint] = None,
    ) -> Tuple[bool, float, float, float, int, float]:
        """2D rigidní lokalizace podle zamčených kotev + kontrola, že obdélník neprotíná zdi!"""
        refs = self.locked_anchors
        if len(refs) < 2 or len(obs_boxes) < 2:
            self.loc_ok = False
            self.last_k = 0
            return False, prev_pose[0], prev_pose[1], prev_pose[2], 0, 999.0

        # Pro rychlou kontrolu průniku zdí podvzorkujeme body zdí (max ~50 bodů)
        w_chk = []
        if wall_pts:
            step = max(1, len(wall_pts) // 50)
            w_chk = [(p.x, p.y) for p in wall_pts[::step]]

        min_k_req = 3 if len(refs) >= 3 else 2
        best = None  # (score, k, err, rx, ry, hdg)
        n_r = len(refs)
        n_o = len(obs_boxes)
        for i in range(n_r):
            for j in range(i + 1, n_r):
                dwx = refs[j][0] - refs[i][0]
                dwy = refs[j][1] - refs[i][1]
                dw = math.hypot(dwx, dwy)
                if dw < 300.0:
                    continue
                ang_w = math.atan2(dwy, dwx)
                for a in range(n_o):
                    for b in range(n_o):
                        if a == b:
                            continue
                        dox = obs_boxes[b][0] - obs_boxes[a][0]
                        doy = obs_boxes[b][1] - obs_boxes[a][1]
                        do = math.hypot(dox, doy)
                        if abs(do - dw) > 125.0:
                            continue
                        theta = ang_w - math.atan2(doy, dox)
                        cs, sn = math.cos(theta), math.sin(theta)
                        rx = refs[i][0] - (obs_boxes[a][0] * cs - obs_boxes[a][1] * sn)
                        ry = refs[i][1] - (obs_boxes[a][0] * sn + obs_boxes[a][1] * cs)
                        if not (-160.0 <= rx <= field_w + 160.0 and -160.0 <= ry <= field_h + 160.0):
                            continue
                        # Zakaž kandidáty, jejichž obdélník pole řeže přes rovné zdi místnosti!
                        wall_intr = 0
                        if w_chk:
                            for wxp, wyp in w_chk:
                                fx = rx + wxp * cs - wyp * sn
                                fy = ry + wxp * sn + wyp * cs
                                if 190.0 <= fx <= field_w - 190.0 and 190.0 <= fy <= field_h - 190.0:
                                    wall_intr += 1
                            if wall_intr > 2:
                                continue

                        errs = []
                        used_r = set()
                        for ox, oy in obs_boxes:
                            wx = rx + ox * cs - oy * sn
                            wy = ry + ox * sn + oy * cs
                            bd, bi = 125.0, -1
                            for ri, (rfx, rfy) in enumerate(refs):
                                if ri in used_r:
                                    continue
                                d = math.hypot(wx - rfx, wy - rfy)
                                if d < bd:
                                    bd, bi = d, ri
                            if bi >= 0:
                                used_r.add(bi)
                                errs.append(bd)
                        k = len(errs)
                        if k < 2:
                            continue
                        err = sum(errs) / k
                        if err > 95.0:
                            continue

                        hdg = (-math.degrees(theta)) % 360.0
                        d_prev = math.hypot(rx - prev_pose[0], ry - prev_pose[1])
                        d_hdg = abs(fv.angle_diff_signed(hdg, prev_pose[2]))

                        # Pokud máme >=3 kotvy, k==2 povolíme JEN poblíž předchozí pozice (žádný skok o 127°!)
                        if k < min_k_req and (d_prev > 380.0 or d_hdg > 35.0):
                            continue

                        sc = k * 1200.0 - err * 4.0 - wall_intr * 350.0 - d_prev * 0.25 - d_hdg * 3.0
                        if best is None or sc > best[0]:
                            best = (sc, k, err, rx, ry, hdg)

        if best is None:
            self.loc_ok = False
            self.last_k = 0
            return False, prev_pose[0], prev_pose[1], prev_pose[2], 0, 999.0

        _, k, err, rx, ry, hdg = best
        self.loc_ok = True
        self.last_k = k
        self.last_err_mm = err
        return True, rx, ry, hdg, k, err


def extract_candidate_box_centers(
    pts: List[fv.RawPoint],
    fit: fv.FieldFit,
    use_mask: bool = True,
    margin_mm: float = 120.0,
    merge_mm: float = 245.0,
) -> List[Tuple[float, float]]:
    """Najde kompaktní shluky (kandidáty na bounding boxy/kotvy) v souřadnicích aktuálního robota."""
    if use_mask and fit.valid:
        cand_pts = [
            p for p in pts
            if margin_mm <= fv.robot_to_field(fit, p.x, p.y)[0] <= fit.field_w_mm - margin_mm
            and margin_mm <= fv.robot_to_field(fit, p.x, p.y)[1] <= fit.field_h_mm - margin_mm
        ]
    else:
        cand_pts = [p for p in pts if p.dist_mm >= 130.0 and p.dist_mm <= 4200.0]

    n = len(cand_pts)
    if n < 3:
        return []
    visited = [False] * n
    r2 = merge_mm * merge_mm
    centers: List[Tuple[float, float]] = []
    for i in range(n):
        if visited[i]:
            continue
        q = [i]
        visited[i] = True
        comp = []
        while q:
            u = q.pop()
            comp.append(cand_pts[u])
            ux, uy = cand_pts[u].x, cand_pts[u].y
            for v in range(n):
                if not visited[v]:
                    dx, dy = cand_pts[v].x - ux, cand_pts[v].y - uy
                    if dx * dx + dy * dy <= r2:
                        visited[v] = True
                        q.append(v)
        if len(comp) < 3:
            continue
        xs = [p.x for p in comp]
        ys = [p.y for p in comp]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if span <= 660.0:
            centers.append((sum(xs) / len(comp), sum(ys) / len(comp)))
    return centers


def analyze_live_locked(
    pts: List[fv.RawPoint],
    detector: fv.FieldDetector,
    anchors: AnchorTracker,
    locked_fit: fv.FieldFit,
    live_pose: Tuple[float, float, float],
) -> Tuple[fv.DetectionResult, Tuple[float, float, float]]:
    """V režimu [L]: pole + kotvy zůstávají zamčené, sleduje polohu robota a průběžně zpřesňuje mapu."""
    valid_pts = sorted(
        (p for p in pts if p.dist_mm >= 130.0 and p.intensity >= 15),
        key=lambda p: p.angle_deg,
    )
    # 0. Najdi dlouhé rovné zdi místnosti — ty NIKDY nesmí být uvnitř pole ani sloužit jako falešná kotva!
    segs = detector._extract_segments(valid_pts)
    dom = detector._find_dominant_angles(segs)
    ext_walls = detector._build_extended_walls(valid_pts, segs, dom)
    wall_mask = [False] * len(valid_pts)
    wall_pts: List[fv.RawPoint] = []
    for ew in ext_walls:
        for idx in ew.indices:
            if 0 <= idx < len(valid_pts):
                wall_mask[idx] = True
                wall_pts.append(valid_pts[idx])
    non_wall_pts = [valid_pts[i] for i in range(len(valid_pts)) if not wall_mask[i]]

    cur_fit = fv.FieldFit(
        valid=True,
        field_w_mm=locked_fit.field_w_mm,
        field_h_mm=locked_fit.field_h_mm,
        long_wall_start=locked_fit.long_wall_start,
        robot_x_mm=live_pose[0],
        robot_y_mm=live_pose[1],
        field_theta_deg=fv.angle_diff_signed(-live_pose[2], 0.0),
        confidence=1.0,
    )
    cur_fit.corners_robot = fv.compute_corners_robot(cur_fit)

    # 1. Hledej kotvy z NE-zděných kompaktních shluků + kontroluj, že obdélník neprotíná zdi místnosti!
    obs_boxes = extract_candidate_box_centers(non_wall_pts, cur_fit, use_mask=False, merge_mm=220.0)
    ok, rx, ry, hdg, k, err = anchors.estimate_pose_from_boxes(
        obs_boxes, locked_fit.field_w_mm, locked_fit.field_h_mm, live_pose, wall_pts=wall_pts
    )
    if not ok:
        # Záloha: když jsou svíčky moc blízko zdí a byly odfiltrované, zkus maskované body z předchozí polohy
        obs_boxes = extract_candidate_box_centers(valid_pts, cur_fit, use_mask=True, merge_mm=220.0)
        ok, rx, ry, hdg, k, err = anchors.estimate_pose_from_boxes(
            obs_boxes, locked_fit.field_w_mm, locked_fit.field_h_mm, live_pose, wall_pts=wall_pts
        )

    if ok:
        dpos = math.hypot(rx - live_pose[0], ry - live_pose[1])
        alpha = 0.55 if dpos > 120.0 else 0.35
        nx = live_pose[0] * (1.0 - alpha) + rx * alpha
        ny = live_pose[1] * (1.0 - alpha) + ry * alpha
        dhdg = fv.angle_diff_signed(hdg, live_pose[2])
        nhdg = (live_pose[2] + alpha * dhdg) % 360.0
        live_pose = (nx, ny, nhdg)
        cur_fit.robot_x_mm = nx
        cur_fit.robot_y_mm = ny
        cur_fit.field_theta_deg = fv.angle_diff_signed(-nhdg, 0.0)
        cur_fit.corners_robot = fv.compute_corners_robot(cur_fit)
        if not anchors.trail or math.hypot(anchors.trail[-1][0] - nx, anchors.trail[-1][1] - ny) > 25.0:
            anchors.trail.append((nx, ny))
            anchors.trail = anchors.trail[-150:]

    # 2. Ořež podle aktuální lokalizované polohy robota a spusť čistou detekci svíček + stěn
    res = fv.DetectionResult(
        raw_count=len(pts),
        valid_count=len(valid_pts),
        zero_count=sum(1 for p in pts if p.dist_mm <= 0.0),
        max_dist_mm=max((p.dist_mm for p in valid_pts), default=3500.0),
        raw_pts=pts,
        valid_pts=valid_pts,
        extended_walls=ext_walls,
        pt_class=[0] * len(valid_pts),
        memory_scans=detector.accumulator.scan_count,
        fit=cur_fit,
        env_label=f"POHYB [L] k={k} ({err:.0f}mm)" if ok else "POHYB [L] hledám kotvy...",
    )
    detector._apply_field_mask(res, margin_mm=140.0, ignore_walls=False)
    res.inside_clusters, res.targets = detector.candle_extractor.extract(
        res.valid_pts, res.pt_class, cur_fit,
        edge_min_mm=210.0, min_sep_mm=560.0, cluster_r_mm=245.0,
    )
    # Aktualizuj mapu jen při jistém zámku kotev (zabrání otravě mapy falešnými boxy!)
    if ok and (k >= 3 or (err < 45.0 and len(anchors.locked_anchors) == 2)):
        anchors.update(res.targets, cur_fit)
    return res, live_pose


def draw_panel_frame(scr, rect: pygame.Rect, title: str, title_col, f_hdr):
    pygame.draw.rect(scr, CARD_BG, rect, border_radius=8)
    pygame.draw.rect(scr, CARD_BORDER, rect, 1, border_radius=8)
    hdr = pygame.Rect(rect.left + 1, rect.top + 1, rect.width - 2, 24)
    pygame.draw.rect(scr, (23, 31, 41), hdr, border_top_left_radius=7, border_top_right_radius=7)
    scr.blit(f_hdr.render(title, True, title_col), (rect.left + 10, rect.top + 5))
    return pygame.Rect(rect.left + 6, rect.top + 28, rect.width - 12, rect.height - 34)


def draw_radar_rings(scr, inner: pygame.Rect, max_r: float, f_sm):
    cx, cy = inner.centerx, inner.centery + 18
    sc = min(inner.width - 16, inner.height - 16) / (2.0 * max_r)
    for m in range(1, int(max_r // 1000) + 2):
        rp = int(m * 1000.0 * sc)
        if 8 < rp < inner.width:
            pygame.draw.circle(scr, GRID_C, (cx, cy), rp, 1)
            scr.blit(f_sm.render(f"{m}m", True, (76, 94, 114)), (cx + 3, cy - rp + 1))
    pygame.draw.line(scr, GRID_C, (inner.left + 1, cy), (inner.right - 1, cy), 1)
    pygame.draw.line(scr, GRID_C, (cx, inner.top + 1), (cx, inner.bottom - 1), 1)
    return cx, cy, sc


def draw_robot_icon(scr, pt: Tuple[int, int], heading_rad: float = 0.0):
    pygame.draw.circle(scr, ROBOT_C, pt, 6)
    pygame.draw.circle(scr, WHITE, pt, 6, 1)
    tx = int(pt[0] + math.sin(heading_rad) * 14)
    ty = int(pt[1] - math.cos(heading_rad) * 14)
    pygame.draw.line(scr, YELLOW, pt, (tx, ty), 2)


def draw_panel_1_raw(scr, inner, res: fv.DetectionResult, max_r: float, f_sm):
    cx, cy, sc = draw_radar_rings(scr, inner, max_r, f_sm)
    r2s = lambda x, y: (int(cx + x * sc), int(cy - y * sc))
    scr.set_clip(inner)
    for p in res.raw_pts:
        if p.dist_mm <= 0.0:
            ar = math.radians(p.angle_deg)
            end = r2s(math.sin(ar) * max_r, math.cos(ar) * max_r)
            pygame.draw.line(scr, (26, 44, 60), (cx, cy), end, 1)
        else:
            col = fv.intensity_color(p.intensity)
            pygame.draw.circle(scr, col, r2s(p.x, p.y), 2)
    draw_robot_icon(scr, (cx, cy), 0.0)
    scr.set_clip(None)
    scr.blit(f_sm.render(f"Bodů: {res.raw_count} | platných: {res.valid_count} | dist==0: {res.zero_count}", True, DIM),
             (inner.left + 4, inner.bottom - 15))


def draw_panel_2_field(scr, inner, res: fv.DetectionResult, max_r: float, f_sm):
    cx, cy, sc = draw_radar_rings(scr, inner, max_r, f_sm)
    r2s = lambda x, y: (int(cx + x * sc), int(cy - y * sc))
    scr.set_clip(inner)
    for p in res.valid_pts:
        pygame.draw.circle(scr, (118, 130, 142), r2s(p.x, p.y), 2)
    for cl in res.clutter_clusters:
        x1, y1 = r2s(cl.min_x, cl.max_y)
        x2, y2 = r2s(cl.max_x, cl.min_y)
        rect = pygame.Rect(min(x1, x2), min(y1, y2), max(6, abs(x2 - x1)), max(6, abs(y2 - y1)))
        pygame.draw.rect(scr, PURPLE, rect, 1)
    for ew in res.extended_walls:
        pygame.draw.line(scr, MAGENTA, r2s(ew.x1, ew.y1), r2s(ew.x2, ew.y2), 2)
    f = res.fit
    if f.valid and f.corners_robot:
        pc = [r2s(x, y) for x, y in f.corners_robot]
        pygame.draw.polygon(scr, GREEN, pc, 2)
        pygame.draw.line(scr, CYAN, pc[0], pc[1], 3)
    draw_robot_icon(scr, (cx, cy), 0.0)
    scr.set_clip(None)
    if f.valid:
        info = f"{res.env_label} | {f.field_w_mm/1000:.2f}×{f.field_h_mm/1000:.2f}m | θ={f.field_theta_deg:+.1f}° | {int(f.confidence*100)}%"
    else:
        info = "Pole nenalezeno"
    scr.blit(f_sm.render(info, True, GREEN if f.valid else RED), (inner.left + 4, inner.bottom - 15))


def draw_panel_3_boxes(scr, inner, res: fv.DetectionResult, max_r: float, f_sm):
    cx, cy, sc = draw_radar_rings(scr, inner, max_r, f_sm)
    r2s = lambda x, y: (int(cx + x * sc), int(cy - y * sc))
    scr.set_clip(inner)
    f = res.fit
    if f.valid and f.corners_robot:
        pc = [r2s(x, y) for x, y in f.corners_robot]
        pygame.draw.polygon(scr, (42, 74, 56), pc, 1)
        pygame.draw.line(scr, (42, 110, 128), pc[0], pc[1], 2)
    for p, cls in zip(res.valid_pts, res.pt_class):
        if cls == 1:
            pygame.draw.circle(scr, YELLOW, r2s(p.x, p.y), 2)
        else:
            pygame.draw.circle(scr, (52, 62, 72), r2s(p.x, p.y), 1)
    for t in res.targets:
        p1 = r2s(t.box_min_x, t.box_max_y)
        p2 = r2s(t.box_max_x, t.box_min_y)
        brect = pygame.Rect(min(p1[0], p2[0]) - 3, min(p1[1], p2[1]) - 3,
                            max(10, abs(p2[0] - p1[0]) + 6), max(10, abs(p2[1] - p1[1]) + 6))
        pygame.draw.rect(scr, YELLOW, brect, 2)
        bw = t.box_max_x - t.box_min_x
        bh = t.box_max_y - t.box_min_y
        scr.blit(f_sm.render(f"BOX #{t.id} ({bw:.0f}×{bh:.0f})", True, YELLOW), (brect.x, brect.y - 14))
    draw_robot_icon(scr, (cx, cy), 0.0)
    scr.set_clip(None)
    in_pts = sum(1 for c in res.pt_class if c == 1)
    scr.blit(f_sm.render(f"Body uvnitř: {in_pts} | boxy (TOP 4): {len(res.targets)}", True, DIM),
             (inner.left + 4, inner.bottom - 15))


def draw_panel_4_candles(scr, inner, res: fv.DetectionResult, max_r: float, f_sm):
    cx, cy, sc = draw_radar_rings(scr, inner, max_r, f_sm)
    r2s = lambda x, y: (int(cx + x * sc), int(cy - y * sc))
    scr.set_clip(inner)
    f = res.fit
    if f.valid and f.corners_robot:
        pc = [r2s(x, y) for x, y in f.corners_robot]
        pygame.draw.polygon(scr, (42, 74, 56), pc, 1)
    for t in res.targets:
        cp = r2s(t.candle_x, t.candle_y)
        pygame.draw.circle(scr, (48, 76, 66), cp, max(8, int(fv.WAYPOINT_DIST_MM * sc)), 1)
        for wx1, wy1, wx2, wy2 in t.walls:
            pygame.draw.line(scr, WHITE, r2s(wx1, wy1), r2s(wx2, wy2), 3)
        wp = r2s(t.wp_x, t.wp_y)
        ep = r2s(t.end_x, t.end_y)
        pygame.draw.circle(scr, CYAN, wp, 3, 1)
        fv.draw_arrow(pygame, scr, CYAN, wp, ep, width=2, head=6)
        pygame.draw.circle(scr, ORANGE if t.candle_seen else YELLOW, cp, 5)
        pygame.draw.circle(scr, WHITE, cp, 2)
        tname = fv.TARGET_NAMES.get(t.target_type, "?")
        scr.blit(f_sm.render(f"#{t.id} {tname}" + ("" if t.candle_seen else "?"), True, WHITE),
                 (cp[0] + 7, cp[1] - 7))
    draw_robot_icon(scr, (cx, cy), 0.0)
    scr.set_clip(None)
    summary = "  ".join(f"#{t.id}:{fv.TARGET_NAMES.get(t.target_type, '?')}" for t in res.targets)
    scr.blit(f_sm.render(summary or "Žádné svíčky uvnitř pole", True, ORANGE if res.targets else DIM),
             (inner.left + 4, inner.bottom - 15))


def draw_panel_5_anchors(scr, inner, res: fv.DetectionResult, tracker: AnchorTracker, f_sm):
    f = res.fit
    fw = f.field_w_mm if f.valid else 2400.0
    fh = f.field_h_mm if f.valid else 3500.0
    sc = min((inner.width - 28) / max(1000.0, fw), (inner.height - 40) / max(1000.0, fh))
    ox = inner.centerx - 0.5 * fw * sc
    oy = inner.centery - 0.5 * fh * sc - 4
    w2s = lambda x, y: (int(ox + x * sc), int(oy + (fh - y) * sc))

    pygame.draw.rect(scr, (18, 30, 24), (int(ox), int(oy), int(fw * sc), int(fh * sc)))
    pygame.draw.rect(scr, (62, 118, 86), (int(ox), int(oy), int(fw * sc), int(fh * sc)), 1)
    for gx in range(500, int(fw), 500):
        px, _ = w2s(gx, 0)
        pygame.draw.line(scr, (30, 50, 40), (px, int(oy)), (px, int(oy + fh * sc)), 1)
    for gy in range(500, int(fh), 500):
        _, py = w2s(0, gy)
        pygame.draw.line(scr, (30, 50, 40), (int(ox), py), (int(ox + fw * sc), py), 1)

    items = tracker.items
    # Zlatá síť kotev mezi potvrzenými středy bounding boxů
    if len(items) >= 2:
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                p1 = w2s(items[i]["fx"], items[i]["fy"])
                p2 = w2s(items[j]["fx"], items[j]["fy"])
                pygame.draw.line(scr, (130, 118, 48), p1, p2, 1)
    for idx, it in enumerate(items):
        ap = w2s(it["fx"], it["fy"])
        pygame.draw.polygon(scr, YELLOW, [(ap[0], ap[1] - 5), (ap[0] + 5, ap[1]),
                                          (ap[0], ap[1] + 5), (ap[0] - 5, ap[1])], 1)
        cp = w2s(it["cx"], it["cy"])
        pygame.draw.circle(scr, ORANGE if it["seen"] else YELLOW, cp, 4)
        scr.blit(f_sm.render(f"K{idx+1} ({it['hits']}×)", True, YELLOW), (ap[0] + 7, ap[1] - 7))

    if f.valid:
        draw_robot_icon(scr, w2s(f.robot_x_mm, f.robot_y_mm), math.radians(-f.field_theta_deg))
    pairs = len(items) * (len(items) - 1) // 2
    if tracker.locked:
        tag = f"ZAMČ. [L] | k={tracker.last_k} ({tracker.last_err_mm:.0f}mm)" if tracker.loc_ok else "ZAMČ. [L] | hledám kotvy..."
        scr.blit(f_sm.render(f"Kotev: {len(items)} ({pairs} p.) | {tag}", True, GREEN if tracker.loc_ok else YELLOW),
                 (inner.left + 4, inner.bottom - 15))
    else:
        scr.blit(f_sm.render(f"Kotev: {len(items)} ({pairs} párů) | paměť: {res.memory_scans}/10 skenů", True, YELLOW),
                 (inner.left + 4, inner.bottom - 15))


def draw_panel_6_world(scr, inner, res: fv.DetectionResult, f_sm, tracker: AnchorTracker = None):
    f = res.fit
    fw = f.field_w_mm if f.valid else 2400.0
    fh = f.field_h_mm if f.valid else 3500.0
    sc = min((inner.width - 28) / max(1000.0, fw), (inner.height - 40) / max(1000.0, fh))
    ox = inner.centerx - 0.5 * fw * sc
    oy = inner.centery - 0.5 * fh * sc - 4
    w2s = lambda x, y: (int(ox + x * sc), int(oy + (fh - y) * sc))

    pygame.draw.rect(scr, (20, 38, 28), (int(ox), int(oy), int(fw * sc), int(fh * sc)))
    pygame.draw.rect(scr, GREEN, (int(ox), int(oy), int(fw * sc), int(fh * sc)), 2)
    pygame.draw.line(scr, CYAN, w2s(0, 0), w2s(fw, 0), 3)
    for gx in range(500, int(fw), 500):
        px, _ = w2s(gx, 0)
        pygame.draw.line(scr, (34, 58, 44), (px, int(oy)), (px, int(oy + fh * sc)), 1)
    for gy in range(500, int(fh), 500):
        _, py = w2s(0, gy)
        pygame.draw.line(scr, (34, 58, 44), (int(ox), py), (int(ox + fw * sc), py), 1)

    if f.valid:
        if tracker and tracker.locked and len(tracker.trail) > 1:
            tpts = [w2s(tx, ty) for tx, ty in tracker.trail]
            pygame.draw.lines(scr, (110, 165, 255), False, tpts, 2)
        if tracker and tracker.locked and tracker.items:
            for idx, it in enumerate(tracker.items):
                cp = w2s(it["cx"], it["cy"])
                pygame.draw.circle(scr, (52, 86, 68), cp, max(6, int(fv.WAYPOINT_DIST_MM * sc)), 1)
                for wx1, wy1, wx2, wy2 in it.get("world_walls", []):
                    pygame.draw.line(scr, WHITE, w2s(wx1, wy1), w2s(wx2, wy2), 3)
                if "world_wp" in it and "world_end" in it:
                    fv.draw_arrow(pygame, scr, CYAN, w2s(*it["world_wp"]), w2s(*it["world_end"]), width=2, head=6)
                pygame.draw.circle(scr, ORANGE if it["seen"] else YELLOW, cp, 5)
                tname = fv.TARGET_NAMES.get(it["type"], "?")
                scr.blit(f_sm.render(f"#{idx+1} {tname} ({it['hits']}×)", True, WHITE), (cp[0] + 6, cp[1] - 7))
        else:
            for t in res.targets:
                cp = w2s(t.field_x, t.field_y)
                pygame.draw.circle(scr, (52, 86, 68), cp, max(6, int(fv.WAYPOINT_DIST_MM * sc)), 1)
                for wx1, wy1, wx2, wy2 in t.walls:
                    fx1, fy1 = fv.robot_to_field(f, wx1, wy1)
                    fx2, fy2 = fv.robot_to_field(f, wx2, wy2)
                    pygame.draw.line(scr, WHITE, w2s(fx1, fy1), w2s(fx2, fy2), 3)
                wfx, wfy = fv.robot_to_field(f, t.wp_x, t.wp_y)
                efx, efy = fv.robot_to_field(f, t.end_x, t.end_y)
                fv.draw_arrow(pygame, scr, CYAN, w2s(wfx, wfy), w2s(efx, efy), width=2, head=6)
                pygame.draw.circle(scr, ORANGE if t.candle_seen else YELLOW, cp, 5)
                scr.blit(f_sm.render(f"#{t.id} ({t.field_x:.0f},{t.field_y:.0f})", True, WHITE),
                         (cp[0] + 6, cp[1] - 7))
        draw_robot_icon(scr, w2s(f.robot_x_mm, f.robot_y_mm), math.radians(-f.field_theta_deg))
        ltag = " [L LIVE]" if (tracker and tracker.locked) else ""
        txt = f"Robot: x={f.robot_x_mm:.0f} y={f.robot_y_mm:.0f} | hdg={(-f.field_theta_deg) % 360.0:.1f}°{ltag}"
    else:
        txt = "Čekám na zamčení pole..."
    scr.blit(f_sm.render(txt, True, GREEN if f.valid else DIM), (inner.left + 4, inner.bottom - 15))


def main():
    ap = argparse.ArgumentParser(description="Kybernoid 27 — 6-panelový krokový debug celé detekce")
    ap.add_argument("--load", help="Konkrétní sken ze scans/*.json")
    ap.add_argument("--demo", choices=["pokoj", "telocvicna", "volno", "divaci"], help="Offline demo scéna")
    ap.add_argument("--wifi", nargs="?", const=fv.WIFI_DEFAULT_IP, help="Živý 360° UDP stream z ESP32")
    args = ap.parse_args()

    pygame.init()
    scr = pygame.display.set_mode((WIN_W, WIN_H), pygame.RESIZABLE)
    pygame.display.set_caption("Kybernoid 27 — Celá detekce krok za krokem (6 panelů)")
    f_title = pygame.font.SysFont("dejavusans", 18, bold=True)
    f_hdr = pygame.font.SysFont("dejavusans", 13, bold=True)
    f_sm = pygame.font.SysFont("dejavusans", 11)
    clock = pygame.time.Clock()

    detector = fv.FieldDetector()
    anchors = AnchorTracker()
    scan_files = sorted(glob.glob("scans/scan_*.json"))
    file_idx = len(scan_files) - 1 if scan_files else -1
    wifi = None
    mode = "FILE"
    demo_kind = ""
    demo_seed = 200
    cur_pts: List[fv.RawPoint] = []
    source_label = ""
    last_rx_seq = -1
    cached_res = fv.DetectionResult()
    live_loc = False
    locked_fit: fv.FieldFit = None
    live_pose = (0.0, 0.0, 0.0)
    status_note = ""
    hz_modes = [3, 4, 6, 8, 0]  # 0 = AUTO (3 Hz start -> 6 Hz jízda)
    hz_idx = 0
    hz_btn_rect = pygame.Rect(0, 0, 0, 0)

    def apply_hz(next_idx: int):
        nonlocal hz_idx, status_note
        hz_idx = next_idx % len(hz_modes)
        hz = hz_modes[hz_idx]
        lbl = "AUTO" if hz == 0 else f"{hz} Hz"
        if mode == "WIFI" and wifi:
            wifi.send_cmd(f"SIM LIDAR_HZ {hz}")
            status_note = f"LiDAR frekvence -> {lbl}"
        else:
            status_note = f"Frekvence ({lbl}) funguje jen v --wifi"

    def load_file(idx: int):
        nonlocal file_idx, cur_pts, source_label, cached_res
        if not scan_files:
            return
        file_idx = idx % len(scan_files)
        fn = scan_files[file_idx]
        cur_pts, _ = fv.load_scan_json(fn)
        detector.reset_memory()
        anchors.reset()
        for _ in range(10):
            cached_res = detector.analyze(cur_pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
            anchors.update(cached_res.targets, cached_res.fit)
        source_label = f"SOUBOR [{file_idx+1}/{len(scan_files)}]: {os.path.basename(fn)}"

    if args.wifi:
        mode = "WIFI"
        wifi = fv.RawWifiReceiver(args.wifi, fv.WIFI_UDP_PORT)
        wifi.start()
        source_label = f"Wi-Fi LIVE ({args.wifi}:{fv.WIFI_UDP_PORT})"
    elif args.demo:
        mode = "DEMO"
        demo_kind = args.demo
        source_label = f"DEMO: {demo_kind}"
        for k in range(10):
            cur_pts = fv.generate_demo_scan(demo_kind, seed=demo_seed + k)
            cached_res = detector.analyze(cur_pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
            anchors.update(cached_res.targets, cached_res.fit)
    elif args.load:
        mode = "FILE"
        if args.load in scan_files:
            load_file(scan_files.index(args.load))
        else:
            cur_pts, _ = fv.load_scan_json(args.load)
            for _ in range(10):
                cached_res = detector.analyze(cur_pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
                anchors.update(cached_res.targets, cached_res.fit)
            source_label = f"SOUBOR: {os.path.basename(args.load)}"
    elif scan_files:
        load_file(len(scan_files) - 1)
    else:
        mode = "DEMO"
        demo_kind = "pokoj"
        source_label = "DEMO: pokoj"
        for k in range(10):
            cur_pts = fv.generate_demo_scan(demo_kind, seed=demo_seed + k)
            cached_res = detector.analyze(cur_pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
            anchors.update(cached_res.targets, cached_res.fit)

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                if hz_btn_rect.collidepoint(ev.pos):
                    apply_hz(hz_idx + 1)
            elif ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_ESCAPE:
                    running = False
                elif ev.key == pygame.K_h:
                    apply_hz(hz_idx + 1)
                elif ev.key == pygame.K_RIGHT and scan_files:
                    mode = "FILE"
                    load_file(file_idx + 1)
                elif ev.key == pygame.K_LEFT and scan_files:
                    mode = "FILE"
                    load_file(file_idx - 1)
                elif ev.key == pygame.K_r:
                    live_loc = False
                    locked_fit = None
                    status_note = ""
                    detector.reset_memory()
                    anchors.reset()
                elif ev.key == pygame.K_l:
                    if not live_loc:
                        if cached_res.fit.valid and anchors.lock():
                            locked_fit = fv.FieldFit(
                                valid=True,
                                field_w_mm=cached_res.fit.field_w_mm,
                                field_h_mm=cached_res.fit.field_h_mm,
                                long_wall_start=cached_res.fit.long_wall_start,
                                robot_x_mm=cached_res.fit.robot_x_mm,
                                robot_y_mm=cached_res.fit.robot_y_mm,
                                field_theta_deg=cached_res.fit.field_theta_deg,
                                confidence=1.0,
                            )
                            live_pose = (
                                locked_fit.robot_x_mm,
                                locked_fit.robot_y_mm,
                                (-locked_fit.field_theta_deg) % 360.0,
                            )
                            live_loc = True
                            status_note = "POHYB [L] ZAP — hýbej robotem!"
                        else:
                            status_note = "Nelze zamknout: potřeba pole + ≥2 kotvy"
                    else:
                        live_loc = False
                        locked_fit = None
                        anchors.unlock()
                        status_note = "POHYB [L] VYP"
                elif ev.key in (pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4):
                    names = {pygame.K_1: "pokoj", pygame.K_2: "telocvicna",
                             pygame.K_3: "volno", pygame.K_4: "divaci"}
                    mode = "DEMO"
                    live_loc = False
                    locked_fit = None
                    status_note = ""
                    demo_kind = names[ev.key]
                    detector.reset_memory()
                    anchors.reset()
                    for k in range(10):
                        cur_pts = fv.generate_demo_scan(demo_kind, seed=demo_seed + k)
                        cached_res = detector.analyze(cur_pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
                        anchors.update(cached_res.targets, cached_res.fit)
                    source_label = f"DEMO: {demo_kind}"

        if mode == "WIFI" and wifi:
            pts, fps, _, seq = wifi.get_latest()
            if seq != last_rx_seq and pts:
                last_rx_seq = seq
                if live_loc and locked_fit is not None:
                    cached_res, live_pose = analyze_live_locked(pts, detector, anchors, locked_fit, live_pose)
                    source_label = f"Wi-Fi LIVE [L] ({fps:.1f} Hz | sken {seq})"
                else:
                    cached_res = detector.analyze(pts, preset_mode="AUTO_ROOM", edge_mode="AUTO")
                    anchors.update(cached_res.targets, cached_res.fit)
                    source_label = f"Wi-Fi LIVE ({fps:.1f} Hz | sken {seq})"

        W, H = scr.get_size()
        scr.fill(BG)
        scr.blit(f_title.render("KYBERNOID 27 — KROKOVÁ DIAGNOSTIKA DETEKCE (6 PANELŮ)", True, CYAN), (14, 11))
        hz_val = hz_modes[hz_idx]
        hz_txt = "HZ: AUTO [H]" if hz_val == 0 else f"HZ: {hz_val} Hz [H]"
        hz_w = f_sm.size(hz_txt)[0] + 18
        hz_btn_rect = pygame.Rect(W - hz_w - 14, 9, hz_w, 24)
        pygame.draw.rect(scr, (38, 62, 92) if hz_val == 3 else (32, 42, 56), hz_btn_rect, border_radius=5)
        pygame.draw.rect(scr, CYAN if hz_val == 3 else (90, 110, 130), hz_btn_rect, 1, border_radius=5)
        scr.blit(f_sm.render(hz_txt, True, CYAN if hz_val == 3 else TXT), (hz_btn_rect.x + 9, hz_btn_rect.y + 5))
        note_s = f" | {status_note}" if status_note else ""
        hint = f"{source_label}{note_s}   |   [L] pohyb  [←/→] skeny  [1–4] demo  [R] reset"
        scr.blit(f_sm.render(hint, True, GREEN if live_loc else DIM), (hz_btn_rect.x - f_sm.size(hint)[0] - 14, 15))

        gap = 10
        cols, rows = 3, 2
        cw = (W - gap * (cols + 1)) // cols
        ch = (H - HDR_H - gap * (rows + 1)) // rows
        rects = [
            pygame.Rect(gap + c * (cw + gap), HDR_H + gap + r * (ch + gap), cw, ch)
            for r in range(rows) for c in range(cols)
        ]

        # Adaptivní zoom: panely 1–2 celé okolí (do 4.2 m), panely 3–4 těsně na detekované pole!
        max_r = max(2800.0, min(4200.0, cached_res.max_dist_mm * 1.02 if cached_res.max_dist_mm > 500 else 3600.0))
        if cached_res.fit.valid:
            field_r = max(2100.0, max(cached_res.fit.field_w_mm, cached_res.fit.field_h_mm) * 0.92)
        else:
            field_r = max_r

        in0 = draw_panel_frame(scr, rects[0], "1. SUROVÝ LIDAR (360°)", CYAN, f_hdr)
        draw_panel_1_raw(scr, in0, cached_res, max_r, f_sm)

        in1 = draw_panel_frame(scr, rects[1], "2. DETEKCE POLE (zdi + boty + obdélník)", GREEN, f_hdr)
        draw_panel_2_field(scr, in1, cached_res, max_r, f_sm)

        in2 = draw_panel_frame(scr, rects[2], "3. OŘEZ + BOUNDING BOXY (TOP 4)", YELLOW, f_hdr)
        draw_panel_3_boxes(scr, in2, cached_res, field_r, f_sm)

        in3 = draw_panel_frame(scr, rects[3], "4. STĚNY & SVÍČKY (nájezd 38 → 20 cm)", ORANGE, f_hdr)
        draw_panel_4_candles(scr, in3, cached_res, field_r, f_sm)

        in4 = draw_panel_frame(scr, rects[4], "5. KOTVY & DLOUHODOBÁ MAPA", YELLOW, f_hdr)
        draw_panel_5_anchors(scr, in4, cached_res, anchors, f_sm)

        in5 = draw_panel_frame(scr, rects[5], "6. POZICE ROBOTA (SVĚT)", GREEN, f_hdr)
        draw_panel_6_world(scr, in5, cached_res, f_sm, anchors)

        pygame.display.flip()
        clock.tick(30)

    if wifi:
        wifi.stop()
    pygame.quit()


if __name__ == "__main__":
    main()
