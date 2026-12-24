#!/usr/bin/env python3
# ============================================================
#  sim_viz.py  –  Krokový simulátor mise (Kybernoid 27)
#
#  Dva zdroje výpočtu (klávesa L):
#    - ESP32:   veškerý výpočet běží na ESP32 (MANUÁL i reálný LIDAR/SNAPSHOT)
#    - PC:      lokální Python simulátor (zrcadlí mission_sim.h) bez nutnosti ESP32
#
#  Spuštění:  python3 sim_viz.py [/dev/ttyUSB0] [921600]
#             python3 sim_viz.py --wifi [192.168.4.1] [3334]
#             python3 sim_viz.py --local
#
#  Ovládání:
#    MEZERNÍK  další krok          A  auto-krokování        R  reset mise
#    M         režim MANUÁL/LIDAR  S  snapshot LiDARu       T  zamířit na svíčku
#    L         zdroj ESP32 / PC    P  umístit robota        Q / E  pootočit start o 5°
#    1 / 2 / 3 typ nové svíčky (volná / 1 stěna / L-roh)
#    Levý klik na hřiště  = přidat svíčku (vybraného typu)
#    Prostřední klik / W  = přepnout typ svíčky (volná → 1 stěna → L-roh)
#    Kolečko myši na svíčce = otočit stěnu/šipku o ±15°
#    Pravý klik na svíčku = smazat svíčku
# ============================================================
import sys, json, math, time, socket, struct
import pygame
import serial
from serial.tools import list_ports

WIN_W, WIN_H = 1360, 980
PANEL_W = 600

BG       = (18, 20, 24)
PANEL_BG = (26, 29, 35)
FIELD_BG = (30, 52, 38)
GRID     = (48, 72, 56)
TEXT     = (220, 225, 230)
DIM      = (130, 138, 148)
ACCENT   = (0, 210, 255)
YELLOW   = (255, 205, 60)
ORANGE   = (255, 140, 30)
RED      = (240, 70, 70)
GREEN    = (80, 220, 120)
MAGENTA  = (230, 80, 200)
WHITE    = (245, 245, 245)
ROBOT_C  = (60, 130, 255)

STATE_CZ = {
    "READY": "Připraven – výběr cíle",
    "TURN_TO_VIA": "Objížďka kolem stěny",
    "DRIVE_TO_VIA": "Natočen na objížďku VIA",
    "TURN_TO_WP": "Cíl vybrán / po objížďce",
    "DRIVE_TO_WP": "Natočen k nájezdové šipce",
    "TURN_TO_CANDLE": "Na začátku šipky (38 cm)",
    "APPROACH_CANDLE": "Míří po šipce na svíčku",
    "EXTINGUISH": "V kruhu (28 cm) – hašení",
    "BACK_OFF": "Svíčka zhasnuta",
    "DONE": "MISE HOTOVÁ",
}
TYPE_CZ = {0: "volná", 1: "1 stěna", 2: "L-roh"}


STATE_NAMES = [
    "READY", "TURN_TO_VIA", "DRIVE_TO_VIA", "TURN_TO_WP", "DRIVE_TO_WP",
    "TURN_TO_CANDLE", "APPROACH_CANDLE", "EXTINGUISH", "BACK_OFF", "DONE"
]
NEXT_TEXTS = [
    "Vybrat nejbližší svíčku", "Otočit k objížďce (VIA)", "Objet stěnu na VIA",
    "Otočit k nájezdové šipce", "Dojet na začátek šipky", "Natočit po šipce na svíčku",
    "Dojet do kruhu (28 cm)", "Sfouknout svíčku (RBCX)", "Couvnout ven o 20 cm", "Mise hotová"
]

# Binární formát SimWifiPacket (musí přesně odpovídat src/wifi_protocol.h!)
_UDP_HDR_FMT    = "<HBBBBBBBBBBBbHHH20f6B"
_UDP_CAND_FMT   = "<bBBhhhh"
_UDP_WALL_FMT   = "<hhhh"
_UDP_SMCAND_FMT = "<hhhhBH"
_UDP_ANC_FMT    = "<hh"
_UDP_RAW_FMT    = "<120h"
_UDP_FIELD_FMT  = "<HHhBBBB"
_UDP_FRAW_FMT   = "<120h"
_UDP_TAIL_FMT   = "<32s96s"
_UDP_PKT_SIZE   = (
    struct.calcsize(_UDP_HDR_FMT)
    + 4 * struct.calcsize(_UDP_CAND_FMT)
    + 8 * struct.calcsize(_UDP_WALL_FMT)
    + 4 * struct.calcsize(_UDP_SMCAND_FMT)
    + 8 * struct.calcsize(_UDP_WALL_FMT)
    + 4 * struct.calcsize(_UDP_ANC_FMT)
    + struct.calcsize(_UDP_RAW_FMT)
    + struct.calcsize(_UDP_FIELD_FMT)
    + struct.calcsize(_UDP_FRAW_FMT)
    + struct.calcsize(_UDP_TAIL_FMT)
)

FIELD_ENV_NAMES = ["NEZNÁMÉ", "VOLNO", "MÍSTNOST", "OBÁLKA/BOTY"]


def unpack_sim_wifi_packet(data):
    if len(data) != _UDP_PKT_SIZE:
        return None, 0, ""
    off = 0
    sz = struct.calcsize(_UDP_HDR_FMT)
    hdr = struct.unpack_from(_UDP_HDR_FMT, data, off)
    off += sz
    if hdr[0] != 0x5349:
        return None, 0, ""

    (magic, mode_i, state_i, done, total, real_on, rbcx_ok, gyro_ok,
     has_via, lfov180, anc_locked, anc_pairs, target_id,
     step, scans, log_seq) = hdr[:16]
    (rx, ry, rh, sx, sy, sh, twpx, twpy, viax, viay,
     scale, ryaw, rdist, fps, lrange, loff,
     locx, locy, locdeg, locconf) = hdr[16:36]
    (cand_cnt, wall_cnt, sm_cand_cnt, sm_wall_cnt, anc_cnt, raw_cnt) = hdr[36:42]

    cands = []
    csz = struct.calcsize(_UDP_CAND_FMT)
    for i in range(4):
        cid, ctype, ext, cx, cy, wpx, wpy = struct.unpack_from(_UDP_CAND_FMT, data, off)
        off += csz
        if i < cand_cnt:
            cands.append([cid, float(cx), float(cy), float(wpx), float(wpy), ext, ctype])

    walls = []
    wsz = struct.calcsize(_UDP_WALL_FMT)
    for i in range(8):
        x1, y1, x2, y2 = struct.unpack_from(_UDP_WALL_FMT, data, off)
        off += wsz
        if i < wall_cnt:
            walls.append([float(x1), float(y1), float(x2), float(y2)])

    sm_cands = []
    smsz = struct.calcsize(_UDP_SMCAND_FMT)
    for i in range(4):
        x, y, wpx, wpy, ctype, hits = struct.unpack_from(_UDP_SMCAND_FMT, data, off)
        off += smsz
        if i < sm_cand_cnt:
            sm_cands.append([float(x), float(y), ctype, float(wpx), float(wpy), hits])

    sm_walls = []
    for i in range(8):
        x1, y1, x2, y2 = struct.unpack_from(_UDP_WALL_FMT, data, off)
        off += wsz
        if i < sm_wall_cnt:
            sm_walls.append([float(x1), float(y1), float(x2), float(y2)])

    anchors = []
    asz = struct.calcsize(_UDP_ANC_FMT)
    for i in range(4):
        ax, ay = struct.unpack_from(_UDP_ANC_FMT, data, off)
        off += asz
        if i < anc_cnt:
            anchors.append([float(ax), float(ay)])

    raw_all = struct.unpack_from(_UDP_RAW_FMT, data, off)
    off += struct.calcsize(_UDP_RAW_FMT)
    raw = list(raw_all[:min(raw_cnt, 60) * 2])

    fw_mm, fh_mm, fth_cdeg, fenv, flock, fconf, fraw_cnt = struct.unpack_from(_UDP_FIELD_FMT, data, off)
    off += struct.calcsize(_UDP_FIELD_FMT)
    if fw_mm < 1000 or fh_mm < 1000:
        fw_mm, fh_mm = 2400, 3500

    fraw_all = struct.unpack_from(_UDP_FRAW_FMT, data, off)
    off += struct.calcsize(_UDP_FRAW_FMT)
    fraw = list(fraw_all[:min(fraw_cnt, 60) * 2])

    cmd_b, log_b = struct.unpack_from(_UDP_TAIL_FMT, data, off)
    last_cmd = cmd_b.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
    last_log = log_b.split(b"\x00", 1)[0].decode("utf-8", errors="replace")

    st_name = STATE_NAMES[state_i] if 0 <= state_i < len(STATE_NAMES) else "READY"
    next_txt = NEXT_TEXTS[state_i] if 0 <= state_i < len(NEXT_TEXTS) else "Další krok"

    st = {
        "sim": 1,
        "mode": "LIDAR" if mode_i == 1 else "MANUAL",
        "state": st_name,
        "next": next_txt,
        "step": step,
        "cmd": last_cmd,
        "robot": [rx, ry, rh],
        "start": [sx, sy, sh],
        "target": target_id,
        "twp": [twpx, twpy],
        "via": [has_via, viax, viay],
        "done": done,
        "total": total,
        "cands": cands,
        "walls": walls,
        "live": [],
        "raw": raw,
        "lcands": [[c[0], c[1], c[2]] for c in sm_cands],
        "lwalls": sm_walls,
        "sm_cands": sm_cands,
        "sm_walls": sm_walls,
        "sm_anchors": anchors,
        "sm_pose": [locx, locy, locdeg, anc_locked, anc_pairs, locconf],
        "lrange": lrange,
        "lfov": 180 if lfov180 else 360,
        "loff": loff,
        "fps": fps,
        "scans": scans,
        "field": [float(fw_mm), float(fh_mm)],
        "field_info": [fenv, flock, fconf, fth_cdeg * 0.01],
        "field_raw": fraw,
        "real": real_on,
        "scale": scale,
        "rbcx": rbcx_ok,
        "rgyro": gyro_ok,
        "ryaw": ryaw,
        "rdist": rdist,
    }
    return st, log_seq, last_log


def get_wifi_target():
    if "--wifi" not in sys.argv:
        return None
    idx = sys.argv.index("--wifi")
    rest = [a for a in sys.argv[idx + 1:] if not a.startswith("-")]
    host = rest[0] if len(rest) > 0 else "192.168.4.1"
    port = int(rest[1]) if len(rest) > 1 else 3334
    return host, port


class UdpBinPort:
    """Ultrarychlý neblokující UDP klient pro binární SimWifiPacket (0 zamrznutí!)."""
    def __init__(self, host, port):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.is_open = True

    def send_cmd(self, cmd):
        self.sock.sendto(cmd.encode("utf-8"), self.addr)

    def recv_newest(self):
        newest = None
        try:
            while True:
                data, _ = self.sock.recvfrom(2048)
                if len(data) == _UDP_PKT_SIZE:
                    newest = data
        except BlockingIOError:
            pass
        except OSError:
            pass
        return newest

    def close(self):
        self.is_open = False
        try:
            self.sock.close()
        except Exception:
            pass


def get_serial_port():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    if len(args) > 0:
        return args[0]
    for p in list_ports.comports():
        if "USB" in p.device or "ACM" in p.device:
            return p.device
    return "/dev/ttyUSB0"


def get_baudrate():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    return int(args[1]) if len(args) > 1 else 921600


class LocalMissionSim:
    """Lokální Python simulátor (zrcadlí src/mission_sim.h pro testování bez ESP32)."""
    FIELD_W_MM = 2400.0
    FIELD_H_MM = 3500.0
    WAYPOINT_DIST_MM = 380.0
    EXTINGUISH_DIST_MM = 280.0
    BACKOFF_MM = 200.0
    WALL_LEN_MM = 300.0
    WALL_OFFSET_MM = 150.0
    ROBOT_RADIUS_MM = 110.0
    START_EDGE_MM = 150.0
    CANDLE_CLEAR_MM = 165.0
    WALL_CLEAR_MM = 145.0
    TURN_SPEED_PCT = 20.0
    DRIVE_SPEED_PCT = 40.0
    APPROACH_SPEED_PCT = 25.0
    EXTINGUISH_MS = 2500
    MAX_CANDLES = 4

    NEXT_TEXT = {
        "READY": "Vybrat nejbližší svíčku",
        "TURN_TO_VIA": "Otočit k objížďce (VIA)",
        "DRIVE_TO_VIA": "Objet stěnu na VIA",
        "TURN_TO_WP": "Otočit k nájezdové šipce",
        "DRIVE_TO_WP": "Dojet na začátek šipky",
        "TURN_TO_CANDLE": "Natočit po šipce na svíčku",
        "APPROACH_CANDLE": "Dojet do kruhu (28 cm)",
        "EXTINGUISH": "Sfouknout svíčku (RBCX)",
        "BACK_OFF": "Couvnout ven o 20 cm",
        "DONE": "Mise hotová",
    }

    def __init__(self):
        self.logs = []
        self.candles = []
        self.walls = []
        self.start = [1200.0, self.START_EDGE_MM, 0.0]
        self.pose = list(self.start)
        self.state = "READY"
        self.target = -1
        self.has_via = False
        self.via = [0.0, 0.0]
        self.step_no = 0
        self.cmd_id = 0
        self.last_cmd = "-"
        self.load_demo()
        self.place(self.FIELD_W_MM * 0.5, 0.0)
        self._log("Lokální simulátor (PC) se stěnami připraven. Klikni DALŠÍ KROK.")

    @staticmethod
    def _norm360(a):
        return a % 360.0

    @staticmethod
    def _angle_diff(target, current):
        d = (target - current) % 360.0
        if d > 180.0:
            d -= 360.0
        return d

    @staticmethod
    def _bearing(fx, fy, tx, ty):
        return math.degrees(math.atan2(tx - fx, ty - fy)) % 360.0

    @staticmethod
    def _point_seg_dist(px, py, ax, ay, bx, by):
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = ((px - ax) * dx + (py - ay) * dy) / l2 if l2 > 1e-6 else 0.0
        t = max(0.0, min(1.0, t))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    @classmethod
    def _seg_seg_dist(cls, a1x, a1y, a2x, a2y, b1x, b1y, b2x, b2y):
        c2 = lambda ax, ay, bx, by: ax * by - ay * bx
        d1 = c2(a2x - a1x, a2y - a1y, b1x - a1x, b1y - a1y)
        d2 = c2(a2x - a1x, a2y - a1y, b2x - a1x, b2y - a1y)
        d3 = c2(b2x - b1x, b2y - b1y, a1x - b1x, a1y - b1y)
        d4 = c2(b2x - b1x, b2y - b1y, a2x - b1x, a2y - b1y)
        if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
            return 0.0
        return min(
            cls._point_seg_dist(a1x, a1y, b1x, b1y, b2x, b2y),
            cls._point_seg_dist(a2x, a2y, b1x, b1y, b2x, b2y),
            cls._point_seg_dist(b1x, b1y, a1x, a1y, a2x, a2y),
            cls._point_seg_dist(b2x, b2y, a1x, a1y, a2x, a2y),
        )

    def _log(self, msg):
        self.logs.append(msg)

    def _rebuild_walls(self):
        self.walls = []
        for c in self.candles:
            rad = math.radians(c["wall_deg"])
            ux, uy = math.sin(rad), math.cos(rad)
            tx, ty = math.cos(rad), -math.sin(rad)
            if c["type"] == 1:  # 1 stěna
                c["fixed_wp"] = True
                c["wpx"] = c["x"] + ux * self.WAYPOINT_DIST_MM
                c["wpy"] = c["y"] + uy * self.WAYPOINT_DIST_MM
                mx, my = c["x"] - ux * self.WALL_OFFSET_MM, c["y"] - uy * self.WALL_OFFSET_MM
                h = self.WALL_LEN_MM * 0.5
                self.walls.append([mx - tx * h, my - ty * h, mx + tx * h, my + ty * h])
            elif c["type"] == 2:  # L-roh
                c["fixed_wp"] = True
                c["wpx"] = c["x"] + ux * self.WAYPOINT_DIST_MM
                c["wpy"] = c["y"] + uy * self.WAYPOINT_DIST_MM
                diag = self.WALL_OFFSET_MM * math.sqrt(2.0)
                vx, vy = c["x"] - ux * diag, c["y"] - uy * diag
                a1 = math.radians(c["wall_deg"] - 45.0)
                a2 = math.radians(c["wall_deg"] + 45.0)
                self.walls.append([vx, vy, vx + math.sin(a1) * self.WALL_LEN_MM, vy + math.cos(a1) * self.WALL_LEN_MM])
                self.walls.append([vx, vy, vx + math.sin(a2) * self.WALL_LEN_MM, vy + math.cos(a2) * self.WALL_LEN_MM])
            else:
                c["fixed_wp"] = False

    def load_demo(self):
        demo = [
            (620.0,  1250.0, 0, 180.0),
            (1820.0, 1550.0, 1, 210.0),
            (760.0,  2620.0, 2, 135.0),
            (1760.0, 2980.0, 1, 250.0),
        ]
        self.candles = [
            {"id": i + 1, "x": x, "y": y, "type": t, "wall_deg": d,
             "fixed_wp": t != 0, "wpx": 0.0, "wpy": 0.0, "ext": False}
            for i, (x, y, t, d) in enumerate(demo)
        ]
        self._rebuild_walls()

    def _renumber(self):
        for i, c in enumerate(self.candles):
            c["id"] = i + 1

    def _find_nearest(self, x, y, max_dist=250.0):
        best_i, best_d = -1, max_dist
        for i, c in enumerate(self.candles):
            d = math.hypot(c["x"] - x, c["y"] - y)
            if d < best_d:
                best_d, best_i = d, i
        return best_i

    def reset_mission(self):
        self.pose = list(self.start)
        self.state = "READY"
        self.target = -1
        self.has_via = False
        self.step_no = 0
        self.cmd_id = 0
        self.last_cmd = "-"
        for c in self.candles:
            c["ext"] = False

    def place(self, x, y):
        dl, dr, db, dt = x, self.FIELD_W_MM - x, y, self.FIELD_H_MM - y
        m = min(dl, dr, db, dt)
        x = max(self.START_EDGE_MM, min(self.FIELD_W_MM - self.START_EDGE_MM, x))
        y = max(self.START_EDGE_MM, min(self.FIELD_H_MM - self.START_EDGE_MM, y))
        if m == db:
            y, h = self.START_EDGE_MM, 0.0
        elif m == dt:
            y, h = self.FIELD_H_MM - self.START_EDGE_MM, 180.0
        elif m == dl:
            x, h = self.START_EDGE_MM, 90.0
        else:
            x, h = self.FIELD_W_MM - self.START_EDGE_MM, 270.0
        self.start = [x, y, h]
        if self.candles:
            self._aim_silent()
        self.reset_mission()
        self._log(f"Start robota: ({self.start[0]:.0f}, {self.start[1]:.0f}) mm, úhel {self.start[2]:.1f}°.")

    def _aim_silent(self):
        best = min(self.candles, key=lambda c: math.hypot(c["x"] - self.start[0], c["y"] - self.start[1]))
        self.start[2] = self._bearing(self.start[0], self.start[1], best["x"], best["y"])

    def _waypoint_for(self, c):
        if c["fixed_wp"]:
            return (c["wpx"], c["wpy"])
        dx, dy = self.pose[0] - c["x"], self.pose[1] - c["y"]
        d = math.hypot(dx, dy)
        if d < 1.0:
            dx, dy, d = 0.0, -1.0, 1.0
        return (c["x"] + dx / d * self.WAYPOINT_DIST_MM, c["y"] + dy / d * self.WAYPOINT_DIST_MM)

    def _extinguish_point_for(self, c):
        wx, wy = self._waypoint_for(c)
        dx, dy = wx - c["x"], wy - c["y"]
        d = math.hypot(dx, dy)
        if d < 1.0:
            dx, dy, d = 0.0, -1.0, 1.0
        return (c["x"] + dx / d * self.EXTINGUISH_DIST_MM, c["y"] + dy / d * self.EXTINGUISH_DIST_MM)

    def _segment_clear(self, ax, ay, bx, by):
        for c in self.candles:
            if self._point_seg_dist(c["x"], c["y"], ax, ay, bx, by) < self.CANDLE_CLEAR_MM:
                return False
        for w in self.walls:
            if self._seg_seg_dist(ax, ay, bx, by, w[0], w[1], w[2], w[3]) < self.WALL_CLEAR_MM:
                return False
        return True

    def _plan_path_to_wp(self, target_idx, wx, wy):
        direct = math.hypot(wx - self.pose[0], wy - self.pose[1])
        if self._segment_clear(self.pose[0], self.pose[1], wx, wy):
            return (True, False, 0.0, 0.0, direct)

        tc = self.candles[target_idx]
        cands = []
        for r in (450.0, 600.0):
            for deg in range(0, 360, 30):
                a = math.radians(deg)
                cands.append((tc["x"] + math.sin(a) * r, tc["y"] + math.cos(a) * r))
        dx, dy = wx - self.pose[0], wy - self.pose[1]
        dl = math.hypot(dx, dy)
        if dl > 1.0:
            nx, ny = -dy / dl, dx / dl
            for j, c in enumerate(self.candles):
                if j == target_idx:
                    continue
                cands.append((c["x"] + nx * 380.0, c["y"] + ny * 380.0))
                cands.append((c["x"] - nx * 380.0, c["y"] - ny * 380.0))

        best = None
        for cx, cy in cands:
            if (cx < self.ROBOT_RADIUS_MM or cx > self.FIELD_W_MM - self.ROBOT_RADIUS_MM or
                    cy < self.ROBOT_RADIUS_MM or cy > self.FIELD_H_MM - self.ROBOT_RADIUS_MM):
                continue
            if not self._segment_clear(self.pose[0], self.pose[1], cx, cy):
                continue
            if not self._segment_clear(cx, cy, wx, wy):
                continue
            L = math.hypot(cx - self.pose[0], cy - self.pose[1]) + math.hypot(wx - cx, wy - cy)
            if best is None or L < best[0]:
                best = (L, cx, cy)
        if best is not None:
            return (True, True, best[1], best[2], best[0])
        return (False, False, 0.0, 0.0, direct)

    def _remaining(self):
        return sum(1 for c in self.candles if not c["ext"])

    def step(self):
        self.step_no += 1
        if self.state == "READY":
            if not self.candles:
                self.step_no -= 1
                self._log("Žádné svíčky v mapě – naklikej je levým tlačítkem.")
                return
            best = None
            for i, c in enumerate(self.candles):
                if c["ext"]:
                    continue
                wx, wy = self._waypoint_for(c)
                ok, hv, vx, vy, dist = self._plan_path_to_wp(i, wx, wy)
                score = dist if ok else dist + 2000.0
                if best is None or score < best[0]:
                    best = (score, i, ok, hv, vx, vy, dist)
            if best is None:
                self.state = "DONE"
                self._log("Všechny svíčky jsou zhasnuté. Mise hotová!")
                return
            _, best_i, ok, hv, vx, vy, dist = best
            self.target = best_i
            self.has_via = hv
            self.via = [vx, vy]
            c = self.candles[best_i]
            wx, wy = self._waypoint_for(c)
            self.last_cmd = "- (jen výpočet)"
            tname = TYPE_CZ.get(c["type"], "?")
            if hv:
                self._log(f"[{self.step_no}] VÝBĚR: svíčka #{c['id']} ({tname}) – stěna v cestě, objížďka přes VIA ({vx:.0f}, {vy:.0f}), celkem {dist:.0f} mm.")
                self.state = "TURN_TO_VIA"
            else:
                turn = self._angle_diff(self._bearing(self.pose[0], self.pose[1], wx, wy), self.pose[2])
                self._log(f"[{self.step_no}] VÝBĚR: svíčka #{c['id']} ({tname}) – přímá trasa, otočit {turn:+.1f}°, ujet {dist:.0f} mm na šipku.")
                if not ok:
                    self._log("POZOR: nenašla se bezkolizní objížďka – trasa vede blízko překážky!")
                self.state = "TURN_TO_WP"
        elif self.state == "TURN_TO_VIA":
            turn = self._angle_diff(self._bearing(self.pose[0], self.pose[1], self.via[0], self.via[1]), self.pose[2])
            self.pose[2] = self._norm360(self.pose[2] + turn)
            self.cmd_id += 1
            self.last_cmd = f"TR,{self.cmd_id},{turn:.1f},{self.TURN_SPEED_PCT:.0f}"
            self._log(f"[{self.step_no}] OTOČENÍ k objízdnému bodu VIA o {turn:+.1f}° → úhel {self.pose[2]:.1f}°.")
            self.state = "DRIVE_TO_VIA"
        elif self.state == "DRIVE_TO_VIA":
            d = math.hypot(self.via[0] - self.pose[0], self.via[1] - self.pose[1])
            self.pose[0], self.pose[1] = self.via[0], self.via[1]
            self.has_via = False
            self.cmd_id += 1
            self.last_cmd = f"MV,{self.cmd_id},{d:.0f},{self.DRIVE_SPEED_PCT:.0f}"
            self._log(f"[{self.step_no}] OBJÍŽĎKA {d:.0f} mm kolem stěny na bod VIA.")
            self.state = "TURN_TO_WP"
        elif self.state == "TURN_TO_WP":
            wx, wy = self._waypoint_for(self.candles[self.target])
            turn = self._angle_diff(self._bearing(self.pose[0], self.pose[1], wx, wy), self.pose[2])
            self.pose[2] = self._norm360(self.pose[2] + turn)
            self.cmd_id += 1
            self.last_cmd = f"TR,{self.cmd_id},{turn:.1f},{self.TURN_SPEED_PCT:.0f}"
            self._log(f"[{self.step_no}] OTOČENÍ na nájezdový bod šipky o {turn:+.1f}° → úhel {self.pose[2]:.1f}°.")
            self.state = "DRIVE_TO_WP"
        elif self.state == "DRIVE_TO_WP":
            wx, wy = self._waypoint_for(self.candles[self.target])
            d = math.hypot(wx - self.pose[0], wy - self.pose[1])
            self.pose[0], self.pose[1] = wx, wy
            self.cmd_id += 1
            self.last_cmd = f"MV,{self.cmd_id},{d:.0f},{self.DRIVE_SPEED_PCT:.0f}"
            self._log(f"[{self.step_no}] JÍZDA {d:.0f} mm na nájezdový bod šipky (38 cm před svíčkou).")
            self.state = "TURN_TO_CANDLE"
        elif self.state == "TURN_TO_CANDLE":
            c = self.candles[self.target]
            turn = self._angle_diff(self._bearing(self.pose[0], self.pose[1], c["x"], c["y"]), self.pose[2])
            self.pose[2] = self._norm360(self.pose[2] + turn)
            self.cmd_id += 1
            self.last_cmd = f"TR,{self.cmd_id},{turn:.1f},{self.TURN_SPEED_PCT:.0f}"
            self._log(f"[{self.step_no}] NATOČENÍ po šipce na svíčku #{c['id']} o {turn:+.1f}°.")
            self.state = "APPROACH_CANDLE"
        elif self.state == "APPROACH_CANDLE":
            ex, ey = self._extinguish_point_for(self.candles[self.target])
            d = math.hypot(ex - self.pose[0], ey - self.pose[1])
            self.pose[0], self.pose[1] = ex, ey
            self.cmd_id += 1
            self.last_cmd = f"MV,{self.cmd_id},{d:.0f},{self.APPROACH_SPEED_PCT:.0f}"
            self._log(f"[{self.step_no}] DOJEZD po šipce {d:.0f} mm dovnitř kruhu (20 cm před svíčkou).")
            self.state = "EXTINGUISH"
        elif self.state == "EXTINGUISH":
            c = self.candles[self.target]
            c["ext"] = True
            self.cmd_id += 1
            self.last_cmd = f"EX,{self.cmd_id},{self.EXTINGUISH_MS}"
            self._log(f"[{self.step_no}] HAŠENÍ svíčky #{c['id']} (RBCX: větrák + kývání ±8°). Zhasnuto {len(self.candles) - self._remaining()}/{len(self.candles)}.")
            self.state = "BACK_OFF"
        elif self.state == "BACK_OFF":
            hr = math.radians(self.pose[2])
            self.pose[0] -= math.sin(hr) * self.BACKOFF_MM
            self.pose[1] -= math.cos(hr) * self.BACKOFF_MM
            self.cmd_id += 1
            self.last_cmd = f"MV,{self.cmd_id},{-self.BACKOFF_MM:.0f},{self.DRIVE_SPEED_PCT:.0f}"
            self.target = -1
            self.has_via = False
            if self._remaining() > 0:
                self.state = "READY"
                self._log(f"[{self.step_no}] COUVNUTÍ o {self.BACKOFF_MM:.0f} mm ven z kruhu. Zbývající svíčky: {self._remaining()}.")
            else:
                self.state = "DONE"
                self._log(f"[{self.step_no}] COUVNUTÍ o {self.BACKOFF_MM:.0f} mm. Všechny svíčky zhasnuty – MISE HOTOVÁ!")
        else:
            self.step_no -= 1
            self._log("Mise je hotová. Stiskni RESET pro nový pokus.")

    def handle_cmd(self, line):
        parts = line.strip().split()
        if len(parts) < 2 or parts[0] != "SIM":
            return
        c = parts[1]
        if c == "STEP":
            self.step()
        elif c == "RESET":
            self.reset_mission()
            self._log("Mise resetována na startovní pozici.")
        elif c == "PLACE" and len(parts) >= 4:
            self.place(float(parts[2]), float(parts[3]))
        elif c == "ROT" and len(parts) >= 3:
            self.start[2] = self._norm360(self.start[2] + float(parts[2]))
            self.reset_mission()
        elif c == "AIM":
            if not self.candles:
                self._log("Není na co mířit – mapa je prázdná.")
            else:
                self._aim_silent()
                self.reset_mission()
                self._log(f"Robot zamířen na nejbližší svíčku ({self.start[2]:.1f}°).")
        elif c == "ADD" and len(parts) >= 4:
            if len(self.candles) >= self.MAX_CANDLES:
                self._log("Maximum jsou 4 svíčky.")
            else:
                x = max(0.0, min(self.FIELD_W_MM, float(parts[2])))
                y = max(0.0, min(self.FIELD_H_MM, float(parts[3])))
                ctype = max(0, min(2, int(parts[4]))) if len(parts) >= 5 else 0
                wdeg = float(parts[5]) if len(parts) >= 6 else 180.0
                self.candles.append({"id": len(self.candles) + 1, "x": x, "y": y,
                                     "type": ctype, "wall_deg": self._norm360(wdeg),
                                     "fixed_wp": ctype != 0, "wpx": 0.0, "wpy": 0.0, "ext": False})
                self._rebuild_walls()
                self.reset_mission()
                self._log(f"Přidána svíčka #{len(self.candles)} ({TYPE_CZ[ctype]}) na ({x:.0f}, {y:.0f}) mm.")
        elif c == "TYPE" and len(parts) >= 4:
            idx = self._find_nearest(float(parts[2]), float(parts[3]))
            if idx >= 0:
                self.candles[idx]["type"] = (self.candles[idx]["type"] + 1) % 3
                self._rebuild_walls()
                self.reset_mission()
                cc = self.candles[idx]
                self._log(f"Svíčka #{cc['id']} přepnuta na: {TYPE_CZ[cc['type']]} (směr {cc['wall_deg']:.0f}°).")
        elif c == "WROT" and len(parts) >= 5:
            idx = self._find_nearest(float(parts[2]), float(parts[3]), 320.0)
            if idx >= 0:
                if self.candles[idx]["type"] == 0:
                    self.candles[idx]["type"] = 1
                self.candles[idx]["wall_deg"] = self._norm360(self.candles[idx]["wall_deg"] + float(parts[4]))
                self._rebuild_walls()
                self.reset_mission()
        elif c == "DEL" and len(parts) >= 4:
            idx = self._find_nearest(float(parts[2]), float(parts[3]))
            if idx >= 0:
                self.candles.pop(idx)
                self._renumber()
                self._rebuild_walls()
                self.reset_mission()
                self._log(f"Svíčka odebrána, zbývá {len(self.candles)}.")
        elif c == "CLEAR":
            self.candles = []
            self.walls = []
            self.reset_mission()
            self._log("Mapa svíček vymazána.")
        elif c == "DEMO":
            self.load_demo()
            self.reset_mission()
            self._log("Načteny 4 demo svíčky se stěnami.")
        elif c in ("MODE", "SNAP", "RESETMAP", "REAL", "SCALE", "STOP"):
            self._log("Ovládání reálného robota / LiDARu vyžaduje ZDROJ: ESP32 (klávesa L).")

    def pop_logs(self):
        out = self.logs
        self.logs = []
        return out

    def get_state(self):
        tid = self.candles[self.target]["id"] if self.target >= 0 else -1
        twp = list(self._waypoint_for(self.candles[self.target])) if self.target >= 0 else [0.0, 0.0]
        cands = []
        for c in self.candles:
            wx, wy = self._waypoint_for(c)
            cands.append([c["id"], c["x"], c["y"], wx, wy, 1 if c["ext"] else 0, c["type"]])
        return {
            "sim": 1,
            "mode": "MANUAL",
            "state": self.state,
            "next": self.NEXT_TEXT.get(self.state, "DALŠÍ KROK"),
            "step": self.step_no,
            "cmd": self.last_cmd,
            "robot": list(self.pose),
            "start": list(self.start),
            "target": tid,
            "twp": twp,
            "via": [1 if self.has_via else 0, self.via[0], self.via[1]],
            "done": len(self.candles) - self._remaining(),
            "total": len(self.candles),
            "cands": cands,
            "walls": list(self.walls),
            "live": [],
            "fps": 0.0,
            "scans": 0,
            "field": [self.FIELD_W_MM, self.FIELD_H_MM],
        }


class Button:
    def __init__(self, rect, label, cmd=None, key_hint="", big=False):
        self.rect = pygame.Rect(rect)
        self.label = label
        self.cmd = cmd
        self.key_hint = key_hint
        self.big = big
        self.active = False

    def draw(self, scr, font, font_small, hover):
        base = (0, 120, 170) if self.big else (52, 58, 70)
        if self.active:
            base = (170, 110, 0)
        if hover:
            base = tuple(min(255, c + 30) for c in base)
        pygame.draw.rect(scr, base, self.rect, border_radius=8)
        pygame.draw.rect(scr, (90, 98, 112), self.rect, 1, border_radius=8)
        t = font.render(self.label, True, WHITE)
        scr.blit(t, t.get_rect(center=(self.rect.centerx, self.rect.centery - (6 if self.key_hint else 0))))
        if self.key_hint:
            h = font_small.render(self.key_hint, True, (190, 200, 210))
            scr.blit(h, h.get_rect(center=(self.rect.centerx, self.rect.bottom - 11)))


class SimViz:
    def __init__(self):
        pygame.init()
        pygame.display.set_caption("Kybernoid 27 – krokový simulátor mise")
        self.scr = pygame.display.set_mode((WIN_W, WIN_H))
        self.clock = pygame.time.Clock()
        self.f_big = pygame.font.SysFont("dejavusans", 24, bold=True)
        self.f = pygame.font.SysFont("dejavusans", 17)
        self.f_b = pygame.font.SysFont("dejavusans", 16, bold=True)
        self.f_s = pygame.font.SysFont("dejavusans", 13)
        self.f_mono = pygame.font.SysFont("dejavusansmono", 22, bold=True)

        self.state = None
        self.logs = []
        self.trail = []
        self.last_rx = 0.0
        self.auto = False
        self.auto_period = 0.85
        self.last_auto = 0.0
        self.place_mode = False
        self.add_type = 1  # výchozí typ nové svíčky: 1 stěna (0=volná, 1=1 stěna, 2=L-roh)
        self.waiting_real = False
        self.rx_buf = b""
        self.last_reconnect = 0.0
        self.free_loc = False
        self.lidar_hz_modes = [0, 3, 6, 8]  # 0 = AUTO (3Hz start -> 6Hz jízda)
        self.lidar_hz_idx = 0
        self.last_udp_log_seq = 0
        self.orig_static_map = None  # Původní statická mapa ze startovního SNAPSHOTu (levá mapka)

        self.field_w_mm, self.field_h_mm = 2400.0, 3500.0
        self.update_field_geometry()

        self.wifi_target = get_wifi_target()
        self.port = f"{self.wifi_target[0]}:{self.wifi_target[1]}" if self.wifi_target else get_serial_port()
        self.baud = get_baudrate()
        self.ser = None
        self.local_sim = LocalMissionSim()
        self.local_mode = ("--local" in sys.argv)
        if not self.local_mode:
            self.open_serial()
            if self.ser is None:
                self.local_mode = True
                self.add_log("ESP32 nepřipojeno → přepnuto na LOKÁLNÍ režim (Python). Přepnutí: L.", YELLOW)
        if self.local_mode:
            self.sync_local()

        x, w = 20, PANEL_W - 40
        half = (w - 10) // 2
        y = 54
        self.btn_step = Button((x, y, w, 52), "▶  DALŠÍ KROK", "SIM STEP", "mezerník", big=True)
        y += 60
        self.btn_auto = Button((x, y, half, 35), "AUTO", None, "A")
        self.btn_reset = Button((x + half + 10, y, half, 35), "RESET MISE", "SIM RESET", "R")
        y += 41
        self.btn_mode = Button((x, y, half, 35), "REŽIM", None, "M")
        self.btn_snap = Button((x + half + 10, y, half, 35), "SNAPSHOT LIDARU", "SIM SNAP", "S")
        y += 41
        self.btn_place = Button((x, y, half, 35), "UMÍSTIT ROBOTA", None, "P + klik")
        self.btn_aim = Button((x + half + 10, y, half, 35), "ZAMÍŘIT NA SVÍČKU", "SIM AIM", "T")
        y += 41
        self.btn_type = Button((x, y, half, 35), "NOVÁ: 1 STĚNA", None, "1 / 2 / 3")
        self.btn_demo = Button((x + half + 10, y, half, 35), "DEMO SVÍČKY", "SIM DEMO", "s stěnami")
        y += 41
        self.btn_source = Button((x, y, half, 35), "ZDROJ: PC", None, "Z")
        self.btn_clear = Button((x + half + 10, y, half, 35), "SMAZAT SVÍČKY", "SIM CLEAR", "")
        y += 41
        fourth = (w - 30) // 4
        self.btn_real = Button((x, y, fourth, 35), "ROBOT: ZAP", None, "B")
        self.btn_scale = Button((x + fourth + 10, y, fourth, 35), "MĚŘ.: 1.0×", None, "K")
        self.btn_hz = Button((x + 2 * (fourth + 10), y, fourth, 35), "HZ: AUTO", None, "H")
        self.btn_stop = Button((x + 3 * (fourth + 10), y, w - 3 * (fourth + 10), 35), "STOP", "SIM STOP", "X")
        self.buttons = [self.btn_step, self.btn_auto, self.btn_reset, self.btn_mode, self.btn_snap,
                        self.btn_place, self.btn_aim, self.btn_type, self.btn_demo,
                        self.btn_source, self.btn_clear,
                        self.btn_real, self.btn_scale, self.btn_hz, self.btn_stop]
        self.panel_info_y = y + 44

    def sync_local(self):
        for txt in self.local_sim.pop_logs():
            col = RED if txt.startswith("POZOR") else TEXT
            self.add_log(txt, col)
        self.on_state(self.local_sim.get_state())

    def toggle_source(self):
        self.auto = False
        self.trail = []
        if self.local_mode:
            self.local_mode = False
            self.state = None
            if self.ser is None:
                self.open_serial()
            if self.ser is not None:
                self.send("SIM PING")
                self.add_log("Přepnuto na ZDROJ: ESP32.", GREEN)
            else:
                self.add_log("ESP32 nenalezeno – zkontroluj USB nebo přepni zpět (L).", RED)
        else:
            self.local_mode = True
            self.add_log("Přepnuto na ZDROJ: LOKÁLNÍ (Python bez ESP32).", YELLOW)
            self.sync_local()

    # ---------------- Serial / Wi-Fi UDP ----------------
    def open_serial(self):
        if self.wifi_target:
            host, port = self.wifi_target
            try:
                self.ser = UdpBinPort(host, port)
                self.ser.send_cmd("SIM PING")
                self.add_log(f"Wi-Fi UDP připraveno ({host}:{port}, binární struktura {_UDP_PKT_SIZE} B)", GREEN)
            except Exception as e:
                self.ser = None
                self.add_log(f"Nelze otevřít UDP {host}:{port}: {e}", RED)
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            self.ser.write(b"SIM PING\n")  # Přepne ESP32 do režimu sim_viz.py
            self.add_log(f"Připojeno k {self.port} @ {self.baud} Bd", GREEN)
        except Exception as e:
            self.ser = None
            self.add_log(f"Nelze otevřít {self.port}: {e}", RED)

    def send(self, cmd):
        # Při SNAPSHOTu si zmrazíme PŮVODNÍ statickou mapu pro porovnání vedle AKTUALIZOVANÉ
        if cmd == "SIM SNAP" and self.state:
            self.orig_static_map = {
                "cands": [list(c) for c in self.state.get("sm_cands", [])],
                "walls": [list(w) for w in self.state.get("sm_walls", [])],
                "anchors": [list(a) for a in self.state.get("sm_anchors", [])],
            }
        elif cmd in ("SIM RESET", "SIM CLEAR", "SIM RESETMAP"):
            self.orig_static_map = None

        if self.local_mode:
            self.local_sim.handle_cmd(cmd)
            self.sync_local()
            return
        if not self.ser:
            self.add_log("ESP32 není připojeno – přepni na ZDROJ: PC (klávesa L).", RED)
            return
        try:
            if isinstance(self.ser, UdpBinPort):
                self.ser.send_cmd(cmd)
            else:
                self.ser.write((cmd + "\n").encode())
        except Exception as e:
            self.add_log(f"Chyba zápisu: {e}", RED)

    def read_serial(self):
        if not self.ser:
            return
        if isinstance(self.ser, UdpBinPort):
            raw_pkt = self.ser.recv_newest()
            if raw_pkt is not None:
                st, log_seq, last_log = unpack_sim_wifi_packet(raw_pkt)
                if st is not None:
                    if log_seq != self.last_udp_log_seq and last_log:
                        self.last_udp_log_seq = log_seq
                        col = RED if (last_log.startswith("POZOR") or last_log.startswith("BACHA") or last_log.startswith("VYŘAZENA")) else (
                              YELLOW if ("PŘEPLÁNOVÁNÍ" in last_log or last_log.startswith("ZASEKNUTÍ")) else (
                              GREEN if ("KOTVY" in last_log or "NOVÁ SVÍČKA" in last_log or "MAPA AKTUALIZ" in last_log) else TEXT))
                        self.add_log(last_log, col)
                    self.on_state(st)
            return

        try:
            n = self.ser.in_waiting
            if n:
                self.rx_buf += self.ser.read(n)
        except Exception as e:
            self.add_log(f"Chyba čtení: {e}", RED)
            self.ser = None
            self.rx_buf = b""
            self.waiting_real = False
            return

        # Ochrana proti starému backlogu v rx_buf
        if len(self.rx_buf) > 131072:
            nl = self.rx_buf.rfind(b"\n", 0, len(self.rx_buf) - 16384)
            if nl >= 0:
                self.rx_buf = self.rx_buf[nl + 1:]

        newest_sim = None
        while b"\n" in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b"\n", 1)
            line = line.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("{"):
                if '"log"' in line:
                    try:
                        msg = json.loads(line)
                        if "log" in msg:
                            txt = msg["log"]
                            col = RED if (txt.startswith("POZOR") or txt.startswith("BACHA") or txt.startswith("VYŘAZENA")) else (
                                  YELLOW if ("PŘEPLÁNOVÁNÍ" in txt or txt.startswith("ZASEKNUTÍ")) else TEXT)
                            self.add_log(txt, col)
                    except json.JSONDecodeError:
                        pass
                elif '"sim":1' in line:
                    newest_sim = line
            elif line.startswith("#"):
                self.add_log(line, DIM)

        # Zpracuj jen NEJNOVĚJŠÍ stavový snímek (maximální svižnost bez zpoždění!)
        if newest_sim is not None:
            try:
                msg = json.loads(newest_sim)
                if msg.get("sim") == 1:
                    self.on_state(msg)
            except json.JSONDecodeError:
                pass

    def on_state(self, st):
        prev = self.state
        self.state = st
        self.last_rx = time.time()
        self.waiting_real = False
        if "field" in st:
            fw, fh = st["field"]
            if (fw, fh) != (self.field_w_mm, self.field_h_mm):
                self.field_w_mm, self.field_h_mm = float(fw), float(fh)
                self.update_field_geometry()
        rx, ry, _ = st["robot"]
        if st["step"] == 0:
            self.trail = [(rx, ry)]
        elif self.trail and math.hypot(self.trail[-1][0] - rx, self.trail[-1][1] - ry) > 500.0:
            self.trail = [(rx, ry)]
        elif not self.trail or (abs(self.trail[-1][0] - rx) > 1 or abs(self.trail[-1][1] - ry) > 1):
            self.trail.append((rx, ry))
        if st["state"] == "DONE" and self.auto:
            self.auto = False
        if prev is None:
            self.add_log("Stav přijat.", GREEN)

    def add_log(self, txt, col=TEXT):
        self.logs.append((time.strftime("%H:%M:%S"), txt, col))
        self.logs = self.logs[-60:]

    # ---------------- Geometrie hřiště ----------------
    def update_field_geometry(self):
        avail_w = WIN_W - PANEL_W - 60
        avail_h = WIN_H - 60
        self.s = min(avail_w / self.field_w_mm, avail_h / self.field_h_mm)
        self.fw_px = self.field_w_mm * self.s
        self.fh_px = self.field_h_mm * self.s
        self.fx0 = WIN_W - 30 - self.fw_px
        self.fy0 = 30

    def w2s(self, x, y):
        return (int(self.fx0 + x * self.s), int(self.fy0 + (self.field_h_mm - y) * self.s))

    def s2w(self, sx, sy):
        return ((sx - self.fx0) / self.s, self.field_h_mm - (sy - self.fy0) / self.s)

    def in_field(self, pos):
        return (self.fx0 <= pos[0] <= self.fx0 + self.fw_px) and (self.fy0 <= pos[1] <= self.fy0 + self.fh_px)

    # ---------------- Kreslení ----------------
    def draw_dashed(self, col, a, b, dash=10, width=2):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        if L < 1:
            return
        n = max(1, int(L // dash))
        for i in range(0, n, 2):
            p1 = (a[0] + dx * i / n, a[1] + dy * i / n)
            p2 = (a[0] + dx * min(i + 1, n) / n, a[1] + dy * min(i + 1, n) / n)
            pygame.draw.line(self.scr, col, p1, p2, width)

    def draw_arrow(self, col, a, b, width=2, head=9):
        pygame.draw.line(self.scr, col, a, b, width)
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        if L < 4:
            return
        ux, uy = dx / L, dy / L
        nx, ny = -uy, ux
        p1 = (b[0] - ux * head + nx * head * 0.55, b[1] - uy * head + ny * head * 0.55)
        p2 = (b[0] - ux * head - nx * head * 0.55, b[1] - uy * head - ny * head * 0.55)
        pygame.draw.polygon(self.scr, col, [b, p1, p2])

    def draw_field(self):
        st = self.state
        r = pygame.Rect(int(self.fx0), int(self.fy0), int(self.fw_px), int(self.fh_px))
        pygame.draw.rect(self.scr, FIELD_BG, r)
        for gx in range(0, int(self.field_w_mm) + 1, 500):
            pygame.draw.line(self.scr, GRID, self.w2s(gx, 0), self.w2s(gx, self.field_h_mm), 1)
            t = self.f_s.render(f"{gx}", True, DIM)
            self.scr.blit(t, (self.w2s(gx, 0)[0] - 10, r.bottom + 4))
        for gy in range(0, int(self.field_h_mm) + 1, 500):
            pygame.draw.line(self.scr, GRID, self.w2s(0, gy), self.w2s(self.field_w_mm, gy), 1)
            t = self.f_s.render(f"{gy}", True, DIM)
            self.scr.blit(t, (r.left - 38, self.w2s(0, gy)[1] - 8))
        pygame.draw.rect(self.scr, WHITE, r, 3)
        dims = self.f_s.render(f"{int(self.field_w_mm)} × {int(self.field_h_mm)} mm   |   kolečko na svíčce = otoč stěnu, prostřední klik / W = změň typ", True, DIM)
        self.scr.blit(dims, (r.left, r.top - 20))

        if not st:
            t = self.f_big.render("Čekám na data z ESP32…", True, YELLOW)
            self.scr.blit(t, t.get_rect(center=r.center))
            return

        # Stěny (bílé 300 mm desky s tmavým okrajem)
        wall_w = max(5, int(22 * self.s))
        for w in st.get("walls", []):
            a, b = self.w2s(w[0], w[1]), self.w2s(w[2], w[3])
            pygame.draw.line(self.scr, (20, 24, 28), a, b, wall_w + 3)
            pygame.draw.line(self.scr, WHITE, a, b, wall_w)

        # Živý náhled z LiDARu
        for lv in st.get("live", []):
            p = self.w2s(lv[0], lv[1])
            pygame.draw.circle(self.scr, MAGENTA, p, 9, 2)
            pygame.draw.line(self.scr, MAGENTA, (p[0] - 5, p[1]), (p[0] + 5, p[1]), 1)
            pygame.draw.line(self.scr, MAGENTA, (p[0], p[1] - 5), (p[0], p[1] + 5), 1)

        # Stopa robota
        if len(self.trail) > 1:
            pts = [self.w2s(x, y) for x, y in self.trail]
            pygame.draw.lines(self.scr, (110, 150, 255), False, pts, 2)

        target = st.get("target", -1)
        rx, ry, rh = st["robot"]
        rp = self.w2s(rx, ry)

        # Svíčky + nájezdové šipky (38 cm → 20 cm)
        for c in st.get("cands", []):
            cid, cx, cy, wx, wy, ext, ctype = c
            p = self.w2s(cx, cy)
            wp = self.w2s(wx, wy)
            # Bod 20 cm (hašicí pozice uvnitř kruhu)
            dx, dy = wx - cx, wy - cy
            d = math.hypot(dx, dy)
            ex = cx + (dx / d * 280.0 if d > 1 else 0.0)
            ey = cy + (dy / d * 280.0 if d > 1 else -280.0)
            ep = self.w2s(ex, ey)

            zone = max(4, int(400 * self.s))
            if not ext:
                pygame.draw.circle(self.scr, (60, 88, 68), p, zone, 1)
            if cid == target:
                pygame.draw.circle(self.scr, YELLOW, p, 20, 3)

            # Nájezdová šipka: waypoint (38 cm) -> bod 20 cm -> směrem do svíčky
            if not ext:
                acol = YELLOW if cid == target else ACCENT
                self.draw_arrow(acol, wp, ep, width=3 if cid == target else 2, head=9)
                pygame.draw.circle(self.scr, acol, wp, 5, 2)  # začátek šipky (38 cm)
                pygame.draw.circle(self.scr, ORANGE, ep, 4)   # konec dojezdu v kruhu (20 cm)
            else:
                pygame.draw.circle(self.scr, (90, 100, 100), wp, 4, 1)

            rad = max(7, int(25 * self.s))
            if ext:
                pygame.draw.circle(self.scr, (95, 95, 95), p, rad)
                pygame.draw.line(self.scr, RED, (p[0] - rad, p[1] - rad), (p[0] + rad, p[1] + rad), 2)
                pygame.draw.line(self.scr, RED, (p[0] - rad, p[1] + rad), (p[0] + rad, p[1] - rad), 2)
            else:
                pygame.draw.circle(self.scr, (15, 15, 15), p, rad)
                pygame.draw.circle(self.scr, ORANGE, (p[0], p[1] - rad - 4), 5)
                pygame.draw.circle(self.scr, YELLOW, (p[0], p[1] - rad - 4), 2)
            lab = self.f_b.render(f"#{cid}", True, WHITE)
            self.scr.blit(lab, (p[0] + rad + 4, p[1] - 10))
            tl = self.f_s.render(TYPE_CZ.get(ctype, "?"), True, DIM)
            self.scr.blit(tl, (p[0] + rad + 4, p[1] + 8))

        # Plánovaná trasa k aktuálnímu cíli (včetně případného VIA objízdného bodu)
        state = st["state"]
        via = st.get("via", [0, 0, 0])
        if target != -1:
            twx, twy = st["twp"]
            twp_s = self.w2s(twx, twy)
            tc = next((c for c in st["cands"] if c[0] == target), None)
            if via[0] == 1 and state in ("TURN_TO_VIA", "DRIVE_TO_VIA"):
                vp = self.w2s(via[1], via[2])
                self.draw_dashed(ACCENT, rp, vp, 10, 3)
                self.draw_dashed(YELLOW, vp, twp_s, 10, 2)
                pygame.draw.circle(self.scr, ACCENT, vp, 7, 2)
                self.scr.blit(self.f_s.render("VIA", True, ACCENT), (vp[0] + 8, vp[1] - 8))
            elif state in ("TURN_TO_WP", "DRIVE_TO_WP"):
                self.draw_dashed(YELLOW, rp, twp_s, 12, 3)
            elif state in ("TURN_TO_CANDLE", "APPROACH_CANDLE", "EXTINGUISH") and tc:
                self.draw_dashed(ORANGE, rp, self.w2s(tc[1], tc[2]), 8, 3)

        # Start (duch) + robot
        sx, sy, sh = st["start"]
        self.draw_robot(sx, sy, sh, ghost=True)
        self.draw_robot(rx, ry, rh, ghost=False, blowing=(state == "BACK_OFF"))

        if self.place_mode:
            t = self.f_b.render("Klikni na hřiště: robot se přichytí k nejbližší hraně", True, YELLOW)
            self.scr.blit(t, (r.left + 10, r.top + 8))

    def draw_robot(self, x, y, h, ghost=False, blowing=False):
        c = self.w2s(x, y)
        rad = max(10, int(110 * self.s))
        hr = math.radians(h)
        fx, fy = math.sin(hr), -math.cos(hr)
        rx_, ry_ = math.cos(hr), math.sin(hr)
        if ghost:
            pygame.draw.circle(self.scr, (90, 100, 130), c, rad, 1)
            pygame.draw.line(self.scr, (90, 100, 130), c, (c[0] + fx * rad, c[1] + fy * rad), 1)
            return
        surf = pygame.Surface((rad * 4, rad * 4), pygame.SRCALPHA)
        pygame.draw.circle(surf, (*ROBOT_C, 150), (rad * 2, rad * 2), rad)
        self.scr.blit(surf, (c[0] - rad * 2, c[1] - rad * 2))
        pygame.draw.circle(self.scr, (170, 200, 255), c, rad, 2)
        for side in (-1, 1):
            wc = (c[0] + rx_ * side * rad * 0.8, c[1] + ry_ * side * rad * 0.8)
            a = (wc[0] - fx * rad * 0.35, wc[1] - fy * rad * 0.35)
            b = (wc[0] + fx * rad * 0.35, wc[1] + fy * rad * 0.35)
            pygame.draw.line(self.scr, (20, 20, 20), a, b, max(4, rad // 4))
        pygame.draw.circle(self.scr, (240, 240, 240), c, max(3, rad // 4))
        tip = (c[0] + fx * rad * 1.5, c[1] + fy * rad * 1.5)
        pygame.draw.line(self.scr, YELLOW, c, tip, 3)
        l = (tip[0] - fx * 9 + rx_ * 6, tip[1] - fy * 9 + ry_ * 6)
        rr = (tip[0] - fx * 9 - rx_ * 6, tip[1] - fy * 9 - ry_ * 6)
        pygame.draw.polygon(self.scr, YELLOW, [tip, l, rr])

    def wrap(self, text, font, width):
        words, lines, cur = text.split(" "), [], ""
        for w in words:
            t = (cur + " " + w).strip()
            if font.size(t)[0] <= width:
                cur = t
            else:
                if cur:
                    lines.append(cur)
                cur = w
        if cur:
            lines.append(cur)
        return lines

    def draw_panel(self, mouse):
        pygame.draw.rect(self.scr, PANEL_BG, (0, 0, PANEL_W, WIN_H))
        t = self.f_big.render("SIMULÁTOR MISE", True, ACCENT)
        self.scr.blit(t, (20, 18))
        if self.local_mode:
            ct = self.f_s.render("LOKÁLNÍ (Python / bez ESP32)", True, YELLOW)
        else:
            conn_ok = self.ser is not None and (time.time() - self.last_rx) < 1.5
            link_tag = "Wi-Fi" if self.wifi_target else "USB"
            ct = self.f_s.render(f"ESP32 {link_tag} {'online' if conn_ok else 'offline'}  ({self.port})", True, GREEN if conn_ok else RED)
        self.scr.blit(ct, (PANEL_W - ct.get_width() - 20, 26))

        st = self.state
        mode = st["mode"] if st else "?"
        self.btn_auto.label = f"AUTO: {'ZAP' if self.auto else 'VYP'}"
        self.btn_auto.active = self.auto
        self.btn_mode.label = f"REŽIM: {'LIDAR' if mode == 'LIDAR' else 'MANUÁL'}"
        self.btn_place.active = self.place_mode
        self.btn_type.label = f"NOVÁ: {TYPE_CZ[self.add_type].upper()}"
        self.btn_source.label = "ZDROJ: PC" if self.local_mode else "ZDROJ: ESP32"
        self.btn_source.active = self.local_mode
        real_on = bool(st and st.get("real", 0))
        scale_val = st.get("scale", 0.5) if st else 0.5
        self.btn_real.label = f"ROBOT: {'ZAP' if real_on else 'VYP'}"
        self.btn_real.active = real_on and not self.local_mode
        self.btn_scale.label = f"MĚŘ.: {scale_val:.1f}×"
        self.btn_scale.active = abs(scale_val - 0.5) < 0.05
        if st:
            self.btn_step.label = "▶  " + st.get("next", "DALŠÍ KROK").upper()
        for b in self.buttons:
            b.draw(self.scr, self.f_b if not b.big else self.f_big, self.f_s, b.rect.collidepoint(mouse))

        y = self.panel_info_y
        pygame.draw.line(self.scr, (60, 66, 78), (20, y - 8), (PANEL_W - 20, y - 8), 1)
        if st:
            rows = [
                ("Stav", STATE_CZ.get(st["state"], st["state"])),
                ("Krok", f"{st['step']}"),
                ("Zhasnuto", f"{st['done']} / {st['total']}"),
                ("Robot", f"x={st['robot'][0]:.0f}  y={st['robot'][1]:.0f}  úhel={st['robot'][2]:.1f}°"),
            ]
            if mode == "LIDAR":
                rows.append(("LiDAR", f"{st.get('fps', 0):.1f} Hz, skenů {st.get('scans', 0)}, vidí {len(st.get('live', []))} svíček"))
                fi = st.get("field_info")
                if fi and len(fi) >= 4:
                    fenv, flock, fconf, fth = fi
                    ename = FIELD_ENV_NAMES[fenv] if 0 <= fenv < len(FIELD_ENV_NAMES) else "?"
                    ltag = "ZAMČ." if flock else "HLEDÁ"
                    rows.append(("Pole", f"{self.field_w_mm/1000:.2f}×{self.field_h_mm/1000:.2f}m {ename} [{ltag} {fconf}%]"))
                if self.free_loc:
                    rows.append(("Pohyb [L]", "AKTIVNÍ (360° + kotvy)"))
            if not self.local_mode:
                if st.get("rbcx", 0):
                    rows.append(("RBCX", f"OK | gyro={st.get('ryaw', 0):.1f}° | ujeto={st.get('rdist', 0):.0f} mm"))
                else:
                    rows.append(("RBCX", "odpojeno (krok jen virtuálně)"))
            for k, v in rows:
                self.scr.blit(self.f.render(k + ":", True, DIM), (20, y))
                self.scr.blit(self.f_b.render(v, True, TEXT), (120, y))
                y += 23
            y += 6
            self.scr.blit(self.f.render("Poslední příkaz pro RBCX (UART):", True, DIM), (20, y))
            y += 23
            box = pygame.Rect(20, y, PANEL_W - 40, 38)
            pygame.draw.rect(self.scr, (10, 12, 14), box, border_radius=6)
            pygame.draw.rect(self.scr, (0, 150, 190), box, 1, border_radius=6)
            cmd = st.get("cmd", "-")
            self.scr.blit(self.f_mono.render(cmd, True, GREEN), (32, y + 6))
            y += 48

        src_name = "Python" if self.local_mode else "ESP32"
        self.scr.blit(self.f_b.render(f"Průběh mise ({src_name}):", True, ACCENT), (20, y))
        y += 22
        radar_h = 258
        radar_top = WIN_H - radar_h - 10
        log_h = max(72, radar_top - y - 10)
        log_area = pygame.Rect(16, y, PANEL_W - 32, log_h)
        pygame.draw.rect(self.scr, (16, 18, 22), log_area, border_radius=6)
        lines = []
        for ts, txt, col in self.logs:
            wrapped = self.wrap(txt, self.f_s, log_area.width - 70)
            for i, wl in enumerate(wrapped):
                lines.append((ts if i == 0 else "", wl, col))
        max_lines = (log_area.height - 8) // 17
        ly = log_area.top + 4
        for ts, wl, col in lines[-max_lines:]:
            if ts:
                self.scr.blit(self.f_s.render(ts, True, DIM), (log_area.left + 6, ly))
            self.scr.blit(self.f_s.render(wl, True, col), (log_area.left + 64, ly))
            ly += 17

        # Tři mapy vedle sebe: POLE 360° (okolí + rám pole) | PŮVODNÍ (SNAPSHOT) | AKTUAL. (ŽIVĚ)
        gap = 6
        third_w = (PANEL_W - 32 - 2 * gap) // 3
        self.draw_field_overview_map(
            pygame.Rect(16, radar_top, third_w, radar_h),
            st,
        )
        self.draw_dual_static_maps(
            pygame.Rect(16 + third_w + gap, radar_top, third_w, radar_h),
            pygame.Rect(16 + 2 * (third_w + gap), radar_top, third_w, radar_h),
            st,
        )

    def draw_field_overview_map(self, rect, st):
        """Náhled detekce hrací plochy (jako field_viz.py): surové 360° body + rám napasovaného pole."""
        pygame.draw.rect(self.scr, (14, 20, 26), rect, border_radius=8)
        pygame.draw.rect(self.scr, (60, 82, 98), rect, 1, border_radius=8)

        fi = st.get("field_info") if st else None
        if fi and len(fi) >= 4:
            fenv, flock, fconf, _ = fi
            ename = FIELD_ENV_NAMES[fenv] if 0 <= fenv < len(FIELD_ENV_NAMES) else "?"
            lcol = GREEN if flock else YELLOW
            title = f"POLE 360° ({fconf}%)"
            sub = f"{self.field_w_mm/1000:.2f}×{self.field_h_mm/1000:.2f}m {ename}"
        else:
            lcol = ACCENT
            title = "POLE 360°"
            sub = "čekám na ESP32"
        self.scr.blit(self.f_s.render(title, True, lcol), (rect.left + 8, rect.top + 5))

        inner = pygame.Rect(rect.left + 6, rect.top + 24, rect.width - 12, rect.height - 46)
        pygame.draw.rect(self.scr, (12, 18, 22), inner, border_radius=4)
        pygame.draw.rect(self.scr, (46, 62, 74), inner, 1, border_radius=4)

        fraw = st.get("field_raw", []) if st else []
        dists = sorted(math.hypot(float(fraw[i]), float(fraw[i + 1])) for i in range(0, len(fraw) - 1, 2))
        p90 = dists[int(len(dists) * 0.90)] if dists else 2600.0
        max_r = max(2500.0, max(self.field_w_mm, self.field_h_mm) * 0.82, min(4000.0, p90 * 1.12))

        sc = min(inner.width - 10, inner.height - 10) / (2.0 * max_r)
        cx, cy = inner.centerx, inner.centery + 8

        def r2s(lx, ly):
            return int(cx + lx * sc), int(cy - ly * sc)

        # Mřížka po 1 m
        for m in range(1, int(max_r // 1000) + 2):
            rp = int(m * 1000.0 * sc)
            if rp > 6 and rp < inner.width:
                pygame.draw.circle(self.scr, (28, 40, 50), (cx, cy), rp, 1)
        pygame.draw.line(self.scr, (28, 40, 50), (inner.left + 1, cy), (inner.right - 1, cy), 1)
        pygame.draw.line(self.scr, (28, 40, 50), (cx, inner.top + 1), (cx, inner.bottom - 1), 1)

        # Rám napasovaného pole převedený do souřadnic aktuálního robota
        rob_x, rob_y, rob_h = st["robot"] if st else (self.field_w_mm * 0.5, 150.0, 0.0)
        hr = math.radians(rob_h)
        cs, sn = math.cos(hr), math.sin(hr)

        def w2r(wx, wy):
            dx, dy = wx - rob_x, wy - rob_y
            return dx * cs - dy * sn, dx * sn + dy * cs

        corners_w = [(0.0, 0.0), (self.field_w_mm, 0.0),
                     (self.field_w_mm, self.field_h_mm), (0.0, self.field_h_mm)]
        corners_s = [r2s(*w2r(wx, wy)) for wx, wy in corners_w]
        self.scr.set_clip(inner)
        pygame.draw.polygon(self.scr, (60, 220, 125), corners_s, 2)
        pygame.draw.line(self.scr, ACCENT, corners_s[0], corners_s[1], 3)

        # Surové 360° body: žluté uvnitř pole, šedofialové vně pole (odfiltrované okolí)
        for i in range(0, len(fraw) - 1, 2):
            lx, ly = float(fraw[i]), float(fraw[i + 1])
            wx = rob_x + lx * cs + ly * sn
            wy = rob_y - lx * sn + ly * cs
            inside = (120.0 <= wx <= self.field_w_mm - 120.0 and 120.0 <= wy <= self.field_h_mm - 120.0)
            col = YELLOW if inside else (155, 120, 175)
            p = r2s(lx, ly)
            pygame.draw.circle(self.scr, col, p, 2)

        # Robot uprostřed
        pygame.draw.circle(self.scr, ROBOT_C, (cx, cy), 5)
        pygame.draw.circle(self.scr, WHITE, (cx, cy), 5, 1)
        pygame.draw.line(self.scr, YELLOW, (cx, cy), (cx, cy - 11), 2)
        self.scr.set_clip(None)

        self.scr.blit(self.f_s.render(sub, True, DIM), (rect.left + 8, rect.bottom - 18))

    def _draw_one_static_map(self, rect, title, title_col, cands, walls, anchors,
                             loc_pose, raw_pts, bounds, empty_msg=None):
        pygame.draw.rect(self.scr, (14, 22, 18), rect, border_radius=8)
        pygame.draw.rect(self.scr, (60, 82, 72), rect, 1, border_radius=8)
        self.scr.blit(self.f_s.render(title, True, title_col), (rect.left + 8, rect.top + 5))

        inner = pygame.Rect(rect.left + 6, rect.top + 24, rect.width - 12, rect.height - 30)
        pygame.draw.rect(self.scr, (20, 34, 26), inner, border_radius=4)
        pygame.draw.rect(self.scr, (48, 72, 58), inner, 1, border_radius=4)

        min_x, max_x, min_y, max_y = bounds
        span_x = max(1200.0, max_x - min_x)
        span_y = max(1200.0, max_y - min_y)
        sc = min((inner.width - 12) / span_x, (inner.height - 12) / span_y)
        mid_x = 0.5 * (min_x + max_x)
        mid_y = 0.5 * (min_y + max_y)

        def m2s(wx, wy):
            return int(inner.centerx + (wx - mid_x) * sc), int(inner.centery - (wy - mid_y) * sc)

        # Čtvercová mřížka po 500 mm (jako spodní statická mapa v lidar_viz.py)
        gx0 = int(math.floor(min_x / 500.0)) * 500
        gx1 = int(math.ceil(max_x / 500.0)) * 500
        gy0 = int(math.floor(min_y / 500.0)) * 500
        gy1 = int(math.ceil(max_y / 500.0)) * 500
        for gx in range(gx0, gx1 + 1, 500):
            px, _ = m2s(gx, 0)
            if inner.left < px < inner.right:
                pygame.draw.line(self.scr, (52, 82, 66) if gx == 0 else (34, 54, 42),
                                 (px, inner.top), (px, inner.bottom), 1)
        for gy in range(gy0, gy1 + 1, 500):
            _, py = m2s(0, gy)
            if inner.top < py < inner.bottom:
                pygame.draw.line(self.scr, (52, 82, 66) if gy == 0 else (34, 54, 42),
                                 (inner.left, py), (inner.right, py), 1)

        if empty_msg:
            msg = self.f_s.render(empty_msg, True, DIM)
            self.scr.blit(msg, msg.get_rect(center=inner.center))
            return

        # 1. Slabá zlatá síť kotev
        if len(anchors) >= 2:
            for i in range(len(anchors)):
                for j in range(i + 1, len(anchors)):
                    p1 = m2s(anchors[i][0], anchors[i][1])
                    p2 = m2s(anchors[j][0], anchors[j][1])
                    if inner.collidepoint(p1) or inner.collidepoint(p2):
                        pygame.draw.line(self.scr, (78, 86, 46), p1, p2, 1)
            for a in anchors:
                ap = m2s(a[0], a[1])
                if inner.collidepoint(ap):
                    pygame.draw.polygon(self.scr, (180, 150, 55),
                                        [(ap[0], ap[1] - 3), (ap[0] + 3, ap[1]),
                                         (ap[0], ap[1] + 3), (ap[0] - 3, ap[1])], 1)

        # 2. Živé body LiDARu (jen v pravé aktualizované mapě)
        loc_x, loc_y, loc_deg = loc_pose
        if raw_pts:
            rad = math.radians(loc_deg)
            cs, sn = math.cos(rad), math.sin(rad)
            for i in range(0, len(raw_pts) - 1, 2):
                lx, ly = float(raw_pts[i]), float(raw_pts[i + 1])
                wx = loc_x + lx * cs + ly * sn
                wy = loc_y - lx * sn + ly * cs
                px, py = m2s(wx, wy)
                if inner.collidepoint(px, py):
                    self.scr.blit(self._dot_surf(), (px - 2, py - 2))

        # 3. Stěny
        for w in walls:
            a = m2s(w[0], w[1])
            b = m2s(w[2], w[3])
            if inner.collidepoint(a) or inner.collidepoint(b):
                pygame.draw.line(self.scr, WHITE, a, b, 2)

        # 4. Svíčky + nájezdové šipky + počet potvrzení (hits)
        for idx, c in enumerate(cands):
            cp = m2s(c[0], c[1])
            if not inner.collidepoint(cp):
                continue
            if len(c) >= 5:
                wp = m2s(c[3], c[4])
                pygame.draw.line(self.scr, ACCENT, wp, cp, 2)
                pygame.draw.circle(self.scr, ACCENT, wp, 2)
            pygame.draw.circle(self.scr, ORANGE, cp, 5)
            pygame.draw.circle(self.scr, YELLOW, cp, 2)
            hits_txt = f" ({c[5]}×)" if (len(c) >= 6 and raw_pts) else ""
            lbl = self.f_s.render(f"#{idx+1}{hits_txt}", True, TEXT)
            self.scr.blit(lbl, (cp[0] + 6, cp[1] - 7))

        # 5. Start (0,0) + robot
        sp = m2s(0.0, 0.0)
        if inner.collidepoint(sp):
            pygame.draw.circle(self.scr, (110, 125, 140), sp, 5, 1)
        rp = m2s(loc_x, loc_y)
        if inner.collidepoint(rp):
            hr = math.radians(loc_deg)
            fx, fy = math.sin(hr), -math.cos(hr)
            pygame.draw.circle(self.scr, ROBOT_C, rp, 6)
            pygame.draw.circle(self.scr, WHITE, rp, 6, 1)
            pygame.draw.line(self.scr, YELLOW, rp, (int(rp[0] + fx * 12), int(rp[1] + fy * 12)), 2)

    def draw_dual_static_maps(self, rect_left, rect_right, st):
        fps = float(st.get("fps", 0.0)) if st else 0.0
        sm_pose = st.get("sm_pose", [0.0, 0.0, 0.0, 0, 0, 0.0]) if st else [0.0, 0.0, 0.0, 0, 0, 0.0]
        loc_x, loc_y, loc_deg = float(sm_pose[0]), float(sm_pose[1]), float(sm_pose[2])
        anc_locked = bool(sm_pose[3]) if len(sm_pose) > 3 else False
        loc_conf = float(sm_pose[5]) if len(sm_pose) > 5 else 0.0

        sm_cands = st.get("sm_cands", []) if st else []
        sm_walls = st.get("sm_walls", []) if st else []
        sm_anchors = st.get("sm_anchors", []) if st else []
        raw_pts = st.get("raw", []) if st else []

        # Společné hranice pro obě mapy (přizpůsobené většímu poli do 2,8 m)
        xs = [0.0, loc_x, -1250.0, 1250.0]
        ys = [-200.0, loc_y, 2800.0]
        for c in sm_cands:
            xs.append(float(c[0])); ys.append(float(c[1]))
        if self.orig_static_map:
            for c in self.orig_static_map["cands"]:
                xs.append(float(c[0])); ys.append(float(c[1]))
        bounds = (min(xs) - 220.0, max(xs) + 220.0, min(ys) - 180.0, max(ys) + 220.0)

        if self.local_mode:
            self._draw_one_static_map(rect_left, "PŮVODNÍ (SNAPSHOT)", DIM, [], [], [], (0, 0, 0), [], bounds, "Režim PC")
            self._draw_one_static_map(rect_right, "AKTUALIZOVANÁ (ŽIVĚ)", DIM, [], [], [], (0, 0, 0), [], bounds, "Režim PC")
            return

        # Levá mapa: původní statická mapa ze startovního SNAPSHOTu
        if self.orig_static_map and self.orig_static_map["cands"]:
            self._draw_one_static_map(
                rect_left,
                f"PŮVODNÍ ({len(self.orig_static_map['cands'])} cílů)",
                YELLOW,
                self.orig_static_map["cands"],
                self.orig_static_map["walls"],
                self.orig_static_map["anchors"],
                (0.0, 0.0, 0.0),
                [],
                bounds,
            )
        else:
            self._draw_one_static_map(
                rect_left, "PŮVODNÍ (čeká)", DIM, [], [], [], (0.0, 0.0, 0.0), [], bounds, "Stiskni SNAPSHOT (S)"
            )

        # Pravá mapa: živě aktualizovaná statická mapa z ESP32 + kotvy + aktuální body
        r_title = f"AKTUAL. {int(loc_conf*100)}% | {fps:.1f}Hz"
        self._draw_one_static_map(
            rect_right,
            r_title,
            ACCENT if anc_locked else YELLOW,
            sm_cands,
            sm_walls,
            sm_anchors,
            (loc_x, loc_y, loc_deg),
            raw_pts,
            bounds,
        )

    def _dot_surf(self):
        if not hasattr(self, "_cached_dot"):
            self._cached_dot = pygame.Surface((4, 4), pygame.SRCALPHA)
            pygame.draw.circle(self._cached_dot, (0, 220, 255, 220), (2, 2), 2)
        return self._cached_dot

    # ---------------- Události ----------------
    def press(self, b):
        if b is self.btn_auto:
            self.auto = not self.auto
            self.last_auto = 0.0
        elif b is self.btn_mode:
            mode = self.state["mode"] if self.state else "MANUAL"
            self.send("SIM MODE " + ("MANUAL" if mode == "LIDAR" else "LIDAR"))
            self.trail = []
        elif b is self.btn_source:
            self.toggle_source()
        elif b is self.btn_real:
            real_on = bool(self.state and self.state.get("real", 0))
            self.send(f"SIM REAL {0 if real_on else 1}")
        elif b is self.btn_scale:
            sc = self.state.get("scale", 0.5) if self.state else 0.5
            self.send(f"SIM SCALE {1.0 if sc < 0.75 else 0.5:.1f}")
        elif b is self.btn_hz:
            self.lidar_hz_idx = (self.lidar_hz_idx + 1) % len(self.lidar_hz_modes)
            hz = self.lidar_hz_modes[self.lidar_hz_idx]
            self.btn_hz.label = "HZ: AUTO" if hz == 0 else f"HZ: {hz} Hz"
            self.send(f"SIM LIDAR_HZ {hz}")
        elif b is self.btn_stop:
            self.auto = False
            self.waiting_real = False
            self.send("SIM STOP")
        elif b is self.btn_type:
            self.add_type = (self.add_type + 1) % 3
        elif b is self.btn_place:
            self.place_mode = not self.place_mode
        elif b.cmd:
            if b is self.btn_reset:
                self.auto = False
                self.free_loc = False
            self.send(b.cmd)

    def handle_click(self, pos, button):
        for b in self.buttons:
            if b.rect.collidepoint(pos) and button == 1:
                self.press(b)
                return
        if not self.in_field(pos):
            return
        wx, wy = self.s2w(*pos)
        if self.place_mode and button == 1:
            self.send(f"SIM PLACE {wx:.0f} {wy:.0f}")
            self.place_mode = False
        elif button == 1:
            self.send(f"SIM ADD {wx:.0f} {wy:.0f} {self.add_type} 180")
        elif button == 2:
            self.send(f"SIM TYPE {wx:.0f} {wy:.0f}")
        elif button == 3:
            self.send(f"SIM DEL {wx:.0f} {wy:.0f}")
        elif button == 4:
            self.send(f"SIM WROT {wx:.0f} {wy:.0f} -15")
        elif button == 5:
            self.send(f"SIM WROT {wx:.0f} {wy:.0f} 15")

    def run(self):
        running = True
        last_ping = 0.0
        while running:
            mouse = pygame.mouse.get_pos()
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    running = False
                elif ev.type == pygame.MOUSEBUTTONDOWN:
                    self.handle_click(ev.pos, ev.button)
                elif ev.type == pygame.KEYDOWN:
                    k = ev.key
                    if k == pygame.K_ESCAPE:
                        if self.place_mode:
                            self.place_mode = False
                        else:
                            running = False
                    elif k == pygame.K_SPACE:
                        self.send("SIM STEP")
                    elif k == pygame.K_a:
                        self.press(self.btn_auto)
                    elif k == pygame.K_r:
                        self.press(self.btn_reset)
                    elif k == pygame.K_m:
                        self.press(self.btn_mode)
                    elif k == pygame.K_s:
                        self.send("SIM SNAP")
                    elif k == pygame.K_t:
                        self.send("SIM AIM")
                    elif k == pygame.K_p:
                        self.place_mode = not self.place_mode
                    elif k == pygame.K_q:
                        self.send("SIM ROT -5")
                    elif k == pygame.K_e:
                        self.send("SIM ROT 5")
                    elif k == pygame.K_l:
                        self.free_loc = not self.free_loc
                        if self.free_loc:
                            self.auto = False
                        self.send(f"SIM LIVE_LOC {1 if self.free_loc else 0}")
                    elif k == pygame.K_z:
                        self.toggle_source()
                    elif k == pygame.K_b:
                        self.press(self.btn_real)
                    elif k == pygame.K_k:
                        self.press(self.btn_scale)
                    elif k == pygame.K_h:
                        self.press(self.btn_hz)
                    elif k == pygame.K_x:
                        self.press(self.btn_stop)
                    elif k == pygame.K_1:
                        self.add_type = 0
                    elif k == pygame.K_2:
                        self.add_type = 1
                    elif k == pygame.K_3:
                        self.add_type = 2
                    elif k == pygame.K_w and self.in_field(mouse):
                        wx, wy = self.s2w(*mouse)
                        self.send(f"SIM TYPE {wx:.0f} {wy:.0f}")

            if not self.local_mode:
                self.read_serial()
            now = time.time()
            if self.auto and not self.waiting_real and now - self.last_auto >= self.auto_period:
                self.last_auto = now
                if not self.local_mode and self.state and self.state.get("real", 0) and self.state.get("rbcx", 0):
                    self.waiting_real = True
                self.send("SIM STEP")
            if not self.local_mode and self.ser and (self.state is None or (isinstance(self.ser, UdpBinPort) and now - self.last_rx > 1.0)) and now - last_ping > 0.6:
                last_ping = now
                self.send("SIM PING")

            self.scr.fill(BG)
            self.draw_field()
            self.draw_panel(mouse)
            pygame.display.flip()
            self.clock.tick(60)

        if self.ser:
            self.ser.close()
        pygame.quit()


if __name__ == "__main__":
    SimViz().run()
