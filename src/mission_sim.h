#pragma once
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include "d200_types.h"
#include "robot_uart_protocol.h"
#include "wifi_protocol.h"

// ============================================================
//  mission_sim.h
//  Krokový simulátor mise hašení svíček – VŠE SE POČÍTÁ NA ESP32.
//  PC (sim_viz.py) jen zobrazuje stav a posílá příkazy "SIM ...".
//
//  Souřadnice hřiště (svět):  X doprava 0..2400 mm, Y nahoru 0..3500 mm
//  Úhel robota (heading):     kompasový, 0° = +Y, kladný = DOPRAVA (jako gyro na RBCX)
//  Souřadnice robota:         X doprava, Y dopředu (stejně jako LidarPoint)
//
//  Stěny a nájezdová šipka:
//    - TARGET_SOLO   (0): volná svíčka bez stěn
//    - TARGET_WALL   (1): 1 rovná deska 300 mm (150 mm za svíčkou)
//    - TARGET_CORNER (2): L-roh ze 2 kolmých desek 300 mm (150 mm od obou stěn)
//    - Nájezdový bod (waypoint): konec šipky 380 mm od svíčky v otevřeném směru
//    - Hašicí bod (v kruhu 400 mm): 200 mm od svíčky po šipce dovnitř
// ============================================================

namespace Sim {

constexpr float FIELD_W_MM        = 2400.0f;
constexpr float FIELD_H_MM        = 3500.0f;
constexpr float WAYPOINT_DIST_MM  = 380.0f;   // začátek nájezdové šipky (okraj kruhu)
constexpr float EXTINGUISH_DIST_MM = 280.0f;  // bezpečný dojezd dovnitř kruhu (28 cm od středu svíčky)
constexpr float BACKOFF_MM        = 200.0f;   // couvnutí po hašení (zpět na okraj kruhu)
constexpr float WALL_LEN_MM       = 300.0f;   // šířka soutěžní desky
constexpr float WALL_OFFSET_MM    = 150.0f;   // vzdálenost svíčky od stěny
constexpr float ROBOT_RADIUS_MM   = 110.0f;
constexpr float START_EDGE_MM     = 150.0f;
constexpr float CANDLE_CLEAR_MM   = 240.0f;   // větší odstup trasy od ostatních svíček (24 cm)
constexpr float WALL_CLEAR_MM     = 175.0f;   // bezpečnější odstup trasy od stěny
// Po kalibraci MOTOR_MAX_TICKS_PER_SEC = 2500 tps (~0.27 m/s):
constexpr float TURN_SPEED_PCT       = 95.0f;  // plná rychlost otáčení (~2375 tps)
constexpr float TURN_FINE_SPEED_PCT  = 45.0f;  // jemné dotočení < 25°
constexpr float DRIVE_SPEED_PCT      = 90.0f;  // běžný přejezd po poli
constexpr float LONG_DRIVE_SPEED_PCT = 100.0f; // dlouhý přejezd (> 500 mm)
constexpr float APPROACH_SPEED_PCT   = 75.0f;  // finální dojezd s LiDAR korekcí
constexpr uint32_t EXTINGUISH_MS  = 2500;
constexpr int   MAX_CANDLES       = 4;
constexpr int   MAX_WALLS         = 8;
constexpr int   MAX_BANNED_OBS    = 8;
constexpr int   MAX_STUCK_TRIES   = 5;        // po 5 zaseknutích u jedné svíčky ji vyřaď a hledej jinou!

enum class Mode : uint8_t { MANUAL = 0, LIDAR = 1 };

enum class State : uint8_t {
    READY = 0,          // vyber nejbližší svíčku (+ případný objízdný bod VIA)
    TURN_TO_VIA,        // otoč se k objízdnému bodu kolem stěny/svíčky
    DRIVE_TO_VIA,       // dojeď k objízdnému bodu
    TURN_TO_WP,         // otoč se k nájezdovému bodu (konec šipky 38 cm)
    DRIVE_TO_WP,        // dojeď na nájezdový bod
    TURN_TO_CANDLE,     // natoč se po šipce přímo na svíčku
    APPROACH_CANDLE,    // dojeď po šipce dovnitř kruhu (na 20 cm od svíčky)
    EXTINGUISH,         // hašení (větrák + kývání)
    BACK_OFF,           // couvni o 20 cm zpět
    DONE
};

struct Pose { float x, y, h; };

struct WorldCandle {
    int   id;
    float x, y;          // střed svíčky
    float wpx, wpy;      // nájezdový bod (380 mm od svíčky)
    float wallDeg;       // otevřený směr nájezdu (0° = +Y, + = doprava)
    int   type;          // TargetType (SOLO / WALL / CORNER)
    bool  fixedWp;       // true = waypoint pevně dán stěnami
    bool  extinguished;
    int   failCount;     // kolikrát se robot zasekl / zastavil před překážkou u této svíčky
    int   lastFailStep;  // ochrana proti dvojímu započtení v jednom kroku
    uint8_t wpRealignCount; // kolikrát jsme u této svíčky přejeli na upřesněný 45° nájezd L-rohu
};

struct WorldWall {
    int   candleId;      // ID svíčky, ke které stěna patří (0 = obecná)
    float x1, y1, x2, y2;
};

// Příkaz pro reálný podvozek RBCX vygenerovaný krokem simulátoru
struct Action {
    uint8_t cmd;
    float   angleDeg;
    float   distMm;
    float   speedPct;
    bool    presnyDojezd;  // true = použít uzavřenou smyčku LiDARu 90°/1m -> 28 cm
};

// ---------- Geometrické pomocníky ----------
inline float norm360(float a) {
    a = fmodf(a, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a;
}
inline float angleDiff(float target, float current) {   // (-180, 180], + = doprava
    float d = fmodf(target - current, 360.0f);
    if (d > 180.0f) d -= 360.0f;
    if (d <= -180.0f) d += 360.0f;
    return d;
}
inline float bearingDeg(float fromX, float fromY, float toX, float toY) {
    return norm360(atan2f(toX - fromX, toY - fromY) * 180.0f / (float)M_PI);
}
inline void robotToWorld(const Pose& p, float rx, float ry, float& wx, float& wy) {
    float h = p.h * (float)M_PI / 180.0f;
    float c = cosf(h), s = sinf(h);
    wx = p.x + rx * c + ry * s;
    wy = p.y - rx * s + ry * c;
}
inline void worldToRobot(const Pose& p, float wx, float wy, float& outRx, float& outRy) {
    float h = p.h * (float)M_PI / 180.0f;
    float c = cosf(h), s = sinf(h);
    float dx = wx - p.x;
    float dy = wy - p.y;
    outRx = dx * c - dy * s;
    outRy = dx * s + dy * c;
}
inline float pointSegDist(float px, float py, float ax, float ay, float bx, float by) {
    float dx = bx - ax, dy = by - ay;
    float l2 = dx * dx + dy * dy;
    float t = (l2 > 1e-6f) ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return hypotf(px - (ax + t * dx), py - (ay + t * dy));
}
inline float cross2(float ax, float ay, float bx, float by) { return ax * by - ay * bx; }
inline float segSegDist(float a1x, float a1y, float a2x, float a2y,
                        float b1x, float b1y, float b2x, float b2y) {
    float d1 = cross2(a2x - a1x, a2y - a1y, b1x - a1x, b1y - a1y);
    float d2 = cross2(a2x - a1x, a2y - a1y, b2x - a1x, b2y - a1y);
    float d3 = cross2(b2x - b1x, b2y - b1y, a1x - b1x, a1y - b1y);
    float d4 = cross2(b2x - b1x, b2y - b1y, a2x - b1x, a2y - b1y);
    if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0))) return 0.0f;
    float m = pointSegDist(a1x, a1y, b1x, b1y, b2x, b2y);
    m = fminf(m, pointSegDist(a2x, a2y, b1x, b1y, b2x, b2y));
    m = fminf(m, pointSegDist(b1x, b1y, a1x, a1y, a2x, a2y));
    m = fminf(m, pointSegDist(b2x, b2y, a1x, a1y, a2x, a2y));
    return m;
}
inline const char* typeName(int t) {
    switch (t) {
        case TARGET_WALL:   return "u stěny";
        case TARGET_CORNER: return "v rohu";
        default:            return "volná";
    }
}

// ============================================================
class MissionSim {
public:
    void begin() {
        _mode = Mode::MANUAL;
        loadDemoCandles();
        place(_fieldW * 0.5f, 0.0f);
        logf("Simulátor připraven (MANUÁL, 4 svíčky se stěnami). Klikni DALŠÍ KROK.");
    }

    // ---------- Sjednocená detekce hrací plochy (z FieldDetector na ESP32) ----------
    void setDetectedField(float wMm, float hMm, float startX, float startY, float startH,
                          uint8_t envType, float conf, bool locked) {
        if (wMm < 1000.0f || hMm < 1000.0f) return;
        _fieldW = wMm;
        _fieldH = hMm;
        _fieldStartX = startX;
        _fieldStartY = startY;
        _fieldStartH = norm360(startH);
        _fieldEnv = envType;
        _fieldConf = conf;
        _fieldLocked = locked;
        _hasDetectedField = true;
    }

    void resetDetectedField() {
        _fieldW = FIELD_W_MM;
        _fieldH = FIELD_H_MM;
        _fieldEnv = 0;
        _fieldConf = 0.0f;
        _fieldLocked = false;
        _hasDetectedField = false;
    }

    float getFieldW() const { return _fieldW; }
    float getFieldH() const { return _fieldH; }
    void  getCurrentPose(float& x, float& y, float& h) const { x = _pose.x; y = _pose.y; h = _pose.h; }

    // ---------- Data z LiDARu (souřadnice robota pro mini-radar) ----------
    void setLiveTargets(const TargetDetail* t, int n, float fps, uint32_t scans) {
        _liveCount = (n < MAX_CANDLES) ? n : MAX_CANDLES;
        for (int i = 0; i < _liveCount; i++) _live[i] = t[i];
        _lidarFps = fps;
        _lidarScans = scans;
    }

    // ---------- Data z kumulativní statické mapy GlobalFieldMap + kotev RobotLocalizer ----------
    void setStaticMapTargets(const TargetDetail* t, int n, uint32_t mapUpdates,
                             bool anchorsLocked, int anchorPairs, float locConf,
                             float locX = 0.0f, float locY = 0.0f, float locDeg = 0.0f,
                             const float* ancX = nullptr, const float* ancY = nullptr, int ancN = 0) {
        _staticCount = (n < MAX_CANDLES) ? n : MAX_CANDLES;
        for (int i = 0; i < _staticCount; i++) _staticMapTargets[i] = t[i];
        _staticMapUpdates = mapUpdates;
        _anchorsLocked = anchorsLocked;
        _anchorPairs = anchorPairs;
        _locConf = locConf;
        _locX = locX;
        _locY = locY;
        _locDeg = locDeg;
        _ancCount = (ancN > MAX_CANDLES) ? MAX_CANDLES : ancN;
        for (int i = 0; i < _ancCount; i++) {
            _ancX[i] = ancX ? ancX[i] : 0.0f;
            _ancY[i] = ancY ? ancY[i] : 0.0f;
        }
    }

    // Helper: nahradí stěny pro danou svíčku 'cid' novými ze statické mapy
    void replaceWallsForCandle(int cid, const TargetDetail& src) {
        int writeIdx = 0;
        for (int i = 0; i < _wallCount; i++) {
            if (_walls[i].candleId != cid) {
                if (writeIdx != i) _walls[writeIdx] = _walls[i];
                writeIdx++;
            }
        }
        _wallCount = writeIdx;

        for (int w = 0; w < src.wall_count && _wallCount < MAX_WALLS; w++) {
            WorldWall& ww = _walls[_wallCount++];
            ww.candleId = cid;
            robotToWorld(_start, src.walls[w].x1, src.walls[w].y1, ww.x1, ww.y1);
            robotToWorld(_start, src.walls[w].x2, src.walls[w].y2, ww.x2, ww.y2);
        }
    }

    // Aktualizuje virtuální pozici podle SKUTEČNĚ ujeté dráhy a kalibrovaného gyra z RBCX
    void applyRealMotion(uint8_t cmd, float realDistMm, float gyroDeg, bool gyroOk) {
        if (gyroOk) {
            _pose.h = norm360(_start.h + gyroDeg);
        }
        if (cmd == CMD_JED_MM && _scale > 0.05f) {
            float worldMm = realDistMm / _scale;
            float hr = _pose.h * (float)M_PI / 180.0f;
            _pose.x = constrain(_poseBeforeAction.x + sinf(hr) * worldMm, 30.0f, _fieldW - 30.0f);
            _pose.y = constrain(_poseBeforeAction.y + cosf(hr) * worldMm, 30.0f, _fieldH - 30.0f);
        }
        _dirty = true;
    }

    void applyExtraBackoff(float realDistMm, float gyroDeg, bool gyroOk) {
        if (gyroOk) {
            _pose.h = norm360(_start.h + gyroDeg);
        }
        if (_scale > 0.05f) {
            float worldMm = realDistMm / _scale;
            float hr = _pose.h * (float)M_PI / 180.0f;
            _pose.x = constrain(_pose.x + sinf(hr) * worldMm, 30.0f, _fieldW - 30.0f);
            _pose.y = constrain(_pose.y + cosf(hr) * worldMm, 30.0f, _fieldH - 30.0f);
        }
        _dirty = true;
    }

    // Převod ze souřadnic hřiště zpět do souřadnic startu (pro trvalé zabanování vyřazené svíčky v GlobalFieldMap)
    void worldToStartRel(float wx, float wy, float& outSx, float& outSy) const {
        float h = _start.h * (float)M_PI / 180.0f;
        float c = cosf(h), s = sinf(h);
        float dx = wx - _start.x;
        float dy = wy - _start.y;
        outSx = dx * c - dy * s;
        outSy = dx * s + dy * c;
    }

    bool popPendingBanStartRel(float& outSx, float& outSy) {
        if (!_hasPendingBan) return false;
        _hasPendingBan = false;
        outSx = _pendingBanSx;
        outSy = _pendingBanSy;
        return true;
    }

    void clearBannedObstacles() {
        _bannedObsCount = 0;
        _hasPendingBan = false;
    }

    bool isDone() const { return _state == State::DONE; }
    int  candleCount() const { return _candleCount; }
    bool isModeLidar() const { return _mode == Mode::LIDAR; }
    bool lastSnapOk() const { return _lastSnapOk; }

    // Započítá zaseknutí u aktuální cílové svíčky; při 5. zaseknutí svíčku vyřadí, pojede k jiné a bude hledat novou!
    void recordTargetStuck(const char* reason) {
        if (_target >= 0 && _target < _candleCount) {
            WorldCandle& c = _candles[_target];
            if (c.lastFailStep != _stepNo) {
                c.failCount++;
                c.lastFailStep = _stepNo;
            }
            if (c.failCount >= MAX_STUCK_TRIES) {
                int badId = c.id;
                float badX = c.x, badY = c.y;

                // 1. Zapamatuj fyzickou překážku, aby přes ni neplánoval přímou čáru k jiným svíčkám
                if (_bannedObsCount < MAX_BANNED_OBS) {
                    _bannedObsX[_bannedObsCount] = badX;
                    _bannedObsY[_bannedObsCount] = badY;
                    _bannedObsCount++;
                }
                // 2. Pošli souřadnice do GlobalFieldMap & BoxDetectoru k trvalému vyřazení a hledání nové svíčky
                worldToStartRel(badX, badY, _pendingBanSx, _pendingBanSy);
                _hasPendingBan = true;

                // 3. Smaž stěny patřící k vyřazené svíčce i samotnou svíčku ze seznamu cílů
                int wWrite = 0;
                for (int w = 0; w < _wallCount; w++) {
                    if (_walls[w].candleId != badId) {
                        if (wWrite != w) _walls[wWrite] = _walls[w];
                        wWrite++;
                    }
                }
                _wallCount = wWrite;
                for (int i = _target; i < _candleCount - 1; i++) _candles[i] = _candles[i + 1];
                _candleCount--;

                logf("VYŘAZENA SVÍČKA #%d (5x zaseknutí u překážky)! Jedu k jiné a hledám novou svíčku!", badId);
                strcpy(_lastCmd, "VYRAZENA -> JINA");
                _state = State::READY;
                _target = -1;
                _hasVia = false;
                _dirty = true;
                return;
            }
            logf("ZASEKNUTÍ %d/%d u svíčky #%d: %s", c.failCount, MAX_STUCK_TRIES, c.id, reason);
        } else {
            logf("%s", reason);
        }
        _state = State::READY;
        _target = -1;
        _hasVia = false;
        strcpy(_lastCmd, "REPLAN (překážka)");
        _dirty = true;
    }

    void triggerReplan(const char* reason) {
        recordTargetStuck(reason);
    }

    // Zkontroluje, zda aktualizovaná mapa neukázala stěnu v aktuální trase ke svíčce -> automatické přeplánování!
    void recheckPlanAfterMapUpdate(int newlyAdded) {
        if (_state == State::DONE && remaining() > 0) {
            _state = State::READY;
            _target = -1;
            _hasVia = false;
            logf("PŘEPLÁNOVÁNÍ: v mapě přibyla další nezhasnutá svíčka – pokračuji v misi!");
            _dirty = true;
            return;
        }
        if (_target < 0 || _target >= _candleCount) return;
        const WorldCandle& tc = _candles[_target];

        // 1. Jsme těsně před svíčkou (TURN_TO_CANDLE / APPROACH_CANDLE) — nestojí mezi námi nově zjištěná stěna
        //    nebo se svíčka zblízka upřesnila z 1 stěny na L-roh (posun nájezdu o ~45°)?
        if (_state == State::TURN_TO_CANDLE || _state == State::APPROACH_CANDLE) {
            bool blockedByWall = false;
            for (int w = 0; w < _wallCount; w++) {
                if (segSegDist(_pose.x, _pose.y, tc.x, tc.y,
                               _walls[w].x1, _walls[w].y1, _walls[w].x2, _walls[w].y2) < 115.0f) {
                    blockedByWall = true;
                    break;
                }
            }
            if (blockedByWall) {
                recordTargetStuck("u svíčky zjištěna stěna v cestě – objedu ji z otevřené strany!");
                return;
            }
            if (tc.fixedWp) {
                float dWp = hypotf(_pose.x - tc.wpx, _pose.y - tc.wpy);
                float fromCandDeg = bearingDeg(tc.x, tc.y, _pose.x, _pose.y);
                float angErr = fabsf(angleDiff(fromCandDeg, tc.wallDeg));

                // L-roh (2 stěny): pokud jsme uvnitř dobré 60° výseče (±30°, s rezervou 32°), vůbec nepřejížděj!
                // Přesun na osu L-rohu proveď jen při velké odchylce (> 32° a > 170 mm) a max 1× na svíčku.
                if (tc.type == TARGET_CORNER && dWp > 170.0f && angErr > 32.0f &&
                    _candles[_target].wpRealignCount < 1) {
                    _candles[_target].wpRealignCount++;
                    float wx, wy;
                    waypointFor(_target, wx, wy);
                    if (segmentClear(_pose.x, _pose.y, wx, wy, _target)) {
                        _hasVia = false;
                        _state = State::TURN_TO_WP;
                        logf("L-ROH UPŘESNĚN (#%d): přejíždím na správný 45° nájezd (odchylka %.0f°, posun %.0f mm)!",
                             tc.id, angErr, dWp);
                        _dirty = true;
                        return;
                    }
                    bool hv = false;
                    float vx = 0, vy = 0, dist = 0;
                    if (planPathToWaypoint(_target, wx, wy, hv, vx, vy, dist) && hv) {
                        _hasVia = true;
                        _viaX = vx;
                        _viaY = vy;
                        _state = State::TURN_TO_VIA;
                        logf("L-ROH UPŘESNĚN (#%d): objíždím na správný 45° nájezd přes VIA (%.0f, %.0f)!",
                             tc.id, vx, vy);
                        _dirty = true;
                        return;
                    }
                    recordTargetStuck("L-roh upřesněn, ale přímý přesun na 45° nájezd blokován – přeplánuji!");
                    return;
                }

                if (dWp > 260.0f && angErr > 55.0f) {
                    recordTargetStuck("u svíčky zjištěna stěna v cestě – objedu ji z otevřené strany!");
                    return;
                }
            }
        }

        // 2. Chystáme se jet na nájezdovou šipku (TURN_TO_WP / DRIVE_TO_WP) — neblokuje trasu nová stěna/svíčka?
        if (_state == State::TURN_TO_WP || _state == State::DRIVE_TO_WP) {
            float wx, wy;
            waypointFor(_target, wx, wy);
            if (!segmentClear(_pose.x, _pose.y, wx, wy, _target)) {
                bool hv = false;
                float vx = 0, vy = 0, dist = 0;
                if (planPathToWaypoint(_target, wx, wy, hv, vx, vy, dist) && hv) {
                    _hasVia = true;
                    _viaX = vx;
                    _viaY = vy;
                    _state = State::TURN_TO_VIA;
                    logf("PŘEPLÁNOVÁNÍ: v trase je překážka – objedu ji přes bod VIA (%.0f, %.0f)!", vx, vy);
                    _dirty = true;
                } else if (_candles[_target].lastFailStep != _stepNo) {
                    // Započítej max. 1x za krok (žádné nekonečné cyklování READY <-> TURN_TO_WP na místě!)
                    recordTargetStuck("přímá trasa blokována a jednobodová objížďka nenalezena!");
                }
                return;
            }
            // Pokud se objevila nová výrazně bližší svíčka ještě před výjezdem
            if (newlyAdded > 0 && _state == State::TURN_TO_WP) {
                float curD = hypotf(wx - _pose.x, wy - _pose.y);
                for (int i = 0; i < _candleCount; i++) {
                    if (i == _target || _candles[i].extinguished) continue;
                    float nwx, nwy;
                    waypointFor(i, nwx, nwy);
                    if (hypotf(nwx - _pose.x, nwy - _pose.y) + 300.0f < curD) {
                        logf("PŘEPLÁNOVÁNÍ: objevena bližší svíčka #%d – měním pořadí!", _candles[i].id);
                        _state = State::READY;
                        _target = -1;
                        _hasVia = false;
                        _dirty = true;
                        return;
                    }
                }
            }
        }
    }

    // Aktualizace pozice robota (z kotev) + zpřesnění stěn/svíček a přidání nově objevených cílů za jízdy
    void syncFromStaticMap(bool hasAnchorPose, float locX, float locY, float locDeg, int kMatched, float errMm,
                           bool allowLargeJump = false) {
        if (_mode != Mode::LIDAR) return;

        if (hasAnchorPose) {
            float wx, wy;
            robotToWorld(_start, locX, locY, wx, wy);
            float wh = norm360(_start.h + locDeg);

            float dPos = hypotf(wx - _pose.x, wy - _pose.y);
            float dAng = fabsf(angleDiff(wh, _pose.h));
            bool okRange = allowLargeJump ? true : (dPos <= 650.0f && dAng <= 28.0f);
            if (okRange && (dPos >= 15.0f || dAng >= 1.5f)) {
                _pose.x = constrain(wx, 30.0f, _fieldW - 30.0f);
                _pose.y = constrain(wy, 30.0f, _fieldH - 30.0f);
                _pose.h = wh;
                if (dPos >= 40.0f || dAng >= 3.5f) {
                    logf("KOTVY (%d cíle, chyba %.0f mm): pozice srovnána o %.0f mm / %.1f°.",
                         kMatched, errMm, dPos, dAng);
                }
                _dirty = true;
            }
        }

        // 1. Zpřesnění existujících nezhasnutých svíček (včetně stěn a nájezdového bodu)
        // 2. Automatické přidání nově objevených svíček z GlobalFieldMap (max 4, rozestup >= 600 mm)
        // 3. Pokud nová svíčka z AKTUAL. nevyhovuje aktuální startovní hraně (2.4 m vs 3.5 m),
        //    zkusíme přepnout rozložení hřiště tak, aby se dovnitř vešly VŠECHNY svíčky!
        int newlyAdded = 0;
        bool triedRefit = false;
        for (int s = 0; s < _staticCount; s++) {
            const TargetDetail& st = _staticMapTargets[s];
            float cx, cy, wpx, wpy;
            robotToWorld(_start, st.candle_x, st.candle_y, cx, cy);
            robotToWorld(_start, st.waypoint_x, st.waypoint_y, wpx, wpy);

            int matchIdx = -1;
            float bestD = 340.0f;
            for (int c = 0; c < _candleCount; c++) {
                float d = hypotf(_candles[c].x - cx, _candles[c].y - cy);
                if (d < bestD) { bestD = d; matchIdx = c; }
            }

            if (matchIdx >= 0) {
                WorldCandle& wc = _candles[matchIdx];
                if (wc.extinguished) {
                    // I u zhasnuté svíčky propíšeme nově odhalenou 2. stěnu (např. 1 stěna -> L-roh po couvnutí),
                    // aby se zobrazila na velké mapě a robot do té 2. stěny nenarazil při odjezdu k další svíčce!
                    if ((int)st.type > wc.type && st.wall_count > 0) {
                        wc.type = st.type;
                        replaceWallsForCandle(wc.id, st);
                        logf("MAPA AKTUALIZOVÁNA: zhasnutá svíčka #%d upřesněna na %s (%d stěn).",
                             wc.id, typeName(wc.type), st.wall_count);
                        _dirty = true;
                    }
                    continue;
                }
                bool typeChanged = (wc.type != (int)st.type);
                float posShift = hypotf(wc.x - cx, wc.y - cy);
                float wpShift = wc.fixedWp ? hypotf(wc.wpx - wpx, wc.wpy - wpy) : 0.0f;
                wc.x = constrain(cx, 50.0f, _fieldW - 50.0f);
                wc.y = constrain(cy, 50.0f, _fieldH - 50.0f);
                wc.type = st.type;
                if (st.type != TARGET_SOLO) {
                    // 60° výseč (±30°): pokud je nová šipka pořád v té samé dobré výseči a typ se nezměnil,
                    // waypointem nehýbeme — robot tak neoverthinkuje a nepopojíždí sem a tam po 5 cm!
                    float dirDeg = bearingDeg(cx, cy, wpx, wpy);
                    float dAngWp = wc.fixedWp ? fabsf(angleDiff(dirDeg, wc.wallDeg)) : 180.0f;
                    bool keepWp = wc.fixedWp && !typeChanged && (dAngWp <= 30.0f) && (wpShift <= 160.0f);
                    if (!keepWp) {
                        float dirRad = dirDeg * (float)M_PI / 180.0f;
                        wc.wallDeg = dirDeg;
                        wc.wpx = constrain(wc.x + sinf(dirRad) * WAYPOINT_DIST_MM, 60.0f, _fieldW - 60.0f);
                        wc.wpy = constrain(wc.y + cosf(dirRad) * WAYPOINT_DIST_MM, 60.0f, _fieldH - 60.0f);
                        wc.fixedWp = true;
                    }
                } else {
                    wc.fixedWp = false;
                }
                replaceWallsForCandle(wc.id, st);
                if (typeChanged || wpShift > 120.0f) {
                    logf("MAPA AKTUALIZOVÁNA: svíčka #%d -> %s (%d stěn).",
                         wc.id, typeName(wc.type), st.wall_count);
                    _dirty = true;
                } else if (posShift > 8.0f || wpShift > 12.0f) {
                    _dirty = true;
                }
            } else if (_candleCount < MAX_CANDLES) {
                bool strictlyOut = (cx < 40.0f || cx > _fieldW - 40.0f ||
                                    cy < 40.0f || cy > _fieldH - 40.0f);
                if (strictlyOut && !triedRefit && _staticCount >= 2) {
                    triedRefit = true;
                    if (tryRefitFieldForAllTargets()) {
                        // Přepočítáme novou polohu aktuální svíčky po přehození startovní hrany
                        robotToWorld(_start, st.candle_x, st.candle_y, cx, cy);
                        robotToWorld(_start, st.waypoint_x, st.waypoint_y, wpx, wpy);
                    }
                }

                // Rezerva +-250 mm pro 4. svíčku po případném refitu
                bool inField = (cx >= -250.0f && cx <= _fieldW + 250.0f &&
                                cy >= 30.0f   && cy <= _fieldH + 250.0f);
                float ccx = constrain(cx, 70.0f, _fieldW - 70.0f);
                float ccy = constrain(cy, 70.0f, _fieldH - 70.0f);
                float cwpx = constrain(wpx + (ccx - cx), 40.0f, _fieldW - 40.0f);
                float cwpy = constrain(wpy + (ccy - cy), 40.0f, _fieldH - 40.0f);

                bool tooClose = false;
                int closeId = -1;
                float closeDist = 9999.0f;
                for (int c = 0; c < _candleCount; c++) {
                    float d = hypotf(_candles[c].x - ccx, _candles[c].y - ccy);
                    if (d < 600.0f) {
                        tooClose = true;
                        if (d < closeDist) { closeDist = d; closeId = _candles[c].id; }
                    }
                }
                if (inField && !tooClose) {
                    float wdeg = bearingDeg(ccx, ccy, cwpx, cwpy);
                    addCandleRaw(ccx, ccy, st.type, wdeg, st.type != TARGET_SOLO, cwpx, cwpy);
                    replaceWallsForCandle(_candles[_candleCount - 1].id, st);
                    newlyAdded++;
                    logf("NOVÁ SVÍČKA #%d (%s) objevena v poli na (%.0f, %.0f) mm!",
                         _candles[_candleCount - 1].id, typeName(st.type), ccx, ccy);
                    _dirty = true;
                } else if (millis() - _lastSkipLogMs > 5000) {
                    _lastSkipLogMs = millis();
                    if (!inField) {
                        logf("SVÍČKA z AKTUAL. přeskočena: mimo pole (%.0f, %.0f) mm.", cx, cy);
                    } else {
                        logf("SVÍČKA z AKTUAL. přeskočena: moc blízko #%d (%.0f mm).", closeId, closeDist);
                    }
                }
            }
        }

        // Okamžitě zkontroluj, zda nová stěna/svíčka nevyžaduje změnu dalšího kroku!
        recheckPlanAfterMapUpdate(newlyAdded);
    }

    // Vrátí aktuální odhadovanou pozici robota vůči startu (pro fallback, když kotvy nejsou zamčené)
    void getPoseRelativeToStart(float& outRx, float& outRy, float& outDeg) const {
        float h = _start.h * (float)M_PI / 180.0f;
        float c = cosf(h), s = sinf(h);
        float dx = _pose.x - _start.x;
        float dy = _pose.y - _start.y;
        outRx = dx * c - dy * s;
        outRy = dx * s + dy * c;
        outDeg = norm360(_pose.h - _start.h);
    }

    // Surové 360° body celého okolí (včetně zdí, bot, diváků) pro náhledovou mapu pole v sim_viz.py
    void setFieldRawPreview(const LidarPoint* pts, int count, float minRangeMm = 130.0f, uint8_t minInt = 15) {
        _frawCount = 0;
        int validTotal = 0;
        for (int i = 0; i < count; i++) {
            if (pts[i].dist_mm >= minRangeMm && pts[i].intensity >= minInt) validTotal++;
        }
        int step = (validTotal > SIM_WIFI_MAX_FRAW) ? (validTotal + SIM_WIFI_MAX_FRAW - 1) / SIM_WIFI_MAX_FRAW : 1;
        int seen = 0;
        for (int i = 0; i < count && _frawCount < SIM_WIFI_MAX_FRAW; i++) {
            if (pts[i].dist_mm < minRangeMm || pts[i].intensity < minInt) continue;
            if ((seen++ % step) != 0) continue;
            _frawX[_frawCount] = (int16_t)lroundf(pts[i].x);
            _frawY[_frawCount] = (int16_t)lroundf(pts[i].y);
            _frawCount++;
        }
    }

    // Náhled surových bodů pro mini-radar vlevo dole v sim_viz.py (souřadnice robota)
    void setRawPreview(const LidarPoint* pts, int count, float maxRangeMm, bool fovLimited, float angleOffsetDeg) {
        _rawRangeMm = maxRangeMm;
        _rawFovLimited = fovLimited;
        _rawAngleOffset = angleOffsetDeg;
        _rawPreviewCount = 0;

        int validTotal = 0;
        for (int i = 0; i < count; i++) if (pts[i].valid) validTotal++;
        int step = (validTotal > 72) ? (validTotal + 71) / 72 : 1;
        int seen = 0;
        for (int i = 0; i < count && _rawPreviewCount < 72; i++) {
            if (!pts[i].valid) continue;
            if ((seen++ % step) != 0) continue;
            _rawX[_rawPreviewCount] = (int16_t)lroundf(pts[i].x);
            _rawY[_rawPreviewCount] = (int16_t)lroundf(pts[i].y);
            _rawPreviewCount++;
        }
    }

    bool isInField() const {
        return hypotf(_pose.x - _start.x, _pose.y - _start.y) > 20.0f;
    }

    // ---------- Příkazy z PC ----------
    bool handleLine(char* line) {
        if (strncmp(line, "SIM ", 4) != 0) return false;
        char* tok[6] = {nullptr};
        int n = 0;
        char* save = nullptr;
        for (char* p = strtok_r(line + 4, " ", &save); p && n < 6; p = strtok_r(nullptr, " ", &save)) {
            tok[n++] = p;
        }
        if (n == 0) return false;
        const char* c = tok[0];
        bool resetMap = false;

        if      (!strcmp(c, "STEP"))   step();
        else if (!strcmp(c, "RESET"))  { resetMission(); logf("Mise resetována na startovní pozici."); }
        else if (!strcmp(c, "MODE") && n >= 2) setMode(!strcmp(tok[1], "LIDAR") ? Mode::LIDAR : Mode::MANUAL);
        else if (!strcmp(c, "SNAP"))   snapshot();
        else if (!strcmp(c, "PLACE") && n >= 3) place(atof(tok[1]), atof(tok[2]));
        else if (!strcmp(c, "ROT") && n >= 2)   rotateStart(atof(tok[1]));
        else if (!strcmp(c, "AIM"))    aimStart();
        else if (!strcmp(c, "ADD") && n >= 3) {
            int t = (n >= 4) ? atoi(tok[3]) : TARGET_SOLO;
            float deg = (n >= 5) ? atof(tok[4]) : 180.0f;
            addCandle(atof(tok[1]), atof(tok[2]), t, deg);
        }
        else if (!strcmp(c, "TYPE") && n >= 3)  cycleCandleType(atof(tok[1]), atof(tok[2]));
        else if (!strcmp(c, "WROT") && n >= 4)  rotateCandleWall(atof(tok[1]), atof(tok[2]), atof(tok[3]));
        else if (!strcmp(c, "DEL") && n >= 3)   removeNearest(atof(tok[1]), atof(tok[2]));
        else if (!strcmp(c, "CLEAR"))  { _candleCount = 0; _wallCount = 0; resetMission(); logf("Mapa svíček vymazána."); }
        else if (!strcmp(c, "DEMO"))   { loadDemoCandles(); resetMission(); logf("Načteny 4 demo svíčky se stěnami."); }
        else if (!strcmp(c, "RESETMAP")) { resetMap = true; logf("Statická mapa LiDARu resetována."); }
        else if (!strcmp(c, "REAL") && n >= 2) {
            _realEnabled = (atoi(tok[1]) != 0);
            logf("Reálný robot RBCX: %s (měřítko %.2fx).", _realEnabled ? "ZAP" : "VYP", _scale);
        }
        else if (!strcmp(c, "SCALE") && n >= 2) {
            float sc = atof(tok[1]);
            _scale = constrain(sc, 0.1f, 2.0f);
            logf("Měřítko vzdáleností nastaveno na %.2fx (1 m -> %.0f mm).", _scale, 1000.0f * _scale);
        }
        else if (!strcmp(c, "STOP"))   { _pendingAction = Action{}; logf("STOP poslán do RBCX!"); }
        else if (!strcmp(c, "PING"))   { /* vynutí odeslání stavu */ }
        else logf("Neznámý příkaz: %s", c);

        _dirty = true;
        return resetMap;
    }

    // --- Propojení s fyzickým robotem RBCX v main.cpp ---
    bool  isRealEnabled() const { return _realEnabled; }
    float getScale() const      { return _scale; }

    bool takeAction(Action& out) {
        if (_pendingAction.cmd == CMD_NIC) return false;
        out = _pendingAction;
        _pendingAction = {CMD_NIC, 0.0f, 0.0f, 0.0f, false};
        return true;
    }

    bool takeGyroReset() {
        if (!_needsGyroReset) return false;
        _needsGyroReset = false;
        return true;
    }

    void setRbcxStatus(bool connected, bool gyroOk, float yawDeg, float distMm) {
        _rbcxOk = connected;
        _rbcxGyroOk = gyroOk;
        _rbcxYaw = yawDeg;
        _rbcxDist = distMm;
    }

    void addLog(const char* text) {
        logf("%s", text);
        _dirty = true;
    }

    void sendIfNeeded(Stream& out) {
        uint32_t now = millis();
        if (!_dirty && now - _lastSendMs < 120) return;
        _dirty = false;
        _lastSendMs = now;
        sendState(out);
    }

    // Naplní pevnou binární strukturu pro ultrarychlý 1-paketový UDP přenos přes Wi-Fi
    void fillWifiPacket(SimWifiPacket& p) const {
        memset(&p, 0, sizeof(p));
        p.magic     = SIM_WIFI_MAGIC;
        p.mode      = (_mode == Mode::LIDAR) ? 1 : 0;
        p.state     = (uint8_t)_state;
        p.done      = (uint8_t)(_candleCount - remaining());
        p.total     = (uint8_t)_candleCount;
        p.realOn    = _realEnabled ? 1 : 0;
        p.rbcxOk    = _rbcxOk ? 1 : 0;
        p.gyroOk    = _rbcxGyroOk ? 1 : 0;
        p.hasVia    = _hasVia ? 1 : 0;
        p.lfov180   = _rawFovLimited ? 1 : 0;
        p.ancLocked = _anchorsLocked ? 1 : 0;
        p.ancPairs  = (uint8_t)_anchorPairs;
        p.targetId  = (_target >= 0) ? (int8_t)_candles[_target].id : -1;
        p.step      = (uint16_t)_stepNo;
        p.scans     = (uint16_t)(_lidarScans & 0xFFFF);
        p.logSeq    = _logSeq;

        p.robotX = _pose.x;  p.robotY = _pose.y;  p.robotH = _pose.h;
        p.startX = _start.x; p.startY = _start.y; p.startH = _start.h;
        if (_target >= 0) waypointFor(_target, p.twpX, p.twpY);
        p.viaX   = _viaX;    p.viaY   = _viaY;
        p.scale  = _scale;
        p.ryaw   = _rbcxYaw;
        p.rdist  = _rbcxDist;
        p.fps    = _lidarFps;
        p.lrange = _rawRangeMm;
        p.loff   = _rawAngleOffset;

        p.locX    = _locX;
        p.locY    = _locY;
        p.locDeg  = _locDeg;
        p.locConf = _locConf;

        p.candCount = (uint8_t)((_candleCount < SIM_WIFI_MAX_CANDS) ? _candleCount : SIM_WIFI_MAX_CANDS);
        for (int i = 0; i < p.candCount; i++) {
            float wx, wy;
            waypointFor(i, wx, wy);
            p.cands[i].id   = (int8_t)_candles[i].id;
            p.cands[i].type = (uint8_t)_candles[i].type;
            p.cands[i].ext  = _candles[i].extinguished ? 1 : 0;
            p.cands[i].x    = (int16_t)lroundf(_candles[i].x);
            p.cands[i].y    = (int16_t)lroundf(_candles[i].y);
            p.cands[i].wpx  = (int16_t)lroundf(wx);
            p.cands[i].wpy  = (int16_t)lroundf(wy);
        }

        p.wallCount = (uint8_t)((_wallCount < SIM_WIFI_MAX_WALLS) ? _wallCount : SIM_WIFI_MAX_WALLS);
        for (int i = 0; i < p.wallCount; i++) {
            p.walls[i].x1 = (int16_t)lroundf(_walls[i].x1);
            p.walls[i].y1 = (int16_t)lroundf(_walls[i].y1);
            p.walls[i].x2 = (int16_t)lroundf(_walls[i].x2);
            p.walls[i].y2 = (int16_t)lroundf(_walls[i].y2);
        }

        // Statická mapa (GlobalFieldMap) — pokud se ještě ustaluje, předběžně použij živé TOP 4
        const TargetDetail* smSrc = (_staticCount > 0) ? _staticMapTargets : _live;
        int smN = (_staticCount > 0) ? _staticCount : _liveCount;
        if (smN > SIM_WIFI_MAX_CANDS) smN = SIM_WIFI_MAX_CANDS;
        p.smCandCount = (uint8_t)smN;
        int smW = 0;
        for (int i = 0; i < smN; i++) {
            p.smCands[i].x    = (int16_t)lroundf(smSrc[i].candle_x);
            p.smCands[i].y    = (int16_t)lroundf(smSrc[i].candle_y);
            p.smCands[i].wpx  = (int16_t)lroundf(smSrc[i].waypoint_x);
            p.smCands[i].wpy  = (int16_t)lroundf(smSrc[i].waypoint_y);
            p.smCands[i].type = (uint8_t)smSrc[i].type;
            p.smCands[i].hits = (uint16_t)((smSrc[i].hits < 65535) ? smSrc[i].hits : 65535);
            for (int w = 0; w < smSrc[i].wall_count && smW < SIM_WIFI_MAX_WALLS; w++) {
                p.smWalls[smW].x1 = (int16_t)lroundf(smSrc[i].walls[w].x1);
                p.smWalls[smW].y1 = (int16_t)lroundf(smSrc[i].walls[w].y1);
                p.smWalls[smW].x2 = (int16_t)lroundf(smSrc[i].walls[w].x2);
                p.smWalls[smW].y2 = (int16_t)lroundf(smSrc[i].walls[w].y2);
                smW++;
            }
        }
        p.smWallCount = (uint8_t)smW;

        p.ancCount = (uint8_t)((_ancCount < SIM_WIFI_MAX_CANDS) ? _ancCount : SIM_WIFI_MAX_CANDS);
        for (int i = 0; i < p.ancCount; i++) {
            p.anchors[i].x = (int16_t)lroundf(_ancX[i]);
            p.anchors[i].y = (int16_t)lroundf(_ancY[i]);
        }

        int rc = (_rawPreviewCount < SIM_WIFI_MAX_RAW) ? _rawPreviewCount : SIM_WIFI_MAX_RAW;
        p.rawCount = (uint8_t)rc;
        for (int i = 0; i < rc; i++) {
            p.rawXY[i * 2]     = _rawX[i];
            p.rawXY[i * 2 + 1] = _rawY[i];
        }

        p.fieldW         = (uint16_t)lroundf(_fieldW);
        p.fieldH         = (uint16_t)lroundf(_fieldH);
        p.fieldThetaCdeg = (int16_t)lroundf(-_fieldStartH * 100.0f);
        p.fieldEnv       = _fieldEnv;
        p.fieldLocked    = _fieldLocked ? 1 : 0;
        p.fieldConfPct   = (uint8_t)constrain((int)lroundf(_fieldConf * 100.0f), 0, 100);
        int frc = (_frawCount < SIM_WIFI_MAX_FRAW) ? _frawCount : SIM_WIFI_MAX_FRAW;
        p.fieldRawCount  = (uint8_t)frc;
        for (int i = 0; i < frc; i++) {
            p.fieldRawXY[i * 2]     = _frawX[i];
            p.fieldRawXY[i * 2 + 1] = _frawY[i];
        }

        strncpy(p.lastCmd, _lastCmd, sizeof(p.lastCmd) - 1);
        strncpy(p.lastLog, _lastLogLine, sizeof(p.lastLog) - 1);
    }

    bool consumeDirty() {
        if (!_dirty) return false;
        _dirty = false;
        return true;
    }

    void flushLogs(Stream& out) {
        for (int i = 0; i < _logCount; i++) {
            out.print(F("{\"log\":\""));
            out.print(_logs[i]);
            out.println(F("\"}"));
        }
        _logCount = 0;
    }

private:
    Mode  _mode = Mode::MANUAL;
    State _state = State::READY;
    float _fieldW = FIELD_W_MM;
    float _fieldH = FIELD_H_MM;
    float _fieldStartX = FIELD_W_MM * 0.5f;
    float _fieldStartY = START_EDGE_MM;
    float _fieldStartH = 0.0f;
    uint8_t _fieldEnv = 0;
    float _fieldConf = 0.0f;
    bool  _fieldLocked = false;
    bool  _hasDetectedField = false;
    Pose  _pose {1200.0f, START_EDGE_MM, 0.0f};
    Pose  _poseBeforeAction {1200.0f, START_EDGE_MM, 0.0f};
    Pose  _start {1200.0f, START_EDGE_MM, 0.0f};

    WorldCandle _candles[MAX_CANDLES];
    int _candleCount = 0;
    WorldWall _walls[MAX_WALLS];
    int _wallCount = 0;
    bool _wallsFromLidar = false;
    bool _lastSnapOk     = false;

    TargetDetail _live[MAX_CANDLES];
    int _liveCount = 0;
    TargetDetail _staticMapTargets[MAX_CANDLES];
    int _staticCount = 0;
    uint32_t _staticMapUpdates = 0;
    bool _anchorsLocked = false;
    int _anchorPairs = 0;
    float _locConf = 0.0f;
    float _locX = 0.0f, _locY = 0.0f, _locDeg = 0.0f;
    float _ancX[MAX_CANDLES] = {0};
    float _ancY[MAX_CANDLES] = {0};
    int _ancCount = 0;
    float _lidarFps = 0.0f;
    uint32_t _lidarScans = 0;

    // Náhled surových bodů pro mini-radar v sim_viz.py (souřadnice robota)
    int16_t _rawX[72];
    int16_t _rawY[72];
    int     _rawPreviewCount = 0;
    int16_t _frawX[SIM_WIFI_MAX_FRAW] = {0};
    int16_t _frawY[SIM_WIFI_MAX_FRAW] = {0};
    int     _frawCount = 0;
    float   _rawRangeMm      = 2800.0f;
    bool    _rawFovLimited   = true;
    float   _rawAngleOffset  = 180.0f;

    int _target = -1;
    bool _hasVia = false;
    float _viaX = 0.0f, _viaY = 0.0f;

    // Fyzické pozice vyřazených svíček (zůstávají jako překážky pro objížďku, ale už nejsou cílem)
    float _bannedObsX[MAX_BANNED_OBS] = {0};
    float _bannedObsY[MAX_BANNED_OBS] = {0};
    int   _bannedObsCount = 0;
    bool  _hasPendingBan = false;
    float _pendingBanSx = 0.0f, _pendingBanSy = 0.0f;

    uint16_t _cmdId = 0;
    int _stepNo = 0;
    char _lastCmd[48] = "-";

    char _logs[10][200];
    int _logCount = 0;
    uint16_t _logSeq = 0;
    char _lastLogLine[96] = "";

    bool _dirty = true;
    uint32_t _lastSendMs = 0;
    uint32_t _lastSkipLogMs = 0;

    // Propojení s reálným robotem RBCX (výchozí: poloviční vzdálenosti 0.5x!)
    bool   _realEnabled = true;
    float  _scale       = 0.5f;
    Action _pendingAction = {CMD_NIC, 0.0f, 0.0f, 0.0f, false};
    bool   _needsGyroReset = true;
    bool   _rbcxOk      = false;
    bool   _rbcxGyroOk  = false;
    float  _rbcxYaw     = 0.0f;
    float  _rbcxDist    = 0.0f;

    void logf(const char* fmt, ...) {
        char tmp[200];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(tmp, sizeof(tmp), fmt, ap);
        va_end(ap);
        for (char* p = tmp; *p; p++) if (*p == '"' || *p == '\\') *p = '\'';
        _logSeq++;
        strncpy(_lastLogLine, tmp, sizeof(_lastLogLine) - 1);
        _lastLogLine[sizeof(_lastLogLine) - 1] = '\0';
        if (_logCount < 10) {
            strcpy(_logs[_logCount], tmp);
            _logCount++;
        }
    }

    // ---------- Generování stěn a waypointu ze svíček (pro MANUÁL) ----------
    void rebuildManualWalls() {
        if (_wallsFromLidar) return;
        _wallCount = 0;
        for (int i = 0; i < _candleCount; i++) {
            WorldCandle& c = _candles[i];
            float rad = c.wallDeg * (float)M_PI / 180.0f;
            float ux = sinf(rad), uy = cosf(rad);        // otevřený směr ven
            float tx = cosf(rad), ty = -sinf(rad);       // kolmo doprava

            if (c.type == TARGET_WALL) {
                c.fixedWp = true;
                c.wpx = c.x + ux * WAYPOINT_DIST_MM;
                c.wpy = c.y + uy * WAYPOINT_DIST_MM;
                if (_wallCount < MAX_WALLS) {
                    float mx = c.x - ux * WALL_OFFSET_MM;
                    float my = c.y - uy * WALL_OFFSET_MM;
                    float half = WALL_LEN_MM * 0.5f;
                    _walls[_wallCount++] = {c.id, mx - tx * half, my - ty * half, mx + tx * half, my + ty * half};
                }
            } else if (c.type == TARGET_CORNER) {
                c.fixedWp = true;
                c.wpx = c.x + ux * WAYPOINT_DIST_MM;
                c.wpy = c.y + uy * WAYPOINT_DIST_MM;
                // Roh V je 150*sqrt(2) za svíčkou; dvě kolmé stěny 300 mm po +-45°
                float diag = WALL_OFFSET_MM * 1.41421356f;
                float vx = c.x - ux * diag;
                float vy = c.y - uy * diag;
                float a1 = (c.wallDeg - 45.0f) * (float)M_PI / 180.0f;
                float a2 = (c.wallDeg + 45.0f) * (float)M_PI / 180.0f;
                if (_wallCount < MAX_WALLS)
                    _walls[_wallCount++] = {c.id, vx, vy, vx + sinf(a1) * WALL_LEN_MM, vy + cosf(a1) * WALL_LEN_MM};
                if (_wallCount < MAX_WALLS)
                    _walls[_wallCount++] = {c.id, vx, vy, vx + sinf(a2) * WALL_LEN_MM, vy + cosf(a2) * WALL_LEN_MM};
            } else {
                c.fixedWp = false;
            }
        }
    }

    void loadDemoCandles() {
        // Realistický mix ze soutěže: 1x volná, 2x u stěny, 1x v L-rohu
        _wallsFromLidar = false;
        _candleCount = 0;
        _wallCount = 0;
        addCandleRaw(620,  1250, TARGET_SOLO,   180.0f, false, 0, 0);
        addCandleRaw(1820, 1550, TARGET_WALL,   210.0f, true,  0, 0);
        addCandleRaw(760,  2620, TARGET_CORNER, 135.0f, true,  0, 0);
        addCandleRaw(1760, 2980, TARGET_WALL,   250.0f, true,  0, 0);
        rebuildManualWalls();
    }

    void addCandleRaw(float x, float y, int type, float wallDeg, bool fixedWp, float wpx, float wpy) {
        if (_candleCount >= MAX_CANDLES) return;
        WorldCandle& c = _candles[_candleCount];
        c.id = _candleCount + 1;
        c.x = x; c.y = y;
        c.type = type;
        c.wallDeg = norm360(wallDeg);
        c.fixedWp = fixedWp;
        c.wpx = wpx; c.wpy = wpy;
        c.extinguished = false;
        c.failCount = 0;
        c.lastFailStep = -1;
        c.wpRealignCount = 0;
        _candleCount++;
    }

    void renumber() {
        for (int i = 0; i < _candleCount; i++) _candles[i].id = i + 1;
    }

    int findNearestCandle(float x, float y, float maxDist = 250.0f) const {
        int best = -1;
        for (int i = 0; i < _candleCount; i++) {
            float d = hypotf(_candles[i].x - x, _candles[i].y - y);
            if (d < maxDist) { maxDist = d; best = i; }
        }
        return best;
    }

    void addCandle(float x, float y, int type, float wallDeg) {
        if (_mode != Mode::MANUAL) { logf("Svíčky lze přidávat jen v režimu MANUÁL."); return; }
        if (_candleCount >= MAX_CANDLES) { logf("Maximum jsou 4 svíčky."); return; }
        _wallsFromLidar = false;
        x = constrain(x, 0.0f, _fieldW);
        y = constrain(y, 0.0f, _fieldH);
        type = constrain(type, 0, 2);
        addCandleRaw(x, y, type, wallDeg, type != TARGET_SOLO, 0, 0);
        rebuildManualWalls();
        resetMission();
        logf("Přidána svíčka #%d (%s) na (%.0f, %.0f) mm.", _candleCount, typeName(type), x, y);
    }

    void cycleCandleType(float x, float y) {
        if (_mode != Mode::MANUAL) return;
        int idx = findNearestCandle(x, y);
        if (idx < 0) return;
        _wallsFromLidar = false;
        _candles[idx].type = (_candles[idx].type + 1) % 3;
        rebuildManualWalls();
        resetMission();
        logf("Svíčka #%d přepnuta na: %s (směr %.0f°).", _candles[idx].id, typeName(_candles[idx].type), _candles[idx].wallDeg);
    }

    void rotateCandleWall(float x, float y, float delta) {
        if (_mode != Mode::MANUAL) return;
        int idx = findNearestCandle(x, y, 320.0f);
        if (idx < 0) return;
        if (_candles[idx].type == TARGET_SOLO) _candles[idx].type = TARGET_WALL;
        _wallsFromLidar = false;
        _candles[idx].wallDeg = norm360(_candles[idx].wallDeg + delta);
        rebuildManualWalls();
        resetMission();
    }

    void removeNearest(float x, float y) {
        int best = findNearestCandle(x, y);
        if (best < 0) return;
        for (int i = best; i < _candleCount - 1; i++) _candles[i] = _candles[i + 1];
        _candleCount--;
        renumber();
        if (!_wallsFromLidar) rebuildManualWalls();
        resetMission();
        logf("Svíčka odebrána, zbývá %d.", _candleCount);
    }

    void setMode(Mode m) {
        _mode = m;
        _candleCount = 0;
        _wallCount = 0;
        _wallsFromLidar = (m == Mode::LIDAR);
        if (m == Mode::LIDAR) _scale = 1.0f;  // Reálný LiDAR měří 1:1 v milimetrech (zapne i živé aktualizace mapy)
        resetMission();
        if (m == Mode::LIDAR) logf("Režim LIDAR (měřítko 1.0x): umísti robota a stiskni SNAPSHOT.");
        else { loadDemoCandles(); resetMission(); logf("Režim MANUÁL: klikáním přidávej svíčky i stěny."); }
    }

    // Najde nejlepší startovní hranu (kratší 2.4 m vs delší 3.5 m), pozici a úhel,
    // aby se do hřiště vešly VŠECHNY svíčky, stěny i waypointy ze statické mapy.
    bool autoFitStartFromTargets(const TargetDetail* src, int srcCount, float& outMinMargin, bool& outLongWall) {
        if (srcCount == 0) return false;

        // Shromáždíme všechny body soustavy v souřadnicích robota
        float px[32], py[32];
        int pc = 0;
        for (int i = 0; i < srcCount; i++) {
            const TargetDetail& t = src[i];
            if (pc < 32) { px[pc] = t.candle_x;   py[pc] = t.candle_y;   pc++; }
            if (pc < 32) { px[pc] = t.waypoint_x; py[pc] = t.waypoint_y; pc++; }
            for (int w = 0; w < t.wall_count; w++) {
                if (pc < 32) { px[pc] = t.walls[w].x1; py[pc] = t.walls[w].y1; pc++; }
                if (pc < 32) { px[pc] = t.walls[w].x2; py[pc] = t.walls[w].y2; pc++; }
            }
        }
        if (pc == 0) return false;

        const float MARGIN = 100.0f;
        bool  found = false;
        float bestScore = -1e9f;
        Pose  bestPose = _start;
        float bestMargin = -1e9f;
        bool  bestLong = false;

        // edge = 0: kratší spodní hrana (2.4 m, robot míří nahoru ~0°)
        // edge = 1: delší levá hrana (3.5 m, robot míří doprava ~90°)
        for (int edge = 0; edge < 2; edge++) {
            float baseH = (edge == 0) ? 0.0f : 90.0f;
            for (int dh = -50; dh <= 50; dh += 2) {
                float h = norm360(baseH + (float)dh);
                float hr = h * (float)M_PI / 180.0f;
                float c = cosf(hr), s = sinf(hr);

                float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
                for (int i = 0; i < pc; i++) {
                    float wx = px[i] * c + py[i] * s;
                    float wy = -px[i] * s + py[i] * c;
                    if (wx < minX) minX = wx;
                    if (wx > maxX) maxX = wx;
                    if (wy < minY) minY = wy;
                    if (wy > maxY) maxY = wy;
                }

                float sx, sy;
                if (edge == 0) {
                    // Spodní hrana (y = START_EDGE_MM), posouváme x tak, aby soustava byla uprostřed pole
                    sy = START_EDGE_MM;
                    float lo = START_EDGE_MM;
                    float hi = _fieldW - START_EDGE_MM;
                    // Rozsah sx, při kterém se vejde X s rezervou MARGIN
                    float fitLo = MARGIN - minX;
                    float fitHi = (_fieldW - MARGIN) - maxX;
                    float targetX = 0.5f * (_fieldW - (minX + maxX));
                    if (fitLo <= fitHi) {
                        sx = constrain(targetX, fmaxf(lo, fitLo), fminf(hi, fitHi));
                    } else {
                        sx = constrain(targetX, lo, hi);
                    }
                } else {
                    // Levá hrana (x = START_EDGE_MM), posouváme y tak, aby soustava byla uprostřed pole
                    sx = START_EDGE_MM;
                    float lo = START_EDGE_MM;
                    float hi = _fieldH - START_EDGE_MM;
                    float fitLo = MARGIN - minY;
                    float fitHi = (_fieldH - MARGIN) - maxY;
                    float targetY = 0.5f * (_fieldH - (minY + maxY));
                    if (fitLo <= fitHi) {
                        sy = constrain(targetY, fmaxf(lo, fitLo), fminf(hi, fitHi));
                    } else {
                        sy = constrain(targetY, lo, hi);
                    }
                }

                float mLeft   = sx + minX;
                float mRight  = _fieldW - (sx + maxX);
                float mBottom = sy + minY;
                float mTop    = _fieldH - (sy + maxY);
                float minMargin = fminf(fminf(mLeft, mRight), fminf(mBottom, mTop));

                // Preferuj řešení, které se celé vejde do pole (minMargin >= 0) s co menším natočením |dh|
                float score = (minMargin >= 0.0f ? 5000.0f : 0.0f)
                            + fminf(minMargin, 400.0f) * 2.0f
                            - fabsf((float)dh) * 14.0f
                            - (edge == 1 ? 30.0f : 0.0f); // mírná preference kratší hrany, když se obě vejdou stejně dobře

                if (score > bestScore) {
                    bestScore = score;
                    bestPose = {sx, sy, h};
                    bestMargin = minMargin;
                    bestLong = (edge == 1);
                    found = true;
                }
            }
        }

        if (found) {
            _start = bestPose;
            outMinMargin = bestMargin;
            outLongWall = bestLong;
        }
        return found;
    }

    // Za jízdy: pokud nově objevená svíčka z AKTUAL. nevyhovuje původně zvolené startovní hraně
    // (např. start byl na kratší 2.4 m stěně, ale reálně to je delší 3.5 m stěna), zkusí znovu
    // napasovat celé hřiště a beze ztráty stavu přemapuje robota, zhasnuté/aktivní svíčky i stěny.
    bool tryRefitFieldForAllTargets() {
        if (_staticCount < 2) return false;
        Pose oldStart = _start;

        // Spočítáme současnou rezervu (minMargin) všech cílů z AKTUAL. pro aktuální _start
        float curMargin = 1e9f;
        for (int i = 0; i < _staticCount; i++) {
            float wx, wy;
            robotToWorld(oldStart, _staticMapTargets[i].candle_x, _staticMapTargets[i].candle_y, wx, wy);
            curMargin = fminf(curMargin, fminf(wx, _fieldW - wx));
            curMargin = fminf(curMargin, fminf(wy, _fieldH - wy));
        }

        float newMargin = -1e9f;
        bool newLongWall = false;
        if (!autoFitStartFromTargets(_staticMapTargets, _staticCount, newMargin, newLongWall)) {
            _start = oldStart;
            return false;
        }

        // Přepneme jen tehdy, když se rozložení citelně zlepší a rozumně se do pole vejde
        if (newMargin < -50.0f || newMargin <= curMargin + 80.0f) {
            _start = oldStart;
            return false;
        }

        Pose newStart = _start;
        float dH = angleDiff(newStart.h, oldStart.h);
        auto remapPt = [&](float& x, float& y) {
            float rx, ry;
            worldToRobot(oldStart, x, y, rx, ry);
            robotToWorld(newStart, rx, ry, x, y);
        };

        remapPt(_pose.x, _pose.y);
        _pose.x = constrain(_pose.x, 30.0f, _fieldW - 30.0f);
        _pose.y = constrain(_pose.y, 30.0f, _fieldH - 30.0f);
        _pose.h = norm360(_pose.h + dH);

        for (int i = 0; i < _candleCount; i++) {
            remapPt(_candles[i].x, _candles[i].y);
            _candles[i].x = constrain(_candles[i].x, 50.0f, _fieldW - 50.0f);
            _candles[i].y = constrain(_candles[i].y, 50.0f, _fieldH - 50.0f);
            _candles[i].wallDeg = norm360(_candles[i].wallDeg + dH);
            if (_candles[i].fixedWp) {
                remapPt(_candles[i].wpx, _candles[i].wpy);
                _candles[i].wpx = constrain(_candles[i].wpx, 40.0f, _fieldW - 40.0f);
                _candles[i].wpy = constrain(_candles[i].wpy, 40.0f, _fieldH - 40.0f);
            }
        }
        for (int w = 0; w < _wallCount; w++) {
            remapPt(_walls[w].x1, _walls[w].y1);
            remapPt(_walls[w].x2, _walls[w].y2);
        }
        for (int b = 0; b < _bannedObsCount; b++) {
            remapPt(_bannedObsX[b], _bannedObsY[b]);
        }
        if (_hasVia) {
            remapPt(_viaX, _viaY);
        }

        logf("PŘEHOZENO HŘIŠTĚ: %s stěna, start (%.0f, %.0f) mm, úhel %.0f° (rezerva %.0f -> %.0f mm, %d cílů).",
             newLongWall ? "delší (3.5 m)" : "kratší (2.4 m)",
             newStart.x, newStart.y, newStart.h, curMargin, newMargin, _staticCount);
        _dirty = true;
        return true;
    }

    void snapshot() {
        _lastSnapOk = false;
        if (_mode != Mode::LIDAR) { logf("SNAPSHOT funguje jen v režimu LIDAR."); return; }

        // SNAPSHOT bere odfiltrované a ustálené cíle z kumulativní statické mapy (GlobalFieldMap)
        const TargetDetail* src = _staticMapTargets;
        int srcCount = _staticCount;
        if (srcCount == 0) {
            logf("Statická mapa se ještě ustaluje (%lu skenů) – počkej ~1 s a klikni SNAPSHOT znovu.",
                 (unsigned long)_staticMapUpdates);
            return;
        }

        // Pokud máme zamčené pole z FieldDetectoru, použijeme přesnou polohu robota i rozměr pole!
        if (_hasDetectedField && _fieldLocked) {
            _start.x = constrain(_fieldStartX, 30.0f, _fieldW - 30.0f);
            _start.y = constrain(_fieldStartY, 30.0f, _fieldH - 30.0f);
            _start.h = _fieldStartH;
            _pose = _start;
        } else {
            // Záložní odhad hrany (2.4 m vs 3.5 m), pokud pole ještě není zamčeno
            float minMargin = 0.0f;
            bool longWall = false;
            autoFitStartFromTargets(src, srcCount, minMargin, longWall);
            (void)minMargin; (void)longWall;
        }

        _wallsFromLidar = true;
        _candleCount = 0;
        _wallCount = 0;
        clearBannedObstacles();
        for (int i = 0; i < srcCount; i++) {
            const TargetDetail& t = src[i];
            float cx, cy, wx, wy;
            robotToWorld(_start, t.candle_x, t.candle_y, cx, cy);
            robotToWorld(_start, t.waypoint_x, t.waypoint_y, wx, wy);
            float wdeg = bearingDeg(cx, cy, wx, wy);
            addCandleRaw(cx, cy, t.type, wdeg, t.type != TARGET_SOLO, wx, wy);
            int cid = _candleCount;
            for (int w = 0; w < t.wall_count && _wallCount < MAX_WALLS; w++) {
                WorldWall& ww = _walls[_wallCount++];
                ww.candleId = cid;
                robotToWorld(_start, t.walls[w].x1, t.walls[w].y1, ww.x1, ww.y1);
                robotToWorld(_start, t.walls[w].x2, t.walls[w].y2, ww.x2, ww.y2);
            }
        }
        resetMission();
        logf("POLE %s: %.2f×%.2f m, start (%.0f, %.0f) mm, úhel %.0f° (%s, %.0f%%).",
             _fieldLocked ? "ZAMČENO" : "AUTO-FIT",
             _fieldW * 0.001f, _fieldH * 0.001f,
             _start.x, _start.y, _start.h,
             _fieldEnv == 2 ? "MÍSTNOST" : (_fieldEnv == 3 ? "OBÁLKA/BOTY" : "VOLNO"),
             _fieldConf * 100.0f);
        _lastSnapOk = true;
        logf("SNAPSHOT ze statické mapy: %d svíček, %d stěn | kotvy %s (%d párů, skenů %lu).",
             _candleCount, _wallCount,
             _anchorsLocked ? "ZAMČENY" : "čekají",
             _anchorPairs, (unsigned long)_staticMapUpdates);
    }

    // ---------- Startovní pozice ----------
    void place(float x, float y) {
        float dl = x, dr = _fieldW - x, db = y, dt = _fieldH - y;
        float m = fminf(fminf(dl, dr), fminf(db, dt));
        x = constrain(x, START_EDGE_MM, _fieldW - START_EDGE_MM);
        y = constrain(y, START_EDGE_MM, _fieldH - START_EDGE_MM);
        float h;
        if (m == db)      { y = START_EDGE_MM;               h = 0.0f;   }
        else if (m == dt) { y = _fieldH - START_EDGE_MM;  h = 180.0f; }
        else if (m == dl) { x = START_EDGE_MM;               h = 90.0f;  }
        else              { x = _fieldW - START_EDGE_MM;  h = 270.0f; }
        _start = {x, y, h};
        if (_candleCount > 0) aimStartSilent();
        resetMission();
        logf("Start robota: (%.0f, %.0f) mm, úhel %.1f°.", _start.x, _start.y, _start.h);
    }

    void rotateStart(float delta) {
        _start.h = norm360(_start.h + delta);
        resetMission();
    }

    void aimStartSilent() {
        int best = -1; float bd = 1e9f;
        for (int i = 0; i < _candleCount; i++) {
            float d = hypotf(_candles[i].x - _start.x, _candles[i].y - _start.y);
            if (d < bd) { bd = d; best = i; }
        }
        if (best >= 0) _start.h = bearingDeg(_start.x, _start.y, _candles[best].x, _candles[best].y);
    }

    void aimStart() {
        if (_candleCount == 0) { logf("Není na co mířit – mapa je prázdná."); return; }
        aimStartSilent();
        resetMission();
        logf("Robot zamířen na nejbližší svíčku (%.1f°).", _start.h);
    }

    void resetMission() {
        _pose = _start;
        _poseBeforeAction = _start;
        _state = State::READY;
        _target = -1;
        _hasVia = false;
        _stepNo = 0;
        _cmdId = 0;
        _needsGyroReset = true;
        clearBannedObstacles();
        strcpy(_lastCmd, "-");
        for (int i = 0; i < _candleCount; i++) {
            _candles[i].extinguished = false;
            _candles[i].failCount = 0;
            _candles[i].lastFailStep = -1;
            _candles[i].wpRealignCount = 0;
        }
        _dirty = true;
    }

    // ---------- Plánování trasy a objíždění stěn ----------
    void waypointFor(int i, float& wx, float& wy) const {
        const WorldCandle& c = _candles[i];
        if (c.fixedWp) { wx = c.wpx; wy = c.wpy; return; }
        float dx = _pose.x - c.x, dy = _pose.y - c.y;
        float d = hypotf(dx, dy);
        if (d < 1.0f) { dx = 0; dy = -1; d = 1; }
        wx = c.x + dx / d * WAYPOINT_DIST_MM;
        wy = c.y + dy / d * WAYPOINT_DIST_MM;
    }

    void extinguishPointFor(int i, float& ex, float& ey) const {
        const WorldCandle& c = _candles[i];
        float wx, wy;
        waypointFor(i, wx, wy);
        float dx = wx - c.x, dy = wy - c.y;
        float d = hypotf(dx, dy);
        if (d < 1.0f) { dx = 0; dy = -1; d = 1; }
        ex = c.x + dx / d * EXTINGUISH_DIST_MM;
        ey = c.y + dy / d * EXTINGUISH_DIST_MM;
    }

    bool segmentClear(float ax, float ay, float bx, float by, int allowTargetIdx = -1) const {
        for (int j = 0; j < _candleCount; j++) {
            // Pro vlastní cílovou svíčku (na jejíž waypoint 38 cm jedeme) hlídáme jen průjezd tělem (165 mm),
            // pro všechny ostatní svíčky v cestě (např. #4 uprostřed pole) plný bezpečný odstup 240 mm!
            float reqClear = (j == allowTargetIdx) ? 165.0f : CANDLE_CLEAR_MM;
            float dSeg = pointSegDist(_candles[j].x, _candles[j].y, ax, ay, bx, by);
            if (dSeg < reqClear) {
                // Pokud robot po couvnutí stojí těsně pod 240 mm od právě zhasnuté svíčky a vzdaluje se od ní, neblokuj výjezd
                float dStart = hypotf(_candles[j].x - ax, _candles[j].y - ay);
                float dEnd   = hypotf(_candles[j].x - bx, _candles[j].y - by);
                if (!(dStart < reqClear && dStart >= 150.0f && dEnd > dStart + 80.0f && fabsf(dSeg - dStart) < 3.0f)) {
                    return false;
                }
            }
        }
        for (int b = 0; b < _bannedObsCount; b++) {
            float dSeg = pointSegDist(_bannedObsX[b], _bannedObsY[b], ax, ay, bx, by);
            if (dSeg < WALL_CLEAR_MM) {
                float dStart = hypotf(_bannedObsX[b] - ax, _bannedObsY[b] - ay);
                float dEnd   = hypotf(_bannedObsX[b] - bx, _bannedObsY[b] - by);
                if (!(dStart < WALL_CLEAR_MM && dEnd > dStart + 60.0f && fabsf(dSeg - dStart) < 3.0f)) {
                    return false;
                }
            }
        }
        for (int w = 0; w < _wallCount; w++) {
            float dSeg = segSegDist(ax, ay, bx, by, _walls[w].x1, _walls[w].y1, _walls[w].x2, _walls[w].y2);
            if (dSeg < WALL_CLEAR_MM) {
                float dStart = pointSegDist(ax, ay, _walls[w].x1, _walls[w].y1, _walls[w].x2, _walls[w].y2);
                float dEnd   = pointSegDist(bx, by, _walls[w].x1, _walls[w].y1, _walls[w].x2, _walls[w].y2);
                if (!(dStart < WALL_CLEAR_MM && dStart >= 115.0f && dEnd > dStart + 80.0f && fabsf(dSeg - dStart) < 3.0f)) {
                    return false;
                }
            }
        }
        return true;
    }

    // Spočítá, zda lze jet na waypoint přímo, nebo je potřeba objízdný bod VIA kolem stěny/svíčky
    bool planPathToWaypoint(int targetIdx, float wx, float wy, bool& hasVia, float& vx, float& vy, float& totalDist) const {
        hasVia = false;
        float direct = hypotf(wx - _pose.x, wy - _pose.y);
        if (segmentClear(_pose.x, _pose.y, wx, wy, targetIdx)) {
            totalDist = direct;
            return true;
        }

        // Kandidáti na objízdný bod: kružnice kolem cílové svíčky i kružnice kolem VŠECH překážejících svíček/překážek!
        float bestLen = 1e9f;
        bool found = false;
        auto tryCand = [&](float cx, float cy) {
            if (cx < ROBOT_RADIUS_MM || cx > _fieldW - ROBOT_RADIUS_MM ||
                cy < ROBOT_RADIUS_MM || cy > _fieldH - ROBOT_RADIUS_MM) return;
            if (!segmentClear(_pose.x, _pose.y, cx, cy, -1)) return;
            if (!segmentClear(cx, cy, wx, wy, targetIdx)) return;
            float len = hypotf(cx - _pose.x, cy - _pose.y) + hypotf(wx - cx, wy - cy);
            if (len < bestLen) { bestLen = len; vx = cx; vy = cy; found = true; }
        };

        const WorldCandle& tc = _candles[targetIdx];
        const float radii[4] = {450.0f, 600.0f, 750.0f, 950.0f};
        for (int r = 0; r < 4; r++) {
            for (int deg = 0; deg < 360; deg += 15) {
                float a = deg * (float)M_PI / 180.0f;
                tryCand(tc.x + sinf(a) * radii[r], tc.y + cosf(a) * radii[r]);
            }
        }
        // Plné kružnice kolem všech ostatních svíček (např. objížďka zprava/zleva kolem volné svíčky #4 uprostřed pole!)
        const float obsRadii[3] = {360.0f, 520.0f, 740.0f};
        for (int j = 0; j < _candleCount; j++) {
            if (j == targetIdx) continue;
            for (int r = 0; r < 3; r++) {
                for (int deg = 0; deg < 360; deg += 20) {
                    float a = deg * (float)M_PI / 180.0f;
                    tryCand(_candles[j].x + sinf(a) * obsRadii[r], _candles[j].y + cosf(a) * obsRadii[r]);
                }
            }
        }
        // Kružnice kolem případných vyřazených překážek
        for (int b = 0; b < _bannedObsCount; b++) {
            for (int r = 0; r < 3; r++) {
                for (int deg = 0; deg < 360; deg += 30) {
                    float a = deg * (float)M_PI / 180.0f;
                    tryCand(_bannedObsX[b] + sinf(a) * obsRadii[r], _bannedObsY[b] + cosf(a) * obsRadii[r]);
                }
            }
        }

        if (found) {
            hasVia = true;
            totalDist = bestLen;
            return true;
        }
        totalDist = direct;
        return false;
    }

    int remaining() const {
        int r = 0;
        for (int i = 0; i < _candleCount; i++) if (!_candles[i].extinguished) r++;
        return r;
    }

    // ---------- Jeden krok mise ----------
    void step() {
        _poseBeforeAction = _pose;
        _stepNo++;
        switch (_state) {
        case State::READY: {
            if (_candleCount == 0) {
                _stepNo--;
                logf("Žádné svíčky v mapě – přidej je nebo udělej SNAPSHOT.");
                return;
            }
            int best = -1; float bd = 1e9f;
            bool bestVia = false; float bvx = 0, bvy = 0; bool bestClear = true;
            for (int i = 0; i < _candleCount; i++) {
                if (_candles[i].extinguished) continue;
                float wx, wy, dist, vx = 0, vy = 0;
                bool hv = false;
                waypointFor(i, wx, wy);
                bool ok = planPathToWaypoint(i, wx, wy, hv, vx, vy, dist);
                float score = ok ? dist : (dist + 2000.0f);
                if (score < bd) { bd = score; best = i; bestVia = hv; bvx = vx; bvy = vy; bestClear = ok; }
            }
            if (best < 0) { _state = State::DONE; logf("Všechny svíčky jsou zhasnuté. Mise hotová!"); return; }
            _target = best;
            _hasVia = bestVia;
            _viaX = bvx; _viaY = bvy;
            float wx, wy;
            waypointFor(best, wx, wy);
            strcpy(_lastCmd, "- (jen výpočet)");

            // Pokud už jsme u vybrané svíčky v dobrém dosahu (20–52 cm) a uvnitř dobré 60° výseče (±30°)
            // bez stěny v cestě, zbytečně necouváme na šipku 38 cm — rovnou se natočíme na svíčku!
            const WorldCandle& bc = _candles[best];
            float dCand = hypotf(bc.x - _pose.x, bc.y - _pose.y);
            bool directOk = (dCand >= 200.0f && dCand <= 520.0f);
            float angFromCand = bearingDeg(bc.x, bc.y, _pose.x, _pose.y);
            float angErr = bc.fixedWp ? fabsf(angleDiff(angFromCand, bc.wallDeg)) : 0.0f;
            if (directOk && bc.fixedWp && angErr > 30.0f) directOk = false;
            if (directOk) {
                for (int w = 0; w < _wallCount; w++) {
                    if (segSegDist(_pose.x, _pose.y, bc.x, bc.y,
                                   _walls[w].x1, _walls[w].y1, _walls[w].x2, _walls[w].y2) < 115.0f) {
                        directOk = false;
                        break;
                    }
                }
            }

            if (directOk) {
                _hasVia = false;
                logf("[%d] VÝBĚR: svíčka #%d (%s) – už jsem v dobrém dosahu (%.0f mm, odchylka %.0f°), mířím rovnou na svíčku!",
                     _stepNo, bc.id, typeName(bc.type), dCand, angErr);
                _state = State::TURN_TO_CANDLE;
            } else if (_hasVia) {
                float d1 = hypotf(_viaX - _pose.x, _viaY - _pose.y);
                float d2 = hypotf(wx - _viaX, wy - _viaY);
                logf("[%d] VÝBĚR: svíčka #%d (%s) – stěna v cestě, objížďka přes VIA (%.0f, %.0f), celkem %.0f mm.",
                     _stepNo, _candles[best].id, typeName(_candles[best].type), _viaX, _viaY, d1 + d2);
                _state = State::TURN_TO_VIA;
            } else {
                float d = hypotf(wx - _pose.x, wy - _pose.y);
                float turn = angleDiff(bearingDeg(_pose.x, _pose.y, wx, wy), _pose.h);
                logf("[%d] VÝBĚR: svíčka #%d (%s) – přímá trasa, otočit %+.1f°, ujet %.0f mm na šipku.",
                     _stepNo, _candles[best].id, typeName(_candles[best].type), turn, d);
                if (!bestClear) logf("POZOR: nenašla se bezkolizní objížďka – trasa vede blízko překážky!");
                _state = State::TURN_TO_WP;
            }
            break;
        }
        case State::TURN_TO_VIA: {
            float turn = angleDiff(bearingDeg(_pose.x, _pose.y, _viaX, _viaY), _pose.h);
            _pose.h = norm360(_pose.h + turn);
            snprintf(_lastCmd, sizeof(_lastCmd), "OTOC %+.1f°", turn);
            _pendingAction = {CMD_OTOC_O, turn, 0.0f, (fabsf(turn) < 25.0f) ? TURN_FINE_SPEED_PCT : TURN_SPEED_PCT, false};
            logf("[%d] OTOČENÍ k objízdnému bodu VIA o %+.1f° → úhel %.1f°.", _stepNo, turn, _pose.h);
            _state = State::DRIVE_TO_VIA;
            break;
        }
        case State::DRIVE_TO_VIA: {
            float d = hypotf(_viaX - _pose.x, _viaY - _pose.y);
            _pose.x = _viaX; _pose.y = _viaY;
            _hasVia = false;
            float spd = (d > 500.0f) ? LONG_DRIVE_SPEED_PCT : DRIVE_SPEED_PCT;
            snprintf(_lastCmd, sizeof(_lastCmd), "JED %.0f mm (real %.0f)", d, d * _scale);
            _pendingAction = {CMD_JED_MM, 0.0f, d, spd, false};
            logf("[%d] OBJÍŽĎKA %.0f mm (reálně %.0f mm, %.0f%%) na bod VIA.", _stepNo, d, d * _scale, spd);
            _state = State::TURN_TO_WP;
            break;
        }
        case State::TURN_TO_WP: {
            float wx, wy;
            waypointFor(_target, wx, wy);
            float turn = angleDiff(bearingDeg(_pose.x, _pose.y, wx, wy), _pose.h);
            _pose.h = norm360(_pose.h + turn);
            snprintf(_lastCmd, sizeof(_lastCmd), "OTOC %+.1f°", turn);
            _pendingAction = {CMD_OTOC_O, turn, 0.0f, (fabsf(turn) < 25.0f) ? TURN_FINE_SPEED_PCT : TURN_SPEED_PCT, false};
            logf("[%d] OTOČENÍ na nájezdový bod šipky o %+.1f° → úhel %.1f°.", _stepNo, turn, _pose.h);
            _state = State::DRIVE_TO_WP;
            break;
        }
        case State::DRIVE_TO_WP: {
            float wx, wy;
            waypointFor(_target, wx, wy);
            float d = hypotf(wx - _pose.x, wy - _pose.y);
            _pose.x = wx; _pose.y = wy;
            float spd = (d > 500.0f) ? LONG_DRIVE_SPEED_PCT : DRIVE_SPEED_PCT;
            snprintf(_lastCmd, sizeof(_lastCmd), "JED %.0f mm (real %.0f)", d, d * _scale);
            _pendingAction = {CMD_JED_MM, 0.0f, d, spd, false};
            logf("[%d] JÍZDA %.0f mm (reálně %.0f mm, %.0f%%) na šipku (38 cm).", _stepNo, d, d * _scale, spd);
            _state = State::TURN_TO_CANDLE;
            break;
        }
        case State::TURN_TO_CANDLE: {
            const WorldCandle& c = _candles[_target];
            float turn = angleDiff(bearingDeg(_pose.x, _pose.y, c.x, c.y), _pose.h);
            _pose.h = norm360(_pose.h + turn);
            snprintf(_lastCmd, sizeof(_lastCmd), "OTOC %+.1f°", turn);
            _pendingAction = {CMD_OTOC_O, turn, 0.0f, (fabsf(turn) < 25.0f) ? TURN_FINE_SPEED_PCT : TURN_SPEED_PCT, false};
            logf("[%d] NATOČENÍ po šipce na svíčku #%d o %+.1f°.", _stepNo, c.id, turn);
            _state = State::APPROACH_CANDLE;
            break;
        }
        case State::APPROACH_CANDLE: {
            float ex, ey;
            extinguishPointFor(_target, ex, ey);
            float d = hypotf(ex - _pose.x, ey - _pose.y);
            _pose.x = ex; _pose.y = ey;
            snprintf(_lastCmd, sizeof(_lastCmd), "JED %.0f mm (real %.0f)", d, d * _scale);
            _pendingAction = {CMD_JED_MM, 0.0f, d, APPROACH_SPEED_PCT, true};
            logf("[%d] DOJEZD %.0f mm (reálně %.0f mm) dovnitř kruhu (28 cm, LiDAR).", _stepNo, d, d * _scale);
            _state = State::EXTINGUISH;
            break;
        }
        case State::EXTINGUISH: {
            WorldCandle& c = _candles[_target];
            c.extinguished = true;
            snprintf(_lastCmd, sizeof(_lastCmd), "HASIT");
            _pendingAction = {CMD_HASIT, 0.0f, 0.0f, 0.0f, false};
            logf("[%d] HAŠENÍ svíčky #%d (RBCX kývání ±8°). Zhasnuto %d/%d.",
                 _stepNo, c.id, _candleCount - remaining(), _candleCount);
            _state = State::BACK_OFF;
            break;
        }
        case State::BACK_OFF: {
            float h = _pose.h * (float)M_PI / 180.0f;
            _pose.x -= sinf(h) * BACKOFF_MM;
            _pose.y -= cosf(h) * BACKOFF_MM;
            snprintf(_lastCmd, sizeof(_lastCmd), "JED -%.0f mm (real -%.0f)", BACKOFF_MM, BACKOFF_MM * _scale);
            _pendingAction = {CMD_JED_MM, 0.0f, -BACKOFF_MM, DRIVE_SPEED_PCT, false};
            _target = -1;
            _hasVia = false;
            if (remaining() > 0) {
                _state = State::READY;
                logf("[%d] COUVNUTÍ o %.0f mm (reálně %.0f mm). Zbývající svíčky: %d.",
                     _stepNo, BACKOFF_MM, BACKOFF_MM * _scale, remaining());
            } else {
                _state = State::DONE;
                logf("[%d] COUVNUTÍ o %.0f mm (reálně %.0f mm). Všechny svíčky zhasnuty – MISE HOTOVÁ!",
                     _stepNo, BACKOFF_MM, BACKOFF_MM * _scale);
            }
            break;
        }
        case State::DONE:
            _stepNo--;
            logf("Mise je hotová. Stiskni RESET pro nový pokus.");
            break;
        }
    }

    static const char* stateName(State s) {
        switch (s) {
            case State::READY:           return "READY";
            case State::TURN_TO_VIA:     return "TURN_TO_VIA";
            case State::DRIVE_TO_VIA:    return "DRIVE_TO_VIA";
            case State::TURN_TO_WP:      return "TURN_TO_WP";
            case State::DRIVE_TO_WP:     return "DRIVE_TO_WP";
            case State::TURN_TO_CANDLE:  return "TURN_TO_CANDLE";
            case State::APPROACH_CANDLE: return "APPROACH_CANDLE";
            case State::EXTINGUISH:      return "EXTINGUISH";
            case State::BACK_OFF:        return "BACK_OFF";
            default:                     return "DONE";
        }
    }
    static const char* nextText(State s) {
        switch (s) {
            case State::READY:           return "Vybrat nejbližší svíčku";
            case State::TURN_TO_VIA:     return "Otočit k objížďce (VIA)";
            case State::DRIVE_TO_VIA:    return "Objet stěnu na VIA";
            case State::TURN_TO_WP:      return "Otočit k nájezdové šipce";
            case State::DRIVE_TO_WP:     return "Dojet na začátek šipky";
            case State::TURN_TO_CANDLE:  return "Natočit po šipce na svíčku";
            case State::APPROACH_CANDLE: return "Dojet do kruhu (28 cm)";
            case State::EXTINGUISH:      return "Sfouknout svíčku (RBCX)";
            case State::BACK_OFF:        return "Couvnout ven o 20 cm";
            default:                     return "Mise hotová";
        }
    }

    void sendState(Stream& out) {
        flushLogs(out);
        char buf[180];
        snprintf(buf, sizeof(buf),
                 "{\"sim\":1,\"mode\":\"%s\",\"state\":\"%s\",\"next\":\"%s\",\"step\":%d,\"cmd\":\"%s\",",
                 _mode == Mode::LIDAR ? "LIDAR" : "MANUAL", stateName(_state), nextText(_state), _stepNo, _lastCmd);
        out.print(buf);
        snprintf(buf, sizeof(buf), "\"robot\":[%.1f,%.1f,%.2f],\"start\":[%.1f,%.1f,%.2f],",
                 _pose.x, _pose.y, _pose.h, _start.x, _start.y, _start.h);
        out.print(buf);

        int tid = (_target >= 0) ? _candles[_target].id : -1;
        float twx = 0, twy = 0;
        if (_target >= 0) waypointFor(_target, twx, twy);
        snprintf(buf, sizeof(buf), "\"target\":%d,\"twp\":[%.1f,%.1f],\"via\":[%d,%.1f,%.1f],\"done\":%d,\"total\":%d,",
                 tid, twx, twy, _hasVia ? 1 : 0, _viaX, _viaY, _candleCount - remaining(), _candleCount);
        out.print(buf);

        out.print(F("\"cands\":["));
        for (int i = 0; i < _candleCount; i++) {
            float wx, wy;
            waypointFor(i, wx, wy);
            snprintf(buf, sizeof(buf), "%s[%d,%.1f,%.1f,%.1f,%.1f,%d,%d]", i ? "," : "",
                     _candles[i].id, _candles[i].x, _candles[i].y, wx, wy,
                     _candles[i].extinguished ? 1 : 0, _candles[i].type);
            out.print(buf);
        }
        out.print(F("],\"walls\":["));
        for (int i = 0; i < _wallCount; i++) {
            snprintf(buf, sizeof(buf), "%s[%.1f,%.1f,%.1f,%.1f]", i ? "," : "",
                     _walls[i].x1, _walls[i].y1, _walls[i].x2, _walls[i].y2);
            out.print(buf);
        }
        out.print(F("],\"live\":["));
        if (_mode == Mode::LIDAR) {
            for (int i = 0; i < _liveCount; i++) {
                float cx, cy;
                robotToWorld(_start, _live[i].candle_x, _live[i].candle_y, cx, cy);
                snprintf(buf, sizeof(buf), "%s[%.1f,%.1f,%d]", i ? "," : "", cx, cy, (int)_live[i].type);
                out.print(buf);
            }
        }
        // Živý náhled z pohledu LiDARu (souřadnice robota) pro mini-radar vlevo dole
        out.print(F("],\"raw\":["));
        for (int i = 0; i < _rawPreviewCount; i++) {
            snprintf(buf, sizeof(buf), "%s%d,%d", i ? "," : "", (int)_rawX[i], (int)_rawY[i]);
            out.print(buf);
        }
        out.print(F("],\"lcands\":["));
        for (int i = 0; i < _liveCount; i++) {
            snprintf(buf, sizeof(buf), "%s[%.0f,%.0f,%d]", i ? "," : "",
                     _live[i].candle_x, _live[i].candle_y, (int)_live[i].type);
            out.print(buf);
        }
        out.print(F("],\"lwalls\":["));
        bool firstWall = true;
        for (int i = 0; i < _liveCount; i++) {
            for (int w = 0; w < _live[i].wall_count; w++) {
                snprintf(buf, sizeof(buf), "%s[%.0f,%.0f,%.0f,%.0f]", firstWall ? "" : ",",
                         _live[i].walls[w].x1, _live[i].walls[w].y1,
                         _live[i].walls[w].x2, _live[i].walls[w].y2);
                out.print(buf);
                firstWall = false;
            }
        }
        // Kumulativní statická mapa (GlobalFieldMap) + kotvy (RobotLocalizer) pro obdélníkovou mapku vlevo dole
        out.print(F("],\"sm_cands\":["));
        for (int i = 0; i < _staticCount; i++) {
            snprintf(buf, sizeof(buf), "%s[%.0f,%.0f,%d,%.0f,%.0f,%d]", i ? "," : "",
                     _staticMapTargets[i].candle_x, _staticMapTargets[i].candle_y,
                     (int)_staticMapTargets[i].type,
                     _staticMapTargets[i].waypoint_x, _staticMapTargets[i].waypoint_y,
                     _staticMapTargets[i].hits);
            out.print(buf);
        }
        out.print(F("],\"sm_walls\":["));
        bool firstSmW = true;
        for (int i = 0; i < _staticCount; i++) {
            for (int w = 0; w < _staticMapTargets[i].wall_count; w++) {
                snprintf(buf, sizeof(buf), "%s[%.0f,%.0f,%.0f,%.0f]", firstSmW ? "" : ",",
                         _staticMapTargets[i].walls[w].x1, _staticMapTargets[i].walls[w].y1,
                         _staticMapTargets[i].walls[w].x2, _staticMapTargets[i].walls[w].y2);
                out.print(buf);
                firstSmW = false;
            }
        }
        out.print(F("],\"sm_anchors\":["));
        for (int i = 0; i < _ancCount; i++) {
            snprintf(buf, sizeof(buf), "%s[%.0f,%.0f]", i ? "," : "", _ancX[i], _ancY[i]);
            out.print(buf);
        }
        snprintf(buf, sizeof(buf),
                 "],\"sm_pose\":[%.0f,%.0f,%.1f,%d,%d,%.2f],\"lrange\":%.0f,\"lfov\":%d,\"loff\":%.0f,\"fps\":%.1f,\"scans\":%lu,\"field\":[%.0f,%.0f],\"real\":%d,\"scale\":%.2f,\"rbcx\":%d,\"rgyro\":%d,\"ryaw\":%.1f,\"rdist\":%.0f}",
                 _locX, _locY, _locDeg, _anchorsLocked ? 1 : 0, _anchorPairs, _locConf,
                 _rawRangeMm, _rawFovLimited ? 180 : 360, _rawAngleOffset,
                 _lidarFps, (unsigned long)_lidarScans, _fieldW, _fieldH,
                 _realEnabled ? 1 : 0, _scale, _rbcxOk ? 1 : 0, _rbcxGyroOk ? 1 : 0, _rbcxYaw, _rbcxDist);
        out.println(buf);
    }
};

} // namespace Sim
