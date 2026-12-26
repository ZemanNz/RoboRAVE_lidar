#pragma once
#include <Arduino.h>
#include <math.h>
#include "d200_types.h"
#include "blbot_detector.h"
#include "wifi_protocol.h"

// ============================================================================
//  blbot_controller.h
//  Kompletní bezpaměťová herní smyčka "Blbot" (větev mod_blby_robot):
//    1. BL_SEARCH       — hledej krátkou stěnu (17–47 cm), jinak volnou svíčku
//    2. BL_TURN_TARGET  — otoč se čelem k cíli
//    3. BL_DRIVE_TARGET — dojeď na ~46 cm od stěny (nebo ~42 cm před volnou svíčku)
//    4. BL_INSPECT      — krátká kontrola přes candle_approach.h (je svíčka volná?)
//    5. BL_ORBIT_ALIGN  — otoč se o 90° bokem ke stěně
//    6. BL_ORBIT_CIRCLE — plynulá jízda do kruhu (CMD_RYCHLOSTI + boční P-korekce)
//                         dokud se na boku neobjeví volná svíčka bez stěny!
//    7. BL_TURN_CANDLE  — z kružnice otoč čelem ke svíčce
//    8. BL_EXTINGUISH   — přesný LiDAR dojezd na 28 cm + hašení (CMD_HASIT)
//    9. BL_ESCAPE       — odskok BEZ paměti z enkodérů: couvni -> otoč 115–160°
//                         pryč od stěny -> poodjeď -> zpět do BL_SEARCH
// ============================================================================

namespace blbot {

enum BlbotState : uint8_t {
    BL_IDLE         = 0,
    BL_SEARCH       = 1,
    BL_TURN_TARGET  = 2,
    BL_DRIVE_TARGET = 3,
    BL_INSPECT      = 4,
    BL_ORBIT_ALIGN  = 5,
    BL_ORBIT_CIRCLE = 6,
    BL_TURN_CANDLE  = 7,
    BL_EXTINGUISH   = 8,
    BL_ESCAPE       = 9
};

inline const char* stateName(BlbotState s) {
    switch (s) {
        case BL_IDLE:         return "CEKAM";
        case BL_SEARCH:       return "HLEDAM STENU";
        case BL_TURN_TARGET:  return "OTACIM SE NA CIL";
        case BL_DRIVE_TARGET: return "JEDU K CILI";
        case BL_INSPECT:      return "KONTROLA PRED STENOU";
        case BL_ORBIT_ALIGN:  return "OTOCENI 90° NA KRUH";
        case BL_ORBIT_CIRCLE: return "OBJIZDIM DO KRUHU";
        case BL_TURN_CANDLE:  return "OTACIM NA SVICKU";
        case BL_EXTINGUISH:   return "DOJEZD & HASENI";
        case BL_ESCAPE:       return "ODJEZD PRYC";
        default:              return "?";
    }
}

// Geometrické a rychlostní konstanty podvozku (odpovídají rbcx/src/robot_pohyb.h)
static constexpr float WHEEL_BASE_MM       = 225.0f;
static constexpr float ORBIT_RADIUS_MM     = 470.0f; // bezpečný poloměr i kolem rohů L/U stěn
static constexpr float ORBIT_BASE_SPEED    = 58.0f;  // průměrná rychlost % (v_out ~ 72%, v_in ~ 44%)
static constexpr float ORBIT_IDEAL_SIDE_MM = 420.0f; // ideální boční odstup od stěny při oblouku
static constexpr float WALL_STOP_MM        = 465.0f; // vzdálenost zastavení před nalezenou stěnou
static constexpr float SOLO_STOP_MM        = 420.0f; // vzdálenost zastavení před volnou svíčkou
static constexpr float EXTINGUISH_DIST_MM  = 280.0f; // finální vzdálenost hašení (střed svíčky)
static constexpr float TURN_SPEED_PCT      = 88.0f;
static constexpr float DRIVE_SPEED_PCT     = 88.0f;
static constexpr float APPROACH_SPEED_PCT   = 65.0f;
static constexpr float ORBIT_PAST_CORNER_DEG = 32.0f; // po zahlédnutí svíčky ještě pootoč o ~32° od rohu stěny!
static constexpr float ORBIT_MAX_DEG        = 395.0f; // po ~1 plném kole bez svíčky odjeď pryč
static constexpr uint32_t ORBIT_TIMEOUT_MS  = 14000;

inline float gyroAngleDiffSigned(float fromDeg, float toDeg) {
    float d = toDeg - fromDeg;
    while (d > 180.0f)   d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

// Výpočet rychlostí levého a pravého kola pro hladkou kružnici + boční P-korekci z LiDARu
inline void computeOrbitWheelSpeeds(int8_t orbitSide,
                                    float sideDistMm,
                                    float& outLeftPct,
                                    float& outRightPct,
                                    float baseSpeedPct = ORBIT_BASE_SPEED,
                                    float radiusMm = ORBIT_RADIUS_MM) {
    float ratioIn  = (radiusMm - 0.5f * WHEEL_BASE_MM) / radiusMm;
    float ratioOut = (radiusMm + 0.5f * WHEEL_BASE_MM) / radiusMm;
    if (ratioIn < 0.25f) ratioIn = 0.25f;

    float vIn  = baseSpeedPct * ratioIn;
    float vOut = baseSpeedPct * ratioOut;

    // Jemná P-korekce z bočního paprsku LiDARu, ať nás nezmate koberec ani trčící roh L/U stěny
    float corr = 0.0f;
    if (sideDistMm > 130.0f && sideDistMm < 850.0f) {
        float err = sideDistMm - ORBIT_IDEAL_SIDE_MM; // >0 = moc daleko, <0 = moc blízko
        corr = err * 0.085f;
        if (corr > 16.0f)  corr = 16.0f;
        if (corr < -22.0f) corr = -22.0f; // ráznější odklon když jsme příliš blízko stěně
    }

    // kladné corr = přitáhnout blíže ke středu kruhu (zrychlit vnější, zpomalit vnitřní)
    vOut += corr;
    vIn  -= corr;

    if (vIn < 18.0f)   vIn = 18.0f;
    if (vOut < 20.0f)  vOut = 20.0f;
    if (vOut > 88.0f)  vOut = 88.0f;
    if (vIn > 88.0f)   vIn = 88.0f;

    if (orbitSide < 0) {
        // Střed je VLEVO -> zatáčíme DOLEVA (CCW): levé = vnitřní, pravé = vnější
        outLeftPct  = vIn;
        outRightPct = vOut;
    } else {
        // Střed je VPRAVO -> zatáčíme DOPRAVA (CW): levé = vnější, pravé = vnitřní
        outLeftPct  = vOut;
        outRightPct = vIn;
    }
}

struct RuntimeState {
    BlbotState state            = BL_IDLE;
    bool       running          = false;
    uint16_t   scans            = 0;
    uint16_t   logSeq           = 0;
    uint8_t    extinguishedCnt  = 0;
    uint8_t    searchSpinCount  = 0;
    uint8_t    escapeCount      = 0;

    TargetType targetType       = TGT_NONE;
    float      targetX          = 0.0f;
    float      targetY          = 0.0f;
    float      targetDistMm     = 0.0f;
    float      targetAngDeg     = 0.0f;
    bool       targetOpenCorner = false;
    float      targetCandleX    = 0.0f;
    float      targetCandleY    = 0.0f;
    int8_t     targetBestOrbit  = 0; // 0 = auto, -1 = CCW (doprava kolem), +1 = CW (doleva kolem)

    int8_t     orbitSide        = -1;    // -1 = CCW (střed vlevo), +1 = CW (střed vpravo)
    float      orbitPrevGyro    = 0.0f;
    float      orbitAccumDeg    = 0.0f;
    uint32_t   orbitStartMs     = 0;
    uint8_t    orbitHitStreak   = 0;
    bool       orbitCandleSeen  = false;
    float      orbitCandleSeenDeg = 0.0f;
    bool       orbitFlipped     = false;
    bool       justEscaped      = false;
    float      lastCandleAng    = 0.0f;
    float      lastCandleDist   = 0.0f;

    float      velLeftPct       = 0.0f;
    float      velRightPct      = 0.0f;
    float      sideDistMm       = 9999.0f;
    bool       sideCandleFound  = false;
    bool       sideWallBlocked  = false;
    float      sideCandleAngDeg = 0.0f;
    float      sideCandleDistMm = 0.0f;

    char       lastLog[96]      = "Pripraven (tlacitko RIGHT / BOOT nebo START v blbot_viz.py)";

    void setLog(const char* msg) {
        strncpy(lastLog, msg, sizeof(lastLog) - 1);
        lastLog[sizeof(lastLog) - 1] = '\0';
        logSeq++;
    }

    void resetForStart() {
        state           = BL_SEARCH;
        running         = true;
        extinguishedCnt = 0;
        searchSpinCount = 0;
        escapeCount     = 0;
        targetType      = TGT_NONE;
        targetOpenCorner = false;
        targetBestOrbit = 0;
        orbitAccumDeg   = 0.0f;
        orbitHitStreak  = 0;
        orbitCandleSeen = false;
        orbitCandleSeenDeg = 0.0f;
        orbitFlipped    = false;
        justEscaped     = true; // Na startu stojíme na okraji pole čelem dovnitř -> hledej JEN dopředu (±90°)!
        velLeftPct      = 0.0f;
        velRightPct     = 0.0f;
        setLog("START blbota: hledam stenu/svicku VPREDU (180° dopredu)...");
    }

    void stop() {
        state       = BL_IDLE;
        running     = false;
        velLeftPct  = 0.0f;
        velRightPct = 0.0f;
        setLog("STOP.");
    }
};

inline void fillWifiPacket(BlbotWifiPacket& pkt,
                           const RuntimeState& rt,
                           const DetectionResult& det,
                           const DetectorConfig& cfg,
                           const LidarPoint* rawPts,
                           int rawCount,
                           float fps,
                           bool rbcxOk,
                           bool gyroOk,
                           float gyroDeg) {
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic            = BLBOT_WIFI_MAGIC;
    pkt.state            = (uint8_t)rt.state;
    pkt.targetType       = (uint8_t)(rt.running ? rt.targetType : det.bestType);
    pkt.rbcxOk           = rbcxOk ? 1 : 0;
    pkt.gyroOk           = gyroOk ? 1 : 0;
    pkt.orbitSide        = rt.orbitSide;
    pkt.sideCandleFound  = rt.sideCandleFound ? 1 : 0;
    pkt.sideWallBlocked  = rt.sideWallBlocked ? 1 : 0;
    pkt.extinguishedCnt  = rt.extinguishedCnt;
    pkt.scans            = rt.scans;
    pkt.logSeq           = rt.logSeq;
    pkt.maxRangeMm       = (uint16_t)cfg.maxRangeMm;

    pkt.fps              = fps;
    pkt.gyroDeg          = gyroDeg;
    pkt.velLeftPct       = rt.velLeftPct;
    pkt.velRightPct      = rt.velRightPct;
    pkt.orbitAccumDeg    = rt.orbitAccumDeg;
    pkt.sideDistMm       = (rt.sideDistMm < 9000.0f) ? rt.sideDistMm : 0.0f;
    pkt.sideCandleAngDeg = rt.sideCandleAngDeg;
    pkt.sideCandleDistMm = rt.sideCandleDistMm;

    if (rt.running) {
        pkt.targetX      = rt.targetX;
        pkt.targetY      = rt.targetY;
        pkt.targetDistMm = rt.targetDistMm;
        pkt.targetAngDeg = rt.targetAngDeg;
    } else {
        pkt.targetX      = det.targetX;
        pkt.targetY      = det.targetY;
        pkt.targetDistMm = det.targetDistMm;
        pkt.targetAngDeg = det.targetAngDeg;
    }

    if (det.bestCorner.valid) {
        pkt.cornerValid = 1 | (det.bestCorner.isU ? 2 : 0) | (det.bestCorner.onOpenSide ? 4 : 0);
        pkt.cornerVx    = (int16_t)lroundf(det.bestCorner.vx);
        pkt.cornerVy    = (int16_t)lroundf(det.bestCorner.vy);
        pkt.cornerCx    = (int16_t)lroundf(det.bestCorner.candleX);
        pkt.cornerCy    = (int16_t)lroundf(det.bestCorner.candleY);
        pkt.cornerWpx   = (int16_t)lroundf(det.bestCorner.wpX);
        pkt.cornerWpy   = (int16_t)lroundf(det.bestCorner.wpY);
    }

    pkt.wallCount = (uint8_t)(det.wallCount < BLBOT_MAX_WALLS ? det.wallCount : BLBOT_MAX_WALLS);
    for (int i = 0; i < pkt.wallCount; ++i) {
        const WallSeg& w = det.walls[i];
        pkt.walls[i].x1    = (int16_t)lroundf(w.x1);
        pkt.walls[i].y1    = (int16_t)lroundf(w.y1);
        pkt.walls[i].x2    = (int16_t)lroundf(w.x2);
        pkt.walls[i].y2    = (int16_t)lroundf(w.y2);
        pkt.walls[i].lenMm = (uint16_t)lroundf(w.lenMm);
        pkt.walls[i].pts   = (uint8_t)(w.pts > 255 ? 255 : w.pts);
        pkt.walls[i].flags = (w.hasCorner ? 1 : 0) | ((det.bestType == TGT_WALL && det.bestIdx == i) ? 2 : 0);
    }

    pkt.roomWallCount = (uint8_t)(det.roomWallCount < BLBOT_MAX_ROOM_WALLS ? det.roomWallCount : BLBOT_MAX_ROOM_WALLS);
    for (int i = 0; i < pkt.roomWallCount; ++i) {
        const WallSeg& w = det.roomWalls[i];
        pkt.roomWalls[i].x1    = (int16_t)lroundf(w.x1);
        pkt.roomWalls[i].y1    = (int16_t)lroundf(w.y1);
        pkt.roomWalls[i].x2    = (int16_t)lroundf(w.x2);
        pkt.roomWalls[i].y2    = (int16_t)lroundf(w.y2);
        pkt.roomWalls[i].lenMm = (uint16_t)lroundf(w.lenMm);
        pkt.roomWalls[i].pts   = (uint8_t)(w.pts > 255 ? 255 : w.pts);
        pkt.roomWalls[i].flags = 0;
    }

    pkt.candleCount = (uint8_t)(det.candleCount < BLBOT_MAX_CANDLES ? det.candleCount : BLBOT_MAX_CANDLES);
    for (int i = 0; i < pkt.candleCount; ++i) {
        const CandleCand& c = det.candles[i];
        pkt.candles[i].x      = (int16_t)lroundf(c.x);
        pkt.candles[i].y      = (int16_t)lroundf(c.y);
        pkt.candles[i].distMm = (uint16_t)lroundf(c.distMm);
        pkt.candles[i].pts    = (uint8_t)(c.pts > 255 ? 255 : c.pts);
        pkt.candles[i].flags  = ((det.bestType == TGT_SOLO_CANDLE && det.bestIdx == i) ? 1 : 0) | (c.isolated ? 2 : 0);
    }

    // Náhled surových bodů ve STEJNÉM atomickém UDP paketu (100% sladěno se stěnami i úhlem robota!)
    int validCount = 0;
    for (int i = 0; i < rawCount; ++i) {
        if (rawPts[i].dist_mm < cfg.minRangeMm || rawPts[i].dist_mm > cfg.maxRangeMm + 800.0f) continue;
        if (rawPts[i].intensity < cfg.minIntensity) continue;
        validCount++;
    }
    int vCnt = 0;
    if (validCount > 0) {
        int seen = 0;
        for (int i = 0; i < rawCount && vCnt < BLBOT_MAX_RAW_PREVIEW; ++i) {
            if (rawPts[i].dist_mm < cfg.minRangeMm || rawPts[i].dist_mm > cfg.maxRangeMm + 800.0f) continue;
            if (rawPts[i].intensity < cfg.minIntensity) continue;
            // Rovnoměrný výběr napříč celým 360° skenem (Bresenham styl)
            int targetIdx = (vCnt * validCount) / BLBOT_MAX_RAW_PREVIEW;
            if (seen >= targetIdx) {
                pkt.rawXY[vCnt * 2]     = (int16_t)lroundf(rawPts[i].x);
                pkt.rawXY[vCnt * 2 + 1] = (int16_t)lroundf(rawPts[i].y);
                vCnt++;
            }
            seen++;
        }
    }
    pkt.rawCount = (uint8_t)vCnt;

    strncpy(pkt.lastLog, rt.lastLog, sizeof(pkt.lastLog) - 1);
    pkt.lastLog[sizeof(pkt.lastLog) - 1] = '\0';
}

} // namespace blbot
