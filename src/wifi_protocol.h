#pragma once
#include <Arduino.h>
#include <stdint.h>

// ============================================================================
//  wifi_protocol.h
//  Ultrarychlý binární UDP protokol pro sim_viz.py --wifi (port 3334)
//  - Jedna pevná struktura (~680 B) = 1 jediný Wi-Fi UDP paket (< 1 ms!)
//  - Žádné TCP zasekávání ani čekání na ACK, žádné formátování JSONu
//  - Příkazy PC -> ESP32 chodí jako krátký textový UDP datagram ("SIM STEP"...)
// ============================================================================

#define WIFI_UDP_PORT       3334
#define SIM_WIFI_MAGIC      0x5349  // "SI"
#define SIM_WIFI_MAX_RAW    60      // max 60 živých bodů uvnitř pole (120 int16)
#define SIM_WIFI_MAX_FRAW   60      // max 60 surových 360° bodů celého okolí pro náhled pole
#define SIM_WIFI_MAX_CANDS  4
#define SIM_WIFI_MAX_WALLS  8

#pragma pack(push, 1)

struct WifiCand {
    int8_t  id;
    uint8_t type;
    uint8_t ext;
    int16_t x;
    int16_t y;
    int16_t wpx;
    int16_t wpy;
};

struct WifiWall {
    int16_t x1;
    int16_t y1;
    int16_t x2;
    int16_t y2;
};

struct WifiSmCand {
    int16_t  x;
    int16_t  y;
    int16_t  wpx;
    int16_t  wpy;
    uint8_t  type;
    uint16_t hits;
};

struct WifiAnchor {
    int16_t x;
    int16_t y;
};

struct SimWifiPacket {
    uint16_t magic;         // 0x5349
    uint8_t  mode;          // 0=MANUAL, 1=LIDAR
    uint8_t  state;         // Sim::State enum
    uint8_t  done;
    uint8_t  total;
    uint8_t  realOn;
    uint8_t  rbcxOk;
    uint8_t  gyroOk;
    uint8_t  hasVia;
    uint8_t  lfov180;       // 1 = 180°, 0 = 360°
    uint8_t  ancLocked;
    uint8_t  ancPairs;
    int8_t   targetId;
    uint16_t step;
    uint16_t scans;
    uint16_t logSeq;        // inkrementuje se při každé nové log zprávě

    float    robotX;
    float    robotY;
    float    robotH;
    float    startX;
    float    startY;
    float    startH;
    float    twpX;
    float    twpY;
    float    viaX;
    float    viaY;
    float    scale;
    float    ryaw;
    float    rdist;
    float    fps;
    float    lrange;
    float    loff;

    float    locX;
    float    locY;
    float    locDeg;
    float    locConf;

    uint8_t  candCount;
    uint8_t  wallCount;
    uint8_t  smCandCount;
    uint8_t  smWallCount;
    uint8_t  ancCount;
    uint8_t  rawCount;

    WifiCand   cands[SIM_WIFI_MAX_CANDS];
    WifiWall   walls[SIM_WIFI_MAX_WALLS];
    WifiSmCand smCands[SIM_WIFI_MAX_CANDS];
    WifiWall   smWalls[SIM_WIFI_MAX_WALLS];
    WifiAnchor anchors[SIM_WIFI_MAX_CANDS];
    int16_t    rawXY[SIM_WIFI_MAX_RAW * 2];

    uint16_t fieldW;        // detekovaná šířka pole v mm (výchozí 2400)
    uint16_t fieldH;        // detekovaná výška pole v mm (výchozí 3500)
    int16_t  fieldThetaCdeg;// natočení pole * 100
    uint8_t  fieldEnv;      // 0=NEZNAMO, 1=VOLNO, 2=MISTNOST, 3=OBALKA
    uint8_t  fieldLocked;   // 1 = pole zamčeno ze startu
    uint8_t  fieldConfPct;  // jistota detekce pole 0..100 %
    uint8_t  fieldRawCount; // počet surových 360° bodů okolí
    int16_t  fieldRawXY[SIM_WIFI_MAX_FRAW * 2];

    char     lastCmd[32];
    char     lastLog[96];
};

// ============================================================================
//  Plný nefiltrovaný 360° RAW sken pro field_viz.py (detekce hřiště na plný dosah)
//  - Posílá se přes stejný UDP port 3334 jako 2-3 pakety (< 2 ms za celý sken)
//  - Zachovává i body s dist_mm == 0 (mimo dosah / bez odrazu)
// ============================================================================
#define RAW_WIFI_MAGIC      0x5257  // "RW"
#define RAW_CHUNK_MAX_PTS   240     // 16 B hlavička + 240 * 5 B = 1216 B (< MTU)

struct RawLidarPt {
    uint16_t angle_cdeg;    // úhel v setinách stupně [0..35999]
    uint16_t dist_mm;       // 0 = mimo dosah / bez odrazu, jinak mm
    uint8_t  intensity;     // odrazivost 0..255
};

struct RawScanChunkPacket {
    uint16_t   magic;        // 0x5257 ("RW")
    uint16_t   scanSeq;      // pořadové číslo skenu
    uint8_t    chunkIdx;     // 0 .. chunkTotal - 1
    uint8_t    chunkTotal;   // celkem částí (1..4)
    uint16_t   totalPts;     // celkový počet surových bodů ve skenu
    uint16_t   pointCount;   // počet bodů v tomto paketu
    uint16_t   angleOffCdeg; // angle_offset_deg * 100
    float      fps;          // frekvence LiDARu (Hz)
    RawLidarPt pts[RAW_CHUNK_MAX_PTS];
};

// ============================================================================
//  Binární UDP stav pro blbot_viz.py (větev mod_blby_robot, port 3334)
//  - Žádné pole, žádné kotvy, žádná mapa — jen detekované stěny (~17-47 cm),
//    volné svíčky, stav stavového automatu a řízení oblouku kolem stěny!
// ============================================================================
#define BLBOT_WIFI_MAGIC      0x424C  // "BL"
#define BLBOT_MAX_WALLS       10
#define BLBOT_MAX_ROOM_WALLS  8
#define BLBOT_MAX_CANDLES     6
#define BLBOT_MAX_RAW_PREVIEW 144  // 1004 B celkem -> pořád 1 jediný UDP paket (< MTU)!

struct BlbotWifiWall {
    int16_t  x1, y1, x2, y2;
    uint16_t lenMm;
    uint8_t  pts;
    uint8_t  flags; // bit 0 = hasCorner (L/U), bit 1 = isTarget
};

struct BlbotWifiCandle {
    int16_t  x, y;
    uint16_t distMm;
    uint8_t  pts;
    uint8_t  flags; // bit 0 = isTarget, bit 1 = isolated
};

struct BlbotWifiPacket {
    uint16_t magic;            // 0x424C
    uint8_t  state;            // BlbotState enum
    uint8_t  targetType;       // 0=NONE, 1=WALL, 2=SOLO_CANDLE
    uint8_t  rbcxOk;
    uint8_t  gyroOk;
    int8_t   orbitSide;        // -1 = střed vlevo (CCW), +1 = střed vpravo (CW)
    uint8_t  sideCandleFound;
    uint8_t  sideWallBlocked;
    uint8_t  extinguishedCnt;
    uint8_t  wallCount;
    uint8_t  roomWallCount;
    uint8_t  candleCount;
    uint8_t  rawCount;
    uint16_t scans;
    uint16_t logSeq;
    uint16_t maxRangeMm;

    float    fps;
    float    gyroDeg;
    float    velLeftPct;
    float    velRightPct;
    float    orbitAccumDeg;
    float    sideDistMm;
    float    sideCandleAngDeg;
    float    sideCandleDistMm;
    float    targetX;
    float    targetY;
    float    targetDistMm;
    float    targetAngDeg;

    uint8_t  cornerValid;      // bit 0 = valid, bit 1 = isU (3 stěny), bit 2 = onOpenSide
    int16_t  cornerVx, cornerVy;
    int16_t  cornerCx, cornerCy;
    int16_t  cornerWpx, cornerWpy;

    BlbotWifiWall   walls[BLBOT_MAX_WALLS];
    BlbotWifiWall   roomWalls[BLBOT_MAX_ROOM_WALLS];
    BlbotWifiCandle candles[BLBOT_MAX_CANDLES];
    int16_t         rawXY[BLBOT_MAX_RAW_PREVIEW * 2];

    char lastLog[96];
};

#pragma pack(pop)
