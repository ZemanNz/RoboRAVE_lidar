#include <Arduino.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "mission_sim.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  LIDAR_SVICKY_27 — Hlavní ESP32 (LiDAR + jednoduchý UART do RBCX)
//  Po připojení RBCX provede test: 1000 mm rovně -> +90° doprava -> -180° doleva
//  Zopakování testu: pošli přes USB Serial "TEST".
// ============================================================================

#define LIDAR_RX_PIN 13
#define LIDAR_TX_PIN 10

D200Driver      lidar(Serial2, LIDAR_RX_PIN, LIDAR_TX_PIN);
Sim::MissionSim sim;

FilterConfig config = {
    .min_range_mm = 130.0f,
    .max_range_mm = 4000.0f,
    .min_intensity = 15,
    .fov_limited = false,
    .fov_angle_deg = 180.0f,
    .angle_offset_deg = 0.0f,
    .blind_spot_enabled = false,
    .blind_min_deg = 170.0f,
    .blind_max_deg = 190.0f
};

static LidarPoint       scanPoints[MAX_LIDAR_POINTS];
static BoundingBox      detectedBoxes[MAX_DETECTED_BOXES];
static TargetDetail     staticTargets[MAX_DETECTED_BOXES];
static int              staticRoute[MAX_DETECTED_BOXES];
static StaticMapTracker staticMap;

// ---- Komunikace s RBCX (dvě jednoduché struktury) ----
static StavPacket stav;
static uint32_t   posledniStavMs = 0;
static uint16_t   dalsiId        = 1;

static bool     rbcxPripojeno()    { return posledniStavMs > 0 && (millis() - posledniStavMs < 500); }
static bool     rbcxHotovo(uint16_t id) { return stav.posledniId == id && stav.hotovo; }

static uint16_t posliDoRbcx(uint8_t prikaz, float uhel = 0, float mm = 0, float rychlost = 0) {
    PrikazPacket pkt = {};
    pkt.id           = dalsiId++;
    pkt.prikaz       = prikaz;
    pkt.uhel         = uhel;
    pkt.vzdalenostMm = mm;
    pkt.rychlost     = rychlost;
    odesliPrikaz(Serial1, pkt);
    return pkt.id;
}

// ---- Jednoduchý test: 1 m -> +90° -> -180° ----
static int      krokTestu   = 0;       // 0=čeká na RBCX, 1..3=pohyby, 99=hotovo
static uint16_t aktivniId   = 0;
static uint32_t casTestuMs  = 0;
static bool     cekaNaRbcx  = false;

static void spustTest() {
    krokTestu = 0;
    cekaNaRbcx = false;
    casTestuMs = millis();
    Serial.println("# [TEST] Pripraveno (1000 mm -> +90 -> -180)");
}

static void obsluzTest() {
    if (krokTestu == 99) return;

    if (krokTestu == 0) {
        if (!rbcxPripojeno()) return;
        krokTestu = 1;
        casTestuMs = millis();
        Serial.printf("# [TEST] RBCX pripojeno (gyroOk=%d), start za 2 s...\n", stav.gyroOk);
        return;
    }

    if (cekaNaRbcx) {
        if (!rbcxHotovo(aktivniId)) return;
        Serial.printf("# [TEST] Krok %d hotovo (uhel=%.1f°, ujeto=%.0f mm)\n",
                      krokTestu, stav.uhel, stav.ujetoMm);
        cekaNaRbcx = false;
        casTestuMs = millis();
        krokTestu = (krokTestu < 3) ? (krokTestu + 1) : 99;
        if (krokTestu == 99) Serial.println("# [TEST] HOTOVO!");
        return;
    }

    uint32_t pauza = (krokTestu == 1) ? 2000 : 500;
    if (millis() - casTestuMs < pauza) return;

    if (krokTestu == 1) {
        posliDoRbcx(CMD_NULUJ_UHEL, 0);
        aktivniId = posliDoRbcx(CMD_JED_MM, 0, 1000, 40);
        Serial.println("# [TEST] 1/3: Jed 1000 mm rovne");
    } else if (krokTestu == 2) {
        aktivniId = posliDoRbcx(CMD_OTOC_O, 90, 0, 20);
        Serial.println("# [TEST] 2/3: Otoc se o +90° doprava");
    } else if (krokTestu == 3) {
        aktivniId = posliDoRbcx(CMD_OTOC_O, -180, 0, 20);
        Serial.println("# [TEST] 3/3: Otoc se o -180° doleva");
    }
    cekaNaRbcx = true;
}

// ---- Příjem textových příkazů z PC přes USB ----
static char rxLine[128];
static int  rxIdx = 0;

static void obsluzPc() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            rxLine[rxIdx] = '\0';
            rxIdx = 0;
            if (strcmp(rxLine, "TEST") == 0) spustTest();
            else if (sim.handleLine(rxLine)) staticMap.reset();
        } else if (rxIdx < (int)sizeof(rxLine) - 1) {
            rxLine[rxIdx++] = c;
        } else {
            rxIdx = 0;
        }
    }
}

void setup() {
    Serial.begin(921600);
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    delay(100);

    lidar.init();
    sim.begin();
    spustTest();
    Serial.println("# [INIT] ESP32 pripravena (UART1 RX=16 TX=17 @ 460800 Bd)");
}

void loop() {
    // 1. LiDAR
    lidar.update(config);
    if (lidar.hasNewScan()) {
        int rawCount = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
        int validCount = 0, boxCount = 0, targetCount = 0, routeCount = 0;
        FilterPipeline::apply(scanPoints, rawCount, config, validCount);
        BoxDetector::process(scanPoints, rawCount, detectedBoxes, boxCount);
        staticMap.update(scanPoints, rawCount, detectedBoxes, boxCount);
        staticMap.getStaticTargets(staticTargets, targetCount, staticRoute, routeCount, 3);
        sim.setLiveTargets(staticTargets, targetCount, lidar.getScanFps(), staticMap.getTotalScans());
    }

    // 2. Příjem stavu z RBCX (každých 40 ms)
    while (prectiStav(Serial1, stav)) {
        posledniStavMs = millis();
    }

    // 3. PC příkazy, test a simulátor
    obsluzPc();
    obsluzTest();
    sim.sendIfNeeded(Serial);
}
