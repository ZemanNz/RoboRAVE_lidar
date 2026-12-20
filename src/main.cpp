#include <Arduino.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "mission_sim.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  LIDAR_SVICKY_27 — Hlavní ESP32 (LiDAR + jednoduchý UART do RBCX)
//  - Serial  (USB,  921600 Bd)  <-> PC (simulátor sim_viz.py / příkaz TEST)
//  - Serial2 (RX13, 230400 Bd)  <-- LiDAR Waveshare D200
//  - Serial1 (RX16/TX17, 460800 Bd) <-> RBCX (dvě struktury: Prikaz / Stav)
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

static void aktualizujStavRbcx() {
    while (prectiStav(Serial1, stav)) {
        posledniStavMs = millis();
    }
}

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

static bool cekejNaRbcx(uint32_t timeoutMs) {
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        aktualizujStavRbcx();
        if (posledniStavMs > 0) return true;
        delay(10);
    }
    return false;
}

static bool rbcxPripojeno() {
    return posledniStavMs > 0 && (millis() - posledniStavMs < 500);
}

static bool cekejNaHotovo(uint16_t id, uint32_t timeoutMs = 15000) {
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        aktualizujStavRbcx();
        // Během jízdy umožníme okamžitý příkaz "SIM STOP" z PC
        while (Serial.available() > 0) {
            if (Serial.peek() == 'S') {
                String line = Serial.readStringUntil('\n');
                line.trim();
                if (line == "SIM STOP") {
                    posliDoRbcx(CMD_STOP);
                    sim.addLog("Nouzový STOP odeslán do RBCX!");
                    return false;
                }
            } else {
                break;
            }
        }
        if (stav.posledniId == id && stav.hotovo) {
            Serial.printf("# [RBCX] Hotovo (id=%u, uhel=%.1f°, ujeto=%.0f mm)\n",
                          id, stav.uhel, stav.ujetoMm);
            return true;
        }
        delay(10);
    }
    Serial.printf("# [RBCX] Timeout na id=%u!\n", id);
    return false;
}

// Provede krok simulátoru i na fyzickém RBCX robotovi (vzdálenost * měřítko)
static void provedAkciNaRobotovi(const Sim::Action& a) {
    if (!sim.isRealEnabled()) return;
    if (!rbcxPripojeno()) {
        sim.addLog("POZOR: RBCX není připojeno – krok proveden jen virtuálně.");
        return;
    }

    float realMm = a.distMm * sim.getScale();
    uint16_t id = posliDoRbcx(a.cmd, a.angleDeg, realMm, a.speedPct);
    bool ok = cekejNaHotovo(id);

    char msg[120];
    if (ok) {
        if (a.cmd == CMD_OTOC_O)
            snprintf(msg, sizeof(msg), "REAL OK: otočeno %+.1f° (gyro %.1f°).", a.angleDeg, stav.uhel);
        else if (a.cmd == CMD_JED_MM)
            snprintf(msg, sizeof(msg), "REAL OK: ujeto %.0f mm (cíl %.0f mm).", stav.ujetoMm, realMm);
        else
            snprintf(msg, sizeof(msg), "REAL OK: příkaz dokončen.");
    } else {
        snprintf(msg, sizeof(msg), "POZOR: REAL akce přerušena nebo timeout (id=%u).", id);
    }
    sim.addLog(msg);
}

// Přehledné pomocné příkazy, které pošlou rozkaz a počkají na dokončení
static void jedAPockej(float mm, float rychlost = 40) {
    Serial.printf("# [TEST] Jed %.0f mm (rychlost %.0f %%)\n", mm, rychlost);
    cekejNaHotovo(posliDoRbcx(CMD_JED_MM, 0, mm, rychlost));
}

static void otocAPockej(float stupne, float rychlost = 20) {
    Serial.printf("# [TEST] Otoc se o %+.1f° (rychlost %.0f %%)\n", stupne, rychlost);
    cekejNaHotovo(posliDoRbcx(CMD_OTOC_O, stupne, 0, rychlost));
}

static void spustTest() {
    Serial.println("# [TEST] Cekam na pripojeni RBCX...");
    if (!cekejNaRbcx(5000)) {
        Serial.println("# [TEST] RBCX neodpovedelo (pokracuji jen s LiDARem).");
        return;
    }

    Serial.printf("# [TEST] RBCX pripojeno (gyroOk=%d). Start za 2 s...\n", stav.gyroOk);
    delay(2000);

    // Tady je celá testovací jízda přehledně řádek po řádku:
    posliDoRbcx(CMD_NULUJ_UHEL, 0);
    delay(50);
    jedAPockej(1000, 40);     // 1) 1 metr rovně dopředu
    delay(500);
    otocAPockej(90, 20);      // 2) +90° doprava
    delay(500);
    otocAPockej(-180, 20);    // 3) -180° doleva

    Serial.println("# [TEST] HOTOVO!");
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
            if (strcmp(rxLine, "TEST") == 0) {
                spustTest();
            } else if (strcmp(rxLine, "SIM STOP") == 0) {
                posliDoRbcx(CMD_STOP);
                sim.handleLine(rxLine);
            } else if (sim.handleLine(rxLine)) {
                staticMap.reset();
            }

            // Pokud simulátor vygeneroval krok pohybu, pošli ho rovnou i do RBCX (vzdálenost * scale)
            Sim::Action a;
            if (sim.takeAction(a)) {
                provedAkciNaRobotovi(a);
            }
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
    Serial.println("# [INIT] ESP32 pripravena (UART1 RX=16 TX=17 @ 460800 Bd)");
    Serial.println("# [INIT] Simulator + realny robot (vychozi meritko 0.5x). Test rucne: posli TEST");
}

void loop() {
    // 1. LiDAR: příjem skenů a detekce svíček / stěn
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

    // 2. Průběžný příjem stavu z RBCX (každých 40 ms)
    aktualizujStavRbcx();
    sim.setRbcxStatus(rbcxPripojeno(), stav.gyroOk, stav.uhel, stav.ujetoMm);

    // 3. Komunikace s PC (simulátor / příkaz TEST)
    obsluzPc();
    sim.sendIfNeeded(Serial);
}
