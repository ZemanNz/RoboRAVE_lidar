#include <Arduino.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "comm_protocol.h"
#include "mission_sim.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  LIDAR_SVICKY_27 — Sjednocené hlavní ESP32 (oba vizualizéry + RBCX)
//  - Serial  (USB,  921600 Bd)      <-> PC: lidar_viz.py (VIZ) i sim_viz.py (SIM ...)
//  - Serial2 (RX13, 230400 Bd)      <-- LiDAR Waveshare D200 (otočený o 180°)
//  - Serial1 (RX16/TX17, 460800 Bd) <-> RBCX (dvě struktury: Prikaz / Stav)
//
//  Automatické přepínání podle připojeného programu na PC:
//    - lidar_viz.py pošle "VIZ" (nebo FOV/RANGE/...) -> plný stream pro lidar_viz.py
//    - sim_viz.py pošle "SIM PING" / "SIM ..."      -> simulátor + mini-radar + RBCX
// ============================================================================

#define LIDAR_RX_PIN 13
#define LIDAR_TX_PIN 10

D200Driver      lidar(Serial2, LIDAR_RX_PIN, LIDAR_TX_PIN);
CommProtocol    comm(Serial);
Sim::MissionSim sim;

// Výchozí nastavení pro náš robot a menší pole
FilterConfig config = {
    .min_range_mm       = 130.0f,   // mrtvá zóna D200
    .max_range_mm       = 2200.0f,  // výchozí rozsah 2,2 m
    .min_intensity      = 15,
    .fov_limited        = true,     // na startu jen předních 180° (v poli automaticky 360°)
    .fov_angle_deg      = 180.0f,
    .angle_offset_deg   = 180.0f,   // LiDAR je fyzicky otočený o 180° oproti předku
    .blind_spot_enabled = false,
    .blind_min_deg      = 170.0f,
    .blind_max_deg      = 190.0f
};

static LidarPoint       scanPoints[MAX_LIDAR_POINTS];
static BoundingBox      detectedBoxes[MAX_DETECTED_BOXES];
static BoundingBox      staticBoxes[MAX_DETECTED_BOXES];
static TargetDetail     staticTargets[MAX_DETECTED_BOXES];
static int              staticRoute[MAX_DETECTED_BOXES];
static StaticMapTracker staticMap;

static bool simMode = false;     // false = lidar_viz.py, true = sim_viz.py
static bool autoFov = true;      // na startu 180°, po vyjetí do pole automaticky 360°

// ---- Komunikace s RBCX (dvě jednoduché struktury) ----
static StavPacket stav;
static uint32_t   posledniStavMs = 0;
static uint16_t   dalsiId        = 1;

static void aktualizujStavRbcx() {
    while (prectiStav(Serial1, stav)) {
        posledniStavMs = millis();
    }
}

static bool rbcxPripojeno() {
    return posledniStavMs > 0 && (millis() - posledniStavMs < 500);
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

static bool cekejNaHotovo(uint16_t id, uint32_t timeoutMs = 15000) {
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        aktualizujStavRbcx();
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

static void jedAPockej(float mm, float rychlost = 40) {
    Serial.printf("# [TEST] Jed %.0f mm (rychlost %.0f %%)\n", mm, rychlost);
    cekejNaHotovo(posliDoRbcx(CMD_JED_MM, 0, mm, rychlost));
}

static void otocAPockej(float stupne, float rychlost = 20) {
    Serial.printf("# [TEST] Otoc se o %+.1f° (rychlost %.0f %%)\n", stupne, rychlost);
    cekejNaHotovo(posliDoRbcx(CMD_OTOC_O, stupne, 0, rychlost));
}

static void spustTest() {
    if (!cekejNaRbcx(5000)) {
        Serial.println("# [TEST] RBCX neodpovedelo.");
        return;
    }
    delay(2000);
    posliDoRbcx(CMD_NULUJ_UHEL, 0);
    delay(50);
    jedAPockej(1000, 40);
    delay(500);
    otocAPockej(90, 20);
    delay(500);
    otocAPockej(-180, 20);
    Serial.println("# [TEST] HOTOVO!");
}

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

// ---- Příjem příkazů z PC (pro lidar_viz.py i sim_viz.py) ----
static char rxLine[128];
static int  rxIdx = 0;

static void zpracujRadekPc(char* line) {
    if (line[0] == '\0') return;

    if (strcmp(line, "TEST") == 0) {
        spustTest();
        return;
    }
    if (strcmp(line, "VIZ") == 0) {
        simMode = false;
        Serial.println(F("# [MODE] Prepnut na plny stream (lidar_viz.py)"));
        return;
    }
    if (strncmp(line, "SIM ", 4) == 0) {
        simMode = true;
        if (strcmp(line, "SIM STOP") == 0) {
            posliDoRbcx(CMD_STOP);
            sim.handleLine(line);
        } else {
            bool isReset = (strcmp(line, "SIM RESET") == 0 || strncmp(line, "SIM PLACE", 9) == 0);
            if (sim.handleLine(line)) staticMap.reset();
            if (isReset) {
                autoFov = true;
                config.fov_limited = true; // zpět na předních 180° na startu
                staticMap.reset();
            }
        }
        Sim::Action a;
        if (sim.takeAction(a)) {
            provedAkciNaRobotovi(a);
        }
        // Jakmile robot opustí startovní hranu, přepni LiDAR z 180° na 360°
        if (autoFov && sim.isInField() && config.fov_limited) {
            config.fov_limited = false;
            sim.addLog("FoV přepnuto automaticky na 360° (robot vyjel do pole).");
        }
        return;
    }

    // Příkazy z lidar_viz.py (FOV, RANGE, INTENSITY, OFFSET, BLIND, RESET_MAP)
    simMode = false;
    if (strncmp(line, "FOV ", 4) == 0) autoFov = false;
    bool resetMapRequested = false;
    bool changed = comm.handleCommandLine(line, config, &resetMapRequested);
    if (changed || resetMapRequested) {
        staticMap.reset();
    }
}

static void obsluzPc() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            rxLine[rxIdx] = '\0';
            rxIdx = 0;
            zpracujRadekPc(rxLine);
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
    Serial.println(F("# [INIT] Kybernoid 27 sjednoceny firmware (range=2200 mm, offset=180°, start FoV=180°)"));
}

void loop() {
    // 1. LiDAR: sběr bodů a výpočet detekce
    lidar.update(config);
    if (lidar.hasNewScan()) {
        uint32_t tStart = micros();
        int rawCount = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
        int validCount = 0, boxCount = 0, staticCount = 0, targetCount = 0, routeCount = 0;

        FilterPipeline::apply(scanPoints, rawCount, config, validCount);
        BoxDetector::process(scanPoints, rawCount, detectedBoxes, boxCount);
        staticMap.update(scanPoints, rawCount, detectedBoxes, boxCount);
        staticMap.getStaticBoxes(staticBoxes, staticCount, 3);
        staticMap.getStaticTargets(staticTargets, targetCount, staticRoute, routeCount, 3);

        // Aktualizuj data pro sim_viz.py (živé cíle + náhled pro mini-radar vlevo dole)
        sim.setLiveTargets(staticTargets, targetCount, lidar.getScanFps(), staticMap.getTotalScans());
        sim.setRawPreview(scanPoints, rawCount, config.max_range_mm, config.fov_limited, config.angle_offset_deg);

        // Pokud je aktivní lidar_viz.py, pošli kompletní JSON rámec
        if (!simMode) {
            LidarDiagnostics diag;
            diag.scan_fps     = lidar.getScanFps();
            diag.total_points = rawCount;
            diag.valid_points = validCount;
            diag.calc_time_us = micros() - tStart;
            diag.free_heap    = ESP.getFreeHeap();
            diag.crc_errors   = lidar.getCrcErrors();
            comm.sendFrame(scanPoints, rawCount, detectedBoxes, boxCount,
                           staticBoxes, staticCount, staticTargets, targetCount,
                           staticRoute, routeCount, diag, 2);
        }
    }

    // 2. Stav z RBCX (každých 40 ms)
    aktualizujStavRbcx();
    sim.setRbcxStatus(rbcxPripojeno(), stav.gyroOk, stav.uhel, stav.ujetoMm);

    // 3. Příkazy z PC a výstup pro sim_viz.py
    obsluzPc();
    if (simMode) {
        sim.sendIfNeeded(Serial);
    }
}
