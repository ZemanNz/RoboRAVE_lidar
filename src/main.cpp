#include <Arduino.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "mission_sim.h"

// ============================================================
//  LIDAR_SVICKY_27 - větev SIMULACE
//  Krokový simulátor mise hašení svíček.
//  ESP32 počítá VŠE (detekce z LiDARu, mapa hřiště, výběr svíčky,
//  úhly, vzdálenosti, UART příkazy pro RBCX). PC (sim_viz.py) jen
//  zobrazuje stav a posílá tlačítka jako textové příkazy "SIM ...".
// ============================================================

// Piny UART2 pro LiDAR
#define LIDAR_RX_PIN 13
#define LIDAR_TX_PIN 10

D200Driver lidar(Serial2, LIDAR_RX_PIN, LIDAR_TX_PIN);
Sim::MissionSim sim;

// Výchozí konfigurace filtrů
FilterConfig config = {
    .min_range_mm = 130.0f,     // Mrtvá zóna D200
    .max_range_mm = 4000.0f,    // Rozsah hřiště / testovací místnosti
    .min_intensity = 15,        // Práh odrazivosti
    .fov_limited = false,       // false = 360°, true = dopředný kužel
    .fov_angle_deg = 180.0f,    // Úhel dopředného kuželu
    .angle_offset_deg = 0.0f,   // Fyzické pootočení
    .blind_spot_enabled = false,
    .blind_min_deg = 170.0f,
    .blind_max_deg = 190.0f
};

// Buffery pro zpracování aktuální otáčky
static LidarPoint scanPoints[MAX_LIDAR_POINTS];
static BoundingBox detectedBoxes[MAX_DETECTED_BOXES];
static TargetDetail staticTargets[MAX_DETECTED_BOXES];
static int staticRoute[MAX_DETECTED_BOXES];
static StaticMapTracker staticMap;

// Příjem řádků z PC (USB Serial)
static char rxLine[128];
static int rxIdx = 0;

static void pollPcCommands() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            rxLine[rxIdx] = '\0';
            rxIdx = 0;
            if (sim.handleLine(rxLine)) {
                staticMap.reset();
            }
        } else if (rxIdx < (int)sizeof(rxLine) - 1) {
            rxLine[rxIdx++] = c;
        } else {
            rxIdx = 0;   // přetečení řádku
        }
    }
}

void setup() {
    Serial.begin(921600);
    delay(100);

    lidar.init();
    sim.begin();

    Serial.println(F("# [INIT] Kybernoid 27 - SIMULATOR MISE pripraven"));
}

void loop() {
    // 1. LiDAR běží pořád (pro režim LIDAR / SNAPSHOT)
    lidar.update(config);

    // 2. Tlačítka z PC
    pollPcCommands();

    // 3. Detekce svíček z aktuální otáčky (souřadnice robota)
    if (lidar.hasNewScan()) {
        int rawCount = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
        int validCount = 0;
        FilterPipeline::apply(scanPoints, rawCount, config, validCount);

        int boxCount = 0;
        BoxDetector::process(scanPoints, rawCount, detectedBoxes, boxCount);
        staticMap.update(scanPoints, rawCount, detectedBoxes, boxCount);

        int targetCount = 0, routeCount = 0;
        staticMap.getStaticTargets(staticTargets, targetCount, staticRoute, routeCount, 3);
        sim.setLiveTargets(staticTargets, targetCount, lidar.getScanFps(), staticMap.getTotalScans());
    }

    // 4. Stav simulace do PC (při změně okamžitě, jinak 5 Hz)
    sim.sendIfNeeded(Serial);
}
