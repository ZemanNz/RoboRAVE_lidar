#include <Arduino.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "mission_sim.h"
#include "rbcx_link.h"

// ============================================================
//  LIDAR_SVICKY_27 - ESP32 Master (LiDAR + binární UART1 -> RBCX)
//  Po handshake s RBCX automaticky spustí testovací sekvenci:
//    1) 1000 mm rovně dopředu
//    2) +90° doprava
//    3) -180° doleva
//  Zopakování testu: pošli přes USB Serial řádek "TEST".
// ============================================================

#define LIDAR_RX_PIN 13
#define LIDAR_TX_PIN 10

D200Driver lidar(Serial2, LIDAR_RX_PIN, LIDAR_TX_PIN);
Sim::MissionSim sim;
RbcxLink rbcx(Serial1, LIDAR_TO_RBCX_RX_PIN, LIDAR_TO_RBCX_TX_PIN);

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

static LidarPoint   scanPoints[MAX_LIDAR_POINTS];
static BoundingBox  detectedBoxes[MAX_DETECTED_BOXES];
static TargetDetail staticTargets[MAX_DETECTED_BOXES];
static int          staticRoute[MAX_DETECTED_BOXES];
static StaticMapTracker staticMap;

static char rxLine[128];
static int  rxIdx = 0;

// ---- Kroky jednorázového UART testu (tabulka = na první pohled vidět co se děje) ----
struct TestStep {
    const char* label;
    uint32_t    delayBeforeMs;
    uint16_t  (*run)();
};

static const TestStep TEST_STEPS[] = {
    { "1/3 MV 1000 mm",       2000, []() -> uint16_t { rbcx.syncYaw(0.0f); return rbcx.moveStraight(1000.0f, 40.0f); } },
    { "2/3 TR +90° doprava",   500, []() -> uint16_t { return rbcx.turnRelative(90.0f, 20.0f); } },
    { "3/3 TR -180° doleva",   500, []() -> uint16_t { return rbcx.turnRelative(-180.0f, 20.0f); } },
};
constexpr size_t TEST_STEP_COUNT = sizeof(TEST_STEPS) / sizeof(TEST_STEPS[0]);

static size_t   testIdx           = 0;
static bool     testWaitHandshake = true;
static bool     testWaitingDone   = false;
static uint32_t testTimerMs       = 0;
static uint16_t testCmdId         = 0;

static void startUartTest() {
    testIdx = 0;
    testWaitHandshake = !rbcx.isConnected();
    testWaitingDone = false;
    testTimerMs = millis();
    Serial.println(F("# [UART TEST] Test zarazen (1 m -> +90 R -> -180 L)"));
}

static void updateUartTest() {
    RbcxErrorEvent err;
    if (rbcx.consumeError(err)) {
        Serial.printf("# [UART TEST] CHYBA (id=%u, stav=%s): %s\n",
                      err.cmdId,
                      RobotUart::motionStateName(rbcx.getMotionState()),
                      RobotUart::errorCodeName(err.code));
    }

    if (testIdx >= TEST_STEP_COUNT) return;

    // 1. Čekání na handshake READY z RBCX
    if (testWaitHandshake) {
        if (!rbcx.isConnected()) return;
        testWaitHandshake = false;
        testTimerMs = millis();
        Serial.printf("# [UART TEST] Handshake OK (gyro_ok=%d). Startuji za 2 s...\n",
                      rbcx.isGyroOk() ? 1 : 0);
        return;
    }

    // 2. Pauza před krokem a odeslání příkazu
    if (!testWaitingDone) {
        if (millis() - testTimerMs < TEST_STEPS[testIdx].delayBeforeMs) return;
        testCmdId = TEST_STEPS[testIdx].run();
        testWaitingDone = true;
        Serial.printf("# [UART TEST] %s (id=%u)\n", TEST_STEPS[testIdx].label, testCmdId);
        return;
    }

    // 3. Čekání na DONE od RBCX
    RbcxDoneEvent done;
    if (rbcx.consumeDone(done) && done.cmdId == testCmdId) {
        Serial.printf("# [UART TEST] %s DONE: dist=%.1f mm, yaw=%.2f°\n",
                      TEST_STEPS[testIdx].label, done.distMm, done.yawDeg);
        testWaitingDone = false;
        testTimerMs = millis();
        if (++testIdx >= TEST_STEP_COUNT) {
            Serial.println(F("# [UART TEST] === TEST DOKONCEN! ==="));
        }
    }
}

static void pollPcCommands() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            rxLine[rxIdx] = '\0';
            rxIdx = 0;
            if (strcmp(rxLine, "TEST") == 0) {
                startUartTest();
            } else if (sim.handleLine(rxLine)) {
                staticMap.reset();
            }
        } else if (rxIdx < (int)sizeof(rxLine) - 1) {
            rxLine[rxIdx++] = c;
        } else {
            rxIdx = 0;
        }
    }
}

static void processLidarScan() {
    if (!lidar.hasNewScan()) return;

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

void setup() {
    Serial.begin(921600);
    delay(100);

    lidar.init();
    sim.begin();
    rbcx.init();

    Serial.println(F("# [INIT] Kybernoid 27 - ESP32 Master + RBCX UART1 (RX=16, TX=17 @ 460800 Bd)"));
    Serial.println(F("# [UART TEST] Cekam na handshake READY z RBCX... (opakovat: posli TEST)"));
}

void loop() {
    lidar.update(config);
    rbcx.update();
    pollPcCommands();
    updateUartTest();
    processLidarScan();
    sim.sendIfNeeded(Serial);
}
