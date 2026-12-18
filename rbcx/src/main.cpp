#include "RBCX.h"
#include <Arduino.h>

auto& man = rb::Manager::get();

#include "robot_pohyb.h"
#include "uart_bridge.h"

constexpr float SPEED_TURN = 20.0f;

// ============================================================================
//  TEST OTÁČENÍ (tlačítko UP): +90° R -> -180° L -> +90° R (návrat na 0°)
// ============================================================================
void testTurnCalibration() {
    struct TurnStep { const char* label; float targetDeg; int dir; uint32_t pauseMs; };
    static const TurnStep steps[] = {
        { "+90° DOPRAVA",  90.0f, +1, 1500 },
        { "-180° DOLEVA", 270.0f, -1, 1500 },
        { "+90° DOPRAVA",   0.0f, +1,  500 },
    };

    clearMotionAbort();
    Serial.println("=== TEST OTACENI (90 R -> 180 L -> 90 R): START za 2 s ===");
    gyroBlinkYellowWait(2000, 150);
    man.leds().green(true);
    gyroReset();

    Serial.printf("[TURN] Start: %.2f°\n", gyroGetAngle360());
    for (const auto& s : steps) {
        Serial.printf("[TURN] %s (cil %.1f°)\n", s.label, s.targetDeg);
        turn_gyro(s.targetDeg, SPEED_TURN, 5000, s.dir);
        delay(s.pauseMs);
        Serial.printf("[TURN] Vysledek: %.2f° (chyba %+.2f°)\n",
                      gyroGetAngle360(), gyroAngleDiff(s.targetDeg, gyroGetAngle()));
    }

    Serial.println("=== TEST OTACENI: HOTOVO ===");
    man.leds().green(false);
    man.leds().yellow(true);
}

// ============================================================================
//  TEST 1000 mm ROVNĚ (tlačítko LEFT)
// ============================================================================
void testOneMeter() {
    clearMotionAbort();
    Serial.println("=== TEST 1000 mm ROVNE: START za 2 s (pust robota!) ===");
    gyroBlinkYellowWait(2000, 150);
    man.leds().green(true);
    gyroReset();

    forward_gyro(1000.0f, 45.0f, 0.0f);
    Serial.printf("[1M] HOTOVO. Konecny uhel: %.2f°\n", gyroGetAngle360());

    man.leds().green(false);
    man.leds().yellow(true);
}

// ============================================================================
//  SETUP & LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n[RBCX SVICKY 27] Startuji...");

    man.install(rb::MAN_DISABLE_MOTOR_FAILSAFE);
    man.leds().yellow(true);
    man.leds().red(false);
    man.leds().green(false);

    movementAndGyroInit();
    UartBridge::init();

    Serial.printf("[READY] UART1 slave @ %lu Bd (RX=%d, TX=%d)\n",
                  static_cast<unsigned long>(RobotUart::BAUD_RATE),
                  RBCX_UART_RX_PIN, RBCX_UART_TX_PIN);
    Serial.println("  LEFT = Test 1000 mm rovne");
    Serial.println("  UP   = Test otaceni (90 R -> 180 L -> 90 R)");
    Serial.println("  DOWN = Prekalibrovat gyro v klidu");
}

void loop() {
    UartBridge::tick();

    if (man.buttons().left() == 1) {
        testOneMeter();
        delay(500);
    } else if (man.buttons().up() == 1) {
        testTurnCalibration();
        delay(500);
    } else if (man.buttons().down() == 1) {
        Serial.println("[GYRO] Prekalibrace driftu v klidu...");
        gyroRequestCalibration();
        delay(500);
    }

    delay(10);
}
