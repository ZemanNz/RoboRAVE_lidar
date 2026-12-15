#include "RBCX.h"
#include <Arduino.h>

auto &man = rb::Manager::get();

#include "robot_pohyb.h"
#include "uart_bridge.h"

constexpr float SPEED_TURN = 20.0f;

// ============================================================================
// TEST PŘESNOSTI EXTERNÍHO GYROSKOPU (tlačítko UP)
// Ověří polaritu osy Z, přesnost 90°/180° otáčení i přímou jízdu.
// ============================================================================
void test_gyro() {
    man.leds().green(true);
    Serial.println("=== TEST EXTERNÍHO GYROSKOPU (MPU-6050): START (0°) ===");
    delay(500);
    gyroReset();

    Serial.printf("[TEST] 1) Otacim o 90° DOLEVA (start: %.2f° -> 270°)\n", gyroGetAngle360());
    turn_gyro(270.0f, SPEED_TURN);
    delay(1000);

    Serial.printf("[TEST] 2) Otacim o 180° DOLEVA (start: %.2f° -> 90°)\n", gyroGetAngle360());
    turn_gyro(90.0f, SPEED_TURN, 5000, -1);
    delay(1000);

    Serial.printf("[TEST] 3) Otacim o 180° DOPRAVA (start: %.2f° -> 270°)\n", gyroGetAngle360());
    turn_gyro(270.0f, SPEED_TURN, 5000, +1);
    Serial.printf("[TEST] Po otocenich (cil 270°): %.2f° -> pauza 3 s...\n", gyroGetAngle360());
    delay(3000);

    Serial.println("[TEST] 4) Jedu 1000 mm rovne na 50% podle gyra (cilovy uhel 270°)...");
    forward_gyro(1000.0f, 50.0f, 270.0f);
    Serial.printf("[TEST] Po dojezdu 1000 mm (KONEC): %.2f°\n", gyroGetAngle360());

    man.leds().green(false);
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n[RBCX SVICKY 27] Startuji...");

    man.install(rb::MAN_DISABLE_MOTOR_FAILSAFE);
    man.leds().yellow(true);
    man.leds().red(false);
    man.leds().green(false);

    // Inicializace motorů a externího MPU-6050 přes I2C (gyro_mpu6050.h)
    movementAndGyroInit();

    // Spuštění rychlého obousměrného UART1 bridge pro komunikaci s LiDAR ESP32
    UartBridge::init();

    Serial.println("[READY] RBCX Motion Driver pripraven.");
    Serial.println("  UP   = Test gyroskopu (90° L, 180° L, 180° R, 1000 mm rovne)");
    Serial.println("  DOWN = Prekalibrovat drift gyroskopu v klidu");
}

void loop() {
    // Obsluha příkazů z LiDAR ESP32 přes UART1 (včetně watchdogu při DRIVE)
    UartBridge::tick();

    // Pro diagnostiku osy gyroskopu a smeru odkomentuj radek nize:
    // static uint32_t last_dbg = 0;
    // if (millis() - last_dbg > 250) { gyroDebugPrintAxes(); last_dbg = millis(); }

    if (man.buttons().up() == 1) {
        man.leds().yellow(false);
        test_gyro();
        man.leds().yellow(true);
        delay(500);
    }

    if (man.buttons().down() == 1) {
        Serial.println("[GYRO] Spoustim prekalibraci driftu v klidu...");
        gyroRequestCalibration();
        delay(500);
    }

    delay(10);
}
