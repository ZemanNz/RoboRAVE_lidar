#include "RBCX.h"
#include <Arduino.h>

auto &man = rb::Manager::get();

#include "robot_pohyb.h"
#include "uart_bridge.h"

constexpr float SPEED_TURN = 20.0f;

// ============================================================================
// TEST OTÁČENÍ GYROSKOPEM (pro doladění GYRO_SCALE_CORRECTION)
// Sekvence: +90° doprava -> pauza -> -180° doleva -> pauza -> +90° doprava (cíl 0°)
// ============================================================================
void test_turn_calibration() {
    clearMotionAbort();
    Serial.println("=== TEST OTACENI (90 R -> 180 L -> 90 R): START za 2 s ===");
    gyroBlinkYellowWait(2000, 150);
    man.leds().green(true);
    gyroReset();

    Serial.printf("[TURN] 0) Start: %.2f°\n", gyroGetAngle360());

    Serial.println("[TURN] 1) +90° DOPRAVA (cil: 90.0°)");
    turn_gyro(90.0f, SPEED_TURN, 5000, +1);
    delay(1500);
    Serial.printf("[TURN] Po kroku 1 (cil 90.0°):  %.2f° (chyba %+.2f°)\n",
                  gyroGetAngle360(), gyroAngleDiff(90.0f, gyroGetAngle()));

    Serial.println("[TURN] 2) -180° DOLEVA (cil: 270.0°)");
    turn_gyro(270.0f, SPEED_TURN, 5000, -1);
    delay(1500);
    Serial.printf("[TURN] Po kroku 2 (cil 270.0°): %.2f° (chyba %+.2f°)\n",
                  gyroGetAngle360(), gyroAngleDiff(270.0f, gyroGetAngle()));

    Serial.println("[TURN] 3) +90° DOPRAVA (cil: 0.0°)");
    turn_gyro(0.0f, SPEED_TURN, 5000, +1);
    delay(500);
    Serial.printf("[TURN] Po kroku 3 (cil 0.0°):   %.2f° (chyba %+.2f°)\n",
                  gyroGetAngle360(), gyroAngleDiff(0.0f, gyroGetAngle()));

    Serial.println("=== TEST OTACENI: HOTOVO ===");
    man.leds().green(false);
    man.leds().yellow(true);
}

// ============================================================================
// TEST 1000 mm ROVNĚ (levé tlačítko)
// ============================================================================
void test_one_meter() {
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

    // Inicializace motorů a externího MPU-6050/6500 přes I2C (gyro_mpu6050.h)
    movementAndGyroInit();

    // Spuštění rychlého obousměrného UART1 bridge pro komunikaci s LiDAR ESP32
    UartBridge::init();

    Serial.println("[READY] RBCX Motion Driver pripraven (UART1 slave rezim).");
    Serial.println("  UART1 = 460800 Bd (RX=16, TX=17), ceka na handshake HI");
    Serial.println("  LEFT  = Test 1000 mm rovne");
    Serial.println("  UP    = Test otaceni (90 R -> 180 L -> 90 R)");
    Serial.println("  DOWN  = Prekalibrovat drift gyroskopu v klidu");
}

void loop() {
    UartBridge::tick();

    if (man.buttons().left() == 1) {
        test_one_meter();
        delay(500);
    }

    if (man.buttons().up() == 1) {
        test_turn_calibration();
        delay(500);
    }

    if (man.buttons().down() == 1) {
        Serial.println("[GYRO] Spoustim prekalibraci driftu v klidu...");
        gyroRequestCalibration();
        delay(500);
    }

    delay(10);
}
