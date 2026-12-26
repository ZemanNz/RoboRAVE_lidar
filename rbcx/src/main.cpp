#include "RBCX.h"
#include <Arduino.h>

auto& man = rb::Manager::get();

#include "robot_pohyb.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  RBCX — Jednoduchý pohybový driver (přes 2 struktury z robot_uart_protocol.h)
//  - Core 0 task: čte PrikazPacket a každých 40 ms posílá StavPacket
//  - loop():      provádí pohybové příkazy (otoč, jeď, hašení, kalibrace)
//  - Tlačítka:    LEFT = 1 m rovně | UP = 90 R -> 180 L -> 90 R | DOWN = kalibrace
// ============================================================================

static PrikazPacket cekajiciPrikaz;
static volatile bool     maPrikaz      = false;
static volatile uint16_t posledniId    = 0;
static volatile bool     hotovo        = true;
static volatile bool     velActive     = false;
static volatile uint32_t velUntilMs    = 0;
static volatile float    velLeftPct    = 0.0f;
static volatile float    velRightPct   = 0.0f;

// Odešle aktuální stav robota do LiDAR ESP32
static void posliStav() {
    StavPacket s = {};
    s.posledniId = posledniId;
    s.hotovo     = hotovo;
    s.gyroOk     = getGyroState().initialized;
    s.uhel       = gyroGetAngle360();
    s.ujetoMm    = motionLastDistMm();
    s.btnUp      = man.buttons().up();
    s.btnDown    = man.buttons().down();
    s.btnLeft    = man.buttons().left();
    s.btnRight   = man.buttons().right();
    odesliStav(Serial1, s);
}

// Task na Core 0: příjem příkazů + pravidelné posílání stavu (25 Hz)
static void taskUart(void*) {
    PrikazPacket rx;
    uint32_t posledniTxMs = millis();

    while (true) {
        if (prectiPrikaz(Serial1, rx)) {
            if (rx.prikaz == CMD_STOP) {
                velActive  = false;
                velLeftPct = 0.0f;
                velRightPct = 0.0f;
                requestMotionAbort();
                stopMotors();
                maPrikaz   = false;
                posledniId = rx.id;
                hotovo     = true;
            } else if (rx.prikaz == CMD_RYCHLOSTI) {
                // Plynulé ovládání L/R pro objíždění stěn do kruhu s bezpečnostním watchdogem
                float wdMs = rx.rychlost;
                if (wdMs < 80.0f)  wdMs = 80.0f;
                if (wdMs > 600.0f) wdMs = 600.0f;
                velLeftPct  = rb::clamp(rx.uhel, -100.0f, 100.0f);
                velRightPct = rb::clamp(rx.vzdalenostMm, -100.0f, 100.0f);
                velUntilMs  = millis() + (uint32_t)wdMs;
                velActive   = true;
                posledniId  = rx.id;
                hotovo      = true;
                setMotorsSpeedFloat(velLeftPct, velRightPct);
            } else if (rx.prikaz == CMD_NULUJ_UHEL) {
                velActive = false;
                gyroSetAngle(rx.uhel);
                posledniId = rx.id;
                hotovo     = true;
            } else if (rx.prikaz != CMD_NIC && hotovo) {
                velActive      = false;
                cekajiciPrikaz = rx;
                posledniId     = rx.id;
                hotovo         = false;
                maPrikaz       = true;
            }
        }

        // Watchdog pro CMD_RYCHLOSTI: když ESP32 přestane posílat, okamžitě zastav!
        if (velActive && (int32_t)(millis() - velUntilMs) >= 0) {
            velActive = false;
            stopMotors();
        }

        if (millis() - posledniTxMs >= 40) {
            posledniTxMs = millis();
            posliStav();
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// Provede jeden přijatý příkaz z LiDAR ESP32
static void provedPrikaz(const PrikazPacket& p) {
    clearMotionAbort();
    motionLastDistMm() = 0.0f;

    switch (p.prikaz) {
    case CMD_OTOC_O:
        turn_gyro(normalizeAngle360(gyroGetAngle360() + p.uhel), p.rychlost);
        break;
    case CMD_JED_MM:
        move_straight_gyro(p.vzdalenostMm, p.rychlost, gyroGetAngle360());
        break;
    case CMD_HASIT: {
        float stred = gyroGetAngle360();
        for (int i = 0; i < 4 && !motionAbortFlag(); i++) {
            float cil = stred + ((i % 2 == 0) ? -8.0f : 8.0f);
            align_gyro(normalizeAngle360(cil), 4.5f, 450);
        }
        if (!motionAbortFlag()) align_gyro(stred, 4.5f, 500);
        stopMotors();
        break;
    }
    case CMD_KALIBRUJ:
        stopMotors();
        gyroRequestCalibration();
        for (uint32_t t0 = millis(); millis() - t0 < 2000; delay(10)) {
            if (!getGyroState().calibrateRequested && !getGyroState().isCalibrating) break;
        }
        break;
    default:
        break;
    }

    if (!motionAbortFlag()) {
        posledniId = p.id;
        hotovo = true;
    }
}

// Lokální testovací tlačítka na desce RBCX
static void testOtaceni() {
    clearMotionAbort();
    gyroBlinkYellowWait(2000, 150);
    man.leds().green(true);
    gyroReset();
    turn_gyro(90.0f,  20.0f, 5000, +1); delay(1500);
    turn_gyro(270.0f, 20.0f, 5000, -1); delay(1500);
    turn_gyro(0.0f,   20.0f, 5000, +1); delay(500);
    man.leds().green(false);
    man.leds().yellow(true);
}

static void testMetr() {
    clearMotionAbort();
    gyroBlinkYellowWait(1500, 120);
    man.leds().green(true);
    gyroReset();

    // 1. 1 m rovne na plnou rychlost (100 % = 2500 tps)
    forward_gyro(1000.0f, 100.0f, 0.0f); delay(300);
    // 2. Rychle otaceni: +90°, -180°, +90°
    turn_gyro(90.0f,  95.0f, 5000, +1);  delay(250);
    turn_gyro(270.0f, 95.0f, 5000, -1);  delay(250);
    turn_gyro(0.0f,   95.0f, 5000, +1);  delay(250);
    // 3. Kratke popojizdeni (dojezd 20 cm + couvnuti 20 cm)
    forward_gyro(200.0f,  75.0f, 0.0f);  delay(250);
    backward_gyro(200.0f, 90.0f, 0.0f);

    man.leds().green(false);
    man.leds().yellow(true);
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n[RBCX SVICKY 27] Startuji...");

    man.install(rb::MAN_DISABLE_MOTOR_FAILSAFE);
    man.leds().yellow(true);
    man.leds().red(false);
    man.leds().green(false);

    movementAndGyroInit();

    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    xTaskCreatePinnedToCore(taskUart, "taskUart", 4096, nullptr, 2, nullptr, 0);

    Serial.println("[READY] RBCX driver bezi (UART1 RX=16 TX=17 @ 460800 Bd)");
}

void loop() {
    if (maPrikaz) {
        PrikazPacket p = cekajiciPrikaz;
        maPrikaz = false;
        provedPrikaz(p);
    }

    if (man.buttons().left())      { testMetr();                 delay(500); }
    else if (man.buttons().up())   { testOtaceni();              delay(500); }
    else if (man.buttons().down()) { gyroRequestCalibration();   delay(500); }

    delay(10);
}
