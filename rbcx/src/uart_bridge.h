#pragma once

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "RBCX.h"
#include "robot_pohyb.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  uart_bridge.h  (RBCX Motion Driver - Slave strana)
//  Rychlý obousměrný UART1 (460800 Bd) pro příjem rozkazů z LiDAR ESP32
//  a odesílání potvrzení, výsledků pohybu a živé telemetrie (25 Hz).
// ============================================================================

// >>> PINY UART1 NA RBCX (uprav podle fyzického zapojení, Serial2 je STM32) <<<
constexpr int RBCX_UART_RX_PIN = 16;
constexpr int RBCX_UART_TX_PIN = 17;

namespace UartBridge {

enum class CmdType : uint8_t {
    NONE = 0,
    TURN_REL,     // TR,<id>,<delta_deg>,<spd>
    TURN_ABS,     // TA,<id>,<abs_deg>,<spd>
    ALIGN_ABS,    // AL,<id>,<abs_deg>
    MOVE_DIST,    // MV,<id>,<dist_mm>,<spd>
    DRIVE_CONT,   // DR,<id>,<spd>,<heading>
    EXTINGUISH,   // EX,<id>,<duration_ms>
    CALIBRATE     // CA,<id>
};

struct PendingCommand {
    CmdType  type    = CmdType::NONE;
    uint16_t id      = 0;
    float    p1      = 0.0f;
    float    p2      = 0.0f;
};

struct BridgeState {
    HardwareSerial* port = &Serial1;
    RobotUart::FrameReader reader;
    SemaphoreHandle_t txMutex = nullptr;
    SemaphoreHandle_t cmdMutex = nullptr;

    volatile bool handshakeDone = false;
    volatile uint32_t lastRxMs = 0;
    volatile RobotUart::MotionState state = RobotUart::MotionState::IDLE;
    volatile uint16_t activeCmdId = 0;

    PendingCommand pending;
    volatile bool hasPending = false;

    // Stav pro plynulou jízdu DR (dokud nepřijde ST nebo watchdog)
    volatile bool driveActive = false;
    uint16_t driveCmdId = 0;
    float driveSpeed = 0.0f;
    float driveHeading = 0.0f;
    float driveFilteredCorr = 0.0f;
    float driveDistMm = 0.0f;
    float driveLeftPos = 0.0f;
    float driveRightPos = 0.0f;
};

inline BridgeState& getBridge() {
    static BridgeState st;
    return st;
}

inline void sendLocked(const char* payload) {
    auto& b = getBridge();
    if (b.txMutex) xSemaphoreTake(b.txMutex, portMAX_DELAY);
    RobotUart::sendFrame(*b.port, payload);
    if (b.txMutex) xSemaphoreGive(b.txMutex);
}

inline void sendAck(uint16_t id) {
    char buf[32];
    snprintf(buf, sizeof(buf), "AK,%u", id);
    sendLocked(buf);
}

inline void sendDone(uint16_t id, float distMm) {
    char buf[48];
    snprintf(buf, sizeof(buf), "DN,%u,%.1f,%.2f", id, distMm, gyroGetAngle360());
    sendLocked(buf);
}

inline void sendError(uint16_t id, const char* code) {
    char buf[48];
    snprintf(buf, sizeof(buf), "ER,%u,%s", id, code);
    sendLocked(buf);
}

inline void sendTelemetry() {
    auto& b = getBridge();
    float dist = b.driveActive ? b.driveDistMm : motionLastDistMm();
    char buf[64];
    snprintf(buf, sizeof(buf), "TL,%.2f,%.1f,%.1f,%u,%u",
             gyroGetAngle360(),
             gyroGetRate(),
             dist,
             static_cast<unsigned>(b.state),
             static_cast<unsigned>(b.activeCmdId));
    sendLocked(buf);
}

// Zpracování jednoho validního payloadu v RX tasku (běží okamžitě i za jízdy!)
inline void handlePayload(char* payload) {
    auto& b = getBridge();
    b.lastRxMs = millis();

    // Rozdělení CSV polí (max 5 tokenů)
    char* tok[5] = {nullptr};
    int n = 0;
    char* p = payload;
    while (p && n < 5) {
        tok[n++] = p;
        char* comma = strchr(p, ',');
        if (comma) {
            *comma = '\0';
            p = comma + 1;
        } else {
            break;
        }
    }
    if (n == 0 || !tok[0]) return;

    const char* cmd = tok[0];
    uint16_t id = (n >= 2) ? static_cast<uint16_t>(atoi(tok[1])) : 0;

    // 1. Startovní handshake: HI,<ver> -> RD,<ver>,<gyro_ok>
    if (strcmp(cmd, "HI") == 0) {
        b.handshakeDone = true;
        char buf[32];
        snprintf(buf, sizeof(buf), "RD,%u,%d",
                 RobotUart::PROTOCOL_VERSION,
                 getGyroState().initialized ? 1 : 0);
        sendLocked(buf);
        return;
    }

    // 2. Ping / Watchdog keep-alive: PI,<id> -> PO,<id>
    if (strcmp(cmd, "PI") == 0) {
        char buf[32];
        snprintf(buf, sizeof(buf), "PO,%u", id);
        sendLocked(buf);
        return;
    }

    // 3. Okamžitý STOP: ST,<id> (přeruší jakýkoli běžící pohyb do 1 ms!)
    if (strcmp(cmd, "ST") == 0) {
        requestMotionAbort();
        b.driveActive = false;
        stopMotors();
        if (b.cmdMutex) xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
        b.hasPending = false;
        if (b.cmdMutex) xSemaphoreGive(b.cmdMutex);
        b.state = RobotUart::MotionState::IDLE;
        b.activeCmdId = 0;
        sendAck(id);
        sendDone(id, motionLastDistMm());
        return;
    }

    // 4. Okamžitá synchronizace úhlu gyra: SY,<id>,<abs_deg>
    if (strcmp(cmd, "SY") == 0 && n >= 3) {
        float deg = static_cast<float>(atof(tok[2]));
        gyroSetAngle(deg);
        sendAck(id);
        sendDone(id, 0.0f);
        return;
    }

    // 5. Pohybové / delší příkazy -> zařazení do exekuce v main loopu
    PendingCommand next;
    next.id = id;

    if (strcmp(cmd, "TR") == 0 && n >= 4) {
        next.type = CmdType::TURN_REL;
        next.p1 = static_cast<float>(atof(tok[2]));
        next.p2 = static_cast<float>(atof(tok[3]));
    } else if (strcmp(cmd, "TA") == 0 && n >= 4) {
        next.type = CmdType::TURN_ABS;
        next.p1 = static_cast<float>(atof(tok[2]));
        next.p2 = static_cast<float>(atof(tok[3]));
    } else if (strcmp(cmd, "AL") == 0 && n >= 3) {
        next.type = CmdType::ALIGN_ABS;
        next.p1 = static_cast<float>(atof(tok[2]));
    } else if (strcmp(cmd, "MV") == 0 && n >= 4) {
        next.type = CmdType::MOVE_DIST;
        next.p1 = static_cast<float>(atof(tok[2]));
        next.p2 = static_cast<float>(atof(tok[3]));
    } else if (strcmp(cmd, "DR") == 0 && n >= 4) {
        next.type = CmdType::DRIVE_CONT;
        next.p1 = static_cast<float>(atof(tok[2]));
        next.p2 = static_cast<float>(atof(tok[3]));
    } else if (strcmp(cmd, "EX") == 0 && n >= 3) {
        next.type = CmdType::EXTINGUISH;
        next.p1 = static_cast<float>(atof(tok[2]));
    } else if (strcmp(cmd, "CA") == 0) {
        next.type = CmdType::CALIBRATE;
    } else {
        sendError(id, "UNKNOWN");
        return;
    }

    // Pokud už běží jiný příkaz (mimo plynulého DRIVE, který lze průběžně aktualizovat)
    if (b.state != RobotUart::MotionState::IDLE &&
        !(b.driveActive && next.type == CmdType::DRIVE_CONT)) {
        sendError(id, "BUSY");
        return;
    }

    if (b.cmdMutex) xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
    b.pending = next;
    b.hasPending = true;
    if (b.cmdMutex) xSemaphoreGive(b.cmdMutex);
    sendAck(id);
}

// FreeRTOS task pro okamžitý příjem UART1 rámců a pravidelnou telemetrii
inline void uartRxTask(void* pvParameters) {
    auto& b = getBridge();
    char payload[RobotUart::MAX_PAYLOAD_LEN + 1];
    uint32_t lastTelemetryMs = millis();

    while (true) {
        auto status = b.reader.feed(*b.port, payload, sizeof(payload));
        if (status == RobotUart::FrameReader::Status::FRAME_OK) {
            handlePayload(payload);
        } else if (status == RobotUart::FrameReader::Status::BAD_CHECKSUM) {
            sendError(0, "BAD_CS");
        }

        uint32_t now = millis();
        if (b.handshakeDone && (now - lastTelemetryMs >= RobotUart::TELEMETRY_PERIOD_MS)) {
            lastTelemetryMs = now;
            sendTelemetry();
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// Inicializace UART1 bridge (volat v setup() PO movementAndGyroInit())
inline void init(HardwareSerial& port = Serial1,
                 int rxPin = RBCX_UART_RX_PIN,
                 int txPin = RBCX_UART_TX_PIN) {
    auto& b = getBridge();
    b.port = &port;
    b.txMutex = xSemaphoreCreateMutex();
    b.cmdMutex = xSemaphoreCreateMutex();

    port.setRxBufferSize(1024);
    port.begin(RobotUart::BAUD_RATE, SERIAL_8N1, rxPin, txPin);

    Serial.printf("[UART Bridge] Serial1 ready @ %lu Bd (RX=%d, TX=%d)\n",
                  (unsigned long)RobotUart::BAUD_RATE, rxPin, txPin);

    xTaskCreatePinnedToCore(
        uartRxTask,
        "uartRxTask",
        4096,
        nullptr,
        2,
        nullptr,
        0 // Core 0 (gyroTask běží na Core 1)
    );
}

// Sekvence hašení svíčky (placeholder: jemné kývání doleva/doprava; doplníme pin větráku)
inline void runExtinguishSequence(uint32_t durationMs) {
    if (durationMs < 500) durationMs = 500;
    if (durationMs > 8000) durationMs = 8000;

    float centerHeading = gyroGetAngle360();
    uint32_t tStart = millis();

    // TODO: Zapnout větrák (např. na volný motor M1/M4 nebo GPIO)
    Serial.printf("[EXTINGUISH] Spoustim haseni na %lu ms (stred %.1f°)\n",
                  (unsigned long)durationMs, centerHeading);

    // Jemné kývání +-8° kolem středu svíčky
    int phase = 0;
    while (!motionAbortFlag() && (millis() - tStart < durationMs)) {
        float target = centerHeading;
        if (phase % 4 == 0) target = normalizeAngle360(centerHeading - 8.0f);
        else if (phase % 4 == 2) target = normalizeAngle360(centerHeading + 8.0f);
        align_gyro(target, 4.5f, 450);
        phase++;
    }

    if (!motionAbortFlag()) {
        align_gyro(centerHeading, 4.5f, 500);
    }
    stopMotors();
    // TODO: Vypnout větrák
    Serial.println("[EXTINGUISH] Haseni dokonceno.");
}

// Volat v loop() – vykonává zařazené pohyby a hlídá watchdog při DR
inline void tick() {
    auto& b = getBridge();

    // 1. Vyzvedni čekající příkaz (pokud je)
    PendingCommand cmd;
    bool haveCmd = false;
    if (b.hasPending) {
        if (b.cmdMutex) xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
        if (b.hasPending) {
            cmd = b.pending;
            b.hasPending = false;
            haveCmd = true;
        }
        if (b.cmdMutex) xSemaphoreGive(b.cmdMutex);
    }

    if (haveCmd) {
        clearMotionAbort();

        if (cmd.type == CmdType::DRIVE_CONT) {
            // Spuštění nebo aktualizace plynulé jízdy rovně
            if (!b.driveActive) {
                auto& man = rb::Manager::get();
                man.motor(MOTOR_LEFT_ID).setCurrentPosition(0);
                man.motor(MOTOR_RIGHT_ID).setCurrentPosition(0);
                b.driveFilteredCorr = 0.0f;
                b.driveDistMm = 0.0f;
                motionLastDistMm() = 0.0f;
            }
            b.driveActive = true;
            b.driveCmdId = cmd.id;
            b.driveSpeed = cmd.p1;
            b.driveHeading = normalizeAngle360(cmd.p2);
            b.activeCmdId = cmd.id;
            b.state = RobotUart::MotionState::DRIVE;
        } else {
            b.driveActive = false;
            b.activeCmdId = cmd.id;
            motionLastDistMm() = 0.0f;

            switch (cmd.type) {
                case CmdType::TURN_REL: {
                    b.state = RobotUart::MotionState::BUSY;
                    float target = normalizeAngle360(gyroGetAngle360() + cmd.p1);
                    turn_gyro(target, cmd.p2);
                    break;
                }
                case CmdType::TURN_ABS: {
                    b.state = RobotUart::MotionState::BUSY;
                    turn_gyro(normalizeAngle360(cmd.p1), cmd.p2);
                    break;
                }
                case CmdType::ALIGN_ABS: {
                    b.state = RobotUart::MotionState::BUSY;
                    align_gyro(normalizeAngle360(cmd.p1));
                    break;
                }
                case CmdType::MOVE_DIST: {
                    b.state = RobotUart::MotionState::BUSY;
                    move_straight_gyro(cmd.p1, cmd.p2, gyroGetAngle360());
                    break;
                }
                case CmdType::EXTINGUISH: {
                    b.state = RobotUart::MotionState::EXTINGUISH;
                    runExtinguishSequence(static_cast<uint32_t>(cmd.p1));
                    break;
                }
                case CmdType::CALIBRATE: {
                    b.state = RobotUart::MotionState::CALIB;
                    stopMotors();
                    gyroRequestCalibration();
                    uint32_t t0 = millis();
                    while (millis() - t0 < 2000) {
                        if (!getGyroState().calibrateRequested && !getGyroState().isCalibrating) break;
                        delay(10);
                    }
                    break;
                }
                default:
                    break;
            }

            bool wasAborted = motionAbortFlag();
            b.state = RobotUart::MotionState::IDLE;
            b.activeCmdId = 0;
            if (!wasAborted) {
                sendDone(cmd.id, motionLastDistMm());
            }
        }
    }

    // 2. Průběžná regulace pro plynulou jízdu DR + bezpečnostní WATCHDOG (400 ms)
    if (b.driveActive) {
        if (motionAbortFlag()) {
            b.driveActive = false;
            stopMotors();
            b.state = RobotUart::MotionState::IDLE;
            b.activeCmdId = 0;
            return;
        }

        if (millis() - b.lastRxMs > RobotUart::WATCHDOG_MS) {
            uint16_t lostId = b.driveCmdId;
            b.driveActive = false;
            stopMotors();
            b.state = RobotUart::MotionState::IDLE;
            b.activeCmdId = 0;
            sendError(lostId, "WDG");
            Serial.println("[UART Bridge] WATCHDOG: Ztrata spojeni -> STOP motoru!");
            return;
        }

        auto& man = rb::Manager::get();
        man.motor(MOTOR_LEFT_ID).requestInfo([&](rb::Motor& info) { b.driveLeftPos = info.position(); });
        man.motor(MOTOR_RIGHT_ID).requestInfo([&](rb::Motor& info) { b.driveRightPos = info.position(); });

        float speedSign = (b.driveSpeed < 0.0f) ? -1.0f : 1.0f;
        float absSpeed = std::min(std::abs(b.driveSpeed), 60.0f);
        float avgTicks = (std::abs(b.driveLeftPos) + std::abs(b.driveRightPos)) / 2.0f;
        b.driveDistMm = (avgTicks / PREVOD_MOTORU) * WHEEL_CIRCUMFERENCE_AVG_MM * speedSign;
        motionLastDistMm() = b.driveDistMm;

        float leftScale  = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_LEFT_MM;
        float rightScale = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_RIGHT_MM;
        float corr = computeSmoothGyroCorrection(b.driveHeading, b.driveFilteredCorr, 0.45f, 0.04f, 6.0f);
        if (speedSign < 0.0f) corr = -corr;

        float speedL = absSpeed * leftScale + corr;
        float speedR = absSpeed * rightScale - corr;
        setMotorsSpeedFloat(speedL * speedSign, speedR * speedSign);
    }
}

} // namespace UartBridge
