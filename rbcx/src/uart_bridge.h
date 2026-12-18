#pragma once

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include "RBCX.h"
#include "robot_pohyb.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  uart_bridge.h  (RBCX Motion Driver - Slave)
//  Binární UART1 bridge (460800 Bd) pro příkazy z LiDAR ESP32 a telemetrii 25 Hz
// ============================================================================

constexpr int RBCX_UART_RX_PIN = 16; // Serial2 je vyhrazen pro STM32
constexpr int RBCX_UART_TX_PIN = 17;

namespace UartBridge {

using RobotUart::CmdType;
using RobotUart::Command;
using RobotUart::ErrorCode;
using RobotUart::MotionState;
using RobotUart::MsgType;

struct BridgeState {
    HardwareSerial* port     = &Serial1;
    RobotUart::PacketReader reader;
    SemaphoreHandle_t txMutex  = nullptr;
    SemaphoreHandle_t cmdMutex = nullptr;

    volatile bool        handshakeDone = false;
    volatile uint32_t    lastRxMs      = 0;
    volatile MotionState state         = MotionState::IDLE;
    volatile uint16_t    activeCmdId   = 0;

    Command       pending;
    volatile bool hasPending = false;

    // Plynulá jízda DRIVE (běží do STOP nebo watchdogu)
    volatile bool driveActive = false;
    uint16_t driveCmdId       = 0;
    float    driveSpeed       = 0.0f;
    float    driveHeading     = 0.0f;
    float    driveFilteredCorr = 0.0f;
    float    driveDistMm      = 0.0f;
    float    driveLeftPos     = 0.0f;
    float    driveRightPos    = 0.0f;
};

inline BridgeState& getBridge() {
    static BridgeState st;
    return st;
}

// --- Thread-safe odesílání ---
template <typename Fn>
inline void sendLocked(Fn fn) {
    auto& b = getBridge();
    if (b.txMutex) xSemaphoreTake(b.txMutex, portMAX_DELAY);
    fn(*b.port);
    if (b.txMutex) xSemaphoreGive(b.txMutex);
}

inline void sendReady(bool gyroOk)      { sendLocked([&](Stream& s) { RobotUart::sendReady(s, RobotUart::PROTOCOL_VERSION, gyroOk); }); }
inline void sendPong(uint16_t id)       { sendLocked([&](Stream& s) { RobotUart::sendPong(s, id); }); }
inline void sendAck(uint16_t id)        { sendLocked([&](Stream& s) { RobotUart::sendAck(s, id); }); }
inline void sendError(uint16_t id, ErrorCode code) { sendLocked([&](Stream& s) { RobotUart::sendError(s, id, code); }); }
inline void sendDone(uint16_t id, float distMm) {
    const float yaw = gyroGetAngle360();
    sendLocked([&](Stream& s) { RobotUart::sendDone(s, id, distMm, yaw); });
}

inline void sendTelemetry() {
    auto& b = getBridge();
    RobotUart::Telemetry tl;
    tl.yawDeg        = gyroGetAngle360();
    tl.rateDegPerSec = gyroGetRate();
    tl.distMm        = b.driveActive ? b.driveDistMm : motionLastDistMm();
    tl.activeId      = b.activeCmdId;
    tl.state         = b.state;
    sendLocked([&](Stream& s) { RobotUart::sendTelemetry(s, tl); });
}

// --- Pomocníci pro stav a frontu 1 příkazu ---
inline void setIdle() {
    auto& b = getBridge();
    b.driveActive = false;
    b.state       = MotionState::IDLE;
    b.activeCmdId = 0;
}

inline void clearPending() {
    auto& b = getBridge();
    if (b.cmdMutex) xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
    b.hasPending = false;
    if (b.cmdMutex) xSemaphoreGive(b.cmdMutex);
}

inline void queuePending(const Command& cmd) {
    auto& b = getBridge();
    if (b.cmdMutex) xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
    b.pending    = cmd;
    b.hasPending = true;
    if (b.cmdMutex) xSemaphoreGive(b.cmdMutex);
}

inline bool takePending(Command& out) {
    auto& b = getBridge();
    if (!b.hasPending) return false;
    bool ok = false;
    if (b.cmdMutex) xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
    if (b.hasPending) { out = b.pending; b.hasPending = false; ok = true; }
    if (b.cmdMutex) xSemaphoreGive(b.cmdMutex);
    return ok;
}

// --- Zpracování paketu v RX tasku (okamžitá reakce i za jízdy) ---
inline void handlePacket(const RobotUart::Packet& pkt) {
    Command cmd;
    if (pkt.type != MsgType::COMMAND || !pkt.readAs(cmd)) {
        sendError(0, ErrorCode::UNKNOWN);
        return;
    }

    auto& b = getBridge();
    b.lastRxMs = millis();

    switch (cmd.type) {
        case CmdType::HANDSHAKE:
            b.handshakeDone = true;
            sendReady(getGyroState().initialized);
            return;

        case CmdType::PING:
            sendPong(cmd.id);
            return;

        case CmdType::STOP:
            requestMotionAbort();
            stopMotors();
            clearPending();
            setIdle();
            sendAck(cmd.id);
            sendDone(cmd.id, motionLastDistMm());
            return;

        case CmdType::SYNC_YAW:
            gyroSetAngle(cmd.angleDeg);
            sendAck(cmd.id);
            sendDone(cmd.id, 0.0f);
            return;

        case CmdType::TURN_REL:
        case CmdType::TURN_ABS:
        case CmdType::ALIGN:
        case CmdType::MOVE:
        case CmdType::DRIVE:
        case CmdType::EXTINGUISH:
        case CmdType::CALIBRATE:
            break;

        default:
            Serial.printf("[UART] Neznamy prikaz %s id=%u -> %s\n",
                          RobotUart::cmdTypeName(cmd.type), cmd.id,
                          RobotUart::errorCodeName(ErrorCode::UNKNOWN));
            sendError(cmd.id, ErrorCode::UNKNOWN);
            return;
    }

    // Plynulý DRIVE lze průběžně aktualizovat, ostatní příkazy vyžadují IDLE
    if (b.state != MotionState::IDLE && !(b.driveActive && cmd.type == CmdType::DRIVE)) {
        Serial.printf("[UART] Odmitam %s id=%u (stav %s) -> %s\n",
                      RobotUart::cmdTypeName(cmd.type), cmd.id,
                      RobotUart::motionStateName(b.state),
                      RobotUart::errorCodeName(ErrorCode::BUSY));
        sendError(cmd.id, ErrorCode::BUSY);
        return;
    }

    queuePending(cmd);
    sendAck(cmd.id);
}

// --- FreeRTOS RX task na Core 0 (gyroTask běží na Core 1) ---
inline void uartRxTask(void*) {
    auto& b = getBridge();
    RobotUart::Packet pkt;
    uint32_t lastTelemetryMs = millis();

    while (true) {
        uint32_t prevBad = b.reader.badChecksums();
        bool gotPacket = b.reader.poll(*b.port, pkt);
        for (uint32_t curBad = b.reader.badChecksums(); prevBad < curBad; ++prevBad) {
            sendError(0, ErrorCode::BAD_CS);
        }
        if (gotPacket) handlePacket(pkt);

        uint32_t now = millis();
        if (b.handshakeDone && (now - lastTelemetryMs >= RobotUart::TELEMETRY_PERIOD_MS)) {
            lastTelemetryMs = now;
            sendTelemetry();
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// --- Inicializace (volat v setup() PO movementAndGyroInit()) ---
inline void init(HardwareSerial& port = Serial1,
                 int rxPin = RBCX_UART_RX_PIN,
                 int txPin = RBCX_UART_TX_PIN) {
    auto& b = getBridge();
    b.port     = &port;
    b.txMutex  = xSemaphoreCreateMutex();
    b.cmdMutex = xSemaphoreCreateMutex();

    port.setRxBufferSize(1024);
    port.begin(RobotUart::BAUD_RATE, SERIAL_8N1, rxPin, txPin);
    Serial.printf("[UART Bridge] Serial1 ready @ %lu Bd (RX=%d, TX=%d)\n",
                  static_cast<unsigned long>(RobotUart::BAUD_RATE), rxPin, txPin);

    xTaskCreatePinnedToCore(uartRxTask, "uartRxTask", 4096, nullptr, 2, nullptr, 0);
}

// --- Sekvence hašení svíčky (placeholder: jemné kývání ±8° kolem středu) ---
inline void runExtinguishSequence(uint32_t durationMs) {
    if (durationMs < 500)  durationMs = 500;
    if (durationMs > 8000) durationMs = 8000;

    const float centerHeading = gyroGetAngle360();
    const uint32_t tStart = millis();

    // TODO: Zapnout větrák (volný motor M1/M4 nebo GPIO)
    Serial.printf("[EXTINGUISH] Start %lu ms (stred %.1f°)\n",
                  static_cast<unsigned long>(durationMs), centerHeading);

    for (int phase = 0; !motionAbortFlag() && (millis() - tStart < durationMs); ++phase) {
        const float offset = (phase % 4 == 0) ? -8.0f : (phase % 4 == 2) ? +8.0f : 0.0f;
        align_gyro(normalizeAngle360(centerHeading + offset), 4.5f, 450);
    }
    if (!motionAbortFlag()) align_gyro(centerHeading, 4.5f, 500);
    stopMotors();
    // TODO: Vypnout větrák
    Serial.println("[EXTINGUISH] Hotovo.");
}

// --- Vykonání jednoho zařazeného příkazu v main loopu ---
inline void executeCommand(const Command& cmd) {
    auto& b = getBridge();
    clearMotionAbort();

    if (cmd.type == CmdType::DRIVE) {
        if (!b.driveActive) {
            auto& man = rb::Manager::get();
            man.motor(MOTOR_LEFT_ID).setCurrentPosition(0);
            man.motor(MOTOR_RIGHT_ID).setCurrentPosition(0);
            b.driveFilteredCorr = 0.0f;
            b.driveDistMm       = 0.0f;
            motionLastDistMm()  = 0.0f;
        }
        b.driveActive  = true;
        b.driveCmdId   = cmd.id;
        b.driveSpeed   = cmd.speedPct;
        b.driveHeading = normalizeAngle360(cmd.angleDeg);
        b.activeCmdId  = cmd.id;
        b.state        = MotionState::DRIVE;
        return;
    }

    b.driveActive = false;
    b.activeCmdId = cmd.id;
    motionLastDistMm() = 0.0f;

    switch (cmd.type) {
        case CmdType::TURN_REL:
            b.state = MotionState::BUSY;
            turn_gyro(normalizeAngle360(gyroGetAngle360() + cmd.angleDeg), cmd.speedPct);
            break;
        case CmdType::TURN_ABS:
            b.state = MotionState::BUSY;
            turn_gyro(normalizeAngle360(cmd.angleDeg), cmd.speedPct);
            break;
        case CmdType::ALIGN:
            b.state = MotionState::BUSY;
            align_gyro(normalizeAngle360(cmd.angleDeg));
            break;
        case CmdType::MOVE:
            b.state = MotionState::BUSY;
            move_straight_gyro(cmd.distMm, cmd.speedPct, gyroGetAngle360());
            break;
        case CmdType::EXTINGUISH:
            b.state = MotionState::EXTINGUISH;
            runExtinguishSequence(cmd.durationMs);
            break;
        case CmdType::CALIBRATE:
            b.state = MotionState::CALIB;
            stopMotors();
            gyroRequestCalibration();
            for (uint32_t t0 = millis(); millis() - t0 < 2000; delay(10)) {
                if (!getGyroState().calibrateRequested && !getGyroState().isCalibrating) break;
            }
            break;
        default:
            break;
    }

    const bool aborted = motionAbortFlag();
    setIdle();
    if (!aborted) sendDone(cmd.id, motionLastDistMm());
}

// --- Průběžná regulace DRIVE + bezpečnostní watchdog (400 ms) ---
inline void updateDrive() {
    auto& b = getBridge();

    if (motionAbortFlag()) {
        stopMotors();
        setIdle();
        return;
    }
    if (millis() - b.lastRxMs > RobotUart::WATCHDOG_MS) {
        const uint16_t lostId = b.driveCmdId;
        stopMotors();
        setIdle();
        sendError(lostId, ErrorCode::WATCHDOG);
        Serial.printf("[UART Bridge] %s: Ztrata spojeni -> STOP motoru!\n",
                      RobotUart::errorCodeName(ErrorCode::WATCHDOG));
        return;
    }

    auto& man = rb::Manager::get();
    man.motor(MOTOR_LEFT_ID).requestInfo([&](rb::Motor& info)  { b.driveLeftPos  = info.position(); });
    man.motor(MOTOR_RIGHT_ID).requestInfo([&](rb::Motor& info) { b.driveRightPos = info.position(); });

    const float speedSign  = (b.driveSpeed < 0.0f) ? -1.0f : 1.0f;
    const float absSpeed   = std::min(std::abs(b.driveSpeed), 60.0f);
    const float avgTicks   = (std::abs(b.driveLeftPos) + std::abs(b.driveRightPos)) / 2.0f;
    b.driveDistMm          = (avgTicks / PREVOD_MOTORU) * WHEEL_CIRCUMFERENCE_AVG_MM * speedSign;
    motionLastDistMm()     = b.driveDistMm;

    const float leftScale  = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_LEFT_MM;
    const float rightScale = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_RIGHT_MM;
    float corr = computeSmoothGyroCorrection(b.driveHeading, b.driveFilteredCorr, 0.45f, 0.04f, 6.0f);
    if (speedSign < 0.0f) corr = -corr;

    setMotorsSpeedFloat((absSpeed * leftScale + corr) * speedSign,
                        (absSpeed * rightScale - corr) * speedSign);
}

// --- Volat v loop() ---
inline void tick() {
    Command cmd;
    if (takePending(cmd)) executeCommand(cmd);
    if (getBridge().driveActive) updateDrive();
}

} // namespace UartBridge
