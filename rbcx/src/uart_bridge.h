#pragma once

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include "RBCX.h"
#include "robot_pohyb.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  uart_bridge.h — RBCX slave přes 2 pevné binární struktury (Serial1 460800)
//  RX: LidarToRbcxPacket | TX: RbcxToLidarPacket každých 40 ms (25 Hz)
// ============================================================================

constexpr int RBCX_UART_RX_PIN = 16; // Serial2 je vyhrazen pro STM32
constexpr int RBCX_UART_TX_PIN = 17;

namespace UartBridge {

using namespace RobotUart;

struct BridgeState {
    HardwareSerial*   port     = &Serial1;
    SemaphoreHandle_t cmdMutex = nullptr;
    volatile uint32_t lastRxMs  = 0;
    volatile uint16_t lastCmdId = 0;
    volatile uint8_t  state     = STATE_IDLE;

    LidarToRbcxPacket pendingCmd;
    volatile bool hasPending = false;

    // Plynulá jízda CMD_DRIVE (běží do CMD_STOP nebo 400ms watchdogu)
    volatile bool driveActive = false;
    uint16_t driveCmdId = 0;
    float driveSpeed = 0.0f, driveHeading = 0.0f, driveFilteredCorr = 0.0f;
    float driveDistMm = 0.0f, driveLeftPos = 0.0f, driveRightPos = 0.0f;
};

inline BridgeState& getBridge() { static BridgeState st; return st; }

inline void sendStatus() {
    auto& b = getBridge();
    const auto& btn = rb::Manager::get().buttons();
    RbcxToLidarPacket tx;
    tx.lastCmdId = b.lastCmdId;        tx.state = b.state;
    tx.gyroOk = getGyroState().initialized;
    tx.currentAngleDeg = gyroGetAngle360();
    tx.turnRateDegPerSec = gyroGetRate();
    tx.distMm = b.driveActive ? b.driveDistMm : motionLastDistMm();
    tx.btnUp = btn.up();     tx.btnDown = btn.down();   tx.btnLeft = btn.left();
    tx.btnRight = btn.right(); tx.btnOn = btn.on();     tx.btnOff = btn.off();
    sendStruct(*b.port, tx, START_RBCX_TO_LIDAR);
}

inline void handleCommand(const LidarToRbcxPacket& rx) {
    auto& b = getBridge();
    b.lastRxMs = millis();
    if (rx.cmd == CMD_NONE) return;

    if (rx.cmd == CMD_STOP) {
        requestMotionAbort();
        stopMotors();
        xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
        b.hasPending = false; b.driveActive = false;
        b.lastCmdId = rx.cmdId; b.state = STATE_DONE;
        xSemaphoreGive(b.cmdMutex);
        return;
    }
    if (rx.cmd == CMD_SET_ANGLE) {
        gyroSetAngle(rx.angleDeg);
        b.lastCmdId = rx.cmdId; b.state = STATE_DONE;
        return;
    }
    // DRIVE lze průběžně aktualizovat; ostatní příkazy čekají, až nebude BUSY
    if (b.state == STATE_BUSY && !(b.driveActive && rx.cmd == CMD_DRIVE)) return;

    xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
    b.pendingCmd = rx; b.hasPending = true;
    b.lastCmdId = rx.cmdId; b.state = STATE_BUSY;
    xSemaphoreGive(b.cmdMutex);
}

// Core 0 task (gyroTask běží na Core 1): příjem příkazů + TX 25 Hz
inline void uartRxTask(void*) {
    auto& b = getBridge();
    LidarToRbcxPacket rx;
    uint32_t lastTxMs = millis();
    while (true) {
        if (readStruct(*b.port, START_LIDAR_TO_RBCX, rx)) handleCommand(rx);
        if (millis() - lastTxMs >= SEND_PERIOD_MS) { lastTxMs = millis(); sendStatus(); }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

inline void init(HardwareSerial& port = Serial1, int rxPin = RBCX_UART_RX_PIN, int txPin = RBCX_UART_TX_PIN) {
    auto& b = getBridge();
    b.port = &port;
    b.cmdMutex = xSemaphoreCreateMutex();
    port.setRxBufferSize(512);
    port.begin(BAUD_RATE, SERIAL_8N1, rxPin, txPin);
    Serial.printf("[UART Bridge] Serial1 @ %lu Bd (RX=%d, TX=%d)\n",
                  static_cast<unsigned long>(BAUD_RATE), rxPin, txPin);
    xTaskCreatePinnedToCore(uartRxTask, "uartRxTask", 4096, nullptr, 2, nullptr, 0);
}

// Placeholder hašení svíčky: jemné kývání ±8° kolem středu
inline void runExtinguishSequence(uint32_t durationMs) {
    durationMs = std::min<uint32_t>(std::max<uint32_t>(durationMs, 500), 8000);
    const float center = gyroGetAngle360();
    const uint32_t t0 = millis();
    for (int i = 0; !motionAbortFlag() && (millis() - t0 < durationMs); ++i) {
        const float offset = (i % 4 == 0) ? -8.0f : (i % 4 == 2) ? +8.0f : 0.0f;
        align_gyro(normalizeAngle360(center + offset), 4.5f, 450);
    }
    if (!motionAbortFlag()) align_gyro(center, 4.5f, 500);
    stopMotors();
}

// Volat v loop() — provádí pohybové příkazy a hlídá watchdog při CMD_DRIVE
inline void tick() {
    auto& b = getBridge();
    LidarToRbcxPacket cmd;
    bool haveCmd = false;
    if (b.hasPending) {
        xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
        if (b.hasPending) { cmd = b.pendingCmd; b.hasPending = false; haveCmd = true; }
        xSemaphoreGive(b.cmdMutex);
    }

    if (haveCmd) {
        clearMotionAbort();
        if (cmd.cmd == CMD_DRIVE) {
            if (!b.driveActive) {
                auto& man = rb::Manager::get();
                man.motor(MOTOR_LEFT_ID).setCurrentPosition(0);
                man.motor(MOTOR_RIGHT_ID).setCurrentPosition(0);
                b.driveFilteredCorr = 0.0f;
                b.driveDistMm = motionLastDistMm() = 0.0f;
            }
            b.driveActive = true; b.driveCmdId = cmd.cmdId;
            b.driveSpeed = cmd.speedPct; b.driveHeading = normalizeAngle360(cmd.angleDeg);
            b.lastCmdId = cmd.cmdId; b.state = STATE_BUSY;
        } else {
            b.driveActive = false; b.lastCmdId = cmd.cmdId; b.state = STATE_BUSY;
            motionLastDistMm() = 0.0f;
            switch (cmd.cmd) {
                case CMD_TURN_REL:   turn_gyro(normalizeAngle360(gyroGetAngle360() + cmd.angleDeg), cmd.speedPct); break;
                case CMD_TURN_ABS:   turn_gyro(normalizeAngle360(cmd.angleDeg), cmd.speedPct); break;
                case CMD_ALIGN:      align_gyro(normalizeAngle360(cmd.angleDeg)); break;
                case CMD_MOVE:       move_straight_gyro(cmd.distMm, cmd.speedPct, gyroGetAngle360()); break;
                case CMD_EXTINGUISH: runExtinguishSequence(cmd.durationMs); break;
                case CMD_CALIBRATE:
                    stopMotors(); gyroRequestCalibration();
                    for (uint32_t t0 = millis(); millis() - t0 < 2000; delay(10)) {
                        if (!getGyroState().calibrateRequested && !getGyroState().isCalibrating) break;
                    }
                    break;
                default: break;
            }
            xSemaphoreTake(b.cmdMutex, portMAX_DELAY);
            if (!motionAbortFlag()) { b.lastCmdId = cmd.cmdId; b.state = STATE_DONE; }
            xSemaphoreGive(b.cmdMutex);
        }
    }

    if (!b.driveActive) return;
    if (motionAbortFlag()) { stopMotors(); b.driveActive = false; return; }
    if (millis() - b.lastRxMs > WATCHDOG_MS) {
        stopMotors(); b.driveActive = false;
        b.lastCmdId = b.driveCmdId; b.state = STATE_ERROR;
        Serial.println("[UART Bridge] WATCHDOG: STOP!");
        return;
    }

    auto& man = rb::Manager::get();
    man.motor(MOTOR_LEFT_ID).requestInfo([&](rb::Motor& m)  { b.driveLeftPos  = m.position(); });
    man.motor(MOTOR_RIGHT_ID).requestInfo([&](rb::Motor& m) { b.driveRightPos = m.position(); });
    const float sign = (b.driveSpeed < 0.0f) ? -1.0f : 1.0f;
    const float spd  = std::min(std::abs(b.driveSpeed), 60.0f);
    const float avg  = (std::abs(b.driveLeftPos) + std::abs(b.driveRightPos)) / 2.0f;
    b.driveDistMm = motionLastDistMm() = (avg / PREVOD_MOTORU) * WHEEL_CIRCUMFERENCE_AVG_MM * sign;

    float corr = computeSmoothGyroCorrection(b.driveHeading, b.driveFilteredCorr, 0.45f, 0.04f, 6.0f);
    if (sign < 0.0f) corr = -corr;
    setMotorsSpeedFloat((spd * (WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_LEFT_MM)  + corr) * sign,
                        (spd * (WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_RIGHT_MM) - corr) * sign);
}

} // namespace UartBridge
