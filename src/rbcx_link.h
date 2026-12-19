#pragma once

#include <Arduino.h>
#include "robot_uart_protocol.h"

// ============================================================================
//  rbcx_link.h (LiDAR ESP32 -> RBCX)
//  Tenký klient nad pevnými binárními strukturami z robot_uart_protocol.h.
//  RBCX posílá stav (RbcxToLidarPacket) průběžně každých 40 ms – bez handshake.
// ============================================================================

constexpr int LIDAR_TO_RBCX_RX_PIN = 16;
constexpr int LIDAR_TO_RBCX_TX_PIN = 17;

class RbcxLink {
public:
    RobotUart::RbcxToLidarPacket status;   // Poslední stav z RBCX (tlačítka, úhel, vzdálenost...)

    RbcxLink(HardwareSerial& serial,
             int rxPin = LIDAR_TO_RBCX_RX_PIN,
             int txPin = LIDAR_TO_RBCX_TX_PIN)
        : _serial(serial), _rxPin(rxPin), _txPin(txPin) {}

    void init() {
        _serial.setRxBufferSize(1024);
        _serial.begin(RobotUart::BAUD_RATE, SERIAL_8N1, _rxPin, _txPin);
        _hasPacket = false;
        _driving = false;
        _lastRxMs = 0;
        _lastDriveSendMs = 0;
    }

    // Volat v každém průchodu loop() – přijímá stav a obnovuje CMD_DRIVE watchdog
    void update() {
        while (RobotUart::readStruct(_serial, RobotUart::START_RBCX_TO_LIDAR, status)) {
            _hasPacket = true;
            _lastRxMs = millis();
        }

        // Při aktivní plynulé jízdě obnovujeme paket každých 150 ms kvůli 400ms watchdogu na RBCX
        if (_driving && (millis() - _lastDriveSendMs >= 150)) {
            _lastDriveSendMs = millis();
            RobotUart::sendStruct(_serial, _lastDrivePkt, RobotUart::START_LIDAR_TO_RBCX);
        }
    }

    // --- Příkazy LiDAR ESP32 -> RBCX (vracejí přidělené cmdId) ---

    uint16_t turnRelative(float deltaDeg, float speedPct = 20.0f) { return send(RobotUart::CMD_TURN_REL, deltaDeg, 0.0f, speedPct); }
    uint16_t turnAbsolute(float absDeg, float speedPct = 20.0f)   { return send(RobotUart::CMD_TURN_ABS, absDeg, 0.0f, speedPct); }
    uint16_t alignAbsolute(float absDeg)                          { return send(RobotUart::CMD_ALIGN, absDeg); }
    uint16_t moveStraight(float distMm, float speedPct = 40.0f)   { return send(RobotUart::CMD_MOVE, 0.0f, distMm, speedPct); }
    uint16_t driveStraight(float speedPct, float headingDeg)      { return send(RobotUart::CMD_DRIVE, headingDeg, 0.0f, speedPct); }
    uint16_t extinguish(uint16_t durationMs = 2500)               { return send(RobotUart::CMD_EXTINGUISH, 0.0f, 0.0f, 0.0f, durationMs); }
    uint16_t stop()                                               { return send(RobotUart::CMD_STOP); }
    uint16_t setAngle(float absDeg)                               { return send(RobotUart::CMD_SET_ANGLE, absDeg); }
    uint16_t calibrateGyro()                                      { return send(RobotUart::CMD_CALIBRATE); }

    // --- Stav spojení a telemetrie z RBCX ---

    bool  isConnected() const         { return _hasPacket && (millis() - _lastRxMs < 500); }
    bool  isGyroOk() const            { return status.gyroOk; }
    float getYawDeg() const           { return status.currentAngleDeg; }
    float getDistMm() const           { return status.distMm; }
    bool  isBusy() const              { return status.state == RobotUart::STATE_BUSY; }
    bool  isDone(uint16_t id) const   { return _hasPacket && status.lastCmdId == id && status.state == RobotUart::STATE_DONE; }
    bool  isError(uint16_t id) const  { return _hasPacket && status.lastCmdId == id && status.state == RobotUart::STATE_ERROR; }

private:
    HardwareSerial& _serial;
    int             _rxPin;
    int             _txPin;

    uint16_t _nextCmdId      = 1;
    bool     _hasPacket      = false;
    uint32_t _lastRxMs       = 0;

    bool                         _driving         = false;
    uint32_t                     _lastDriveSendMs = 0;
    RobotUart::LidarToRbcxPacket _lastDrivePkt;

    uint16_t nextId() {
        uint16_t id = _nextCmdId++;
        if (_nextCmdId == 0) _nextCmdId = 1;
        return id;
    }

    uint16_t send(uint8_t cmd, float angleDeg = 0.0f, float distMm = 0.0f,
                  float speedPct = 0.0f, uint16_t durationMs = 0) {
        RobotUart::LidarToRbcxPacket pkt;
        pkt.cmdId = nextId();
        pkt.cmd = cmd;
        pkt.angleDeg = angleDeg;
        pkt.distMm = distMm;
        pkt.speedPct = speedPct;
        pkt.durationMs = durationMs;

        if (cmd == RobotUart::CMD_DRIVE) {
            _lastDrivePkt = pkt;
            _lastDriveSendMs = millis();
            _driving = true;
        } else if (cmd != RobotUart::CMD_SET_ANGLE) {
            _driving = false;
        }

        RobotUart::sendStruct(_serial, pkt, RobotUart::START_LIDAR_TO_RBCX);
        return pkt.cmdId;
    }
};
