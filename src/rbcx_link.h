#pragma once

#include <Arduino.h>
#include "robot_uart_protocol.h"

// ============================================================================
//  rbcx_link.h  (LiDAR ESP32 - Master strana)
//  Klient binárního UART1 protokolu (460800 Bd) pro řízení RBCX desky.
//  - Automatický startovní handshake (HANDSHAKE -> READY)
//  - Automatický watchdog keep-alive (PING každých 150 ms během DRIVE)
//  - Příjem živé telemetrie, potvrzení a chyb jako packed struct
// ============================================================================

// Piny UART1 na LiDAR ESP32 (Serial2 je vyhrazený pro LiDAR)
constexpr int LIDAR_TO_RBCX_RX_PIN = 16;
constexpr int LIDAR_TO_RBCX_TX_PIN = 17;

struct RbcxDoneEvent {
    uint16_t cmdId  = 0;
    float    distMm = 0.0f;
    float    yawDeg = 0.0f;
    bool     valid  = false;
};

struct RbcxErrorEvent {
    uint16_t             cmdId = 0;
    RobotUart::ErrorCode code  = RobotUart::ErrorCode::NONE;
    bool                 valid = false;
};

class RbcxLink {
public:
    RbcxLink(HardwareSerial& serial,
             int rxPin = LIDAR_TO_RBCX_RX_PIN,
             int txPin = LIDAR_TO_RBCX_TX_PIN)
        : _serial(serial), _rxPin(rxPin), _txPin(txPin) {}

    void init() {
        _serial.setRxBufferSize(1024);
        _serial.begin(RobotUart::BAUD_RATE, SERIAL_8N1, _rxPin, _txPin);
        _reader.reset();
        _connected = false;
        _gyroOk = false;
        _lastHandshakeMs = 0;
        _lastPingMs = 0;
    }

    // Volat v každém průchodu loop() – neblokující příjem, handshake a watchdog
    void update() {
        RobotUart::Packet pkt;
        while (_reader.poll(_serial, pkt)) {
            handlePacket(pkt);
        }

        const uint32_t now = millis();

        // Startovní handshake, dokud RBCX nepotvrdí READY
        if (!_connected) {
            if (now - _lastHandshakeMs >= RobotUart::HANDSHAKE_PERIOD_MS) {
                _lastHandshakeMs = now;
                RobotUart::sendCommand(_serial, RobotUart::Command::handshake());
            }
            return;
        }

        // Během plynulé jízdy DRIVE udržujeme watchdog na RBCX každých 150 ms
        if (_state == RobotUart::MotionState::DRIVE && (now - _lastPingMs >= WATCHDOG_PING_MS)) {
            _lastPingMs = now;
            ping();
        }
    }

    // --- Příkazy Master -> RBCX (vracejí přidělené cmdId) ---

    uint16_t turnRelative(float deltaDeg, float speedPct = 20.0f) {
        return send(RobotUart::Command::turnRel(nextId(), deltaDeg, speedPct));
    }

    uint16_t turnAbsolute(float absDeg, float speedPct = 20.0f) {
        return send(RobotUart::Command::turnAbs(nextId(), absDeg, speedPct));
    }

    uint16_t alignAbsolute(float absDeg) {
        return send(RobotUart::Command::align(nextId(), absDeg));
    }

    uint16_t moveStraight(float distMm, float speedPct = 40.0f) {
        return send(RobotUart::Command::move(nextId(), distMm, speedPct));
    }

    uint16_t driveStraight(float speedPct, float headingDeg) {
        _lastPingMs = millis();
        return send(RobotUart::Command::drive(nextId(), speedPct, headingDeg));
    }

    uint16_t extinguish(uint32_t durationMs = 2500) {
        return send(RobotUart::Command::extinguish(nextId(), durationMs));
    }

    uint16_t stop() {
        return send(RobotUart::Command::stop(nextId()));
    }

    uint16_t syncYaw(float absDeg) {
        return send(RobotUart::Command::syncYaw(nextId(), absDeg));
    }

    uint16_t calibrateGyro() {
        return send(RobotUart::Command::calibrate(nextId()));
    }

    uint16_t ping() {
        return send(RobotUart::Command::ping(nextId()));
    }

    // --- Stav a živá telemetrie z RBCX ---

    bool isConnected() const { return _connected; }
    bool isGyroOk() const { return _gyroOk; }
    float getYawDeg() const { return _yawDeg; }
    float getRateDegPerSec() const { return _rateDegPerSec; }
    float getDistMm() const { return _distMm; }
    RobotUart::MotionState getMotionState() const { return _state; }
    bool isBusy() const { return _state != RobotUart::MotionState::IDLE; }
    uint16_t getActiveCmdId() const { return _activeCmdId; }
    uint16_t getLastAckId() const { return _lastAckId; }
    uint32_t getLastTelemetryAgeMs() const { return millis() - _lastRxMs; }
    uint32_t getBadChecksums() const { return _reader.badChecksums(); }

    bool consumeDone(RbcxDoneEvent& out) {
        if (!_lastDone.valid) return false;
        out = _lastDone;
        _lastDone.valid = false;
        return true;
    }

    bool consumeError(RbcxErrorEvent& out) {
        if (!_lastError.valid) return false;
        out = _lastError;
        _lastError.valid = false;
        return true;
    }

private:
    static constexpr uint32_t WATCHDOG_PING_MS = 150;

    HardwareSerial&         _serial;
    int                     _rxPin;
    int                     _txPin;
    RobotUart::PacketReader _reader;

    uint16_t _nextCmdId      = 1;
    bool     _connected      = false;
    bool     _gyroOk         = false;
    uint32_t _lastHandshakeMs = 0;
    uint32_t _lastPingMs     = 0;
    uint32_t _lastRxMs       = 0;

    float                  _yawDeg        = 0.0f;
    float                  _rateDegPerSec = 0.0f;
    float                  _distMm        = 0.0f;
    RobotUart::MotionState _state         = RobotUart::MotionState::IDLE;
    uint16_t               _activeCmdId   = 0;
    uint16_t               _lastAckId     = 0;

    RbcxDoneEvent  _lastDone;
    RbcxErrorEvent _lastError;

    uint16_t nextId() {
        uint16_t id = _nextCmdId++;
        if (_nextCmdId == 0) _nextCmdId = 1;
        return id;
    }

    uint16_t send(const RobotUart::Command& cmd) {
        RobotUart::sendCommand(_serial, cmd);
        return cmd.id;
    }

    void handlePacket(const RobotUart::Packet& pkt) {
        _lastRxMs = millis();

        switch (pkt.type) {
            case RobotUart::MsgType::READY: {
                RobotUart::ReadyReport r;
                if (pkt.readAs(r)) {
                    _connected = true;
                    _gyroOk = r.isGyroOk();
                }
                break;
            }
            case RobotUart::MsgType::PONG:
                break;

            case RobotUart::MsgType::ACK: {
                RobotUart::IdReport r;
                if (pkt.readAs(r)) _lastAckId = r.id;
                break;
            }
            case RobotUart::MsgType::DONE: {
                RobotUart::DoneReport r;
                if (pkt.readAs(r)) {
                    _lastDone.cmdId  = r.id;
                    _lastDone.distMm = r.distMm;
                    _lastDone.yawDeg = r.yawDeg;
                    _lastDone.valid  = true;
                    _yawDeg = r.yawDeg;
                    _state = RobotUart::MotionState::IDLE;
                    _activeCmdId = 0;
                }
                break;
            }
            case RobotUart::MsgType::TELEMETRY: {
                RobotUart::Telemetry t;
                if (pkt.readAs(t)) {
                    _yawDeg = t.yawDeg;
                    _rateDegPerSec = t.rateDegPerSec;
                    _distMm = t.distMm;
                    _state = t.state;
                    _activeCmdId = t.activeId;
                }
                break;
            }
            case RobotUart::MsgType::ERROR: {
                RobotUart::ErrorReport r;
                if (pkt.readAs(r)) {
                    _lastError.cmdId = r.id;
                    _lastError.code  = r.code;
                    _lastError.valid = true;
                }
                break;
            }
            default:
                break;
        }
    }
};
