#pragma once

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "robot_uart_protocol.h"

// ============================================================================
//  rbcx_link.h  (LiDAR ESP32 - Master strana)
//  Klient rychlého obousměrného UART1 (460800 Bd) pro řízení RBCX desky.
//  - Automatický startovní handshake (HI -> RD)
//  - Automatický watchdog keep-alive (PI -> PO) během jízdy
//  - Příjem živé telemetrie (úhel gyra, rychlost otáčení, vzdálenost, stav)
//  - Přehledné metody pro pohyb, hašení, synchronizaci úhlu a okamžitý STOP
// ============================================================================

// >>> PINY UART1 NA LIDAR ESP32 (uprav podle fyzického zapojení, Serial2 je LiDAR) <<<
constexpr int LIDAR_TO_RBCX_RX_PIN = 16;
constexpr int LIDAR_TO_RBCX_TX_PIN = 17;

struct RbcxDoneEvent {
    uint16_t cmdId = 0;
    float distMm = 0.0f;
    float yawDeg = 0.0f;
    bool valid = false;
};

struct RbcxErrorEvent {
    uint16_t cmdId = 0;
    char code[16] = {0};
    bool valid = false;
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
        _connected = false;
        _lastHandshakeMs = 0;
        _lastPingMs = 0;
    }

    // Volat v každém průchodu loop() – neblokující příjem a handshake/watchdog
    void update() {
        char payload[RobotUart::MAX_PAYLOAD_LEN + 1];
        while (true) {
            auto st = _reader.feed(_serial, payload, sizeof(payload));
            if (st == RobotUart::FrameReader::Status::FRAME_OK) {
                handlePayload(payload);
            } else if (st == RobotUart::FrameReader::Status::BAD_CHECKSUM) {
                _badChecksums++;
            } else {
                break;
            }
        }

        uint32_t now = millis();

        // Startovní handshake, dokud RBCX nepotvrdí RD
        if (!_connected) {
            if (now - _lastHandshakeMs >= RobotUart::HANDSHAKE_PERIOD_MS) {
                _lastHandshakeMs = now;
                char buf[24];
                snprintf(buf, sizeof(buf), "HI,%u", RobotUart::PROTOCOL_VERSION);
                RobotUart::sendFrame(_serial, buf);
            }
            return;
        }

        // Během plynulé jízdy DR posíláme pravidelný PI (150 ms) pro watchdog RBCX
        if (_state == RobotUart::MotionState::DRIVE && (now - _lastPingMs >= 150)) {
            _lastPingMs = now;
            ping();
        }
    }

    // --- Příkazy Master -> RBCX (vracejí přidělené cmdId) ---

    uint16_t turnRelative(float deltaDeg, float speedPct = 20.0f) {
        uint16_t id = nextId();
        char buf[64];
        snprintf(buf, sizeof(buf), "TR,%u,%.2f,%.1f", id, deltaDeg, speedPct);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t turnAbsolute(float absDeg, float speedPct = 20.0f) {
        uint16_t id = nextId();
        char buf[64];
        snprintf(buf, sizeof(buf), "TA,%u,%.2f,%.1f", id, absDeg, speedPct);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t alignAbsolute(float absDeg) {
        uint16_t id = nextId();
        char buf[48];
        snprintf(buf, sizeof(buf), "AL,%u,%.2f", id, absDeg);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t moveStraight(float distMm, float speedPct = 40.0f) {
        uint16_t id = nextId();
        char buf[64];
        snprintf(buf, sizeof(buf), "MV,%u,%.1f,%.1f", id, distMm, speedPct);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t driveStraight(float speedPct, float headingDeg) {
        uint16_t id = nextId();
        char buf[64];
        snprintf(buf, sizeof(buf), "DR,%u,%.1f,%.2f", id, speedPct, headingDeg);
        RobotUart::sendFrame(_serial, buf);
        _lastPingMs = millis();
        return id;
    }

    uint16_t extinguish(uint32_t durationMs = 2500) {
        uint16_t id = nextId();
        char buf[48];
        snprintf(buf, sizeof(buf), "EX,%u,%lu", id, (unsigned long)durationMs);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t stop() {
        uint16_t id = nextId();
        char buf[32];
        snprintf(buf, sizeof(buf), "ST,%u", id);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t syncYaw(float absDeg) {
        uint16_t id = nextId();
        char buf[48];
        snprintf(buf, sizeof(buf), "SY,%u,%.2f", id, absDeg);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t calibrateGyro() {
        uint16_t id = nextId();
        char buf[32];
        snprintf(buf, sizeof(buf), "CA,%u", id);
        RobotUart::sendFrame(_serial, buf);
        return id;
    }

    uint16_t ping() {
        uint16_t id = nextId();
        char buf[32];
        snprintf(buf, sizeof(buf), "PI,%u", id);
        RobotUart::sendFrame(_serial, buf);
        return id;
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
    uint32_t getBadChecksums() const { return _badChecksums; }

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
    HardwareSerial& _serial;
    int _rxPin;
    int _txPin;
    RobotUart::FrameReader _reader;

    uint16_t _nextCmdId = 1;
    bool _connected = false;
    bool _gyroOk = false;
    uint32_t _lastHandshakeMs = 0;
    uint32_t _lastPingMs = 0;
    uint32_t _lastRxMs = 0;
    uint32_t _badChecksums = 0;

    float _yawDeg = 0.0f;
    float _rateDegPerSec = 0.0f;
    float _distMm = 0.0f;
    RobotUart::MotionState _state = RobotUart::MotionState::IDLE;
    uint16_t _activeCmdId = 0;
    uint16_t _lastAckId = 0;

    RbcxDoneEvent _lastDone;
    RbcxErrorEvent _lastError;

    uint16_t nextId() {
        uint16_t id = _nextCmdId++;
        if (_nextCmdId == 0) _nextCmdId = 1;
        return id;
    }

    void handlePayload(char* payload) {
        _lastRxMs = millis();

        char* tok[7] = {nullptr};
        int n = 0;
        char* p = payload;
        while (p && n < 7) {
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

        // RD,<ver>,<gyro_ok>
        if (strcmp(cmd, "RD") == 0 && n >= 3) {
            _connected = true;
            _gyroOk = (atoi(tok[2]) != 0);
            return;
        }

        // PO,<id>
        if (strcmp(cmd, "PO") == 0) {
            return;
        }

        // AK,<id>
        if (strcmp(cmd, "AK") == 0 && n >= 2) {
            _lastAckId = static_cast<uint16_t>(atoi(tok[1]));
            return;
        }

        // DN,<id>,<dist_mm>,<yaw_deg>
        if (strcmp(cmd, "DN") == 0 && n >= 4) {
            _lastDone.cmdId = static_cast<uint16_t>(atoi(tok[1]));
            _lastDone.distMm = static_cast<float>(atof(tok[2]));
            _lastDone.yawDeg = static_cast<float>(atof(tok[3]));
            _lastDone.valid = true;
            _yawDeg = _lastDone.yawDeg;
            _state = RobotUart::MotionState::IDLE;
            _activeCmdId = 0;
            return;
        }

        // TL,<yaw>,<rate>,<dist>,<state>,<active_id>
        if (strcmp(cmd, "TL") == 0 && n >= 6) {
            _yawDeg = static_cast<float>(atof(tok[1]));
            _rateDegPerSec = static_cast<float>(atof(tok[2]));
            _distMm = static_cast<float>(atof(tok[3]));
            _state = static_cast<RobotUart::MotionState>(atoi(tok[4]));
            _activeCmdId = static_cast<uint16_t>(atoi(tok[5]));
            return;
        }

        // ER,<id>,<code>
        if (strcmp(cmd, "ER") == 0 && n >= 3) {
            _lastError.cmdId = static_cast<uint16_t>(atoi(tok[1]));
            strncpy(_lastError.code, tok[2], sizeof(_lastError.code) - 1);
            _lastError.code[sizeof(_lastError.code) - 1] = '\0';
            _lastError.valid = true;
            return;
        }
    }
};
