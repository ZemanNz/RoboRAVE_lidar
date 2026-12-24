#pragma once
#include <Arduino.h>
#include <cstring>
#include "d200_types.h"

// ============================================================
//  d200_driver.h
//  Nízkoúrovňový ovladač pro Waveshare D200 / LD14P
//  - Čtení z UART2 (Serial2) s 4096 B RX bufferem (RX=13, TX=14)
//  - Řízení otáček 3..8 Hz výhradně přes 8B UART příkazy (CRC-8 0x4D, bez PWM)
//  - Bezpečný přechod: 3,5 s po startu + 900 ms ignorace + 2 zahozené otáčky
//  - Kompaktní heap buffery (RawPt 6 B) pro až 1500 bodů/otáčku (3 Hz HD sken)
//  - Převod do pravotočivého kartézského systému robota (+X vpravo, +Y vpřed)
// ============================================================

class D200Driver {
private:
    struct RawPt {
        uint16_t angle_cdeg; // 0.01° v nativním úhlu LiDARu [0..35999]
        uint16_t dist_mm;
        uint8_t  intensity;
    };

    HardwareSerial& _serial;
    int _rxPin;
    int _txPin;

    static const int PACKET_SIZE = 47;
    static const uint32_t STARTUP_WAIT_MS = 3500;
    static const uint32_t SPEED_IGNORE_MS = 900;
    static const uint8_t  DISCARD_REVS    = 2;

    uint8_t _packet[PACKET_SIZE];
    int _packetIndex = 0;

    // CRC8 lookup tabulka pro LD14P / LD06 / D200 (polynom 0x4D)
    static const uint8_t CrcTable[256];

    // Kompaktní heap buffery (2 × 1500 × 6 B = 18 KB místo 60 KB v .dram0.bss)
    RawPt* _accumPoints   = nullptr;
    RawPt* _completedScan = nullptr;
    int _accumCount = 0;
    int _completedCount = 0;
    bool _scanReady = false;

    float _prevStartAngle = -1.0f;
    float _lastOffsetDeg  = 183.0f;
    uint32_t _lastScanTimeMs = 0;
    float _currentScanFps = 0.0f;
    uint32_t _crcErrors = 0;

    // Řízení otáček přes UART (GPIO 14)
    uint32_t _bootMs        = 0;
    uint32_t _ignoreUntilMs = 0;
    uint8_t  _discardRevs   = 0;
    uint8_t  _targetHz      = 6;
    uint8_t  _pendingHz     = 0; // 0 = žádný čekající příkaz

    uint8_t calCrc8(const uint8_t *ptr, uint16_t len) const {
        uint8_t crc = 0;
        while (len--) {
            crc = CrcTable[(crc ^ *ptr++) & 0xFF];
        }
        return crc;
    }

    static const uint8_t* cmdForHz(uint8_t hz) {
        static const uint8_t CMD_3HZ[8] = {0x54, 0xA2, 0x04, 0x38, 0x04, 0x00, 0x00, 0xBB};
        static const uint8_t CMD_4HZ[8] = {0x54, 0xA2, 0x04, 0xA0, 0x05, 0x00, 0x00, 0x6F};
        static const uint8_t CMD_5HZ[8] = {0x54, 0xA2, 0x04, 0x08, 0x07, 0x00, 0x00, 0xD2};
        static const uint8_t CMD_6HZ[8] = {0x54, 0xA2, 0x04, 0x70, 0x08, 0x00, 0x00, 0xA1};
        static const uint8_t CMD_7HZ[8] = {0x54, 0xA2, 0x04, 0xD8, 0x09, 0x00, 0x00, 0x16};
        static const uint8_t CMD_8HZ[8] = {0x54, 0xA2, 0x04, 0x40, 0x0B, 0x00, 0x00, 0xC8};
        switch (hz) {
            case 3: return CMD_3HZ;
            case 4: return CMD_4HZ;
            case 5: return CMD_5HZ;
            case 6: return CMD_6HZ;
            case 7: return CMD_7HZ;
            case 8: return CMD_8HZ;
            default: return nullptr;
        }
    }

    void sendPendingHzIfReady() {
        if (_pendingHz == 0) return;
        if (millis() - _bootMs < STARTUP_WAIT_MS) return;

        const uint8_t* cmd = cmdForHz(_pendingHz);
        uint8_t hz = _pendingHz;
        _pendingHz = 0;
        if (!cmd) return;

        _serial.write(cmd, 8);
        _serial.flush();
        _targetHz       = hz;
        _packetIndex    = 0;
        _accumCount     = 0;
        _prevStartAngle = -1.0f;
        _ignoreUntilMs  = millis() + SPEED_IGNORE_MS;
        _discardRevs    = DISCARD_REVS;
    }

    void processPacket() {
        if (!_accumPoints || !_completedScan) return;

        // Kontrola CRC-8 (polynom 0x4D) nad prvními 46 bajty; špatný paket zahodíme
        uint8_t expectedCrc = _packet[PACKET_SIZE - 1];
        if (calCrc8(_packet, PACKET_SIZE - 1) != expectedCrc) {
            _crcErrors++;
            return;
        }

        uint16_t startAngleX100 = _packet[4] | (_packet[5] << 8);
        uint16_t endAngleX100   = _packet[42] | (_packet[43] << 8);

        float startAngle = (startAngleX100 % 36000u) / 100.0f;
        float endAngle   = (endAngleX100 % 36000u) / 100.0f;

        // Detekce dokončení celé 360° otáčky (přechod přes 360° -> 0°, bez umělého limitu 620!)
        bool angleRollover = (_prevStartAngle > 280.0f && startAngle < 80.0f);
        if ((angleRollover && _accumCount >= 240) || _accumCount >= MAX_LIDAR_POINTS) {
            if (_discardRevs > 0) {
                _discardRevs--;
            } else {
                memcpy(_completedScan, _accumPoints, _accumCount * sizeof(RawPt));
                _completedCount = _accumCount;
                _scanReady = true;

                uint32_t now = millis();
                if (_lastScanTimeMs > 0) {
                    uint32_t dt = now - _lastScanTimeMs;
                    if (dt > 0) {
                        _currentScanFps = 1000.0f / (float)dt;
                    }
                }
                _lastScanTimeMs = now;
            }
            _accumCount = 0;
        }
        _prevStartAngle = startAngle;

        // Úhlový krok mezi 12 body v paketu
        float step;
        if (endAngle < startAngle) {
            step = (endAngle + 360.0f - startAngle) / 11.0f;
        } else {
            step = (endAngle - startAngle) / 11.0f;
        }

        for (int i = 0; i < 12; i++) {
            if (_accumCount >= MAX_LIDAR_POINTS) break;

            int baseIdx = 6 + i * 3;
            uint16_t dist = _packet[baseIdx] | (_packet[baseIdx + 1] << 8);
            uint8_t intensity = _packet[baseIdx + 2];

            float rawAngle = startAngle + step * i;
            while (rawAngle >= 360.0f) rawAngle -= 360.0f;
            while (rawAngle < 0.0f)   rawAngle += 360.0f;

            RawPt pt;
            pt.angle_cdeg = (uint16_t)(rawAngle * 100.0f + 0.5f) % 36000u;
            pt.dist_mm    = dist;
            pt.intensity  = intensity;
            _accumPoints[_accumCount++] = pt;
        }
    }

public:
    D200Driver(HardwareSerial& serial = Serial2, int rxPin = 13, int txPin = 14)
        : _serial(serial), _rxPin(rxPin), _txPin(txPin) {}

    void init() {
        if (!_accumPoints)   _accumPoints   = new RawPt[MAX_LIDAR_POINTS];
        if (!_completedScan) _completedScan = new RawPt[MAX_LIDAR_POINTS];

        _serial.setRxBufferSize(4096);
        _serial.begin(230400, SERIAL_8N1, _rxPin, _txPin);
        _packetIndex    = 0;
        _accumCount     = 0;
        _completedCount = 0;
        _scanReady      = false;
        _crcErrors      = 0;
        _prevStartAngle = -1.0f;
        _bootMs         = millis();
        _ignoreUntilMs  = 0;
        _discardRevs    = 0;
        _targetHz       = 6;
        _pendingHz      = 0;
    }

    // Nastaví cílové otáčky D200 (3..8 Hz) přes UART na GPIO 14.
    // Pokud od startu ještě neuplynuly 3,5 s, příkaz se odešle automaticky po rozběhu motoru.
    bool setScanHz(uint8_t hz, bool force = false) {
        if (hz < 3 || hz > 8) return false;
        if (!force && hz == _targetHz && _pendingHz == 0) return false;
        _pendingHz = hz;
        sendPendingHzIfReady();
        return true;
    }

    uint8_t getTargetHz() const { return _pendingHz ? _pendingHz : _targetHz; }
    bool    isSpeedSwitching() const { return (_ignoreUntilMs != 0) || (_discardRevs > 0); }

    // Volat v každém průchodu loop()
    void update(const FilterConfig& cfg) {
        _lastOffsetDeg = cfg.angle_offset_deg;
        sendPendingHzIfReady();

        // Během 900 ms přechodu po změně rychlosti jen vyprázdníme RX buffer
        if (_ignoreUntilMs != 0) {
            if ((int32_t)(millis() - _ignoreUntilMs) < 0) {
                while (_serial.available()) (void)_serial.read();
                _packetIndex = 0;
                return;
            }
            _ignoreUntilMs = 0;
        }

        while (_serial.available()) {
            uint8_t c = (uint8_t)_serial.read();

            // Synchronizace na OBA bajty 0x54 0x2C (odliší 8B odpovědi 0x54 0xA2...)
            if (_packetIndex == 0) {
                if (c == 0x54) {
                    _packet[_packetIndex++] = c;
                }
            } else if (_packetIndex == 1) {
                if (c == 0x2C) {
                    _packet[_packetIndex++] = c;
                } else if (c == 0x54) {
                    _packetIndex = 1;
                } else {
                    _packetIndex = 0;
                }
            } else {
                _packet[_packetIndex++] = c;
                if (_packetIndex == PACKET_SIZE) {
                    processPacket();
                    _packetIndex = 0;
                }
            }
        }
    }

    bool hasNewScan() const {
        return _scanReady;
    }

    // Načte dokončený sken, převede do kartézských souřadnic robota (+X vpravo, +Y vpřed) a resetuje flag
    int getCompletedScan(LidarPoint* outBuffer, int maxPoints) {
        if (!_scanReady || !_completedScan || !outBuffer) return 0;
        int count = min(_completedCount, maxPoints);
        const float offsetDeg = _lastOffsetDeg;
        const float deg2rad = (float)PI / 180.0f;

        for (int i = 0; i < count; i++) {
            const RawPt& rp = _completedScan[i];
            float rawAngle = rp.angle_cdeg * 0.01f;
            float robotAngle = rawAngle + 180.0f - offsetDeg;
            while (robotAngle >= 360.0f) robotAngle -= 360.0f;
            while (robotAngle < 0.0f)   robotAngle += 360.0f;

            float rad = robotAngle * deg2rad;
            float distF = (float)rp.dist_mm;

            LidarPoint& pt = outBuffer[i];
            pt.angle_deg = robotAngle;
            pt.dist_mm   = distF;
            pt.intensity = rp.intensity;
            pt.x         = distF * sinf(rad); // Vpravo (+X)
            pt.y         = distF * cosf(rad); // Dopředu (+Y)
            pt.valid     = true;
        }
        _scanReady = false;
        return count;
    }

    float getScanFps() const { return _currentScanFps; }
    uint32_t getCrcErrors() const { return _crcErrors; }
};

// Definice ověřené lookup tabulky CRC-8 (polynom 0x4D, MSB-first, init 0x00)
const uint8_t D200Driver::CrcTable[256] = {
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07, 0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90, 0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26, 0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd, 0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45, 0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a, 0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8
};
