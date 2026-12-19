#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// ============================================================================
//  robot_uart_protocol.h — pevný binární UART1 protokol LiDAR ESP32 <-> RBCX
//  Rámec: [startByte] [data...] [checksum (XOR)] [endByte = 0xFE] | C++14
// ============================================================================

namespace RobotUart {

constexpr uint32_t BAUD_RATE           = 460800;
constexpr uint8_t  START_LIDAR_TO_RBCX = 0xAA;
constexpr uint8_t  START_RBCX_TO_LIDAR = 0x55;
constexpr uint8_t  END_BYTE            = 0xFE;
constexpr uint32_t WATCHDOG_MS         = 400;
constexpr uint32_t SEND_PERIOD_MS      = 40;   // 25 Hz

// Příkazy posílané z LiDAR ESP32 do RBCX
enum RobotCmd : uint8_t {
    CMD_NONE       = 0,
    CMD_STOP       = 1,   // Okamžité zastavení motorů
    CMD_TURN_REL   = 2,   // Relativní otočení (angleDeg = delta, speedPct)
    CMD_TURN_ABS   = 3,   // Absolutní otočení [0..360) (angleDeg, speedPct)
    CMD_ALIGN      = 4,   // Jemné dotočení (angleDeg)
    CMD_MOVE       = 5,   // Jízda rovně na vzdálenost (distMm, speedPct)
    CMD_DRIVE      = 6,   // Plynulá jízda rovně do STOP/watchdogu (speedPct, angleDeg = kurz)
    CMD_EXTINGUISH = 7,   // Sekvence hašení svíčky (durationMs)
    CMD_SET_ANGLE  = 8,   // Nastavení úhlu gyra (angleDeg)
    CMD_CALIBRATE  = 9    // Rekalibrace gyra v klidu
};

// Stav RBCX posílaný zpět do LiDAR ESP32
enum RobotState : uint8_t {
    STATE_IDLE  = 0,
    STATE_BUSY  = 1,
    STATE_DONE  = 2,
    STATE_ERROR = 3
};

#pragma pack(push, 1)

// LiDAR ESP32 -> RBCX (20 B)
struct LidarToRbcxPacket {
    uint8_t  startByte = START_LIDAR_TO_RBCX;
    uint16_t cmdId = 0;
    uint8_t  cmd = CMD_NONE;
    float    angleDeg = 0.0f, distMm = 0.0f, speedPct = 0.0f;
    uint16_t durationMs = 0;
    uint8_t  checksum = 0, endByte = END_BYTE;
};

// RBCX -> LiDAR ESP32 (25 B)
struct RbcxToLidarPacket {
    uint8_t  startByte = START_RBCX_TO_LIDAR;
    uint16_t lastCmdId = 0;
    uint8_t  state = STATE_IDLE;
    bool     gyroOk = false;
    float    currentAngleDeg = 0.0f, turnRateDegPerSec = 0.0f, distMm = 0.0f;
    bool     btnUp = false, btnDown = false, btnLeft = false;
    bool     btnRight = false, btnOn = false, btnOff = false;
    uint8_t  checksum = 0, endByte = END_BYTE;
};

#pragma pack(pop)

static_assert(sizeof(bool) == 1 && sizeof(float) == 4, "Neocekavana velikost bool/float");
static_assert(sizeof(LidarToRbcxPacket) == 20, "Neocekavana velikost LidarToRbcxPacket");
static_assert(sizeof(RbcxToLidarPacket) == 25, "Neocekavana velikost RbcxToLidarPacket");

// XOR checksum přes bajty bez posledních dvou (checksum, endByte)
inline uint8_t calculateChecksum(const uint8_t* data, size_t len) {
    uint8_t cs = 0;
    for (size_t i = 0; i < len; ++i) cs ^= data[i];
    return cs;
}

// Doplní hlavičku, checksum a koncový bajt a odešle celý paket
template <typename T>
inline void sendStruct(Stream& port, T& pkt, uint8_t startByte) {
    uint8_t* raw = reinterpret_cast<uint8_t*>(&pkt);
    pkt.startByte = startByte;
    pkt.checksum  = calculateChecksum(raw, sizeof(T) - 2);
    pkt.endByte   = END_BYTE;
    port.write(raw, sizeof(T));
}

// Neblokující příjem pevného paketu s kontrolou startByte, endByte a checksumu
template <typename T>
inline bool readStruct(Stream& port, uint8_t startByte, T& out) {
    static uint8_t buf[sizeof(T)];
    static size_t  idx = 0;

    while (port.available() > 0) {
        uint8_t b = static_cast<uint8_t>(port.read());
        if (idx == 0) {
            if (b == startByte) buf[idx++] = b;
            continue;
        }

        buf[idx++] = b;
        if (idx < sizeof(T)) continue;

        idx = 0;
        if (buf[sizeof(T) - 1] == END_BYTE &&
            buf[sizeof(T) - 2] == calculateChecksum(buf, sizeof(T) - 2)) {
            memcpy(&out, buf, sizeof(T));
            return true;
        }

        // Při chybě synchronizace hledej další startByte uvnitř bufferu
        for (size_t i = 1; i < sizeof(T); ++i) {
            if (buf[i] == startByte) {
                idx = sizeof(T) - i;
                memmove(buf, buf + i, idx);
                break;
            }
        }
    }
    return false;
}

} // namespace RobotUart
