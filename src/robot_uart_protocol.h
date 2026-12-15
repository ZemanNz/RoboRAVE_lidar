#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

// ============================================================================
//  robot_uart_protocol.h
//  Sdílený rychlý obousměrný UART protokol mezi LiDAR ESP32 (Master) a RBCX (Slave)
//
//  Parametry linky: Serial1 @ 460800 Bd, 8N1
//  Formát rámce:    $<PAYLOAD>*<XX>\n
//    - $         = začátek rámce
//    - PAYLOAD   = CSV řetězec (např. "TR,12,-45.0,20" nebo "TL,180.2,0.0,0.0,0,0")
//    - *XX       = 8bit XOR checksum přes celý PAYLOAD v 2místném hex (velká písmena)
//    - \n        = konec rámce
//
//  Příkazy Master -> RBCX:
//    HI,<ver>                     Startovní handshake
//    PI,<id>                      Ping / Watchdog keep-alive
//    ST,<id>                      Okamžité zastavení motorů a přerušení pohybu
//    TR,<id>,<delta_deg>,<spd>    Relativní otočení (- doleva, + doprava)
//    TA,<id>,<abs_deg>,<spd>      Otočení na absolutní globální úhel [0..360)
//    AL,<id>,<abs_deg>            Jemné dotočení (align_gyro)
//    MV,<id>,<dist_mm>,<spd>      Popojetí rovně (+ vpřed, - vzad)
//    DR,<id>,<spd>,<heading>      Plynulá jízda rovně do ST nebo vypršení watchdogu
//    EX,<id>,<duration_ms>        Sekvence hašení svíčky
//    SY,<id>,<abs_deg>            Synchronizace / reset globálního úhlu gyra
//    CA,<id>                      Rekalibrace driftu gyra v klidu
//
//  Odpovědi RBCX -> Master:
//    RD,<ver>,<gyro_ok>           Handshake odpověď (RBCX připraven)
//    PO,<id>                      Pong odpověď na PI
//    AK,<id>                      Potvrzení přijetí příkazu
//    DN,<id>,<dist_mm>,<yaw_deg>  Dokončení příkazu + ujetá dráha + aktuální úhel
//    TL,<yaw>,<rate>,<dist>,<st>,<id>  Živá telemetrie (25 Hz)
//    ER,<id>,<code>               Chyba (BAD_CS, BUSY, WDG, GYRO, UNKNOWN)
// ============================================================================

namespace RobotUart {

constexpr uint32_t BAUD_RATE          = 460800;
constexpr uint8_t  PROTOCOL_VERSION   = 1;
constexpr uint32_t WATCHDOG_MS        = 400;
constexpr uint32_t TELEMETRY_PERIOD_MS = 40;  // 25 Hz
constexpr uint32_t HANDSHAKE_PERIOD_MS = 200;
constexpr size_t   MAX_PAYLOAD_LEN    = 96;

enum class MotionState : uint8_t {
    IDLE       = 0,
    BUSY       = 1,
    DRIVE      = 2,
    EXTINGUISH = 3,
    CALIB      = 4,
    ERR        = 5
};

inline uint8_t calcChecksum(const char* payload) {
    uint8_t cs = 0;
    for (size_t i = 0; payload[i] != '\0'; i++) {
        cs ^= static_cast<uint8_t>(payload[i]);
    }
    return cs;
}

inline int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// Odešle rámec ve formátu "$<payload>*<XX>\n"
inline void sendFrame(Stream& port, const char* payload) {
    uint8_t cs = calcChecksum(payload);
    char buf[MAX_PAYLOAD_LEN + 8];
    int n = snprintf(buf, sizeof(buf), "$%s*%02X\n", payload, cs);
    if (n > 0) {
        port.write(reinterpret_cast<const uint8_t*>(buf), static_cast<size_t>(n));
    }
}

// Neblokující čtečka rámců "$...*XX\n" s ověřením checksumu
class FrameReader {
public:
    enum class Status : uint8_t {
        NONE,
        FRAME_OK,
        BAD_CHECKSUM
    };

    Status feed(Stream& port, char* outPayload, size_t outSize) {
        while (port.available() > 0) {
            int ch = port.read();
            if (ch < 0) break;
            char c = static_cast<char>(ch);

            if (c == '$') {
                _inFrame = true;
                _len = 0;
                continue;
            }
            if (!_inFrame) {
                continue;
            }
            if (c == '\r') {
                continue;
            }
            if (c == '\n') {
                _inFrame = false;
                _buf[_len] = '\0';
                return parseBuffer(outPayload, outSize);
            }
            if (_len < sizeof(_buf) - 1) {
                _buf[_len++] = c;
            } else {
                // Přetečení rámce -> zahodit
                _inFrame = false;
                _len = 0;
            }
        }
        return Status::NONE;
    }

private:
    char _buf[MAX_PAYLOAD_LEN + 8];
    size_t _len = 0;
    bool _inFrame = false;

    Status parseBuffer(char* outPayload, size_t outSize) {
        // Najdi '*' pro kontrolní součet
        char* star = strrchr(_buf, '*');
        if (!star || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
            return Status::BAD_CHECKSUM;
        }

        int hi = hexNibble(star[1]);
        int lo = hexNibble(star[2]);
        if (hi < 0 || lo < 0) {
            return Status::BAD_CHECKSUM;
        }
        uint8_t expected = static_cast<uint8_t>((hi << 4) | lo);
        *star = '\0';

        if (calcChecksum(_buf) != expected) {
            return Status::BAD_CHECKSUM;
        }

        strncpy(outPayload, _buf, outSize - 1);
        outPayload[outSize - 1] = '\0';
        return Status::FRAME_OK;
    }
};

} // namespace RobotUart
