#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// ============================================================================
//  robot_uart_protocol.h
//  Sdílený binární UART1 protokol mezi LiDAR ESP32 (Master) a RBCX (Slave)
//
//  Parametry linky: Serial1 @ 460800 Bd, 8N1
//  Binární rámec:   [0xAA] [0x55] [MsgType] [len] [payload: len B] [xorCS]
//    - 0xAA, 0x55   = synchronizační hlavička rámce
//    - MsgType      = typ zprávy (uint8_t)
//    - len          = délka payloadu v bajtech (uint8_t)
//    - payload      = #pragma pack(1) struct (little-endian ESP32)
//    - xorCS        = XOR přes MsgType, len a všechny bajty payloadu
//
//  Bez ručního parsování CSV řetězců (žádné snprintf / atoi / atof / strchr).
//  Kompatibilní s C++14 (GCC 5.2 na RBCX Arduino 1.0.4 i novějším ESP32).
// ============================================================================

namespace RobotUart {

// --- Parametry linky ---
constexpr uint32_t BAUD_RATE           = 460800;
constexpr uint8_t  PROTOCOL_VERSION    = 1;
constexpr uint32_t WATCHDOG_MS         = 400;
constexpr uint32_t TELEMETRY_PERIOD_MS = 40;   // 25 Hz
constexpr uint32_t HANDSHAKE_PERIOD_MS = 200;

// --- Rámcování ---
constexpr uint8_t  SYNC_BYTE_1         = 0xAA;
constexpr uint8_t  SYNC_BYTE_2         = 0x55;
constexpr size_t   MAX_PAYLOAD_SIZE    = 24;

// --- Typy zpráv (bit 7 = směr RBCX -> Master) ---
enum class MsgType : uint8_t {
    INVALID   = 0x00,
    COMMAND   = 0x01,  // Master -> RBCX: Command

    READY     = 0x81,  // RBCX -> Master: ReadyReport
    PONG      = 0x82,  // RBCX -> Master: IdReport
    ACK       = 0x83,  // RBCX -> Master: IdReport
    DONE      = 0x84,  // RBCX -> Master: DoneReport
    TELEMETRY = 0x85,  // RBCX -> Master: Telemetry
    ERROR     = 0x86   // RBCX -> Master: ErrorReport
};

// --- Příkazy Master -> RBCX ---
enum class CmdType : uint8_t {
    NONE       = 0,
    HANDSHAKE  = 1,   // Startovní handshake (version)
    PING       = 2,   // Watchdog keep-alive (id)
    STOP       = 3,   // Okamžité zastavení motorů (id)
    TURN_REL   = 4,   // Relativní otočení (id, angleDeg = delta, speedPct)
    TURN_ABS   = 5,   // Absolutní otočení [0..360) (id, angleDeg = abs, speedPct)
    ALIGN      = 6,   // Jemné dotočení (id, angleDeg = abs)
    MOVE       = 7,   // Popojetí rovně (id, distMm, speedPct)
    DRIVE      = 8,   // Plynulá jízda rovně do STOP/WDG (id, speedPct, angleDeg = heading)
    EXTINGUISH = 9,   // Sekvence hašení svíčky (id, durationMs)
    SYNC_YAW   = 10,  // Nastavení globálního úhlu gyra (id, angleDeg = abs)
    CALIBRATE  = 11   // Rekalibrace driftu gyra v klidu (id)
};

// --- Stav pohybu RBCX ---
enum class MotionState : uint8_t {
    IDLE       = 0,
    BUSY       = 1,
    DRIVE      = 2,
    EXTINGUISH = 3,
    CALIB      = 4,
    ERR        = 5
};

// --- Kódy chyb RBCX -> Master ---
enum class ErrorCode : uint8_t {
    NONE     = 0,
    BAD_CS   = 1,
    BUSY     = 2,
    WATCHDOG = 3,
    GYRO     = 4,
    UNKNOWN  = 5
};

// --- Čitelné názvy pro Serial logy ---
inline const char* errorCodeName(ErrorCode code) {
    switch (code) {
        case ErrorCode::NONE:     return "NONE";
        case ErrorCode::BAD_CS:   return "BAD_CS";
        case ErrorCode::BUSY:     return "BUSY";
        case ErrorCode::WATCHDOG: return "WDG";
        case ErrorCode::GYRO:     return "GYRO";
        case ErrorCode::UNKNOWN:  return "UNKNOWN";
    }
    return "UNKNOWN";
}

inline const char* motionStateName(MotionState state) {
    switch (state) {
        case MotionState::IDLE:       return "IDLE";
        case MotionState::BUSY:       return "BUSY";
        case MotionState::DRIVE:      return "DRIVE";
        case MotionState::EXTINGUISH: return "EXTINGUISH";
        case MotionState::CALIB:      return "CALIB";
        case MotionState::ERR:        return "ERR";
    }
    return "UNKNOWN";
}

inline const char* cmdTypeName(CmdType cmd) {
    switch (cmd) {
        case CmdType::NONE:       return "NONE";
        case CmdType::HANDSHAKE:  return "HANDSHAKE";
        case CmdType::PING:       return "PING";
        case CmdType::STOP:       return "STOP";
        case CmdType::TURN_REL:   return "TURN_REL";
        case CmdType::TURN_ABS:   return "TURN_ABS";
        case CmdType::ALIGN:      return "ALIGN";
        case CmdType::MOVE:       return "MOVE";
        case CmdType::DRIVE:      return "DRIVE";
        case CmdType::EXTINGUISH: return "EXTINGUISH";
        case CmdType::SYNC_YAW:   return "SYNC_YAW";
        case CmdType::CALIBRATE:  return "CALIBRATE";
    }
    return "UNKNOWN";
}

// ============================================================================
//  Packed payload struktury (pole řazena od největšího po nejmenší -> zarovnáno)
// ============================================================================
#pragma pack(push, 1)

struct Command {
    float    angleDeg   = 0.0f;            // TURN_REL: delta, TURN_ABS/ALIGN/DRIVE/SYNC_YAW: abs úhel
    float    distMm     = 0.0f;            // MOVE: vzdálenost v mm (+ vpřed, - vzad)
    float    speedPct   = 0.0f;            // TURN_REL/TURN_ABS/MOVE/DRIVE: rychlost v %
    uint32_t durationMs = 0;               // EXTINGUISH: doba hašení v ms
    uint16_t id         = 0;               // ID příkazu (0 pro HANDSHAKE)
    CmdType  type       = CmdType::NONE;   // Typ příkazu
    uint8_t  version    = 0;               // HANDSHAKE: verze protokolu

    static Command handshake(uint8_t ver = PROTOCOL_VERSION) {
        Command c;
        c.type = CmdType::HANDSHAKE;
        c.version = ver;
        return c;
    }

    static Command ping(uint16_t cmdId) {
        Command c;
        c.type = CmdType::PING;
        c.id = cmdId;
        return c;
    }

    static Command stop(uint16_t cmdId) {
        Command c;
        c.type = CmdType::STOP;
        c.id = cmdId;
        return c;
    }

    static Command turnRel(uint16_t cmdId, float deltaDeg, float spdPct) {
        Command c;
        c.type = CmdType::TURN_REL;
        c.id = cmdId;
        c.angleDeg = deltaDeg;
        c.speedPct = spdPct;
        return c;
    }

    static Command turnAbs(uint16_t cmdId, float absDeg, float spdPct) {
        Command c;
        c.type = CmdType::TURN_ABS;
        c.id = cmdId;
        c.angleDeg = absDeg;
        c.speedPct = spdPct;
        return c;
    }

    static Command align(uint16_t cmdId, float absDeg) {
        Command c;
        c.type = CmdType::ALIGN;
        c.id = cmdId;
        c.angleDeg = absDeg;
        return c;
    }

    static Command move(uint16_t cmdId, float distanceMm, float spdPct) {
        Command c;
        c.type = CmdType::MOVE;
        c.id = cmdId;
        c.distMm = distanceMm;
        c.speedPct = spdPct;
        return c;
    }

    static Command drive(uint16_t cmdId, float spdPct, float headingDeg) {
        Command c;
        c.type = CmdType::DRIVE;
        c.id = cmdId;
        c.speedPct = spdPct;
        c.angleDeg = headingDeg;
        return c;
    }

    static Command extinguish(uint16_t cmdId, uint32_t durMs) {
        Command c;
        c.type = CmdType::EXTINGUISH;
        c.id = cmdId;
        c.durationMs = durMs;
        return c;
    }

    static Command syncYaw(uint16_t cmdId, float absDeg) {
        Command c;
        c.type = CmdType::SYNC_YAW;
        c.id = cmdId;
        c.angleDeg = absDeg;
        return c;
    }

    static Command calibrate(uint16_t cmdId) {
        Command c;
        c.type = CmdType::CALIBRATE;
        c.id = cmdId;
        return c;
    }
};

struct ReadyReport {
    uint8_t version = PROTOCOL_VERSION;
    uint8_t gyroOk  = 0;

    bool isGyroOk() const { return gyroOk != 0; }
};

struct IdReport {
    uint16_t id = 0;
};

struct DoneReport {
    float    distMm = 0.0f;
    float    yawDeg = 0.0f;
    uint16_t id     = 0;
};

struct Telemetry {
    float       yawDeg        = 0.0f;
    float       rateDegPerSec = 0.0f;
    float       distMm        = 0.0f;
    uint16_t    activeId      = 0;
    MotionState state         = MotionState::IDLE;
};

struct ErrorReport {
    uint16_t  id   = 0;
    ErrorCode code = ErrorCode::NONE;
};

#pragma pack(pop)

// Kontrola velikostí na obou ESP32 platformách
static_assert(sizeof(float)       == 4,  "float musi mit 32 bitu");
static_assert(sizeof(Command)     == 20, "Neocekavana velikost Command");
static_assert(sizeof(ReadyReport) == 2,  "Neocekavana velikost ReadyReport");
static_assert(sizeof(IdReport)    == 2,  "Neocekavana velikost IdReport");
static_assert(sizeof(DoneReport)  == 10, "Neocekavana velikost DoneReport");
static_assert(sizeof(Telemetry)   == 15, "Neocekavana velikost Telemetry");
static_assert(sizeof(ErrorReport) == 3,  "Neocekavana velikost ErrorReport");

static_assert(sizeof(Command)     <= MAX_PAYLOAD_SIZE, "Command presahuje MAX_PAYLOAD_SIZE");
static_assert(sizeof(Telemetry)   <= MAX_PAYLOAD_SIZE, "Telemetry presahuje MAX_PAYLOAD_SIZE");
static_assert(sizeof(DoneReport)  <= MAX_PAYLOAD_SIZE, "DoneReport presahuje MAX_PAYLOAD_SIZE");

// ============================================================================
//  Dekódovaný paket + checksum + odesílání
// ============================================================================
struct Packet {
    MsgType type = MsgType::INVALID;
    uint8_t len  = 0;
    uint8_t data[MAX_PAYLOAD_SIZE] = {};

    // Bezpečné přečtení payloadu do cílové struktury (alignment-safe memcpy)
    template <typename T>
    bool readAs(T& out) const {
        if (len != sizeof(T)) return false;
        memcpy(&out, data, sizeof(T));
        return true;
    }
};

inline uint8_t calcChecksum(MsgType type, uint8_t len, const uint8_t* data) {
    uint8_t cs = static_cast<uint8_t>(type) ^ len;
    for (uint8_t i = 0; i < len; ++i) {
        cs ^= data[i];
    }
    return cs;
}

template <typename T>
inline void sendPacket(Stream& port, MsgType type, const T& payload) {
    static_assert(sizeof(T) <= MAX_PAYLOAD_SIZE, "Payload presahuje MAX_PAYLOAD_SIZE");

    const uint8_t len = static_cast<uint8_t>(sizeof(T));
    uint8_t frame[4 + sizeof(T) + 1];
    frame[0] = SYNC_BYTE_1;
    frame[1] = SYNC_BYTE_2;
    frame[2] = static_cast<uint8_t>(type);
    frame[3] = len;
    memcpy(frame + 4, &payload, sizeof(T));
    frame[4 + sizeof(T)] = calcChecksum(type, len, frame + 4);
    port.write(frame, sizeof(frame));
}

// Typované zkratky pro odesílání
inline void sendCommand(Stream& port, const Command& cmd) {
    sendPacket(port, MsgType::COMMAND, cmd);
}

inline void sendReady(Stream& port, uint8_t version, bool gyroOk) {
    ReadyReport r;
    r.version = version;
    r.gyroOk = gyroOk ? 1 : 0;
    sendPacket(port, MsgType::READY, r);
}

inline void sendPong(Stream& port, uint16_t id) {
    IdReport r;
    r.id = id;
    sendPacket(port, MsgType::PONG, r);
}

inline void sendAck(Stream& port, uint16_t id) {
    IdReport r;
    r.id = id;
    sendPacket(port, MsgType::ACK, r);
}

inline void sendDone(Stream& port, uint16_t id, float distMm, float yawDeg) {
    DoneReport r;
    r.distMm = distMm;
    r.yawDeg = yawDeg;
    r.id = id;
    sendPacket(port, MsgType::DONE, r);
}

inline void sendTelemetry(Stream& port, const Telemetry& telemetry) {
    sendPacket(port, MsgType::TELEMETRY, telemetry);
}

inline void sendError(Stream& port, uint16_t id, ErrorCode code) {
    ErrorReport r;
    r.id = id;
    r.code = code;
    sendPacket(port, MsgType::ERROR, r);
}

// ============================================================================
//  Neblokující čtečka binárních rámců
// ============================================================================
class PacketReader {
public:
    bool poll(Stream& port, Packet& out) {
        while (port.available() > 0) {
            int raw = port.read();
            if (raw < 0) break;
            uint8_t b = static_cast<uint8_t>(raw);

            switch (_state) {
                case State::WAIT_SYNC1:
                    if (b == SYNC_BYTE_1) {
                        _state = State::WAIT_SYNC2;
                    }
                    break;

                case State::WAIT_SYNC2:
                    if (b == SYNC_BYTE_2) {
                        _state = State::READ_TYPE;
                    } else if (b != SYNC_BYTE_1) {
                        _state = State::WAIT_SYNC1;
                    }
                    break;

                case State::READ_TYPE:
                    _pkt.type = static_cast<MsgType>(b);
                    _state = State::READ_LEN;
                    break;

                case State::READ_LEN:
                    if (b > MAX_PAYLOAD_SIZE) {
                        _badChecksums++;
                        _state = State::WAIT_SYNC1;
                    } else {
                        _pkt.len = b;
                        _index = 0;
                        _state = (b == 0) ? State::READ_CHECKSUM : State::READ_PAYLOAD;
                    }
                    break;

                case State::READ_PAYLOAD:
                    _pkt.data[_index++] = b;
                    if (_index >= _pkt.len) {
                        _state = State::READ_CHECKSUM;
                    }
                    break;

                case State::READ_CHECKSUM: {
                    uint8_t expected = calcChecksum(_pkt.type, _pkt.len, _pkt.data);
                    _state = State::WAIT_SYNC1;
                    if (b == expected) {
                        out = _pkt;
                        return true;
                    }
                    _badChecksums++;
                    break;
                }
            }
        }
        return false;
    }

    uint32_t badChecksums() const { return _badChecksums; }

    void reset() {
        _state = State::WAIT_SYNC1;
        _index = 0;
    }

private:
    enum class State : uint8_t {
        WAIT_SYNC1,
        WAIT_SYNC2,
        READ_TYPE,
        READ_LEN,
        READ_PAYLOAD,
        READ_CHECKSUM
    };

    State    _state = State::WAIT_SYNC1;
    uint8_t  _index = 0;
    uint32_t _badChecksums = 0;
    Packet   _pkt;
};

} // namespace RobotUart
