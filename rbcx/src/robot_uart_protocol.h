#pragma once
#include <Arduino.h>

// ============================================================================
//  robot_uart_protocol.h
//  Jednoduchá komunikace mezi LiDAR ESP32 a RBCX (stejný styl jako ESP-Demo-Box)
//  Po drátě běží jen dvě pevné struktury:
//    - PrikazPacket  (ESP32 -> RBCX)
//    - StavPacket    (RBCX  -> ESP32, každých 40 ms)
// ============================================================================

#define UART_BAUD       460800
#define UART_RX_PIN     16
#define UART_TX_PIN     17

#define START_PRIKAZ    0xAA
#define START_STAV      0x55
#define END_BYTE        0xFE

enum Prikaz : uint8_t {
    CMD_NIC         = 0,
    CMD_STOP        = 1,   // okamžitě zastaví motory
    CMD_OTOC_O      = 2,   // otoč se o 'uhel' stupňů (+ doprava, - doleva)
    CMD_JED_MM      = 3,   // popojeď rovně o 'vzdalenostMm' (+ dopředu, - dozadu)
    CMD_HASIT       = 4,   // hašení svíčky (kývání ±8°, později větrák)
    CMD_NULUJ_UHEL  = 5,   // nastav úhel gyroskopu na hodnotu 'uhel'
    CMD_KALIBRUJ    = 6,   // překalibruj gyroskop v klidu
    CMD_RYCHLOSTI   = 7    // plynulá jízda obloukem: uhel=L%, vzdalenostMm=R%, rychlost=watchdog ms
};

#pragma pack(push, 1)

// 1. Balík: LiDAR ESP32 -> RBCX
struct PrikazPacket {
    uint8_t  start;          // 0xAA
    uint16_t id;             // číslo příkazu (mění se při každém novém příkazu)
    uint8_t  prikaz;         // enum Prikaz
    float    uhel;           // stupně (+ doprava, - doleva)
    float    vzdalenostMm;   // milimetry (+ dopředu, - dozadu)
    float    rychlost;       // rychlost motorů v % (např. 20 nebo 40)
    uint8_t  checksum;       // XOR kontrolní součet
    uint8_t  end;            // 0xFE
};

// 2. Balík: RBCX -> LiDAR ESP32
struct StavPacket {
    uint8_t  start;          // 0x55
    uint16_t posledniId;     // ID posledního přijatého / hotového příkazu
    bool     hotovo;         // true = hotovo, false = robot ještě jede
    bool     gyroOk;         // true = gyroskop běží a je zkalibrovaný
    float    uhel;           // aktuální úhel z gyroskopu (0..360°)
    float    ujetoMm;        // ujetá vzdálenost z enkodérů (mm)
    bool     btnUp;          // tlačítka na RBCX
    bool     btnDown;
    bool     btnLeft;
    bool     btnRight;
    uint8_t  checksum;       // XOR kontrolní součet
    uint8_t  end;            // 0xFE
};

#pragma pack(pop)

// XOR kontrolní součet ze všech bajtů před checksumem
inline uint8_t spocitejChecksum(const uint8_t* data, size_t len) {
    uint8_t cs = 0;
    for (size_t i = 0; i < len; i++) {
        cs ^= data[i];
    }
    return cs;
}

// --- Odeslání ---
inline void odesliPrikaz(Stream& port, PrikazPacket& pkt) {
    pkt.start    = START_PRIKAZ;
    pkt.checksum = spocitejChecksum((const uint8_t*)&pkt, sizeof(pkt) - 2);
    pkt.end      = END_BYTE;
    port.write((const uint8_t*)&pkt, sizeof(pkt));
}

inline void odesliStav(Stream& port, StavPacket& pkt) {
    pkt.start    = START_STAV;
    pkt.checksum = spocitejChecksum((const uint8_t*)&pkt, sizeof(pkt) - 2);
    pkt.end      = END_BYTE;
    port.write((const uint8_t*)&pkt, sizeof(pkt));
}

// --- Příjem (neblokující) ---
inline bool prectiPrikaz(Stream& port, PrikazPacket& out) {
    while (port.available() > 0) {
        if (port.peek() != START_PRIKAZ) { port.read(); continue; }
        if (port.available() < (int)sizeof(PrikazPacket)) return false;

        PrikazPacket tmp;
        port.readBytes((char*)&tmp, sizeof(tmp));
        if (tmp.end == END_BYTE &&
            tmp.checksum == spocitejChecksum((const uint8_t*)&tmp, sizeof(tmp) - 2)) {
            out = tmp;
            return true;
        }
    }
    return false;
}

inline bool prectiStav(Stream& port, StavPacket& out) {
    while (port.available() > 0) {
        if (port.peek() != START_STAV) { port.read(); continue; }
        if (port.available() < (int)sizeof(StavPacket)) return false;

        StavPacket tmp;
        port.readBytes((char*)&tmp, sizeof(tmp));
        if (tmp.end == END_BYTE &&
            tmp.checksum == spocitejChecksum((const uint8_t*)&tmp, sizeof(tmp) - 2)) {
            out = tmp;
            return true;
        }
    }
    return false;
}
