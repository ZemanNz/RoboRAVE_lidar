#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "field_detector.h"
#include "field_localizer.h"
#include "comm_protocol.h"
#include "mission_sim.h"
#include "candle_approach.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  LIDAR_SVICKY_27 — Sjednocené hlavní ESP32 (oba vizualizéry + RBCX)
//  - Serial  (USB,  921600 Bd)      <-> PC: lidar_viz.py (VIZ) i sim_viz.py (SIM ...)
//  - Serial2 (RX13, 230400 Bd)      <-- LiDAR Waveshare D200 (otočený o 180°)
//  - Serial1 (RX16/TX17, 460800 Bd) <-> RBCX (dvě struktury: Prikaz / Stav)
//
//  Automatické přepínání podle připojeného programu na PC:
//    - lidar_viz.py pošle "VIZ" (nebo FOV/RANGE/...) -> plný stream pro lidar_viz.py
//    - sim_viz.py pošle "SIM PING" / "SIM ..."      -> simulátor + mini-radar + RBCX
// ============================================================================

#define LIDAR_RX_PIN 13
#define LIDAR_TX_PIN 10

// Wi-Fi přístupový bod:
//   - UDP 3334: ultrarychlý 1-paketový binární přenos pro sim_viz.py --wifi (SimWifiPacket)
//   - TCP 3333: stream pro lidar_viz.py --wifi (1-paketový BufferedStream)
static const char*    WIFI_AP_SSID  = "Kybernoid27";
static const char*    WIFI_AP_PASS  = "12345678";
static const uint16_t WIFI_TCP_PORT = 3333;
static WiFiServer     wifiServer(WIFI_TCP_PORT);
static WiFiClient     wifiClient;
static WiFiUDP        wifiUdp;
static IPAddress      udpPeerIp;
static uint16_t       udpPeerPort   = 0;
static uint32_t       lastUdpTxMs   = 0;
static SimWifiPacket  udpTxPkt;

// Plný nefiltrovaný 360° UDP stream pro field_viz.py (aktivuje se příkazem "RAW PING")
static IPAddress          rawUdpIp;
static uint16_t           rawUdpPort    = 0;
static uint32_t           lastRawPingMs = 0;
static uint16_t           rawScanSeq    = 0;
static RawScanChunkPacket rawChunkPkt;

// Rychlý RAM buffer pro Wi-Fi / Serial: místo 100–1800 malých TCP paketů za snímek
// složí celý JSON v RAM a odešle ho JEDNÍM voláním write() (< 1.5 ms, nulové zasekávání!)
class BufferedStream : public Stream {
public:
    void begin(Stream& target) { _target = &target; _len = 0; }
    void flushOut() {
        if (_target && _len > 0) {
            _target->write(_buf, _len);
            _len = 0;
        }
    }
    size_t write(uint8_t b) override {
        _buf[_len++] = b;
        if (_len >= sizeof(_buf)) flushOut();
        return 1;
    }
    size_t write(const uint8_t* data, size_t size) override {
        size_t sent = 0;
        while (size > 0) {
            size_t space = sizeof(_buf) - _len;
            size_t chunk = (size < space) ? size : space;
            memcpy(_buf + _len, data, chunk);
            _len += chunk;
            data += chunk;
            size -= chunk;
            sent += chunk;
            if (_len >= sizeof(_buf)) flushOut();
        }
        return sent;
    }
    int available() override { return _target ? _target->available() : 0; }
    int read() override      { return _target ? _target->read() : -1; }
    int peek() override      { return _target ? _target->peek() : -1; }
    void flush() override    { flushOut(); }

private:
    Stream* _target = nullptr;
    uint8_t _buf[4096];
    size_t  _len = 0;
};

static BufferedStream txBuf;

static Stream& pcRawVystup() {
    if (wifiClient && wifiClient.connected()) return wifiClient;
    return Serial;
}

static void obsluzWifiKlienta() {
    if (wifiServer.hasClient()) {
        WiFiClient novy = wifiServer.available();
        if (wifiClient) wifiClient.stop();
        wifiClient = novy;
        wifiClient.setNoDelay(true);
        wifiClient.setTimeout(20);
        Serial.println(F("# [WIFI] Klient pripojen na TCP 3333"));
    }
}

D200Driver      lidar(Serial2, LIDAR_RX_PIN, LIDAR_TX_PIN);
CommProtocol    comm(Serial);
Sim::MissionSim sim;

// Výchozí nastavení pro náš robot a větší hřiště (2,8 m)
FilterConfig config = {
    .min_range_mm       = 130.0f,   // mrtvá zóna D200
    .max_range_mm       = 4200.0f,  // plný dosah pro 3.5×2.4 m pole (okolí ořezává FieldDetector)
    .min_intensity      = 15,
    .fov_limited        = true,     // na startu jen předních 180° (v poli automaticky 360°)
    .fov_angle_deg      = 180.0f,
    .angle_offset_deg   = 183.0f,   // fyzické otočení LiDARu (změřeno v test_svicka_1m)
    .blind_spot_enabled = false,
    .blind_min_deg      = 170.0f,
    .blind_max_deg      = 190.0f
};

static LidarPoint       scanPoints[MAX_LIDAR_POINTS];
static BoundingBox      detectedBoxes[MAX_DETECTED_BOXES];
static BoundingBox      staticBoxes[MAX_DETECTED_BOXES];
static TargetDetail     staticTargets[MAX_DETECTED_BOXES];
static TargetDetail     confirmedMapTargets[MAX_DETECTED_BOXES];
static int              staticRoute[MAX_DETECTED_BOXES];
static StaticMapTracker   staticMap;
static RobotLocalizer     fieldLoc;
static GlobalFieldMap     fieldMap;
static fd::FieldDetector* fieldDet = nullptr;

static void aktualizujStatickouMapuVSim(int confirmedCount) {
    float ax[MAX_DETECTED_BOXES] = {0}, ay[MAX_DETECTED_BOXES] = {0};
    int an = fieldLoc.isLocked() ? fieldLoc.refCount() : 0;
    for (int i = 0; i < an; i++) {
        ax[i] = fieldLoc.refX(i);
        ay[i] = fieldLoc.refY(i);
    }
    float lx = 0.0f, ly = 0.0f, ld = 0.0f;
    if (fieldLoc.isLocked() && fieldLoc.confidence() >= 0.35f) {
        lx = fieldLoc.robotX();
        ly = fieldLoc.robotY();
        ld = fieldLoc.robotDeg();
    } else {
        sim.getPoseRelativeToStart(lx, ly, ld);
    }
    sim.setStaticMapTargets(confirmedMapTargets, confirmedCount, fieldMap.totalUpdates(),
                            fieldLoc.isLocked(), fieldLoc.anchorPairs(), fieldLoc.confidence(),
                            lx, ly, ld, ax, ay, an);
}

// Propíše vyřazenou svíčku (po 5 zaseknutích) z MissionSim do GlobalFieldMap i RobotLocalizeru
static void zpracujVyrazenouSvicku() {
    float bx = 0.0f, by = 0.0f;
    if (sim.popPendingBanStartRel(bx, by)) {
        fieldMap.banAndRemove(bx, by, 380.0f);
        fieldLoc.removeAnchorNear(bx, by, 380.0f);
        staticMap.reset();
        int cCnt = fieldMap.getConfirmed(confirmedMapTargets, MAX_DETECTED_BOXES, 5);
        aktualizujStatickouMapuVSim(cCnt);
    }
}

// Přepočítá zabanované pozice ze souřadnic startu do aktuálních lokálních souřadnic robota pro BoxDetector
static int pripravLokalniBany(float* outLx, float* outLy) {
    int n = fieldMap.banCount();
    if (n <= 0) return 0;
    float rx = 0.0f, ry = 0.0f, rdeg = 0.0f;
    if (!sim.isInField()) {
        rx = fieldLoc.isLocked() ? fieldLoc.robotX() : 0.0f;
        ry = fieldLoc.isLocked() ? fieldLoc.robotY() : 0.0f;
        rdeg = fieldLoc.isLocked() ? fieldLoc.robotDeg() : 0.0f;
    } else if (fieldLoc.isLocked() && fieldLoc.confidence() > 0.35f) {
        rx = fieldLoc.robotX();
        ry = fieldLoc.robotY();
        rdeg = fieldLoc.robotDeg();
    } else {
        sim.getPoseRelativeToStart(rx, ry, rdeg);
    }
    float rad = rdeg * (float)M_PI / 180.0f;
    float c = cosf(rad), s = sinf(rad);
    for (int i = 0; i < n; i++) {
        float dx = fieldMap.banX(i) - rx;
        float dy = fieldMap.banY(i) - ry;
        outLx[i] = dx * c - dy * s;
        outLy[i] = dx * s + dy * c;
    }
    return n;
}

static bool simMode = true;      // výchozí sim_viz.py (lidar_viz.py po připojení pošle "VIZ")
static bool autoFov = true;      // na startu 180°, po vyjetí do pole automaticky 360°
static bool gyroZeroed = false;  // true po vynulování gyra RBCX na startovní úhel 0.0°
static bool freeLocMode = false; // klávesa L: volný pohyb robotem rukou + živá lokalizace podle kotev

// ---- Komunikace s RBCX (dvě jednoduché struktury) ----
static StavPacket stav;
static uint32_t   posledniStavMs = 0;
static uint16_t   dalsiId        = 1;

static void aktualizujStavRbcx() {
    while (prectiStav(Serial1, stav)) {
        posledniStavMs = millis();
    }
}

static bool rbcxPripojeno() {
    return posledniStavMs > 0 && (millis() - posledniStavMs < 500);
}

static uint16_t posliDoRbcx(uint8_t prikaz, float uhel = 0, float mm = 0, float rychlost = 0) {
    PrikazPacket pkt = {};
    pkt.id           = dalsiId++;
    pkt.prikaz       = prikaz;
    pkt.uhel         = uhel;
    pkt.vzdalenostMm = mm;
    pkt.rychlost     = rychlost;
    odesliPrikaz(Serial1, pkt);
    return pkt.id;
}

static bool cekejNaRbcx(uint32_t timeoutMs) {
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        aktualizujStavRbcx();
        if (posledniStavMs > 0) return true;
        delay(10);
    }
    return false;
}

static bool zkontrolujStop(Stream& port) {
    while (port.available() > 0) {
        if (port.peek() == 'S') {
            String line = port.readStringUntil('\n');
            line.trim();
            if (line == "SIM STOP") {
                posliDoRbcx(CMD_STOP);
                sim.addLog("Nouzový STOP odeslán do RBCX!");
                return true;
            }
        } else {
            break;
        }
    }
    return false;
}

static void odesliUdpStav(bool force = false) {
    if (udpPeerPort == 0) return;
    uint32_t now = millis();
    if (!force && (now - lastUdpTxMs < 100)) return;
    lastUdpTxMs = now;
    sim.fillWifiPacket(udpTxPkt);
    wifiUdp.beginPacket(udpPeerIp, udpPeerPort);
    wifiUdp.write((const uint8_t*)&udpTxPkt, sizeof(udpTxPkt));
    wifiUdp.endPacket();
}

static bool zkontrolujUdpStop() {
    int pktLen = wifiUdp.parsePacket();
    if (pktLen <= 0) return false;
    char buf[64];
    int n = wifiUdp.read(buf, sizeof(buf) - 1);
    if (n <= 0) return false;
    buf[n] = '\0';
    while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == '\n' || buf[n - 1] == ' ')) buf[--n] = '\0';
    udpPeerIp = wifiUdp.remoteIP();
    udpPeerPort = wifiUdp.remotePort();
    if (strcmp(buf, "SIM STOP") == 0) {
        posliDoRbcx(CMD_STOP);
        sim.addLog("Nouzový STOP odeslán do RBCX (UDP)!");
        odesliUdpStav(true);
        return true;
    }
    return false;
}

static void odesliSimStavTed(bool forceUdp = false) {
    if (udpPeerPort != 0) {
        odesliUdpStav(forceUdp || sim.consumeDirty());
    }
    // USB Serial funguje vždy paralelně (když není připojený TCP klient)
    if (!wifiClient || !wifiClient.connected()) {
        txBuf.begin(Serial);
        sim.sendIfNeeded(txBuf);
        txBuf.flushOut();
    } else {
        txBuf.begin(wifiClient);
        sim.sendIfNeeded(txBuf);
        txBuf.flushOut();
    }
}

static bool cekejNaHotovo(uint16_t id, uint32_t timeoutMs = 15000,
                          int smerHlidani = 0, float stopDistMm = 235.0f,
                          bool* outKolize = nullptr, float* outPrekazkaMm = nullptr) {
    if (outKolize) *outKolize = false;
    if (outPrekazkaMm) *outPrekazkaMm = 0.0f;

    // Zahodíme případný starý sken před rozjezdem, aby antikolize hodnotila jen čerstvý pohled
    if (smerHlidani != 0 && lidar.hasNewScan()) {
        lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
    }

    uint32_t t0 = millis();
    uint32_t lastUiMs = millis();
    while (millis() - t0 < timeoutMs) {
        lidar.update(config);   // Udržuje LiDAR na 6.5 Hz i během pohybu!
        aktualizujStavRbcx();
        obsluzWifiKlienta();
        if (zkontrolujStop(Serial)) return false;
        if (wifiClient && wifiClient.connected() && zkontrolujStop(wifiClient)) return false;
        if (zkontrolujUdpStop()) return false;

        // Aktivní antikolizní LiDAR nárazník ("Bacha, nebouráš!") za jízdy vpřed (+1) i vzad (-1)
        if (smerHlidani != 0 && lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            float minY = 9999.0f;
            bool narazHrozi = (smerHlidani > 0)
                ? jePrekazkaPredRobotem(scanPoints, raw, stopDistMm, 145.0f, &minY)
                : jePrekazkaZaRobotem(scanPoints, raw, stopDistMm, 145.0f);
            if (narazHrozi) {
                posliDoRbcx(CMD_STOP);
                if (outKolize) *outKolize = true;
                if (outPrekazkaMm) *outPrekazkaMm = (smerHlidani > 0) ? minY : stopDistMm;
                // Krátké počkání na dobrzdění a aktualizaci stav.ujetoMm z RBCX
                uint32_t tb = millis();
                while (millis() - tb < 140) {
                    aktualizujStavRbcx();
                    delay(5);
                }
                return false;
            }
        }

        // Průběžně posílej živé gyro/ujeto během jízdy (1 UDP paket < 0.5 ms!)
        if (simMode && millis() - lastUiMs >= 120) {
            lastUiMs = millis();
            sim.setRbcxStatus(rbcxPripojeno(), stav.gyroOk, stav.uhel, stav.ujetoMm);
            odesliSimStavTed(true);
        }

        if (stav.posledniId == id && stav.hotovo) {
            Serial.printf("# [RBCX] Hotovo (id=%u, uhel=%.1f°, ujeto=%.0f mm)\n",
                          id, stav.uhel, stav.ujetoMm);
            return true;
        }
        delay(2);
    }
    Serial.printf("# [RBCX] Timeout na id=%u!\n", id);
    return false;
}

static void jedAPockej(float mm, float rychlost = 40) {
    Serial.printf("# [TEST] Jed %.0f mm (rychlost %.0f %%)\n", mm, rychlost);
    cekejNaHotovo(posliDoRbcx(CMD_JED_MM, 0, mm, rychlost));
}

static void otocAPockej(float stupne, float rychlost = 20) {
    Serial.printf("# [TEST] Otoc se o %+.1f° (rychlost %.0f %%)\n", stupne, rychlost);
    cekejNaHotovo(posliDoRbcx(CMD_OTOC_O, stupne, 0, rychlost));
}

static void spustTest() {
    if (!cekejNaRbcx(5000)) {
        Serial.println("# [TEST] RBCX neodpovedelo.");
        return;
    }
    delay(2000);
    posliDoRbcx(CMD_NULUJ_UHEL, 0);
    delay(50);
    jedAPockej(1000, 40);
    delay(500);
    otocAPockej(90, 20);
    delay(500);
    otocAPockej(-180, 20);
    Serial.println("# [TEST] HOTOVO!");
}

static bool cekejNaPauzu(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        lidar.update(config);
        aktualizujStavRbcx();
        obsluzWifiKlienta();
        if (zkontrolujStop(Serial)) return false;
        if (wifiClient && wifiClient.connected() && zkontrolujStop(wifiClient)) return false;
        if (zkontrolujUdpStop()) return false;
        delay(2);
    }
    return true;
}

// Po zastavení motorů vyčistí starou lokální staticMap a nasbírá dostatek čistých 360° klidových skenů
// (s maskováním vně zamčeného pole!), takže se nová svíčka i 2. stěna (L-roh) okamžitě propíší do plánu.
static void obnovMapuPoZastaveni(int targetScans = 9, uint32_t timeoutMs = 2000) {
    if (sim.getScale() < 0.95f) return;

    staticMap.reset();
    int fresh = 0;
    int lastRaw = 0;
    uint32_t t0 = millis();
    if (lidar.hasNewScan()) lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);

    while (fresh < targetScans && millis() - t0 < timeoutMs) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (lidar.hasNewScan()) {
            lastRaw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            // Ulož surový 360° náhled okolí pro mapu POLE 360° v sim_viz.py
            sim.setFieldRawPreview(scanPoints, lastRaw, config.min_range_mm, config.min_intensity);
            int valid = 0, bCnt = 0, sCnt = 0, tCnt = 0, rCnt = 0;
            float banLx[8], banLy[8];
            int banCnt = pripravLokalniBany(banLx, banLy);
            FilterPipeline::apply(scanPoints, lastRaw, config, valid);
            // DŮLEŽITÉ: stejná maska vnějšího okolí jako v loop() — jinak by rescan znovu viděl zdi/boty!
            if (fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
                float curFx = 0.0f, curFy = 0.0f, curFh = 0.0f;
                sim.getCurrentPose(curFx, curFy, curFh);
                valid = fieldDet->maskOutsidePoints(scanPoints, lastRaw, curFx, curFy, curFh);
            }
            BoxDetector::process(scanPoints, lastRaw, detectedBoxes, bCnt, 190.0f, 3, 3.2f, banLx, banLy, banCnt);
            staticMap.update(scanPoints, lastRaw, detectedBoxes, bCnt);
            staticMap.getStaticBoxes(staticBoxes, sCnt, 3);
            staticMap.getStaticTargets(staticTargets, tCnt, staticRoute, rCnt, 4, config.fov_limited);

            const BoundingBox* lb = (sCnt >= 2) ? staticBoxes : detectedBoxes;
            int lbc = (sCnt >= 2) ? sCnt : bCnt;
            if (fieldLoc.isLocked() && lbc >= 2) {
                bool useGyro = sim.isInField() && stav.gyroOk && gyroZeroed;
                fieldLoc.estimatePose(lb, lbc, useGyro, stav.uhel);
            }

            float rx = 0.0f, ry = 0.0f, rdeg = 0.0f;
            if (fieldLoc.isLocked() && fieldLoc.confidence() > 0.35f) {
                rx = fieldLoc.robotX();
                ry = fieldLoc.robotY();
                rdeg = fieldLoc.robotDeg();
            } else {
                sim.getPoseRelativeToStart(rx, ry, rdeg);
            }
            if (tCnt > 0) {
                fieldMap.ingestTargets(staticTargets, tCnt, rx, ry, rdeg);
            }
            fresh++;
        }
        delay(2);
    }

    if (lastRaw > 0) {
        sim.setRawPreview(scanPoints, lastRaw, config.max_range_mm, config.fov_limited, config.angle_offset_deg);
    }

    int cCnt = fieldMap.getConfirmed(confirmedMapTargets, MAX_DETECTED_BOXES, 5);
    for (int i = 0; i < cCnt; i++) {
        if (confirmedMapTargets[i].hits >= 8) {
            fieldLoc.tryAddConfirmedBoxAnchor(confirmedMapTargets[i].box);
        }
    }
    aktualizujStatickouMapuVSim(cCnt);

    int minK = (stav.gyroOk && gyroZeroed) ? 2 : 3;
    bool anchorOk = fieldLoc.isLocked() && fieldLoc.confidence() >= 0.55f &&
                    fieldLoc.lastK() >= minK && fieldLoc.lastErrorMm() < 75.0f;
    sim.syncFromStaticMap(anchorOk, fieldLoc.robotX(), fieldLoc.robotY(), fieldLoc.robotDeg(),
                          fieldLoc.lastK(), fieldLoc.lastErrorMm());
    zpracujVyrazenouSvicku();
    odesliSimStavTed(true);
}

// Bezpečné couvnutí a přeplánování při detekci překážky před robotem
static void vyresPrekazkuAPreplanuj(float prekazkaMm) {
    char msg[140];
    // Zkontroluj jedním čerstvým skenem, jestli za robotem není stěna před couvnutím
    bool vzaduVolno = true;
    uint32_t t0 = millis();
    while (millis() - t0 < 250) {
        lidar.update(config);
        if (lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            vzaduVolno = !jePrekazkaZaRobotem(scanPoints, raw, 210.0f, 145.0f);
            break;
        }
        delay(2);
    }

    if (vzaduVolno) {
        uint16_t bid = posliDoRbcx(CMD_JED_MM, 0.0f, -130.0f, 30.0f);
        cekejNaHotovo(bid, 4000, -1, 175.0f);
        sim.applyExtraBackoff(stav.ujetoMm, stav.uhel, stav.gyroOk);
    }

    // Po kolizi udělej delší klidové přeskenování (12 skenů ~2 s), ať si robot všimne i 2. stěny (L-roh) nebo nové svíčky!
    obnovMapuPoZastaveni(12, 2600);
    snprintf(msg, sizeof(msg),
             "BACHA PŘEKÁŽKA (%.0f mm)! Zastaveno%s, přeskenováno (12 skenů) -> přehodnocuji trasu!",
             prekazkaMm, vzaduVolno ? " + couvnuto 13 cm" : "");
    sim.triggerReplan(msg);
    zpracujVyrazenouSvicku();
    odesliSimStavTed(true);
}

// Přesný uzavřený dojezd ke svíčce pomocí LiDARu (90° / 1 m -> 28 cm, s ochranou proti stěně!)
static void provedPresnyDojezdNaSvicku(const Sim::Action& a) {
    char msg[140];
    // Drž virtuální pozici na skutečném výchozím místě, dokud robot opravdu nepopojede
    sim.applyRealMotion(CMD_JED_MM, 0.0f, stav.uhel, stav.gyroOk);
    SvickaMereni akt = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1500);

    // Ochrana: v jízdním koridoru před svíčkou stojí stěna -> NEBOURAT, aktualizovat mapu a objet!
    if (akt.blokovanoStenou) {
        snprintf(msg, sizeof(msg),
                 "POZOR: Před svíčkou stojí stěna (%.0f mm) – zastavuji, aktualizuji mapu a objedu ji!",
                 akt.stenaVzdalMm);
        sim.addLog(msg);
        obnovMapuPoZastaveni(12, 2600);
        sim.triggerReplan("Stěna mezi robotem a svíčkou – přeskenováno, přeplánuji nájezd z otevřené strany!");
        zpracujVyrazenouSvicku();
        odesliSimStavTed(true);
        return;
    }

    if (!akt.nalezena) {
        // Fallback s aktivním antikolizním LiDAR nárazníkem!
        float realMm = a.distMm * sim.getScale();
        sim.addLog("LiDAR nevidí svíčku v ±45°/1m – opatrný dojezd s antikolizí.");
        uint16_t id = posliDoRbcx(CMD_JED_MM, 0.0f, realMm, a.speedPct);
        bool kolize = false;
        float prekMm = 0.0f;
        bool ok = cekejNaHotovo(id, 15000, (realMm > 0.0f) ? 1 : 0, 195.0f, &kolize, &prekMm);
        sim.applyRealMotion(CMD_JED_MM, stav.ujetoMm, stav.uhel, stav.gyroOk);
        if (kolize) {
            vyresPrekazkuAPreplanuj(prekMm);
            return;
        }
        snprintf(msg, sizeof(msg), ok ? "REAL OK: ujeto %.0f mm (cíl %.0f mm)."
                                      : "POZOR: dojezd přerušen (id=%u).",
                 ok ? stav.ujetoMm : (float)id, realMm);
        staticMap.reset();
        sim.addLog(msg);
        return;
    }

    // 1. Až 2 rychlé korekce úhlu na místě, dokud nemíříme na svíčku (<= 2.5°)
    for (int pokus = 1; pokus <= 2; pokus++) {
        if (fabsf(akt.uhelDeg) <= 2.5f) break;
        if (fabsf(akt.uhelDeg) > 48.0f) break;

        uint16_t tid = posliDoRbcx(CMD_OTOC_O, akt.uhelDeg, 0.0f, Sim::TURN_SPEED_PCT);
        if (!cekejNaHotovo(tid)) return;
        sim.applyRealMotion(CMD_OTOC_O, 0.0f, stav.uhel, stav.gyroOk);
        if (!cekejNaPauzu(50)) return;

        SvickaMereni mk = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1500);
        if (mk.blokovanoStenou) {
            obnovMapuPoZastaveni();
            sim.triggerReplan("Po dotočení zjištěna stěna před svíčkou – přeplánuji nájezd!");
            zpracujVyrazenouSvicku();
            odesliSimStavTed(true);
            return;
        }
        if (!mk.nalezena) {
            sim.addLog("POZOR: Po dotočení LiDAR ztratil svíčku – dojíždím opatrně s antikolizí.");
            break;
        }
        snprintf(msg, sizeof(msg), "LiDAR ZÁMĚR #%d: otočeno %+.1f° → zbývá %+.1f° (%.0f mm).",
                 pokus, akt.uhelDeg, mk.uhelDeg, mk.distStredMm);
        sim.addLog(msg);
        akt = mk;
    }

    // 2. Dojezd přesně na 280 mm od středu svíčky (s antikolizním stopem na 185 mm!)
    float jizdaMm = akt.distStredMm - Sim::EXTINGUISH_DIST_MM;
    if (fabsf(jizdaMm) >= 15.0f) {
        uint16_t did = posliDoRbcx(CMD_JED_MM, 0.0f, jizdaMm, a.speedPct);
        bool kolize = false;
        float prekMm = 0.0f;
        bool ok = cekejNaHotovo(did, 15000, (jizdaMm > 0.0f) ? 1 : ((jizdaMm < 0.0f) ? -1 : 0), 185.0f, &kolize, &prekMm);
        sim.applyRealMotion(CMD_JED_MM, stav.ujetoMm, stav.uhel, stav.gyroOk);
        if (kolize) {
            vyresPrekazkuAPreplanuj(prekMm);
            return;
        }
        if (!ok) return;
        if (!cekejNaPauzu(50)) return;
    }

    // 3. Rychlá kontrola po dojezdu + případné jemné srovnání úhlu
    SvickaMereni mPo = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1500);
    if (mPo.nalezena && fabsf(mPo.uhelDeg) > 3.0f && fabsf(mPo.uhelDeg) <= 40.0f) {
        uint16_t fid = posliDoRbcx(CMD_OTOC_O, mPo.uhelDeg, 0.0f, Sim::TURN_SPEED_PCT);
        if (!cekejNaHotovo(fid)) return;
        sim.applyRealMotion(CMD_OTOC_O, 0.0f, stav.uhel, stav.gyroOk);
        if (!cekejNaPauzu(50)) return;
        SvickaMereni mFin = zmerSvickuStabilne(lidar, scanPoints, config, 2, true, 1000);
        if (mFin.nalezena) mPo = mFin;
    }

    if (mPo.nalezena) {
        snprintf(msg, sizeof(msg), "LiDAR DOJEZD OK: %.0f mm (cíl %.0f, %+.0f) | úhel %+.1f°.",
                 mPo.distStredMm, Sim::EXTINGUISH_DIST_MM,
                 mPo.distStredMm - Sim::EXTINGUISH_DIST_MM, mPo.uhelDeg);
    } else {
        snprintf(msg, sizeof(msg), "REAL OK: LiDAR dojezd %.0f mm dokončen.", jizdaMm);
    }
    staticMap.reset();
    sim.addLog(msg);
}

static void provedAkciNaRobotovi(const Sim::Action& a) {
    if (!sim.isRealEnabled()) return;
    if (!rbcxPripojeno()) {
        sim.addLog("POZOR: RBCX není připojeno – krok proveden jen virtuálně.");
        return;
    }

    // Před prvním pohybem nové mise vynuluj gyroskop a krátce počkej
    if (sim.takeGyroReset()) {
        uint16_t zid = posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
        if (cekejNaHotovo(zid, 1500)) {
            gyroZeroed = true;
            sim.addLog("Gyroskop vynulován na 0.0° před startem mise.");
            if (!cekejNaPauzu(100)) return;
        }
    }

    if (a.presnyDojezd && a.cmd == CMD_JED_MM) {
        provedPresnyDojezdNaSvicku(a);
        return;
    }

    float realMm = a.distMm * sim.getScale();
    int smerHlidani = (a.cmd == CMD_JED_MM) ? ((realMm > 0.0f) ? 1 : ((realMm < 0.0f) ? -1 : 0)) : 0;
    float stopDist = (smerHlidani > 0) ? 235.0f : 175.0f;
    bool kolize = false;
    float prekMm = 0.0f;

    uint16_t id = posliDoRbcx(a.cmd, a.angleDeg, realMm, a.speedPct);
    bool ok = cekejNaHotovo(id, 15000, smerHlidani, stopDist, &kolize, &prekMm);

    // Vždy zapiš SKUTEČNĚ ujetou dráhu a reálný úhel z gyra (i při zastavení před překážkou!)
    if (a.cmd == CMD_JED_MM || a.cmd == CMD_OTOC_O) {
        sim.applyRealMotion(a.cmd, stav.ujetoMm, stav.uhel, stav.gyroOk);
    }

    if (kolize) {
        if (smerHlidani > 0) {
            vyresPrekazkuAPreplanuj(prekMm);
            return;
        } else {
            sim.addLog("COUVNUTÍ zkráceno – za robotem detekována stěna, pokračuji bezpečně dál.");
            obnovMapuPoZastaveni();
            return;
        }
    }

    char msg[120];
    if (ok) {
        if (a.cmd == CMD_OTOC_O)
            snprintf(msg, sizeof(msg), "REAL OK: otočeno %+.1f° (gyro %.1f°).", a.angleDeg, stav.uhel);
        else if (a.cmd == CMD_JED_MM)
            snprintf(msg, sizeof(msg), "REAL OK: ujeto %.0f mm (cíl %.0f mm).", stav.ujetoMm, realMm);
        else
            snprintf(msg, sizeof(msg), "REAL OK: příkaz dokončen.");
    } else {
        snprintf(msg, sizeof(msg), "POZOR: REAL akce přerušena nebo timeout (id=%u).", id);
    }
    sim.addLog(msg);

    // Po každém přejezdu i otočení aktualizuj statickou mapu, kotvy a zkontroluj, zda netřeba přeplánovat!
    if (ok && (a.cmd == CMD_JED_MM || a.cmd == CMD_OTOC_O)) {
        obnovMapuPoZastaveni();
    }
}

// ---- Příjem příkazů z PC (USB Serial i Wi-Fi TCP) ----
static char rxLineUsb[128];
static int  rxIdxUsb = 0;
static char rxLineWifi[128];
static int  rxIdxWifi = 0;

static void zpracujRadekPc(char* line) {
    if (line[0] == '\0') return;

    if (strcmp(line, "TEST") == 0) {
        spustTest();
        return;
    }
    if (strcmp(line, "VIZ") == 0) {
        simMode = false;
        pcRawVystup().println(F("# [MODE] Prepnut na plny stream (lidar_viz.py)"));
        return;
    }
    if (strncmp(line, "SIM ", 4) == 0) {
        simMode = true;
        if (strcmp(line, "SIM STOP") == 0) {
            posliDoRbcx(CMD_STOP);
            sim.handleLine(line);
        } else {
            bool isReset = (strcmp(line, "SIM RESET") == 0 || strncmp(line, "SIM PLACE", 9) == 0);
            bool isSnap  = (strcmp(line, "SIM SNAP") == 0);
            if (isSnap) {
                // Při SNAPSHOTu zamkni stabilní BoundingBoxy ze startu (střed boxu na střed boxu!)
                int sCnt = 0;
                staticMap.getStaticBoxes(staticBoxes, sCnt, 3);
                if (!fieldLoc.isLocked() && sCnt >= 2) {
                    fieldLoc.lockMap(staticBoxes, sCnt);
                }
                if (rbcxPripojeno()) {
                    posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
                    gyroZeroed = true;
                }
                int cCnt = fieldMap.getConfirmed(confirmedMapTargets, MAX_DETECTED_BOXES, 5);
                aktualizujStatickouMapuVSim(cCnt);
            }
            if (sim.handleLine(line)) {
                staticMap.reset();
                fieldLoc.unlock();
                fieldMap.reset();
                gyroZeroed = false;
            }
            if (isReset) {
                autoFov = true;
                config.fov_limited = true; // zpět na předních 180° na startu
                staticMap.reset();
                fieldLoc.unlock();
                fieldMap.reset();
                fieldDet->reset();
                sim.resetDetectedField();
                gyroZeroed = false;
                freeLocMode = false;
            }
            if (strcmp(line, "SIM REFIT_FIELD") == 0) {
                fieldDet->reset();
                sim.resetDetectedField();
                staticMap.reset();
                fieldLoc.unlock();
                fieldMap.reset();
                freeLocMode = false;
                sim.addLog("Pole odemčeno — přepočítávám z okolních skenů...");
            }
            if (strncmp(line, "SIM LIVE_LOC ", 13) == 0) {
                bool on = (atoi(line + 13) != 0);
                freeLocMode = on;
                if (on) {
                    autoFov = false;
                    config.fov_limited = false; // 360° pro spolehlivé držení kotev při pohybu rukou!
                    if (fieldDet && !fieldDet->isLocked() && fieldDet->lastFit().valid) {
                        fieldDet->lockNow();
                        const fd::FieldFit& ff = fieldDet->lockedFit();
                        sim.setDetectedField(ff.field_w_mm, ff.field_h_mm,
                                             ff.robot_x_mm, ff.robot_y_mm, -ff.field_theta_deg,
                                             (uint8_t)ff.env_type, ff.confidence, true);
                    }
                    int sCnt = 0;
                    staticMap.getStaticBoxes(staticBoxes, sCnt, 2);
                    if (!fieldLoc.isLocked() && sCnt >= 2) {
                        fieldLoc.lockMap(staticBoxes, sCnt);
                    }
                    int cCnt = fieldMap.getConfirmed(confirmedMapTargets, MAX_DETECTED_BOXES, 5);
                    aktualizujStatickouMapuVSim(cCnt);
                    sim.addLog("VOLNÝ POHYB [L]: ZAP! Pole + kotvy zamčeny, FoV=360° — hýbej robotem, sleduji polohu a zpřesňuji mapu.");
                } else {
                    sim.addLog("VOLNÝ POHYB [L]: VYP. Mapa a kotvy zůstávají zachovány.");
                }
                odesliSimStavTed(true);
                return;
            }
        }
        Sim::Action a;
        if (sim.takeAction(a)) {
            provedAkciNaRobotovi(a);
        }
        // Jakmile robot opustí startovní hranu, přepni LiDAR z 180° na 360°
        if (autoFov && sim.isInField() && config.fov_limited) {
            config.fov_limited = false;
            sim.addLog("FoV přepnuto automaticky na 360° (robot vyjel do pole).");
        }
        return;
    }

    // Příkazy z lidar_viz.py (FOV, RANGE, INTENSITY, OFFSET, BLIND, RESET_MAP)
    simMode = false;
    if (strncmp(line, "FOV ", 4) == 0) autoFov = false;
    bool resetMapRequested = false;
    bool changed = comm.handleCommandLine(line, config, &resetMapRequested);
    if (changed || resetMapRequested) {
        staticMap.reset();
        fieldLoc.unlock();
        fieldMap.reset();
    }
}

static void obsluzPcStream(Stream& port, char* buf, int& idx) {
    while (port.available() > 0) {
        char c = (char)port.read();
        if (c == '\r') continue;
        if (c == '\n') {
            buf[idx] = '\0';
            idx = 0;
            zpracujRadekPc(buf);
        } else if (idx < 127) {
            buf[idx++] = c;
        } else {
            idx = 0;
        }
    }
}

static void odesliRawUdpSken(const LidarPoint* pts, int rawCount, float fps, float angleOffDeg) {
    if (rawUdpPort == 0) return;
    if (millis() - lastRawPingMs > 4000) {
        rawUdpPort = 0;
        return;
    }
    if (rawCount <= 0) return;

    rawScanSeq++;
    int chunks = (rawCount + RAW_CHUNK_MAX_PTS - 1) / RAW_CHUNK_MAX_PTS;
    if (chunks > 4) chunks = 4;

    float normOff = fmodf(angleOffDeg, 360.0f);
    if (normOff < 0.0f) normOff += 360.0f;
    uint16_t offCdeg = (uint16_t)(normOff * 100.0f + 0.5f);

    for (int ci = 0; ci < chunks; ci++) {
        int startIdx = ci * RAW_CHUNK_MAX_PTS;
        int n = rawCount - startIdx;
        if (n > RAW_CHUNK_MAX_PTS) n = RAW_CHUNK_MAX_PTS;

        rawChunkPkt.magic        = RAW_WIFI_MAGIC;
        rawChunkPkt.scanSeq      = rawScanSeq;
        rawChunkPkt.chunkIdx     = (uint8_t)ci;
        rawChunkPkt.chunkTotal   = (uint8_t)chunks;
        rawChunkPkt.totalPts     = (uint16_t)rawCount;
        rawChunkPkt.pointCount   = (uint16_t)n;
        rawChunkPkt.angleOffCdeg = offCdeg;
        rawChunkPkt.fps          = fps;

        for (int j = 0; j < n; j++) {
            const LidarPoint& p = pts[startIdx + j];
            float ang = fmodf(p.angle_deg, 360.0f);
            if (ang < 0.0f) ang += 360.0f;
            uint32_t aCdeg = (uint32_t)(ang * 100.0f + 0.5f);
            if (aCdeg >= 36000) aCdeg = 0;
            uint32_t dMm = (p.dist_mm > 0.0f) ? (uint32_t)(p.dist_mm + 0.5f) : 0;
            if (dMm > 65535) dMm = 65535;
            rawChunkPkt.pts[j].angle_cdeg = (uint16_t)aCdeg;
            rawChunkPkt.pts[j].dist_mm    = (uint16_t)dMm;
            rawChunkPkt.pts[j].intensity  = p.intensity;
        }

        size_t pktSize = (size_t)offsetof(RawScanChunkPacket, pts) + (size_t)n * sizeof(RawLidarPt);
        wifiUdp.beginPacket(rawUdpIp, rawUdpPort);
        wifiUdp.write((const uint8_t*)&rawChunkPkt, pktSize);
        wifiUdp.endPacket();
    }
}

static void obsluzUdp() {
    int pktLen = wifiUdp.parsePacket();
    while (pktLen > 0) {
        char buf[128];
        int n = wifiUdp.read(buf, sizeof(buf) - 1);
        if (n > 0) {
            buf[n] = '\0';
            while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == '\n')) buf[--n] = '\0';
            if (strcmp(buf, "RAW PING") == 0) {
                rawUdpIp = wifiUdp.remoteIP();
                rawUdpPort = wifiUdp.remotePort();
                lastRawPingMs = millis();
            } else if (strncmp(buf, "RAW OFFSET ", 11) == 0) {
                config.angle_offset_deg = (float)atof(buf + 11);
                rawUdpIp = wifiUdp.remoteIP();
                rawUdpPort = wifiUdp.remotePort();
                lastRawPingMs = millis();
            } else if (strcmp(buf, "RAW STOP") == 0) {
                rawUdpPort = 0;
            } else {
                udpPeerIp = wifiUdp.remoteIP();
                udpPeerPort = wifiUdp.remotePort();
                zpracujRadekPc(buf);
                odesliUdpStav(true);
            }
        }
        pktLen = wifiUdp.parsePacket();
    }
}

static void obsluzPc() {
    obsluzWifiKlienta();
    obsluzUdp();
    obsluzPcStream(Serial, rxLineUsb, rxIdxUsb);
    if (wifiClient && wifiClient.connected()) {
        obsluzPcStream(wifiClient, rxLineWifi, rxIdxWifi);
    }
}

void setup() {
    Serial.begin(921600);
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    delay(100);

    // Wi-Fi AP pro bezdrátové připojení notebooku (UDP 3334 = sim_viz.py, TCP 3333 = lidar_viz.py)
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    wifiServer.begin();
    wifiServer.setNoDelay(true);
    wifiUdp.begin(WIFI_UDP_PORT);

    lidar.init();
    sim.begin();
    fieldDet = new fd::FieldDetector();
    Serial.printf("# [INIT] Kybernoid 27 | Wi-Fi AP '%s' (%s UDP:%u TCP:%u) | offset=183° | heap=%u B\n",
                  WIFI_AP_SSID, WiFi.softAPIP().toString().c_str(), WIFI_UDP_PORT, WIFI_TCP_PORT, ESP.getFreeHeap());
}

void loop() {
    // 1. Příkazy z PC (USB i Wi-Fi) vyřídíme hned, aby VIZ / SIM PING / STOP neměly zpoždění
    obsluzPc();

    // 2. LiDAR: sběr bodů a výpočet detekce
    lidar.update(config);
    if (lidar.hasNewScan()) {
        uint32_t tStart = micros();
        int rawCount = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
        // Pokud naslouchá field_viz.py, odešli plný nefiltrovaný 360° sken (vč. dist==0 mimo dosah)
        odesliRawUdpSken(scanPoints, rawCount, lidar.getScanFps(), config.angle_offset_deg);
        // Surový 360° náhled okolí (zdi, boty, diváci) pro 3. mapu pole v sim_viz.py
        sim.setFieldRawPreview(scanPoints, rawCount, config.min_range_mm, config.min_intensity);
        int validCount = 0, boxCount = 0, staticCount = 0, targetCount = 0, routeCount = 0;

        // 2a. Sjednocená detekce pole (360° nefiltrovaný sken PŘED ořezem FilterPipeline!)
        if (fieldDet && !sim.isInField() && !fieldDet->isLocked()) {
            const fd::FieldFit& ff = fieldDet->pushAndAnalyze(scanPoints, rawCount, true);
            if (ff.valid) {
                // Konvence úhlů: FieldDetector theta CCW, MissionSim heading CW -> záporné znaménko!
                sim.setDetectedField(ff.field_w_mm, ff.field_h_mm,
                                     ff.robot_x_mm, ff.robot_y_mm, -ff.field_theta_deg,
                                     (uint8_t)ff.env_type, ff.confidence, fieldDet->isLocked());
                if (fieldDet->isLocked()) {
                    char fmsg[112];
                    snprintf(fmsg, sizeof(fmsg), "POLE ZAMČENO [%s]: %.2f×%.2f m, start (%.0f,%.0f), θ=%.1f° (%.0f%%).",
                             fd::envTypeName(ff.env_type),
                             ff.field_w_mm * 0.001f, ff.field_h_mm * 0.001f,
                             ff.robot_x_mm, ff.robot_y_mm, ff.field_theta_deg,
                             ff.confidence * 100.0f);
                    sim.addLog(fmsg);
                }
            }
        }

        float banLx[8], banLy[8];
        int banCnt = pripravLokalniBany(banLx, banLy);
        FilterPipeline::apply(scanPoints, rawCount, config, validCount);

        // 2b. Ořež vše vně detekovaného pole (zdi pokoje, boty, nohy diváků) před BoxDetector/StaticMapTracker!
        if (fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
            if (freeLocMode) {
                // Při pohybu rukou [L] maskuj jen když kotvy spolehlivě drží pozici (jinak při přenosu neztrať kotvy!)
                if (fieldLoc.isLocked() && fieldLoc.confidence() >= 0.40f && fieldLoc.lastErrorMm() < 90.0f) {
                    float curFx = 0.0f, curFy = 0.0f, curFh = 0.0f;
                    sim.getCurrentPose(curFx, curFy, curFh);
                    validCount = fieldDet->maskOutsidePoints(scanPoints, rawCount, curFx, curFy, curFh);
                }
            } else if (!sim.isInField()) {
                int kept = 0;
                for (int i = 0; i < rawCount; i++) {
                    if (!scanPoints[i].valid) continue;
                    if (!fieldDet->isInsideStartField(scanPoints[i].x, scanPoints[i].y)) {
                        scanPoints[i].valid = false;
                    } else {
                        kept++;
                    }
                }
                validCount = kept;
            } else {
                float curFx = 0.0f, curFy = 0.0f, curFh = 0.0f;
                sim.getCurrentPose(curFx, curFy, curFh);
                validCount = fieldDet->maskOutsidePoints(scanPoints, rawCount, curFx, curFy, curFh);
            }
        }

        BoxDetector::process(scanPoints, rawCount, detectedBoxes, boxCount, 190.0f, 3, 3.2f, banLx, banLy, banCnt);
        staticMap.update(scanPoints, rawCount, detectedBoxes, boxCount);
        staticMap.getStaticBoxes(staticBoxes, staticCount, freeLocMode ? 2 : 3);
        staticMap.getStaticTargets(staticTargets, targetCount, staticRoute, routeCount, freeLocMode ? 2 : 3, config.fov_limited);

        // Lokalizace podle kotev (RobotLocalizer) + kumulativní statická mapa (GlobalFieldMap) přímo na ESP32
        const BoundingBox* locBoxes = (staticCount >= 2) ? staticBoxes : detectedBoxes;
        int locBoxCount = (staticCount >= 2) ? staticCount : boxCount;

        // Automatické zamknutí referenčních kotev ze startu po ustálení (min. 8 skenů a >= 2 boxy)
        if (!fieldLoc.isLocked() && !sim.isInField() && !freeLocMode && staticCount >= 2 && staticMap.getTotalScans() >= 8) {
            if (fieldLoc.lockMap(staticBoxes, staticCount)) {
                char msg[96];
                snprintf(msg, sizeof(msg), "KOTVY ZAMČENY ze startu: %d boxů (%d kotevních párů).",
                         fieldLoc.refCount(), fieldLoc.anchorPairs());
                sim.addLog(msg);
            }
        }
        if (fieldLoc.isLocked() && locBoxCount >= 2) {
            bool useGyro = !freeLocMode && sim.isInField() && stav.gyroOk && gyroZeroed;
            fieldLoc.estimatePose(locBoxes, locBoxCount, useGyro, stav.uhel);
        }

        // Průběžné krmení statické mapy GlobalFieldMap, kdykoli robot stojí v klidu (loop() neběží během jízdy motorů!).
        // Díky 360° FoV v poli i v režimu [L] se mapa plynule zpřesňuje!
        float rx = 0.0f, ry = 0.0f, rdeg = 0.0f;
        if (freeLocMode) {
            if (fieldLoc.isLocked() && fieldLoc.confidence() >= 0.35f && fieldLoc.lastK() >= 2 && fieldLoc.lastErrorMm() < 95.0f) {
                rx = fieldLoc.robotX();
                ry = fieldLoc.robotY();
                rdeg = fieldLoc.robotDeg();
                if (targetCount > 0) {
                    fieldMap.ingestTargets(staticTargets, targetCount, rx, ry, rdeg);
                }
            }
        } else if (!sim.isInField()) {
            rx = fieldLoc.isLocked() ? fieldLoc.robotX() : 0.0f;
            ry = fieldLoc.isLocked() ? fieldLoc.robotY() : 0.0f;
            rdeg = fieldLoc.isLocked() ? fieldLoc.robotDeg() : 0.0f;
            if (!fieldLoc.isLocked() || fieldLoc.confidence() > 0.3f) {
                fieldMap.ingestTargets(staticTargets, targetCount, rx, ry, rdeg);
            }
        } else if (sim.getScale() >= 0.95f && staticMap.getTotalScans() >= 4) {
            if (fieldLoc.isLocked() && fieldLoc.confidence() > 0.35f) {
                rx = fieldLoc.robotX();
                ry = fieldLoc.robotY();
                rdeg = fieldLoc.robotDeg();
            } else {
                sim.getPoseRelativeToStart(rx, ry, rdeg);
            }
            if (targetCount > 0) {
                fieldMap.ingestTargets(staticTargets, targetCount, rx, ry, rdeg);
            }
        }

        int confirmedCount = fieldMap.getConfirmed(confirmedMapTargets, MAX_DETECTED_BOXES, 5);
        for (int i = 0; i < confirmedCount; i++) {
            if (confirmedMapTargets[i].hits >= 8) {
                fieldLoc.tryAddConfirmedBoxAnchor(confirmedMapTargets[i].box);
            }
        }

        // Aktualizuj data pro sim_viz.py (obdélníková statická mapa + kotvy + surové body)
        sim.setLiveTargets(staticTargets, targetCount, lidar.getScanFps(), staticMap.getTotalScans());
        aktualizujStatickouMapuVSim(confirmedCount);
        sim.setRawPreview(scanPoints, rawCount, config.max_range_mm, config.fov_limited, config.angle_offset_deg);

        // ŽIVÉ PROPOJENÍ MAPY A KROKŮ: když robot stojí v poli (nebo v režimu volného pohybu [L]),
        // jakákoli nově potvrzená svíčka, zpřesněná stěna i poloha z kotev se okamžitě propíší do velké mapy!
        if (simMode && (freeLocMode || (sim.isInField() && sim.getScale() >= 0.95f)) && confirmedCount > 0) {
            int minK = (freeLocMode || (stav.gyroOk && gyroZeroed)) ? 2 : 3;
            float maxErr = freeLocMode ? 95.0f : 75.0f;
            float minConf = freeLocMode ? 0.35f : 0.55f;
            bool anchorOk = fieldLoc.isLocked() && fieldLoc.confidence() >= minConf &&
                            fieldLoc.lastK() >= minK && fieldLoc.lastErrorMm() < maxErr;
            sim.syncFromStaticMap(anchorOk, fieldLoc.robotX(), fieldLoc.robotY(), fieldLoc.robotDeg(),
                                  fieldLoc.lastK(), fieldLoc.lastErrorMm(), freeLocMode);
            zpracujVyrazenouSvicku();
        }

        // Pokud je aktivní lidar_viz.py, pošli kompletní JSON rámec V JEDNOM TCP PAKETU!
        if (!simMode) {
            txBuf.begin(pcRawVystup());
            comm.setPort(txBuf);
            LidarDiagnostics diag;
            diag.scan_fps     = lidar.getScanFps();
            diag.total_points = rawCount;
            diag.valid_points = validCount;
            diag.calc_time_us = micros() - tStart;
            diag.free_heap    = ESP.getFreeHeap();
            diag.crc_errors   = lidar.getCrcErrors();
            comm.sendFrame(scanPoints, rawCount, detectedBoxes, boxCount,
                           staticBoxes, staticCount, staticTargets, targetCount,
                           staticRoute, routeCount, diag, 2);
            txBuf.flushOut();
        }
    }

    // 3. Stav z RBCX (každých 40 ms) a 1-paketový výstup pro sim_viz.py
    aktualizujStavRbcx();
    sim.setRbcxStatus(rbcxPripojeno(), stav.gyroOk, stav.uhel, stav.ujetoMm);

    if (simMode) {
        odesliSimStavTed();
    }
}
