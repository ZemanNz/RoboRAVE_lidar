#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "detector.h"
#include "field_detector.h"
#include "unified_candle_tracker.h"
#include "field_localizer.h"
#include "comm_protocol.h"
#include "mission_sim.h"
#include "candle_approach.h"
#include "robot_uart_protocol.h"
#include "blbot_detector.h"
#include "blbot_controller.h"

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
#define LIDAR_TX_PIN 14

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

// UDP stream pro blbot_viz.py (větev mod_blby_robot)
static IPAddress              blbotUdpIp;
static uint16_t               blbotUdpPort   = 0;
static uint32_t               lastBlbotTxMs  = 0;
static BlbotWifiPacket        blbotTxPkt;
static blbot::BlbotDetector*  blbotDet       = nullptr;
static blbot::RuntimeState    blbotRt;
static blbot::DetectionResult blbotLastDet;
static bool                   blbotMode      = true; // výchozí režim na větvi mod_blby_robot
static uint32_t               blbotLastVelMs = 0;
static uint8_t                blbotSearchScans = 0;
static uint32_t               blbotStateEnteredMs = 0;
static int                    lastScanRawCount = 0;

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
    uint8_t _buf[2048];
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
static fd::FieldDetector*          fieldDet  = nullptr;
static uct::InsideCandleExtractor* candleExt = nullptr;
static uct::UnifiedAnchorTracker   anchorTrk;
static float                       inPtsX[uct::MAX_IN_PTS];
static float                       inPtsY[uct::MAX_IN_PTS];
static uct::UTarget                uTargets[uct::MAX_BOXES];
static uct::UBox                   uBoxes[uct::MAX_BOXES];

static void aktualizujStatickouMapuVSim(int confirmedCount) {
    float ax[MAX_DETECTED_BOXES] = {0}, ay[MAX_DETECTED_BOXES] = {0};
    int an = 0;
    float lx = 0.0f, ly = 0.0f, ld = 0.0f;
    if (fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
        const fd::FieldFit& sf = fieldDet->isLocked() ? fieldDet->lockedFit() : fieldDet->lastFit();
        an = anchorTrk.exportStartRelAnchors(sf, ax, ay, MAX_DETECTED_BOXES);
        if (anchorTrk.isLocked() && anchorTrk.confidence() >= 0.35f) {
            anchorTrk.exportStartRelPose(sf, lx, ly, ld);
        } else {
            sim.getPoseRelativeToStart(lx, ly, ld);
        }
        sim.setStaticMapTargets(confirmedMapTargets, confirmedCount, anchorTrk.totalUpdates(),
                                anchorTrk.isLocked(), anchorTrk.anchorPairs(), anchorTrk.confidence(),
                                lx, ly, ld, ax, ay, an);
    } else {
        sim.getPoseRelativeToStart(lx, ly, ld);
        sim.setStaticMapTargets(confirmedMapTargets, confirmedCount, 0, false, 0, 0.0f, lx, ly, ld, ax, ay, 0);
    }
}

// Propíše vyřazenou svíčku (po 5 zaseknutích) z MissionSim do UnifiedAnchorTrackeru
static void zpracujVyrazenouSvicku() {
    float bx = 0.0f, by = 0.0f;
    if (sim.popPendingBanStartRel(bx, by) && fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
        const fd::FieldFit& sf = fieldDet->isLocked() ? fieldDet->lockedFit() : fieldDet->lastFit();
        float fx = 0.0f, fy = 0.0f;
        fd::robotToField(sf, bx, by, fx, fy);
        anchorTrk.banNear(fx, fy, 380.0f);
        int cCnt = anchorTrk.exportStartRelTargets(sf, confirmedMapTargets, MAX_DETECTED_BOXES, 3);
        aktualizujStatickouMapuVSim(cCnt);
    }
}

static void resetujSjednocenouDetekci(bool resetField) {
    staticMap.reset();
    anchorTrk.reset();
    if (resetField && fieldDet) {
        fieldDet->reset();
        sim.resetDetectedField();
    }
}

static bool simMode = true;      // výchozí sim_viz.py (lidar_viz.py po připojení pošle "VIZ")
static bool autoFov = true;      // na startu 180°, po vyjetí do pole automaticky 360°
static bool autoLidarHz = true;  // hybridní režim: 3 Hz HD na startu -> 6 Hz za jízdy v poli
static bool gyroZeroed = false;  // true po vynulování gyra RBCX na startovní úhel 0.0°
static bool freeLocMode = false; // klávesa L: volný pohyb robotem rukou + živá lokalizace podle kotev

// ---- Autonomní mise bez simulátoru (tlačítko RIGHT na RBCX nebo BOOT na ESP32) ----
#define BOOT_BTN_PIN 0
enum AutoMissionState : uint8_t {
    AUTO_IDLE = 0,
    AUTO_WAIT_START,
    AUTO_RUNNING
};
static AutoMissionState autoState        = AUTO_IDLE;
static uint32_t         autoStartMs      = 0;
static uint32_t         autoLastStepMs   = 0;
static uint32_t         autoBtnDownMs    = 0;
static uint32_t         autoBtnIdleMs    = 0;
static bool             autoBtnArmed     = false; // musí být nejprve puštěno po startu ESP32 (žádný ghost-run!)
static bool             autoBtnTriggered = false;
static uint32_t         lastBtnEdgeMs    = 0;
static bool             bootStopSent     = false;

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
    return posledniStavMs > 0 && (millis() - posledniStavMs < 1500);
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
    if (strcmp(buf, "SIM STOP") == 0 || strcmp(buf, "BL STOP") == 0) {
        posliDoRbcx(CMD_STOP);
        if (strcmp(buf, "BL STOP") == 0) {
            blbotRt.stop();
        } else {
            sim.addLog("Nouzový STOP odeslán do RBCX (UDP)!");
            odesliUdpStav(true);
        }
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

// Sjednocený 1:1 krok detekce (FieldDetector -> ořez -> InsideCandleExtractor -> UnifiedAnchorTracker)
// Používá se jak v loop(), tak při přeskenování po zastavení motorů.
static int zpracujSjednocenySken(int rawCount, bool syncToSim) {
    if (!fieldDet || !candleExt || rawCount <= 0) return 0;

    // 1. Surový 360° náhled okolí pro 3. mapu POLE 360° v sim_viz.py
    sim.setFieldRawPreview(scanPoints, rawCount, config.min_range_mm, config.min_intensity);

    // 2. Detekce pole na startu (dokud se nezamkne po 10 skenech)
    if (!sim.isInField() && !freeLocMode && !fieldDet->isLocked()) {
        const fd::FieldFit& ff = fieldDet->pushAndAnalyze(scanPoints, rawCount, true);
        if (ff.valid) {
            float startH = fmodf(-ff.field_theta_deg + 360.0f, 360.0f);
            sim.setDetectedField(ff.field_w_mm, ff.field_h_mm,
                                 ff.robot_x_mm, ff.robot_y_mm, startH,
                                 (uint8_t)ff.env_type, ff.confidence, fieldDet->isLocked());
            if (!anchorTrk.isLocked()) {
                anchorTrk.setInitialPose(ff.robot_x_mm, ff.robot_y_mm, startH);
            }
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

    const fd::FieldFit& startFit = fieldDet->isLocked() ? fieldDet->lockedFit() : fieldDet->lastFit();
    if (!startFit.valid) return 0;

    // 3. Aktuální poloha robota pro ořez okolí
    fd::FieldFit curFit = startFit;
    bool moving = sim.isInField() || freeLocMode;
    if (moving) {
        if (anchorTrk.isLocked() && anchorTrk.confidence() >= 0.40f) {
            curFit.robot_x_mm    = anchorTrk.poseFieldX();
            curFit.robot_y_mm    = anchorTrk.poseFieldY();
            curFit.field_theta_deg = fd::angleDiffSigned(-anchorTrk.poseFieldHdg(), 0.0f);
        } else {
            float fx = 0.0f, fy = 0.0f, fh = 0.0f;
            sim.getCurrentPose(fx, fy, fh);
            curFit.robot_x_mm    = fx;
            curFit.robot_y_mm    = fy;
            curFit.field_theta_deg = fd::angleDiffSigned(-fh, 0.0f);
        }
    }

    // 4. Sběr čistých bodů uvnitř pole (140 mm rezerva od okrajů pole)
    auto collectInside = [&](const fd::FieldFit& fUse, int& outN) {
        outN = 0;
        for (int i = 0; i < rawCount; ++i) {
            scanPoints[i].valid = false;
            if (scanPoints[i].dist_mm < config.min_range_mm || scanPoints[i].dist_mm > config.max_range_mm) continue;
            if (scanPoints[i].intensity < config.min_intensity) continue;
            float fx, fy;
            fd::robotToField(fUse, scanPoints[i].x, scanPoints[i].y, fx, fy);
            if (fx >= fieldDet->wallMarginMm && fx <= fUse.field_w_mm - fieldDet->wallMarginMm &&
                fy >= fieldDet->wallMarginMm && fy <= fUse.field_h_mm - fieldDet->wallMarginMm) {
                scanPoints[i].valid = true;
                if (outN < uct::MAX_IN_PTS) {
                    inPtsX[outN] = scanPoints[i].x;
                    inPtsY[outN] = scanPoints[i].y;
                    outN++;
                }
            }
        }
    };

    int inN = 0;
    collectInside(curFit, inN);

    // 5. Extrakce TOP 4 boxů, stěn, L-rohů a svíček uvnitř pole
    int uBoxN = 0;
    int tCnt = candleExt->extract(inPtsX, inPtsY, inN, curFit, uTargets, uct::MAX_BOXES, uBoxes, &uBoxN);

    // Automatické zamčení kotev na startu po ustálení pole + >= 2 boxů
    if (!anchorTrk.isLocked() && !moving && fieldDet->isLocked() &&
        anchorTrk.itemCount() >= 2 && anchorTrk.totalUpdates() >= 6) {
        if (anchorTrk.lock()) {
            char amsg[96];
            snprintf(amsg, sizeof(amsg), "KOTVY ZAMČENY ze startu: %d boxů (%d kotevních párů).",
                     anchorTrk.anchorCount(), anchorTrk.anchorPairs());
            sim.addLog(amsg);
        }
    }

    // 6. 2D lokalizace podle zamčených kotev + aktualizace dlouhodobé mapy
    if (anchorTrk.isLocked()) {
        if (uBoxN >= 2) {
            float obsX[uct::MAX_BOXES], obsY[uct::MAX_BOXES];
            for (int b = 0; b < uBoxN; ++b) { obsX[b] = uBoxes[b].cx; obsY[b] = uBoxes[b].cy; }
            bool useGyro = !freeLocMode && sim.isInField() && stav.gyroOk && gyroZeroed;
            float startH = fmodf(-startFit.field_theta_deg + 360.0f, 360.0f);
            float gyroFieldHdg = fmodf(startH + stav.uhel + 720.0f, 360.0f);
            if (anchorTrk.estimatePose(obsX, obsY, uBoxN, startFit.field_w_mm, startFit.field_h_mm,
                                       useGyro, gyroFieldHdg)) {
                curFit.robot_x_mm    = anchorTrk.poseFieldX();
                curFit.robot_y_mm    = anchorTrk.poseFieldY();
                curFit.field_theta_deg = fd::angleDiffSigned(-anchorTrk.poseFieldHdg(), 0.0f);
                collectInside(curFit, inN);
                tCnt = candleExt->extract(inPtsX, inPtsY, inN, curFit, uTargets, uct::MAX_BOXES, uBoxes, &uBoxN);
                if (anchorTrk.lastK() >= 3 || (anchorTrk.lastErrMm() < 45.0f && anchorTrk.anchorCount() == 2) || useGyro) {
                    anchorTrk.update(uTargets, tCnt, curFit);
                }
            }
        }
    } else if (tCnt > 0) {
        anchorTrk.update(uTargets, tCnt, curFit);
    }

    // 7. Export potvrzených cílů, kotev a polohy do MissionSim + sim_viz.py
    int confirmedCount = anchorTrk.exportStartRelTargets(startFit, confirmedMapTargets, MAX_DETECTED_BOXES, 3);
    sim.setLiveTargets(confirmedMapTargets, confirmedCount, lidar.getScanFps(), anchorTrk.totalUpdates());
    aktualizujStatickouMapuVSim(confirmedCount);
    sim.setRawPreview(scanPoints, rawCount, config.max_range_mm, config.fov_limited, config.angle_offset_deg);

    if (syncToSim && (freeLocMode || (sim.isInField() && sim.getScale() >= 0.95f)) && confirmedCount > 0) {
        int minK = (freeLocMode || (stav.gyroOk && gyroZeroed)) ? 2 : 3;
        float maxErr = freeLocMode ? 95.0f : 75.0f;
        float minConf = freeLocMode ? 0.35f : 0.50f;
        bool anchorOk = anchorTrk.isLocked() && anchorTrk.confidence() >= minConf &&
                        anchorTrk.lastK() >= minK && anchorTrk.lastErrMm() < maxErr;
        float lx = 0.0f, ly = 0.0f, ld = 0.0f;
        anchorTrk.exportStartRelPose(startFit, lx, ly, ld);
        sim.syncFromStaticMap(anchorOk, lx, ly, ld, anchorTrk.lastK(), anchorTrk.lastErrMm(), freeLocMode);
        zpracujVyrazenouSvicku();
    }
    return confirmedCount;
}

// Po zastavení motorů nasbírá dostatek čistých 360° klidových skenů přes sjednocenou detekci,
// takže se nová svíčka i 2. stěna (L-roh) okamžitě propíší do plánu před dalším krokem.
static void obnovMapuPoZastaveni(int targetScans = 9, uint32_t timeoutMs = 2000) {
    if (sim.getScale() < 0.95f) return;
    if (lidar.getTargetHz() <= 3 && targetScans > 5) targetScans = 5;
    if (lidar.isSpeedSwitching() && timeoutMs < 2600) timeoutMs = 2600;

    // Krátké ustálení po zabrzdění + zahození prvního rozjetého skenu,
    // aby se L-roh rozpoznal čistě už na 1. zastávce bez 3× popojíždění!
    if (!cekejNaPauzu(120)) return;
    if (lidar.hasNewScan()) lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
    uint32_t tDrop = millis();
    while (millis() - tDrop < 320) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (lidar.hasNewScan()) {
            lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            break;
        }
        delay(2);
    }

    int fresh = 0;
    uint32_t t0 = millis();

    while (fresh < targetScans && millis() - t0 < timeoutMs) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (lidar.hasNewScan()) {
            int lastRaw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            zpracujSjednocenySken(lastRaw, false);
            fresh++;
        }
        delay(2);
    }

    if (fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
        const fd::FieldFit& sf = fieldDet->isLocked() ? fieldDet->lockedFit() : fieldDet->lastFit();
        int cCnt = anchorTrk.exportStartRelTargets(sf, confirmedMapTargets, MAX_DETECTED_BOXES, 3);
        aktualizujStatickouMapuVSim(cCnt);
        int minK = (stav.gyroOk && gyroZeroed) ? 2 : 3;
        bool anchorOk = anchorTrk.isLocked() && anchorTrk.confidence() >= 0.50f &&
                        anchorTrk.lastK() >= minK && anchorTrk.lastErrMm() < 75.0f;
        float lx = 0.0f, ly = 0.0f, ld = 0.0f;
        anchorTrk.exportStartRelPose(sf, lx, ly, ld);
        sim.syncFromStaticMap(anchorOk, lx, ly, ld, anchorTrk.lastK(), anchorTrk.lastErrMm(), false);
        zpracujVyrazenouSvicku();
    }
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
        aktualizujStavRbcx();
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
    SvickaMereni akt = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1500, aktualizujStavRbcx);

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

        SvickaMereni mk = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1500, aktualizujStavRbcx);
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

    // 2. Dojezd přesně na 280 mm od středu svíčky (ignoruj drobné < 3 cm posuny sem a tam!)
    float jizdaMm = akt.distStredMm - Sim::EXTINGUISH_DIST_MM;
    if (fabsf(jizdaMm) >= 30.0f) {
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
    SvickaMereni mPo = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1500, aktualizujStavRbcx);
    if (mPo.nalezena && fabsf(mPo.uhelDeg) > 3.0f && fabsf(mPo.uhelDeg) <= 40.0f) {
        uint16_t fid = posliDoRbcx(CMD_OTOC_O, mPo.uhelDeg, 0.0f, Sim::TURN_SPEED_PCT);
        if (!cekejNaHotovo(fid)) return;
        sim.applyRealMotion(CMD_OTOC_O, 0.0f, stav.uhel, stav.gyroOk);
        if (!cekejNaPauzu(50)) return;
        SvickaMereni mFin = zmerSvickuStabilne(lidar, scanPoints, config, 2, true, 1000, aktualizujStavRbcx);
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

static void odesliRawUdpSken(const LidarPoint* pts, int rawCount, float fps, float angleOffDeg);

static void odesliBlbotUdp(bool force = false) {
    if (blbotUdpPort == 0 || !blbotDet) return;
    uint32_t now = millis();
    if (!force && (now - lastBlbotTxMs < 40)) return;
    lastBlbotTxMs = now;
    blbot::fillWifiPacket(blbotTxPkt, blbotRt, blbotLastDet, blbotDet->cfg,
                          scanPoints, lastScanRawCount,
                          lidar.getScanFps(), rbcxPripojeno(), stav.gyroOk, stav.uhel);
    wifiUdp.beginPacket(blbotUdpIp, blbotUdpPort);
    wifiUdp.write((const uint8_t*)&blbotTxPkt, sizeof(blbotTxPkt));
    wifiUdp.endPacket();
}

static void startBlbotMission() {
    blbotMode = true;
    simMode = false;
    autoState = AUTO_IDLE;
    config.fov_limited = false;
    config.max_range_mm = blbotDet ? blbotDet->cfg.maxRangeMm : 2200.0f;
    posliDoRbcx(CMD_STOP);
    if (rbcxPripojeno()) {
        posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
        gyroZeroed = true;
    }
    blbotRt.resetForStart();
    blbotSearchScans = 0;
    blbotStateEnteredMs = millis();
    blbotLastVelMs = 0;
    odesliBlbotUdp(true);
}

static void stopBlbotMission(const char* reason = "STOP.") {
    posliDoRbcx(CMD_STOP);
    blbotRt.stop();
    blbotRt.setLog(reason);
    odesliBlbotUdp(true);
}

static bool blbotZkontrolujPrekazkyBehemPohybu(uint16_t id, uint32_t timeoutMs,
                                               int smerHlidani, float stopDistMm,
                                               bool* outKolize = nullptr,
                                               bool* outBlizkaSvicka = nullptr) {
    if (outKolize) *outKolize = false;
    if (outBlizkaSvicka) *outBlizkaSvicka = false;
    if (smerHlidani != 0 && lidar.hasNewScan()) {
        lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
    }
    uint32_t t0 = millis();
    uint32_t lastUi = millis();
    while (millis() - t0 < timeoutMs) {
        lidar.update(config);
        aktualizujStavRbcx();
        obsluzWifiKlienta();
        if (zkontrolujStop(Serial)) { blbotRt.stop(); return false; }
        if (wifiClient && wifiClient.connected() && zkontrolujStop(wifiClient)) { blbotRt.stop(); return false; }
        if (zkontrolujUdpStop()) return false;

        // Čerstvé skeny posílej živě i BĚHEM OTÁČENÍ (smerHlidani == 0), ať vizualizér nezamrzá!
        if (lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            lastScanRawCount = raw;
            if (blbotDet) {
                blbotRt.scans++;
                blbotLastDet = blbotDet->process(scanPoints, raw);
            }
            odesliRawUdpSken(scanPoints, raw, lidar.getScanFps(), config.angle_offset_deg);
            odesliBlbotUdp(true);

            // Když jedeme dopředu ke stěně a cestou máme těsně před sebou pěknou volnou svíčku -> rovnou sfouknout!
            if (outBlizkaSvicka && smerHlidani > 0) {
                SvickaMereni sm = najdiSvickuVKuzelu(scanPoints, raw, 150.0f, 700.0f, 76.0f);
                if (sm.nalezena && !sm.blokovanoStenou && sm.pocetBodu >= 3 && sm.sirkaMm >= 14.0f && sm.sirkaMm <= 82.0f) {
                    posliDoRbcx(CMD_STOP);
                    *outBlizkaSvicka = true;
                    delay(60);
                    aktualizujStavRbcx();
                    return false;
                }
            }

            if (smerHlidani != 0) {
                bool hit = (smerHlidani > 0)
                    ? jePrekazkaPredRobotem(scanPoints, raw, stopDistMm, 145.0f)
                    : jePrekazkaZaRobotem(scanPoints, raw, stopDistMm, 145.0f);
                if (hit) {
                    posliDoRbcx(CMD_STOP);
                    if (outKolize) *outKolize = true;
                    delay(80);
                    aktualizujStavRbcx();
                    return false;
                }
            }
        }

        if (millis() - lastUi >= 45) {
            lastUi = millis();
            odesliBlbotUdp(true);
        }
        if (stav.posledniId == id && stav.hotovo) return true;
        delay(2);
    }
    posliDoRbcx(CMD_STOP);
    return false;
}

static bool blbotTurnAndWait(float angleDeg, float speedPct = blbot::TURN_SPEED_PCT) {
    if (fabsf(angleDeg) < 2.5f) return true;
    uint16_t id = posliDoRbcx(CMD_OTOC_O, angleDeg, 0.0f, speedPct);
    return blbotZkontrolujPrekazkyBehemPohybu(id, 8000, 0, 0.0f);
}

static bool blbotDriveAndWait(float mm, float speedPct, int dirCheck, float stopDistMm,
                              bool* outKolize = nullptr, bool* outBlizkaSvicka = nullptr) {
    if (fabsf(mm) < 15.0f) return true;
    uint16_t id = posliDoRbcx(CMD_JED_MM, 0.0f, mm, speedPct);
    return blbotZkontrolujPrekazkyBehemPohybu(id, 12000, dirCheck, stopDistMm, outKolize, outBlizkaSvicka);
}

// Vybere směr objíždění stěny podle volnějšího místa vlevo/vpravo (výchozí střídání)
static int8_t blbotVyberSmerObjizdeni(const LidarPoint* pts, int rawCount) {
    float minL = 9999.0f, minR = 9999.0f;
    for (int i = 0; i < rawCount; ++i) {
        if (pts[i].dist_mm < 130.0f || pts[i].intensity < 15) continue;
        float rel = blbot::wrap180(pts[i].angle_deg);
        if (rel >= -115.0f && rel <= -65.0f && pts[i].dist_mm < minL) minL = pts[i].dist_mm;
        if (rel >=   65.0f && rel <=  115.0f && pts[i].dist_mm < minR) minR = pts[i].dist_mm;
    }
    // Pokud máme znatelně víc místa vpravo, otočíme se doprava (+90°, stěna zůstane vlevo -> orbitSide = -1)
    if (minR > minL + 180.0f) return -1;
    if (minL > minR + 180.0f) return +1;
    return (blbotRt.escapeCount % 2 == 0) ? -1 : +1;
}

static void blbotStepOnLoop(bool hasNewScan, int rawCount) {
    if (!blbotDet) return;
    if (hasNewScan) {
        blbotRt.scans++;
        blbotLastDet = blbotDet->process(scanPoints, rawCount,
                                         blbotRt.justEscaped && blbotRt.searchSpinCount == 0);
    }

    if (!blbotRt.running) return;
    if (!rbcxPripojeno()) {
        stopBlbotMission("RBCX neni pripojeno!");
        return;
    }

    uint32_t now = millis();
    switch (blbotRt.state) {
    case blbot::BL_SEARCH: {
        if (!hasNewScan) break;
        // Počkej aspoň na 2 čerstvé klidové skeny
        if (blbotSearchScans < 1) {
            blbotSearchScans++;
            break;
        }
        blbotSearchScans = 0;
        if (blbotLastDet.bestType != blbot::TGT_NONE) {
            blbotRt.targetType      = blbotLastDet.bestType;
            blbotRt.targetX         = blbotLastDet.targetX;
            blbotRt.targetY         = blbotLastDet.targetY;
            blbotRt.targetDistMm    = blbotLastDet.targetDistMm;
            blbotRt.targetAngDeg    = blbotLastDet.targetAngDeg;
            blbotRt.searchSpinCount = 0;
            blbotRt.justEscaped     = false;
            blbotRt.targetOpenCorner = false;
            blbotRt.targetBestOrbit  = 0;
            if (blbotRt.targetType == blbot::TGT_CORNER && blbotLastDet.bestCorner.valid) {
                const blbot::WallCorner& lc = blbotLastDet.bestCorner;
                blbotRt.targetOpenCorner = lc.onOpenSide;
                blbotRt.targetCandleX    = lc.candleX;
                blbotRt.targetCandleY    = lc.candleY;
                // Křížový součin řekne kratší stranu obejití kolem vrcholu L/U rohu!
                float vl = hypotf(lc.vx, lc.vy);
                if (vl > 1.0f) {
                    float det2 = (lc.vx / vl) * lc.dirY - (lc.vy / vl) * lc.dirX;
                    blbotRt.targetBestOrbit = (det2 >= 0.0f) ? -1 : +1;
                }
            }
            char msg[96];
            const char* lbl = (blbotRt.targetType == blbot::TGT_SOLO_CANDLE) ? "VOLNA SVICKA"
                            : (blbotRt.targetType == blbot::TGT_CORNER)
                                ? (blbotLastDet.bestCorner.isU ? "U-BOX" : (blbotRt.targetOpenCorner ? "L-ROH (45° OTEVR.)" : "L-ROH (ZADU)"))
                                : "STENA";
            snprintf(msg, sizeof(msg), "CIL [%s]: %.0f mm, uhel %+.0f° -> otacim se!",
                     lbl, blbotRt.targetDistMm, blbotRt.targetAngDeg);
            blbotRt.setLog(msg);
            blbotRt.state = blbot::BL_TURN_TARGET;
            blbotStateEnteredMs = now;
            odesliBlbotUdp(true);
        } else {
            blbotRt.searchSpinCount++;
            if (blbotRt.searchSpinCount <= 5) {
                blbotRt.setLog("Nevidim stenu -> otacim se o +70° a hledam dal.");
                odesliBlbotUdp(true);
                if (!blbotTurnAndWait(70.0f, blbot::TURN_SPEED_PCT)) return;
            } else {
                blbotRt.searchSpinCount = 0;
                blbotRt.setLog("360° prazdne -> popojizdim 45 cm vpred.");
                odesliBlbotUdp(true);
                bool hit = false;
                blbotDriveAndWait(450.0f, blbot::DRIVE_SPEED_PCT, +1, 280.0f, &hit);
                if (hit && blbotRt.running) blbotTurnAndWait(120.0f, blbot::TURN_SPEED_PCT);
            }
        }
        break;
    }

    case blbot::BL_TURN_TARGET: {
        if (!blbotTurnAndWait(blbotRt.targetAngDeg, blbot::TURN_SPEED_PCT)) return;
        blbotRt.state = blbot::BL_DRIVE_TARGET;
        blbotStateEnteredMs = millis();
        break;
    }

    case blbot::BL_DRIVE_TARGET: {
        // Spojený L-roh / U-box z OTEVŘENÉ strany: jeď rovnou na nájezdový bod 45°/0° a otoč se na svíčku!
        float stopDist = (blbotRt.targetType == blbot::TGT_SOLO_CANDLE) ? blbot::SOLO_STOP_MM
                       : (blbotRt.targetType == blbot::TGT_CORNER && blbotRt.targetOpenCorner) ? 0.0f
                       : blbot::WALL_STOP_MM;
        float travelMm = blbotRt.targetDistMm - stopDist;
        char msg[96];
        snprintf(msg, sizeof(msg), "Jedu k %s %.0f mm...",
                 blbotRt.targetType == blbot::TGT_SOLO_CANDLE ? "svicce"
                 : (blbotRt.targetType == blbot::TGT_CORNER ? "L/U rohu" : "stene"), travelMm);
        blbotRt.setLog(msg);
        odesliBlbotUdp(true);

        bool hit = false;
        bool blizkaSvicka = false;
        if (travelMm > 60.0f) {
            float guard = (blbotRt.targetType == blbot::TGT_SOLO_CANDLE) ? 220.0f : 260.0f;
            blbotDriveAndWait(travelMm, blbot::DRIVE_SPEED_PCT, +1, guard, &hit, &blizkaSvicka);
            if (!blbotRt.running) return;
        }
        if (blizkaSvicka) {
            blbotRt.setLog("Blizky kulaty shluk primo prede mnou -> rovnou ho sfouknu!");
            blbotRt.state = blbot::BL_EXTINGUISH;
        } else if (blbotRt.targetType == blbot::TGT_SOLO_CANDLE) {
            blbotRt.state = blbot::BL_EXTINGUISH;
        } else if (blbotRt.targetType == blbot::TGT_CORNER && blbotRt.targetOpenCorner) {
            // Na konci nájezdu na 45° bod se natoč přímo dovnitř rohu na odhadovaný střed svíčky!
            float relCx = blbotLastDet.bestCorner.valid ? blbotLastDet.bestCorner.candleX : blbotRt.targetCandleX;
            float relCy = blbotLastDet.bestCorner.valid ? blbotLastDet.bestCorner.candleY : blbotRt.targetCandleY;
            float aimDeg = atan2f(relCx, relCy) * 180.0f / (float)M_PI;
            blbotRt.setLog("Jsem v 45° bode L/U rohu -> otacim se primo do svicky!");
            odesliBlbotUdp(true);
            if (!blbotTurnAndWait(aimDeg, blbot::TURN_SPEED_PCT)) return;
            blbotRt.state = blbot::BL_EXTINGUISH;
        } else {
            blbotRt.state = blbot::BL_INSPECT;
        }
        blbotStateEnteredMs = millis();
        break;
    }

    case blbot::BL_INSPECT: {
        blbotRt.setLog("Kontroluji stenu zblizka (je svicka volne prede mnou?)...");
        odesliBlbotUdp(true);
        SvickaMereni m = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1300, aktualizujStavRbcx);
        if (!blbotRt.running) return;

        if (m.nalezena && !m.blokovanoStenou) {
            blbotRt.lastCandleAng  = m.uhelDeg;
            blbotRt.lastCandleDist = m.distStredMm;
            blbotRt.setLog("Svicka je prima pred stenou -> jedu ji rovnou zhasnout!");
            blbotRt.state = blbot::BL_EXTINGUISH;
        } else {
            // Pokud jsme u spojeného L/U rohu zezadu, vyber rovnou kratší stranu k otevřené puse!
            blbotRt.orbitSide = (blbotRt.targetBestOrbit != 0)
                                    ? blbotRt.targetBestOrbit
                                    : blbotVyberSmerObjizdeni(scanPoints, lastScanRawCount);
            blbotRt.orbitFlipped = false;
            char msg[96];
            snprintf(msg, sizeof(msg), "Svicka kryta stenou -> otacim 90° a objizdim %s!",
                     blbotRt.orbitSide < 0 ? "CCW (stred vlevo)" : "CW (stred vpravo)");
            blbotRt.setLog(msg);
            blbotRt.state = blbot::BL_ORBIT_ALIGN;
        }
        blbotStateEnteredMs = millis();
        odesliBlbotUdp(true);
        break;
    }

    case blbot::BL_ORBIT_ALIGN: {
        // orbitSide = -1 (střed vlevo) -> otoč +90° vpravo; orbitSide = +1 (střed vpravo) -> otoč -90° vlevo
        float turnDeg = (blbotRt.orbitSide < 0) ? 90.0f : -90.0f;
        if (!blbotTurnAndWait(turnDeg, blbot::TURN_SPEED_PCT)) return;
        blbotRt.orbitPrevGyro  = stav.uhel;
        blbotRt.orbitAccumDeg  = 0.0f;
        blbotRt.orbitStartMs   = millis();
        blbotRt.orbitHitStreak = 0;
        blbotRt.orbitCandleSeen = false;
        blbotRt.orbitCandleSeenDeg = 0.0f;
        blbotRt.sideCandleFound = false;
        blbotRt.sideWallBlocked = false;
        blbot::computeOrbitWheelSpeeds(blbotRt.orbitSide, 9999.0f,
                                       blbotRt.velLeftPct, blbotRt.velRightPct);
        blbotRt.state = blbot::BL_ORBIT_CIRCLE;
        blbotLastVelMs = 0;
        blbotRt.setLog("Objizdim stenu do kruhu (hledam svicku na boku)...");
        odesliBlbotUdp(true);
        break;
    }

    case blbot::BL_ORBIT_CIRCLE: {
        // Sledování úhlu otočení kolem stěny přes gyroskop
        float dAng = blbot::gyroAngleDiffSigned(blbotRt.orbitPrevGyro, stav.uhel);
        blbotRt.orbitAccumDeg += dAng;
        blbotRt.orbitPrevGyro  = stav.uhel;

        if (fabsf(blbotRt.orbitAccumDeg) >= blbot::ORBIT_MAX_DEG ||
            (now - blbotRt.orbitStartMs) >= blbot::ORBIT_TIMEOUT_MS) {
            posliDoRbcx(CMD_STOP);
            blbotRt.velLeftPct = blbotRt.velRightPct = 0.0f;
            blbotRt.setLog("Objel jsem cely kruh bez svicky -> jedu pryc.");
            blbotRt.state = blbot::BL_ESCAPE;
            odesliBlbotUdp(true);
            break;
        }

        if (hasNewScan) {
            // 1. Antikolize dopředu během oblouku: napřed zkus obrátit směr kružnice (super pro U-box / kraj!)
            if (jePrekazkaPredRobotem(scanPoints, rawCount, 240.0f, 145.0f)) {
                posliDoRbcx(CMD_STOP);
                blbotRt.velLeftPct = blbotRt.velRightPct = 0.0f;
                if (!blbotRt.orbitFlipped) {
                    blbotRt.orbitFlipped = true;
                    blbotRt.orbitSide = (int8_t)(-blbotRt.orbitSide);
                    blbotRt.setLog("Prekazka na kruznici -> otacim se o 180° a objizdim z druhe strany!");
                    odesliBlbotUdp(true);
                    if (!blbotTurnAndWait(180.0f, blbot::TURN_SPEED_PCT)) return;
                    blbotRt.orbitPrevGyro  = stav.uhel;
                    blbotRt.orbitAccumDeg  = 0.0f;
                    blbotRt.orbitStartMs   = millis();
                    blbotRt.orbitHitStreak = 0;
                    blbot::computeOrbitWheelSpeeds(blbotRt.orbitSide, 9999.0f,
                                                   blbotRt.velLeftPct, blbotRt.velRightPct);
                    blbotLastVelMs = 0;
                    break;
                }
                blbotRt.setLog("Prekazka na obou stranach kruznice -> couvam a menim smer!");
                blbotRt.state = blbot::BL_ESCAPE;
                odesliBlbotUdp(true);
                break;
            }

            // 2. Kontrola boku: odstup od stěny + hledání nezakryté svíčky!
            blbot::SideCheckResult sc = blbotDet->checkSideForOrbit(scanPoints, rawCount, blbotRt.orbitSide, 900.0f);
            blbotRt.sideDistMm       = sc.sideDistMm;
            blbotRt.sideCandleFound  = sc.candleFound;
            blbotRt.sideWallBlocked  = sc.wallBlocked;
            blbotRt.sideCandleAngDeg = sc.candleAngDeg;
            blbotRt.sideCandleDistMm = sc.candleDistMm;

            blbot::computeOrbitWheelSpeeds(blbotRt.orbitSide, sc.sideDistMm,
                                           blbotRt.velLeftPct, blbotRt.velRightPct);

            if (sc.candleFound) {
                blbotRt.orbitHitStreak++;
                blbotRt.lastCandleAng  = sc.candleAngDeg;
                blbotRt.lastCandleDist = sc.candleDistMm;
                if (blbotRt.orbitHitStreak >= 2 && !blbotRt.orbitCandleSeen) {
                    blbotRt.orbitCandleSeen = true;
                    blbotRt.orbitCandleSeenDeg = blbotRt.orbitAccumDeg;
                    blbotRt.setLog("Svicka na boku zahlidnuta -> prejíždím roh (+32°) pro lepsi uhel!");
                    odesliBlbotUdp(true);
                }
                // Nezastavuj hned na hraně stěny — přetoč ještě ~32° do volného úhlu!
                if (blbotRt.orbitCandleSeen) {
                    float passedDeg = fabsf(blbotRt.orbitAccumDeg - blbotRt.orbitCandleSeenDeg);
                    if (passedDeg >= blbot::ORBIT_PAST_CORNER_DEG) {
                        posliDoRbcx(CMD_STOP);
                        blbotRt.velLeftPct = blbotRt.velRightPct = 0.0f;
                        char msg[96];
                        snprintf(msg, sizeof(msg), "DOBRY UHEL (+%.0f° od rohu, mezera %.0f°) -> otacim na svicku!",
                                 passedDeg, sc.wallEdgeClearDeg);
                        blbotRt.setLog(msg);
                        blbotRt.state = blbot::BL_TURN_CANDLE;
                        odesliBlbotUdp(true);
                        break;
                    }
                }
            } else {
                // Pokud už byla svíčka potvrzená a najednou ji začíná krýt druhá stěna (U-box), hned zastav!
                if (blbotRt.orbitCandleSeen) {
                    posliDoRbcx(CMD_STOP);
                    blbotRt.velLeftPct = blbotRt.velRightPct = 0.0f;
                    blbotRt.setLog("U-box / konec pruzoru -> zastavuji v nejlepsim miste a otacim se!");
                    blbotRt.state = blbot::BL_TURN_CANDLE;
                    odesliBlbotUdp(true);
                    break;
                }
                blbotRt.orbitHitStreak = 0;
            }
        }

        // Posílej průběžné rychlosti pro hladkou kružnici (watchdog 300 ms na RBCX)
        if (now - blbotLastVelMs >= 80) {
            blbotLastVelMs = now;
            posliDoRbcx(CMD_RYCHLOSTI, blbotRt.velLeftPct, blbotRt.velRightPct, 300.0f);
        }
        break;
    }

    case blbot::BL_TURN_CANDLE: {
        delay(80);
        if (!blbotTurnAndWait(blbotRt.lastCandleAng, blbot::TURN_SPEED_PCT)) return;
        blbotRt.state = blbot::BL_EXTINGUISH;
        blbotStateEnteredMs = millis();
        break;
    }

    case blbot::BL_EXTINGUISH: {
        SvickaMereni m = zmerSvickuStabilne(lidar, scanPoints, config, 3, true, 1400, aktualizujStavRbcx);
        if (!blbotRt.running) return;

        if (m.blokovanoStenou) {
            blbotRt.setLog("Na posledni chvili blokovano stenou -> pokracuji v kruhu!");
            blbotRt.state = blbot::BL_ORBIT_ALIGN;
            odesliBlbotUdp(true);
            break;
        }
        if (!m.nalezena) {
            // Malý úhlový doscan doleva/doprava pro jistotu
            blbotTurnAndWait(-18.0f, 55.0f);
            m = zmerSvickuStabilne(lidar, scanPoints, config, 2, true, 1000, aktualizujStavRbcx);
            if (!m.nalezena && blbotRt.running) {
                blbotTurnAndWait(36.0f, 55.0f);
                m = zmerSvickuStabilne(lidar, scanPoints, config, 2, true, 1000, aktualizujStavRbcx);
            }
            if (!blbotRt.running) return;
            if (!m.nalezena || m.blokovanoStenou) {
                blbotRt.setLog("Svicku jsem ztratil -> odjizdim k dalsi stene.");
                blbotRt.state = blbot::BL_ESCAPE;
                odesliBlbotUdp(true);
                break;
            }
        }

        // Až 2 přesné korekce úhlu na svíčku
        for (int p = 0; p < 2 && fabsf(m.uhelDeg) > 2.5f && fabsf(m.uhelDeg) <= 45.0f; ++p) {
            if (!blbotTurnAndWait(m.uhelDeg, 55.0f)) return;
            SvickaMereni m2 = zmerSvickuStabilne(lidar, scanPoints, config, 2, true, 1100, aktualizujStavRbcx);
            if (m2.blokovanoStenou) {
                blbotRt.state = blbot::BL_ORBIT_ALIGN;
                return;
            }
            if (m2.nalezena) m = m2;
        }

        float driveMm = m.distStredMm - blbot::EXTINGUISH_DIST_MM;
        if (fabsf(driveMm) >= 30.0f) {
            bool hit = false;
            blbotDriveAndWait(driveMm, blbot::APPROACH_SPEED_PCT,
                              driveMm > 0.0f ? +1 : -1, 185.0f, &hit);
            if (!blbotRt.running) return;
        }

        // Finální jemné srovnání úhlu a hašení
        SvickaMereni mFin = zmerSvickuStabilne(lidar, scanPoints, config, 2, true, 1000, aktualizujStavRbcx);
        if (mFin.nalezena && fabsf(mFin.uhelDeg) > 3.0f && fabsf(mFin.uhelDeg) <= 35.0f) {
            blbotTurnAndWait(mFin.uhelDeg, 50.0f);
        }

        uint16_t hid = posliDoRbcx(CMD_HASIT);
        blbotZkontrolujPrekazkyBehemPohybu(hid, 3500, 0, 0.0f);
        if (!blbotRt.running) return;

        blbotRt.extinguishedCnt++;
        char msg[96];
        snprintf(msg, sizeof(msg), "SVICKA #%u ZHASNUTA! Odjizdim pryc bez pameti.", blbotRt.extinguishedCnt);
        blbotRt.setLog(msg);
        blbotRt.state = blbot::BL_ESCAPE;
        odesliBlbotUdp(true);
        break;
    }

    case blbot::BL_ESCAPE: {
        // Odskok bez paměti z enkodérů: couvni -> otoč 135–165° pryč -> poodjeď 45 cm (příp. uhni do volna)
        blbotRt.setLog("Odskok: couvam, otacim se pryc a poodjizdim...");
        odesliBlbotUdp(true);
        blbotDriveAndWait(-240.0f, 80.0f, -1, 175.0f);
        if (!blbotRt.running) return;

        float turnSign = (blbotRt.escapeCount % 2 == 0) ? 1.0f : -1.0f;
        float turnAway = turnSign * (135.0f + (float)((blbotRt.escapeCount % 3) * 15));
        if (!blbotTurnAndWait(turnAway, blbot::TURN_SPEED_PCT)) return;

        bool hit = false;
        blbotDriveAndWait(450.0f, blbot::DRIVE_SPEED_PCT, +1, 260.0f, &hit);
        if (!blbotRt.running) return;
        if (hit) {
            if (!blbotTurnAndWait(turnSign * 95.0f, blbot::TURN_SPEED_PCT)) return;
            blbotDriveAndWait(350.0f, blbot::DRIVE_SPEED_PCT, +1, 260.0f, &hit);
            if (!blbotRt.running) return;
        }

        blbotRt.escapeCount++;
        blbotRt.searchSpinCount = 0;
        blbotRt.justEscaped = true;
        blbotSearchScans = 0;
        blbotRt.state = blbot::BL_SEARCH;
        blbotRt.setLog("Hledam dalsi kratkou stenu vpredu (17-47 cm)...");
        odesliBlbotUdp(true);
        break;
    }

    default:
        blbotRt.stop();
        break;
    }
}

static void zpracujRadekPc(char* line) {
    if (line[0] == '\0') return;

    if (strcmp(line, "TEST") == 0) {
        spustTest();
        return;
    }
    if (strcmp(line, "VIZ") == 0) {
        simMode = false;
        blbotMode = false;
        pcRawVystup().println(F("# [MODE] Prepnut na plny stream (lidar_viz.py)"));
        return;
    }
    if (strncmp(line, "BL ", 3) == 0 || strcmp(line, "BL") == 0) {
        blbotMode = true;
        simMode = false;
        if (strcmp(line, "BL START") == 0) {
            startBlbotMission();
        } else if (strcmp(line, "BL STOP") == 0) {
            stopBlbotMission("STOP z vizualizeru.");
        } else if (strncmp(line, "BL RANGE ", 9) == 0 && blbotDet) {
            float r = (float)atof(line + 9);
            if (r >= 1000.0f && r <= 4200.0f) {
                blbotDet->cfg.maxRangeMm = r;
                config.max_range_mm = r;
                char msg[64];
                snprintf(msg, sizeof(msg), "Dosah detekce sten -> %.2f m", r * 0.001f);
                blbotRt.setLog(msg);
            }
        } else if (strncmp(line, "BL HZ ", 6) == 0) {
            int hz = atoi(line + 6);
            if (hz >= 3 && hz <= 8) {
                lidar.setScanHz((uint8_t)hz, true);
                char msg[64];
                snprintf(msg, sizeof(msg), "LiDAR otacky -> %d Hz", hz);
                blbotRt.setLog(msg);
            }
        } else if (strcmp(line, "BL TEST_ORBIT") == 0) {
            if (rbcxPripojeno()) {
                startBlbotMission();
                blbotRt.orbitSide = -1;
                blbotRt.orbitPrevGyro = stav.uhel;
                blbotRt.orbitAccumDeg = 0.0f;
                blbotRt.orbitStartMs = millis();
                blbotRt.orbitHitStreak = 0;
                blbot::computeOrbitWheelSpeeds(blbotRt.orbitSide, 9999.0f,
                                               blbotRt.velLeftPct, blbotRt.velRightPct);
                blbotRt.state = blbot::BL_ORBIT_CIRCLE;
                blbotRt.setLog("TEST KRUHU: jedu CCW oblouk (R=47 cm)!");
            } else {
                blbotRt.setLog("TEST KRUHU: RBCX neni pripojeno!");
            }
        }
        odesliBlbotUdp(true);
        return;
    }
    if (strncmp(line, "SIM ", 4) == 0) {
        simMode = true;
        if (strcmp(line, "SIM STOP") == 0) {
            autoState = AUTO_IDLE;
            posliDoRbcx(CMD_STOP);
            sim.handleLine(line);
        } else {
            bool isReset = (strcmp(line, "SIM RESET") == 0 || strncmp(line, "SIM PLACE", 9) == 0);
            bool isSnap  = (strcmp(line, "SIM SNAP") == 0);
            if (isSnap && sim.isModeLidar()) {
                // Při SNAPSHOTu (jen v režimu LIDAR) exportuj/zamkni pole i kotvy ze sjednoceného trackeru
                if (fieldDet && !fieldDet->isLocked() && fieldDet->lastFit().valid) {
                    fieldDet->lockNow();
                    const fd::FieldFit& ff = fieldDet->lockedFit();
                    float startH = fmodf(-ff.field_theta_deg + 360.0f, 360.0f);
                    sim.setDetectedField(ff.field_w_mm, ff.field_h_mm,
                                         ff.robot_x_mm, ff.robot_y_mm, startH,
                                         (uint8_t)ff.env_type, ff.confidence, true);
                    anchorTrk.setInitialPose(ff.robot_x_mm, ff.robot_y_mm, startH);
                }
                if (!anchorTrk.isLocked()) anchorTrk.lock();
                if (fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
                    const fd::FieldFit& sf = fieldDet->isLocked() ? fieldDet->lockedFit() : fieldDet->lastFit();
                    int cCnt = anchorTrk.exportStartRelTargets(sf, confirmedMapTargets, MAX_DETECTED_BOXES, 3);
                    aktualizujStatickouMapuVSim(cCnt);
                }
            }
            if (strncmp(line, "SIM LIDAR_HZ ", 13) == 0) {
                int hz = atoi(line + 13);
                if (hz == 0) {
                    autoLidarHz = true;
                    uint8_t tgt = sim.isInField() ? 6 : 3;
                    lidar.setScanHz(tgt, true);
                    char lmsg[80];
                    snprintf(lmsg, sizeof(lmsg), "LiDAR otáčky: AUTO (%u Hz).", tgt);
                    sim.addLog(lmsg);
                } else if (hz >= 3 && hz <= 8) {
                    autoLidarHz = false;
                    lidar.setScanHz((uint8_t)hz, true);
                    char lmsg[80];
                    snprintf(lmsg, sizeof(lmsg), "LiDAR otáčky ručně přepnuty na %d Hz.", hz);
                    sim.addLog(lmsg);
                }
                odesliSimStavTed(true);
                return;
            }
            if (sim.handleLine(line)) {
                resetujSjednocenouDetekci(false);
                gyroZeroed = false;
            }
            if (isSnap && sim.lastSnapOk()) {
                if (rbcxPripojeno()) {
                    posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
                    gyroZeroed = true;
                }
                if (autoLidarHz && lidar.setScanHz(6)) {
                    sim.addLog("LiDAR přepnut z 3 Hz (HD start) -> 6 Hz (svižná jízda + antikolize).");
                }
            }
            if (isReset) {
                autoState = AUTO_IDLE;
                autoFov = true;
                autoLidarHz = true;
                config.fov_limited = true; // zpět na předních 180° na startu
                resetujSjednocenouDetekci(true);
                gyroZeroed = false;
                freeLocMode = false;
                lidar.setScanHz(3);
            }
            if (strcmp(line, "SIM REFIT_FIELD") == 0) {
                resetujSjednocenouDetekci(true);
                freeLocMode = false;
                if (autoLidarHz) lidar.setScanHz(3);
                sim.addLog("Pole odemčeno — přepočítávám z okolních skenů (3 Hz HD)...");
            }
            if (strncmp(line, "SIM LIVE_LOC ", 13) == 0) {
                bool on = (atoi(line + 13) != 0);
                freeLocMode = on;
                if (on) {
                    autoFov = false;
                    config.fov_limited = false;
                    if (fieldDet && !fieldDet->isLocked() && fieldDet->lastFit().valid) {
                        fieldDet->lockNow();
                        const fd::FieldFit& ff = fieldDet->lockedFit();
                        float startH = fmodf(-ff.field_theta_deg + 360.0f, 360.0f);
                        sim.setDetectedField(ff.field_w_mm, ff.field_h_mm,
                                             ff.robot_x_mm, ff.robot_y_mm, startH,
                                             (uint8_t)ff.env_type, ff.confidence, true);
                        anchorTrk.setInitialPose(ff.robot_x_mm, ff.robot_y_mm, startH);
                    }
                    if (!anchorTrk.isLocked()) anchorTrk.lock();
                    if (fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid)) {
                        const fd::FieldFit& sf = fieldDet->isLocked() ? fieldDet->lockedFit() : fieldDet->lastFit();
                        int cCnt = anchorTrk.exportStartRelTargets(sf, confirmedMapTargets, MAX_DETECTED_BOXES, 3);
                        aktualizujStatickouMapuVSim(cCnt);
                    }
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
    if (chunks > 8) chunks = 8;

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
        if (ci + 1 < chunks) delayMicroseconds(350); // zabrání zahlcení TX fronty Wi-Fi AP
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
            } else if (strncmp(buf, "BL", 2) == 0 && (buf[2] == '\0' || buf[2] == ' ')) {
                blbotUdpIp = wifiUdp.remoteIP();
                blbotUdpPort = wifiUdp.remotePort();
                zpracujRadekPc(buf);
                odesliBlbotUdp(true);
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

    // Na větvi mod_blby_robot alokuj JEN lehký blbotDet (~18 KB) místo fieldDet+candleExt (~50 KB),
    // aby měla WiFi.softAP() hromadu souvislé volné RAM!
    blbotDet  = new blbot::BlbotDetector();
    lidar.init();
    simMode = false;
    blbotMode = true;
    config.fov_limited = false;
    config.max_range_mm = blbotDet ? blbotDet->cfg.maxRangeMm : 2200.0f;
    lidar.setScanHz(3, true);
    sim.begin();
    pinMode(BOOT_BTN_PIN, INPUT_PULLUP);

    // Wi-Fi AP pro bezdrátové připojení notebooku (UDP 3334 = blbot_viz.py / sim_viz.py, TCP 3333 = lidar_viz.py)
    Serial.printf("# [INIT] Pred WiFi.softAP | freeHeap=%u B | maxAlloc=%u B\n",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap());
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    bool apOk = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    wifiServer.begin();
    wifiServer.setNoDelay(true);
    wifiUdp.begin(WIFI_UDP_PORT);

    Serial.printf("# [INIT] Kybernoid 27 BLBOT | AP '%s' ok=%d (%s UDP:%u TCP:%u) | 3Hz HD | heap=%u B\n",
                  WIFI_AP_SSID, apOk ? 1 : 0, WiFi.softAPIP().toString().c_str(),
                  WIFI_UDP_PORT, WIFI_TCP_PORT, ESP.getFreeHeap());
}

static void spustiSimPrikaz(const char* cmd) {
    char buf[64];
    strncpy(buf, cmd, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    zpracujRadekPc(buf);
}

static void obsluzAutonomniStart() {
    uint32_t now = millis();

    // Při startu ESP32 (bez restartu RBCX) pošli 1× STOP, aby RBCX nedojíždělo starý příkaz!
    if (!bootStopSent && rbcxPripojeno()) {
        posliDoRbcx(CMD_STOP);
        bootStopSent = true;
        Serial.println(F("# [INIT] Poslan uvodni CMD_STOP do RBCX (ochrana proti ghost-runu)"));
    }

    bool btnNow = (rbcxPripojeno() && stav.btnRight) || (digitalRead(BOOT_BTN_PIN) == LOW);

    // Ochrana po restartu ESP32: ignoruj první 2,5 s a nejprve vyžaduj tlačítko puštěné >= 300 ms
    if (!autoBtnArmed) {
        if (now < 2500 || btnNow) {
            autoBtnIdleMs = 0;
            return;
        }
        if (autoBtnIdleMs == 0) autoBtnIdleMs = now;
        if (now - autoBtnIdleMs >= 300) {
            autoBtnArmed = true;
        }
        return;
    }

    // Debounce stisku (>= 60 ms stabilně stisknuté -> 1 čistá hrana)
    bool pressedEdge = false;
    if (btnNow) {
        if (autoBtnDownMs == 0) autoBtnDownMs = now;
        if (!autoBtnTriggered && (now - autoBtnDownMs >= 60) && (now - lastBtnEdgeMs > 500)) {
            pressedEdge = true;
            autoBtnTriggered = true;
            lastBtnEdgeMs = now;
        }
    } else {
        autoBtnDownMs = 0;
        autoBtnTriggered = false;
    }

    if (pressedEdge) {
        if (blbotMode) {
            if (blbotRt.running) {
                stopBlbotMission("ZASTAVENO tlacitkem!");
                Serial.println(F("# [BLBOT] STOP tlacitkem"));
            } else {
                startBlbotMission();
                Serial.println(F("# [BLBOT] START tlacitkem -> jedu hledat steny (17-47 cm)!"));
            }
            return;
        }
        if (autoState != AUTO_IDLE) {
            // Druhý stisk během přípravy/běhu = okamžitý nouzový STOP
            autoState = AUTO_IDLE;
            posliDoRbcx(CMD_STOP);
            sim.addLog("AUTONOMNÍ MISE: ZASTAVENO tlačítkem!");
            Serial.println(F("# [AUTO] STOP tlacitkem"));
            odesliSimStavTed(true);
            return;
        }
        // Nový autonomní start: zastavit, resetovat mapu, zpomalit na 3 Hz HD a nasbírat čisté skeny!
        posliDoRbcx(CMD_STOP);
        simMode = true;
        freeLocMode = false;
        autoFov = true;
        autoLidarHz = true;
        config.fov_limited = true;
        resetujSjednocenouDetekci(true);
        gyroZeroed = false;
        lidar.setScanHz(3, true);
        spustiSimPrikaz("SIM MODE LIDAR");
        spustiSimPrikaz("SIM SCALE 1.0");
        spustiSimPrikaz("SIM ROBOT 1");

        autoState = AUTO_WAIT_START;
        autoStartMs = now;
        sim.addLog("AUTONOMNÍ START: zpomaleno na 3 Hz HD — sbírám čisté skeny pole a svíček...");
        Serial.println(F("# [AUTO] START tlacitkem -> 3 Hz HD, cekam na ustaleni pole a svicek..."));
        odesliSimStavTed(true);
        return;
    }

    if (autoState == AUTO_WAIT_START) {
        uint32_t elapsed = now - autoStartMs;
        bool lidarReady = !lidar.isSpeedSwitching() && (elapsed >= 2500);
        bool fullReady  = lidarReady && fieldDet && fieldDet->isLocked() &&
                          anchorTrk.itemCount() >= 2 && anchorTrk.totalUpdates() >= 8;
        bool fallbackOk = lidarReady && (elapsed >= 9500) &&
                          fieldDet && (fieldDet->isLocked() || fieldDet->lastFit().valid) &&
                          anchorTrk.itemCount() >= 1 && anchorTrk.totalUpdates() >= 5;

        if (fullReady || fallbackOk) {
            spustiSimPrikaz("SIM SNAP");
            if (!sim.lastSnapOk() || sim.candleCount() <= 0) {
                autoState = AUTO_IDLE;
                sim.addLog("AUTONOMNÍ START: SNAPSHOT selhal nebo nevidím svíčku – mise zrušena!");
                Serial.println(F("# [AUTO] SNAPSHOT selhal / 0 svicek, zruseno."));
                odesliSimStavTed(true);
                return;
            }
            autoState = AUTO_RUNNING;
            autoLastStepMs = millis() + 200; // krátká pauza pro čistý reset gyra a rozběh 6 Hz
            Serial.printf("# [AUTO] SNAPSHOT hotov (%d svicek, %lu skenu, pole=%s) -> VYJIZDIM!\n",
                          sim.candleCount(), (unsigned long)anchorTrk.totalUpdates(),
                          fieldDet->isLocked() ? "LOCK" : "VALID");
            sim.addLog("AUTONOMNÍ MISE: 3 Hz HD SNAPSHOT hotov -> přepínám na 6 Hz a vyjíždím!");
            odesliSimStavTed(true);
        } else if (elapsed >= 12000) {
            autoState = AUTO_IDLE;
            sim.addLog("AUTONOMNÍ START: timeout (nepodařilo se ustálit pole/svíčky) – zrušeno!");
            Serial.println(F("# [AUTO] Timeout ustaleni pole/svicek, zruseno."));
            odesliSimStavTed(true);
        }
        return;
    }

    if (autoState == AUTO_RUNNING) {
        if (sim.isDone()) {
            autoState = AUTO_IDLE;
            Serial.println(F("# [AUTO] MISE HOTOVA!"));
            sim.addLog("AUTONOMNÍ MISE: HOTOVO!");
            odesliSimStavTed(true);
            return;
        }
        if ((int32_t)(now - autoLastStepMs) >= 250) {
            spustiSimPrikaz("SIM STEP");
            autoLastStepMs = millis();
            odesliSimStavTed(true);
        }
    }
}

void loop() {
    // 1. Příkazy z PC (USB i Wi-Fi) vyřídíme hned, aby VIZ / SIM PING / STOP neměly zpoždění
    obsluzPc();

    // 2. LiDAR: sběr bodů a výpočet detekce
    lidar.update(config);
    bool gotNewScan = false;
    int  gotRawCount = 0;
    if (lidar.hasNewScan()) {
        uint32_t tStart = micros();
        int rawCount = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
        lastScanRawCount = rawCount;
        gotNewScan = true;
        gotRawCount = rawCount;
        // Pokud naslouchá blbot_viz.py / field_viz.py / pipeline_viz.py, odešli plný nefiltrovaný 360° sken
        odesliRawUdpSken(scanPoints, rawCount, lidar.getScanFps(), config.angle_offset_deg);

        if (blbotMode) {
            // Blbot běží níže v blbotStepOnLoop()
        } else if (simMode) {
            // Sjednocená 1:1 detekce z pipeline_viz.py:
            // FieldDetector -> ořez -> InsideCandleExtractor -> UnifiedAnchorTracker -> MissionSim
            zpracujSjednocenySken(rawCount, true);
        } else {
            // Plný JSON stream pro starší lidar_viz.py
            int validCount = 0, boxCount = 0, staticCount = 0, targetCount = 0, routeCount = 0;
            FilterPipeline::apply(scanPoints, rawCount, config, validCount);
            BoxDetector::process(scanPoints, rawCount, detectedBoxes, boxCount, 190.0f, 3, 3.2f);
            staticMap.update(scanPoints, rawCount, detectedBoxes, boxCount);
            staticMap.getStaticBoxes(staticBoxes, staticCount, 3);
            staticMap.getStaticTargets(staticTargets, targetCount, staticRoute, routeCount, 3, config.fov_limited);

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

    // 3. Stav z RBCX (každých 40 ms) a telemetrie
    aktualizujStavRbcx();
    sim.setRbcxStatus(rbcxPripojeno(), stav.gyroOk, stav.uhel, stav.ujetoMm);

    // 4. Autonomní start (RIGHT na RBCX nebo BOOT na ESP32)
    obsluzAutonomniStart();

    if (blbotMode) {
        blbotStepOnLoop(gotNewScan, gotRawCount);
        odesliBlbotUdp(gotNewScan);
    } else if (simMode) {
        odesliSimStavTed();
    }
}
