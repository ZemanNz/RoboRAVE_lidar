#include <Arduino.h>
#include <math.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"
#include "robot_uart_protocol.h"

// ============================================================================
//  TEST: Přesný dojezd k 1 svíčce na 28 cm (branch: test_svicka_1m)
//  - LiDAR měří pouze do 1000 mm v dopředném výseku 90° (-45° až +45°)
//  - Body jsou před shlukováním seřazené podle úhlu (-45..+45), takže se
//    svíčka přesně před robotem (0° / 360°) nikdy nerozpadne na 2 části!
//  - Uzavřená smyčka: změří -> otočí -> ZNOVU změří -> dotočí -> dojede na
//    280 mm -> ZNOVU změří a vypíše skutečnou odchylku úhlu i vzdálenosti.
//
//  Hardware:
//    - Serial  (USB,  921600 Bd)      <-> PC (test_svicka.py / Serial Monitor)
//    - Serial2 (RX13, 230400 Bd)      <-- LiDAR D200 (offset 180°)
//    - Serial1 (RX16/TX17, 460800 Bd) <-> RBCX (dvě struktury: Prikaz / Stav)
// ============================================================================

#define LIDAR_RX_PIN 13
#define LIDAR_TX_PIN 10

D200Driver lidar(Serial2, LIDAR_RX_PIN, LIDAR_TX_PIN);

// Konfigurace měřicího výseku: 1 m dopředu, -45° až +45° (90°)
FilterConfig config = {
    .min_range_mm       = 130.0f,   // mrtvá zóna D200
    .max_range_mm       = 1000.0f,  // 1 metr dopředu
    .min_intensity      = 15,
    .fov_limited        = true,
    .fov_angle_deg      = 90.0f,    // -45° až +45°
    .angle_offset_deg   = 183.0f,   // fyzické otočení LiDARu (změřeno 183°)
    .blind_spot_enabled = false,
    .blind_min_deg      = 170.0f,
    .blind_max_deg      = 190.0f
};

// Parametry testu (lze měnit za běhu z PC)
static float cilVzdalMm     = 280.0f;  // cílový odstup od středu svíčky (mm)
static float rychlostOtac   = 25.0f;   // max povolená rychlost v turn_gyro() (%)
static float rychlostJizda  = 45.0f;   // svižný a přesný dojezd s gyrem (%)
static const float POLOMER_SVICKY_MM = 25.0f;  // Ø 50 mm -> střed je za přední plochou
static const float MAX_SOUSED_MM     = 55.0f;  // max mezera mezi sousedními body shluku
static const float MIN_SIRKA_MM      = 10.0f;  // min šířka svíčky
static const float MAX_SIRKA_MM      = 110.0f; // max šířka (odfiltruje stěnu)
static const int   MIN_BODU_BLIZKO   = 3;      // pod 700 mm chceme aspon 3 body (proti sumu)
static const int   MIN_BODU_DALKA    = 2;      // nad 700 mm staci 2 body
static const int   MAX_BODU_SVICKA   = 40;

// Struktura nalezené svíčky
struct SvickaVysledek {
    bool  nalezena    = false;
    float x           = 0.0f;   // odhadovaný střed svíčky v souřadnicích robota (mm, +X vpravo)
    float y           = 0.0f;   // odhadovaný střed svíčky (+Y dopředu)
    float uhelDeg     = 0.0f;   // úhel ke svíčce (-45..+45°, + = doprava, - = doleva)
    float distStredMm = 0.0f;   // vzdálenost ke středu svíčky (mm)
    float distPovrchMm= 0.0f;   // vzdálenost k viditelné přední ploše (mm)
    float sirkaMm     = 0.0f;   // naměřená šířka shluku (mm)
    int   pocetBodu   = 0;
};

struct SortBod {
    float relAngle;
    float x;
    float y;
    float dist;
};

static LidarPoint     scanPoints[MAX_LIDAR_POINTS];
static SortBod        conePoints[MAX_LIDAR_POINTS];
static int            coneCount = 0;
static SvickaVysledek posledniSvicka;
static bool           sekvenceBezi = false;

// ---- Komunikace s RBCX (stejné 2 struktury) ----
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

static void logPc(const char* fmt, ...) {
    char msg[220];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    for (char* p = msg; *p; p++) {
        if (*p == '"' || *p == '\\') *p = '\'';
    }
    Serial.print(F("{\"log\":\""));
    Serial.print(msg);
    Serial.println(F("\"}"));
}

// Normalizace úhlu do rozsahu [-180, +180]
static float naRozsah180(float angleDeg) {
    while (angleDeg > 180.0f)  angleDeg -= 360.0f;
    while (angleDeg <= -180.0f) angleDeg += 360.0f;
    return angleDeg;
}

// Vypočte nejbližší shluk velikosti svíčky uvnitř zadaného výseku (-45°..+45°, 130..1000 mm)
static SvickaVysledek najdiSvicku(const LidarPoint* pts, int count, SortBod* outCone, int& outConeCount) {
    outConeCount = 0;
    float halfFov = config.fov_angle_deg * 0.5f;

    // 1. Vyber jen platné body uvnitř výseku
    for (int i = 0; i < count && outConeCount < MAX_LIDAR_POINTS; i++) {
        if (!pts[i].valid) continue;
        float rel = naRozsah180(pts[i].angle_deg);
        if (fabsf(rel) > halfFov) continue;
        if (pts[i].dist_mm < config.min_range_mm || pts[i].dist_mm > config.max_range_mm) continue;
        outCone[outConeCount++] = {rel, pts[i].x, pts[i].y, pts[i].dist_mm};
    }

    SvickaVysledek best;
    if (outConeCount < MIN_BODU_DALKA) return best;

    // 2. Seřaď body podle relAngle (-45° -> +45°), aby se svíčka na 0° nerozpůlila!
    for (int i = 1; i < outConeCount; i++) {
        SortBod key = outCone[i];
        int j = i - 1;
        while (j >= 0 && outCone[j].relAngle > key.relAngle) {
            outCone[j + 1] = outCone[j];
            j--;
        }
        outCone[j + 1] = key;
    }

    // 3. Shlukování sousedních bodů a výběr nejbližší svíčky
    int start = 0;
    for (int i = 1; i <= outConeCount; i++) {
        bool navazuje = false;
        if (i < outConeCount) {
            float dx = outCone[i].x - outCone[i - 1].x;
            float dy = outCone[i].y - outCone[i - 1].y;
            if (hypotf(dx, dy) <= MAX_SOUSED_MM) {
                navazuje = true;
            }
        }

        if (!navazuje) {
            int end = i - 1;
            int n = end - start + 1;
            if (n >= MIN_BODU_DALKA && n <= MAX_BODU_SVICKA) {
                float sirka = hypotf(outCone[end].x - outCone[start].x,
                                     outCone[end].y - outCone[start].y);
                if (sirka >= MIN_SIRKA_MM && sirka <= MAX_SIRKA_MM) {
                    float sx = 0.0f, sy = 0.0f;
                    for (int k = start; k <= end; k++) {
                        sx += outCone[k].x;
                        sy += outCone[k].y;
                    }
                    float mx = sx / (float)n;
                    float my = sy / (float)n;
                    float dPovrch = hypotf(mx, my);

                    // U blizkych objektu vyzadujeme aspon 3 body (odfiltruje nahodny 2bodovy sum)
                    if (dPovrch < 700.0f && n < MIN_BODU_BLIZKO) {
                        start = i;
                        continue;
                    }

                    // Posun ze střední odrazové plochy o ~20 mm dozadu ke středu Ø 50 mm svíčky
                    float posun = POLOMER_SVICKY_MM * 0.8f;
                    float cx = mx + (dPovrch > 1.0f ? (mx / dPovrch) * posun : 0.0f);
                    float cy = my + (dPovrch > 1.0f ? (my / dPovrch) * posun : 0.0f);
                    float dStred = dPovrch + posun;
                    float uhel = atan2f(cx, cy) * 180.0f / (float)M_PI;

                    if (!best.nalezena || dStred < best.distStredMm) {
                        best.nalezena     = true;
                        best.x            = cx;
                        best.y            = cy;
                        best.uhelDeg      = uhel;
                        best.distStredMm  = dStred;
                        best.distPovrchMm = dPovrch;
                        best.sirkaMm      = sirka;
                        best.pocetBodu    = n;
                    }
                }
            }
            start = i;
        }
    }

    return best;
}

// Odešle 1 kompaktní JSON stav pro test_svicka.py
static void posliTelemetrii() {
    Serial.print(F("{\"test\":1,\"fov\":"));
    Serial.print(config.fov_angle_deg, 0);
    Serial.print(F(",\"range\":"));
    Serial.print(config.max_range_mm, 0);
    Serial.print(F(",\"offset\":"));
    Serial.print(config.angle_offset_deg, 1);
    Serial.print(F(",\"target_mm\":"));
    Serial.print(cilVzdalMm, 0);
    Serial.print(F(",\"busy\":"));
    Serial.print(sekvenceBezi ? 1 : 0);
    Serial.print(F(",\"fps\":"));
    Serial.print(lidar.getScanFps(), 1);
    Serial.print(F(",\"found\":"));
    Serial.print(posledniSvicka.nalezena ? 1 : 0);
    Serial.print(F(",\"cx\":"));
    Serial.print(posledniSvicka.x, 1);
    Serial.print(F(",\"cy\":"));
    Serial.print(posledniSvicka.y, 1);
    Serial.print(F(",\"dist\":"));
    Serial.print(posledniSvicka.distStredMm, 1);
    Serial.print(F(",\"surf\":"));
    Serial.print(posledniSvicka.distPovrchMm, 1);
    Serial.print(F(",\"ang\":"));
    Serial.print(posledniSvicka.uhelDeg, 2);
    Serial.print(F(",\"cpts\":"));
    Serial.print(posledniSvicka.pocetBodu);
    Serial.print(F(",\"cw\":"));
    Serial.print(posledniSvicka.sirkaMm, 1);
    Serial.print(F(",\"rbcx\":"));
    Serial.print(rbcxPripojeno() ? 1 : 0);
    Serial.print(F(",\"gyro_ok\":"));
    Serial.print(stav.gyroOk ? 1 : 0);
    Serial.print(F(",\"gyro\":"));
    Serial.print(stav.uhel, 1);
    Serial.print(F(",\"ujeto\":"));
    Serial.print(stav.ujetoMm, 0);
    Serial.print(F(",\"pts\":["));
    for (int i = 0; i < coneCount; i++) {
        if (i > 0) Serial.print(',');
        Serial.print((int)lroundf(conePoints[i].x));
        Serial.print(',');
        Serial.print((int)lroundf(conePoints[i].y));
    }
    Serial.println(F("]}"));
}

// Zkontroluje, zda z PC přišel příkaz STOP
static bool priselStop() {
    static char buf[32];
    static int idx = 0;
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            buf[idx] = '\0';
            idx = 0;
            if (strcmp(buf, "STOP") == 0) {
                posliDoRbcx(CMD_STOP);
                logPc("Nouzovy STOP odeslan do RBCX!");
                return true;
            }
        } else if (idx < (int)sizeof(buf) - 1) {
            buf[idx++] = c;
        }
    }
    return false;
}

// Počká na dokončení příkazu v RBCX (během čekání dál krmí LiDAR a hlídá STOP)
static bool cekejNaHotovo(uint16_t id, uint32_t timeoutMs = 12000) {
    uint32_t t0 = millis();
    uint32_t lastTx = 0;
    while (millis() - t0 < timeoutMs) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (priselStop()) return false;

        if (lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            int valid = 0;
            FilterPipeline::apply(scanPoints, raw, config, valid);
            posledniSvicka = najdiSvicku(scanPoints, raw, conePoints, coneCount);
            if (millis() - lastTx >= 100) {
                lastTx = millis();
                posliTelemetrii();
            }
        }

        if (stav.posledniId == id && stav.hotovo) {
            return true;
        }
        delay(2);
    }
    logPc("POZOR: timeout pri cekani na RBCX (id=%u).", id);
    return false;
}

// Čeká daný čas bez blokování LiDARu a UARTu
static bool pockej(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (priselStop()) return false;
        if (lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            int valid = 0;
            FilterPipeline::apply(scanPoints, raw, config, valid);
            posledniSvicka = najdiSvicku(scanPoints, raw, conePoints, coneCount);
        }
        delay(2);
    }
    return true;
}

// Pomocný výpočet mediánu z malého pole floatů
static float medianFloat(const float* arr, int n) {
    float tmp[15];
    if (n > 15) n = 15;
    for (int i = 0; i < n; i++) tmp[i] = arr[i];
    for (int i = 1; i < n; i++) {
        float key = tmp[i];
        int j = i - 1;
        while (j >= 0 && tmp[j] > key) {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }
    if (n % 2 == 1) return tmp[n / 2];
    return 0.5f * (tmp[n / 2 - 1] + tmp[n / 2]);
}

// Zahodí právě rozjetý sken, aby další měření vzniklo 100 % v klidu po zastavení
static bool zahodPrvniSken(uint32_t timeoutMs = 450) {
    if (lidar.hasNewScan()) {
        lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
    }
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (priselStop()) return false;
        if (lidar.hasNewScan()) {
            lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            return true;
        }
        delay(2);
    }
    return true;
}

// Robustní a rychlé měření: nasbírá N čerstvých klidových skenů, spočítá medián,
// zahodí úlety (> 4° nebo > 40 mm od mediánu) a zprůměruje jen čisté hodnoty.
static SvickaVysledek zmerSvickuPrumer(int cilSkenu = 3, uint32_t timeoutMs = 1500,
                                       float* outRozptylAng = nullptr, int* outOk = nullptr,
                                       bool zahoditPrvni = true) {
    if (outRozptylAng) *outRozptylAng = 0.0f;
    if (outOk) *outOk = 0;

    if (zahoditPrvni && !zahodPrvniSken(350)) return SvickaVysledek{};

    const int MAX_S = 11;
    if (cilSkenu > MAX_S) cilSkenu = MAX_S;

    float vX[MAX_S], vY[MAX_S], vDist[MAX_S], vSurf[MAX_S], vAng[MAX_S], vW[MAX_S];
    int   vPts[MAX_S];
    int   cnt = 0;
    uint32_t t0 = millis();

    while (cnt < cilSkenu && millis() - t0 < timeoutMs) {
        lidar.update(config);
        aktualizujStavRbcx();
        if (priselStop()) return SvickaVysledek{};
        if (lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
            int valid = 0;
            FilterPipeline::apply(scanPoints, raw, config, valid);
            SvickaVysledek v = najdiSvicku(scanPoints, raw, conePoints, coneCount);
            posledniSvicka = v;
            if (v.nalezena) {
                vX[cnt]    = v.x;
                vY[cnt]    = v.y;
                vDist[cnt] = v.distStredMm;
                vSurf[cnt] = v.distPovrchMm;
                vAng[cnt]  = v.uhelDeg;
                vW[cnt]    = v.sirkaMm;
                vPts[cnt]  = v.pocetBodu;
                cnt++;
            }
            posliTelemetrii();
        }
        delay(2);
    }

    if (cnt < 2) return SvickaVysledek{};

    // Medián a odfiltrování úletů (blikání / stěna / odraz)
    float medAng  = medianFloat(vAng, cnt);
    float medDist = medianFloat(vDist, cnt);

    float sumX = 0, sumY = 0, sumDist = 0, sumSurf = 0, sumAng = 0, sumW = 0;
    float sumPts = 0, minAng = 999.0f, maxAng = -999.0f;
    int inliers = 0;

    for (int i = 0; i < cnt; i++) {
        if (fabsf(vAng[i] - medAng) <= 4.0f && fabsf(vDist[i] - medDist) <= 40.0f) {
            sumX    += vX[i];
            sumY    += vY[i];
            sumDist += vDist[i];
            sumSurf += vSurf[i];
            sumAng  += vAng[i];
            sumW    += vW[i];
            sumPts  += (float)vPts[i];
            if (vAng[i] < minAng) minAng = vAng[i];
            if (vAng[i] > maxAng) maxAng = vAng[i];
            inliers++;
        }
    }

    SvickaVysledek out;
    if (inliers == 0) {
        // Kdyby se všechna měření lišila, vrátíme čistý medián
        out.nalezena    = true;
        out.uhelDeg     = medAng;
        out.distStredMm = medDist;
        out.distPovrchMm = medianFloat(vSurf, cnt);
        out.x           = medianFloat(vX, cnt);
        out.y           = medianFloat(vY, cnt);
        out.sirkaMm     = medianFloat(vW, cnt);
        out.pocetBodu   = vPts[0];
        if (outRozptylAng) *outRozptylAng = 99.0f;
        if (outOk) *outOk = 1;
    } else {
        out.nalezena     = true;
        out.x            = sumX / inliers;
        out.y            = sumY / inliers;
        out.distStredMm  = sumDist / inliers;
        out.distPovrchMm = sumSurf / inliers;
        out.uhelDeg      = sumAng / inliers;
        out.sirkaMm      = sumW / inliers;
        out.pocetBodu    = (int)lroundf(sumPts / inliers);
        if (outRozptylAng) *outRozptylAng = (maxAng - minAng) * 0.5f;
        if (outOk) *outOk = inliers;
    }
    posledniSvicka = out;
    return out;
}

static float rozdilUhlu(float cil, float start) {
    float d = fmodf(cil - start, 360.0f);
    if (d > 180.0f)  d -= 360.0f;
    if (d <= -180.0f) d += 360.0f;
    return d;
}

static bool otocAPockej(float stupne, const char* popisek) {
    float gyroPred = stav.uhel;
    uint16_t id = posliDoRbcx(CMD_OTOC_O, stupne, 0, rychlostOtac);
    bool ok = cekejNaHotovo(id);
    if (!ok) return false;
    float gyroDelta = rozdilUhlu(stav.uhel, gyroPred);
    logPc("[%s] OTOC zadano=%+.1f deg | gyro delta=%+.1f deg (nyni %.1f deg)",
          popisek, stupne, gyroDelta, stav.uhel);
    return pockej(50);
}

static bool jedAPockej(float mm, const char* popisek) {
    uint16_t id = posliDoRbcx(CMD_JED_MM, 0, mm, rychlostJizda);
    bool ok = cekejNaHotovo(id);
    if (!ok) return false;
    logPc("[%s] JED zadano=%+.0f mm | enkoder=%+.0f mm", popisek, mm, stav.ujetoMm);
    return pockej(50);
}

// ---------- Hlavní testovací sekvence (rychlá uzavřená smyčka) ----------
static void spustTest(bool otocit, bool dojet) {
    if (!rbcxPripojeno()) {
        logPc("CHYBA: RBCX neni pripojeno (UART RX16/TX17 @ 460800)!");
        return;
    }

    sekvenceBezi = true;
    uint32_t tStartMs = millis();
    logPc("=== START (cil=%.0f mm, off=%.1f deg, rot=%.0f%%, drv=%.0f%%) ===",
          cilVzdalMm, config.angle_offset_deg, rychlostOtac, rychlostJizda);

    // 0. Reset gyroskopu na 0.0° a krátké ustálení
    uint16_t zId = posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
    if (!cekejNaHotovo(zId, 1500)) { sekvenceBezi = false; return; }
    if (!pockej(100)) { sekvenceBezi = false; return; }

    // 1. Rychlé počáteční měření (robot už stojí -> není potřeba zahazovat sken)
    float rozptyl = 0.0f;
    int inliers = 0;
    SvickaVysledek m1 = zmerSvickuPrumer(3, 1500, &rozptyl, &inliers, false);
    if (!m1.nalezena) {
        logPc("CHYBA: V zornem poli (-%.0f..+%.0f deg, do %.0f mm) nevidim zadnou svicku.",
              config.fov_angle_deg * 0.5f, config.fov_angle_deg * 0.5f, config.max_range_mm);
        sekvenceBezi = false;
        return;
    }
    logPc("[1] MERENI: uhel=%+.2f deg (+-%.1f, %d sk.), stred=%.0f mm",
          m1.uhelDeg, rozptyl, inliers, m1.distStredMm);

    SvickaVysledek akt = m1;

    // 2. Přesné zamíření na místě (až 2 rychlé iterace, tolerance <= 2.5°)
    if (otocit) {
        for (int pokus = 1; pokus <= 2; pokus++) {
            if (fabsf(akt.uhelDeg) <= 2.5f) {
                logPc("[2] ZAMIRENO (%+.2f deg) - vyjizdim!", akt.uhelDeg);
                break;
            }
            if (fabsf(akt.uhelDeg) > 48.0f) {
                logPc("POZOR: Neobvykle velky uhel %+.1f deg - prerusuji.", akt.uhelDeg);
                sekvenceBezi = false;
                return;
            }

            char label[16];
            snprintf(label, sizeof(label), "OTOC%d", pokus);
            if (!otocAPockej(akt.uhelDeg, label)) { sekvenceBezi = false; return; }

            SvickaVysledek mk = zmerSvickuPrumer(3, 1500, &rozptyl, &inliers, true);
            if (!mk.nalezena) {
                logPc("POZOR: Po otoceni #%d svicku nevidim!", pokus);
                sekvenceBezi = false;
                return;
            }
            logPc("[2.%d] KONTROLA: uhel=%+.2f deg (+-%.1f, %d sk.), stred=%.0f mm",
                  pokus, mk.uhelDeg, rozptyl, inliers, mk.distStredMm);
            akt = mk;
        }
    }

    // 3. Dojezd (nebo couvnutí) přesně na cilVzdalMm (280 mm)
    if (dojet) {
        float jizdaMm = akt.distStredMm - cilVzdalMm;
        if (fabsf(jizdaMm) >= 15.0f) {
            if (!jedAPockej(jizdaMm, "DOJEZD")) { sekvenceBezi = false; return; }
        } else {
            logPc("[3] Uz jsem na cilove vzdalenosti (%+.0f mm).", jizdaMm);
        }

        // 4. Rychlá kontrola po dojezdu (3 skeny, bez zbytečného zdržování)
        SvickaVysledek m4 = zmerSvickuPrumer(3, 1500, &rozptyl, &inliers, true);
        if (!m4.nalezena) {
            logPc("POZOR: Po dojezdu svicku nevidim!");
            sekvenceBezi = false;
            return;
        }
        float chybaMm = m4.distStredMm - cilVzdalMm;

        if (otocit && fabsf(m4.uhelDeg) > 3.0f && fabsf(m4.uhelDeg) <= 40.0f) {
            logPc("[4] Korekce po dojezdu: uhel=%+.2f deg, stred=%.0f mm (chyba %+.0f mm)",
                  m4.uhelDeg, m4.distStredMm, chybaMm);
            if (!otocAPockej(m4.uhelDeg, "FINAL")) { sekvenceBezi = false; return; }
            SvickaVysledek m5 = zmerSvickuPrumer(2, 1000, &rozptyl, &inliers, true);
            if (m5.nalezena) {
                logPc("=== HOTOVO za %.1f s: %.0f mm (%+.0f) | %+.2f deg ===",
                      (millis() - tStartMs) * 0.001f, m5.distStredMm, m5.distStredMm - cilVzdalMm, m5.uhelDeg);
            } else {
                logPc("=== HOTOVO za %.1f s ===", (millis() - tStartMs) * 0.001f);
            }
        } else {
            logPc("=== HOTOVO za %.1f s: %.0f mm (%+.0f) | %+.2f deg ===",
                  (millis() - tStartMs) * 0.001f, m4.distStredMm, chybaMm, m4.uhelDeg);
        }
    } else {
        logPc("=== OTOCENI za %.1f s: uhel=%+.2f deg, stred=%.0f mm ===",
              (millis() - tStartMs) * 0.001f, akt.uhelDeg, akt.distStredMm);
    }

    sekvenceBezi = false;
}

// ---- Příjem příkazů z PC ----
static char rxLine[128];
static int  rxIdx = 0;

static void zpracujRadekPc(char* line) {
    if (line[0] == '\0') return;

    if (strcmp(line, "STOP") == 0) {
        posliDoRbcx(CMD_STOP);
        logPc("Nouzovy STOP odeslan do RBCX!");
    } else if (strcmp(line, "GO") == 0) {
        spustTest(true, true);
    } else if (strcmp(line, "TURN") == 0) {
        spustTest(true, false);
    } else if (strcmp(line, "DRIVE") == 0) {
        spustTest(false, true);
    } else if (strcmp(line, "MEASURE") == 0) {
        float rozptyl = 0.0f;
        int inliers = 0;
        SvickaVysledek m = zmerSvickuPrumer(3, 1500, &rozptyl, &inliers, false);
        if (m.nalezena) {
            logPc("MERENI: uhel=%+.2f deg (+-%.1f, %d sk.), stred=%.0f mm (povrch=%.0f mm, sirka=%.0f mm, %d bodu)",
                  m.uhelDeg, rozptyl, inliers, m.distStredMm, m.distPovrchMm, m.sirkaMm, m.pocetBodu);
        } else {
            logPc("MERENI: zadna svicka v zornem poli.");
        }
    } else if (strcmp(line, "ZERO") == 0) {
        posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
        logPc("Uhel gyroskopu vynulovan na 0 deg.");
    } else if (strcmp(line, "CAL") == 0) {
        if (!rbcxPripojeno()) {
            logPc("CHYBA: RBCX neni pripojeno!");
            return;
        }
        sekvenceBezi = true;
        logPc("Kalibrace gyroskopu (~3.5 s, nehybej robotem - zluta/cervena LED)...");
        posliDoRbcx(CMD_KALIBRUJ, 0.0f);
        pockej(3600);
        uint16_t zId = posliDoRbcx(CMD_NULUJ_UHEL, 0.0f);
        cekejNaHotovo(zId, 1500);
        logPc("Kalibrace dokoncena, uhel nastaven na 0.0 deg.");
        sekvenceBezi = false;
    } else if (strncmp(line, "OFFSET ", 7) == 0) {
        float val = atof(line + 7);
        while (val >= 360.0f) val -= 360.0f;
        while (val < 0.0f)    val += 360.0f;
        config.angle_offset_deg = val;
        logPc("LiDAR offset nastaven na %.1f deg.", config.angle_offset_deg);
    } else if (strncmp(line, "TARGET ", 7) == 0) {
        cilVzdalMm = constrain(atof(line + 7), 160.0f, 800.0f);
        logPc("Cilovy odstup nastaven na %.0f mm.", cilVzdalMm);
    } else if (strncmp(line, "RANGE ", 6) == 0) {
        config.max_range_mm = constrain(atof(line + 6), 400.0f, 2500.0f);
        logPc("Max vzdalenost nastavena na %.0f mm.", config.max_range_mm);
    } else if (strncmp(line, "FOV ", 4) == 0) {
        config.fov_angle_deg = constrain(atof(line + 4), 20.0f, 180.0f);
        logPc("Zorne pole nastaveno na %.0f deg (-%.0f..+%.0f).",
              config.fov_angle_deg, config.fov_angle_deg * 0.5f, config.fov_angle_deg * 0.5f);
    } else if (strncmp(line, "SPEED ", 6) == 0) {
        float t = 0, d = 0;
        if (sscanf(line + 6, "%f %f", &t, &d) == 2) {
            rychlostOtac  = constrain(t, 8.0f, 25.0f);
            rychlostJizda = constrain(d, 10.0f, 80.0f);
            logPc("Rychlosti: otaceni=%.0f%%, jizda=%.0f%%.", rychlostOtac, rychlostJizda);
        }
    } else if (strcmp(line, "PING") == 0) {
        posliTelemetrii();
    } else {
        logPc("Neznamy prikaz: %s", line);
    }
}

static void obsluzPc() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            rxLine[rxIdx] = '\0';
            rxIdx = 0;
            zpracujRadekPc(rxLine);
        } else if (rxIdx < (int)sizeof(rxLine) - 1) {
            rxLine[rxIdx++] = c;
        } else {
            rxIdx = 0;
        }
    }
}

void setup() {
    Serial.begin(921600);
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    delay(100);

    lidar.init();
    logPc("[INIT] test_svicka_1m pripraven: 130..%.0f mm, FoV %.0f deg (-%.0f..+%.0f), offset %.1f deg, cil %.0f mm",
          config.max_range_mm, config.fov_angle_deg,
          config.fov_angle_deg * 0.5f, config.fov_angle_deg * 0.5f,
          config.angle_offset_deg, cilVzdalMm);
}

void loop() {
    lidar.update(config);
    aktualizujStavRbcx();
    obsluzPc();

    if (lidar.hasNewScan()) {
        int raw = lidar.getCompletedScan(scanPoints, MAX_LIDAR_POINTS);
        int valid = 0;
        FilterPipeline::apply(scanPoints, raw, config, valid);
        posledniSvicka = najdiSvicku(scanPoints, raw, conePoints, coneCount);
        posliTelemetrii();
    }
}
