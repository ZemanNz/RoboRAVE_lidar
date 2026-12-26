#pragma once
#include <Arduino.h>
#include <math.h>
#include "d200_types.h"
#include "d200_driver.h"
#include "filter_pipeline.h"

// ============================================================================
//  candle_approach.h
//  Ověřený modul z větve test_svicka_1m:
//  - Ořízne výsek na předních 90° (-45° až +45°) do 1 m
//  - Seřadí body podle úhlu, aby se svíčka na 0°/360° nikdy nerozpůlila
//  - Najde nejbližší shluk velikosti svíčky (Ø 50 mm, posun +20 mm do středu)
//  - Průměruje 3 klidové skeny s mediánovým filtrem proti blikání/úletům
// ============================================================================

struct SvickaMereni {
    bool  nalezena;
    float x;
    float y;
    float uhelDeg;      // + = doprava, - = doleva
    float distStredMm;  // odhadovaná vzdálenost ke středu svíčky (mm)
    float distPovrchMm; // vzdálenost k přední odrazové ploše (mm)
    float sirkaMm;
    int   pocetBodu;
    bool  blokovanoStenou; // true = v jízdním koridoru před svíčkou stojí stěna!
    float stenaVzdalMm;    // vzdálenost nejbližší stěny v koridoru (mm)
};

struct _ConeSortPoint {
    float relAngle;
    float x;
    float y;
};

inline float _wrap180(float a) {
    while (a > 180.0f)   a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

inline float _medianArr(const float* arr, int n) {
    float tmp[11];
    if (n > 11) n = 11;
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
    return (n % 2 == 1) ? tmp[n / 2] : 0.5f * (tmp[n / 2 - 1] + tmp[n / 2]);
}

// Najde nejbližší svíčku v dopředném kuželu (-fovDeg/2 .. +fovDeg/2)
inline SvickaMereni najdiSvickuVKuzelu(const LidarPoint* pts, int count,
                                       float minRangeMm = 130.0f,
                                       float maxRangeMm = 1000.0f,
                                       float fovDeg     = 90.0f) {
    static _ConeSortPoint cone[MAX_LIDAR_POINTS];
    int coneCount = 0;
    float halfFov = fovDeg * 0.5f;

    for (int i = 0; i < count && coneCount < MAX_LIDAR_POINTS; i++) {
        if (!pts[i].valid) continue;
        float rel = _wrap180(pts[i].angle_deg);
        if (fabsf(rel) > halfFov) continue;
        if (pts[i].dist_mm < minRangeMm || pts[i].dist_mm > maxRangeMm) continue;
        cone[coneCount++] = {rel, pts[i].x, pts[i].y};
    }

    SvickaMereni best = {false, 0, 0, 0, 0, 0, 0, 0, false, 9999.0f};
    if (coneCount < 2) return best;

    // Seřadit podle úhlu (-45° -> +45°), aby se svíčka na 0°/360° nerozdělila
    for (int i = 1; i < coneCount; i++) {
        _ConeSortPoint key = cone[i];
        int j = i - 1;
        while (j >= 0 && cone[j].relAngle > key.relAngle) {
            cone[j + 1] = cone[j];
            j--;
        }
        cone[j + 1] = key;
    }

    const float MAX_SOUSED_MM = 55.0f;
    const float MIN_SIRKA_MM  = 10.0f;
    const float MAX_SIRKA_MM  = 85.0f;  // zpřísněno ze 110 na 85 mm, aby si nepletl 30cm stěnu se svíčkou!
    const float POSUN_STRED   = 20.0f;  // 0.8 * poloměr Ø 50 mm svíčky
    float minWallCorridorY    = 9999.0f;

    int start = 0;
    for (int i = 1; i <= coneCount; i++) {
        bool navazuje = false;
        if (i < coneCount) {
            float dx = cone[i].x - cone[i - 1].x;
            float dy = cone[i].y - cone[i - 1].y;
            if (hypotf(dx, dy) <= MAX_SOUSED_MM) navazuje = true;
        }

        if (!navazuje) {
            int end = i - 1;
            int n = end - start + 1;
            if (n >= 2) {
                float sirka = hypotf(cone[end].x - cone[start].x,
                                     cone[end].y - cone[start].y);

                // Široký shluk (> 90 mm, >= 4 body) je STĚNA — hlídej, zda neleží v jízdním koridoru |x| <= 150 mm!
                if (sirka > 90.0f && n >= 4) {
                    for (int k = start; k <= end; k++) {
                        if (fabsf(cone[k].x) <= 150.0f && cone[k].y > 130.0f && cone[k].y < minWallCorridorY) {
                            minWallCorridorY = cone[k].y;
                        }
                    }
                } else if (n <= 40 && sirka >= MIN_SIRKA_MM && sirka <= MAX_SIRKA_MM) {
                    float sx = 0.0f, sy = 0.0f;
                    for (int k = start; k <= end; k++) {
                        sx += cone[k].x;
                        sy += cone[k].y;
                    }
                    float mx = sx / (float)n;
                    float my = sy / (float)n;
                    float dPovrch = hypotf(mx, my);

                    if (dPovrch < 700.0f && n < 3) {
                        start = i;
                        continue;
                    }

                    float cx = mx + (dPovrch > 1.0f ? (mx / dPovrch) * POSUN_STRED : 0.0f);
                    float cy = my + (dPovrch > 1.0f ? (my / dPovrch) * POSUN_STRED : 0.0f);
                    float dStred = dPovrch + POSUN_STRED;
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

    best.stenaVzdalMm = minWallCorridorY;
    // Pokud je v koridoru stěna a buď žádnou svíčku nevidíme, nebo stěna stojí PŘED/VEDLE svíčky -> blokováno!
    if (minWallCorridorY < 900.0f) {
        if (!best.nalezena || minWallCorridorY < best.y + 35.0f) {
            best.blokovanoStenou = true;
        }
    }

    return best;
}

// Nasbírá 'cilSkenu' čerstvých klidových skenů v kuželu 90°/1m a vyhodí úlety mediánem
inline SvickaMereni zmerSvickuStabilne(D200Driver& lidar,
                                       LidarPoint* scanBuf,
                                       const FilterConfig& baseCfg,
                                       int cilSkenu = 3,
                                       bool zahoditPrvni = true,
                                       uint32_t timeoutMs = 1500,
                                       void (*pollFn)() = nullptr) {
    FilterConfig coneCfg = baseCfg;
    coneCfg.min_range_mm  = 130.0f;
    coneCfg.max_range_mm  = 1000.0f;
    coneCfg.fov_limited   = true;
    coneCfg.fov_angle_deg = 90.0f;

    // Zahodí rozjetý částečný sken po pohybu, aby další body byly 100 % v klidu
    if (zahoditPrvni) {
        if (lidar.hasNewScan()) lidar.getCompletedScan(scanBuf, MAX_LIDAR_POINTS);
        uint32_t td = millis();
        while (millis() - td < 350) {
            lidar.update(coneCfg);
            if (pollFn) pollFn();
            if (lidar.hasNewScan()) {
                lidar.getCompletedScan(scanBuf, MAX_LIDAR_POINTS);
                break;
            }
            delay(2);
        }
    }

    if (cilSkenu > 7) cilSkenu = 7;
    float vX[7], vY[7], vDist[7], vSurf[7], vAng[7], vW[7];
    int   vPts[7];
    int   cnt = 0;
    int   wallBlockedVotes = 0;
    float minWallY = 9999.0f;
    uint32_t t0 = millis();

    while (cnt < cilSkenu && millis() - t0 < timeoutMs) {
        lidar.update(coneCfg);
        if (pollFn) pollFn();
        if (lidar.hasNewScan()) {
            int raw = lidar.getCompletedScan(scanBuf, MAX_LIDAR_POINTS);
            int valid = 0;
            FilterPipeline::apply(scanBuf, raw, coneCfg, valid);
            SvickaMereni v = najdiSvickuVKuzelu(scanBuf, raw, coneCfg.min_range_mm, coneCfg.max_range_mm, coneCfg.fov_angle_deg);
            if (v.blokovanoStenou) {
                wallBlockedVotes++;
                if (v.stenaVzdalMm < minWallY) minWallY = v.stenaVzdalMm;
            }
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
        }
        delay(2);
    }

    SvickaMereni out = {false, 0, 0, 0, 0, 0, 0, 0, wallBlockedVotes >= 2, minWallY};
    if (cnt < 2) return out;

    float medAng  = _medianArr(vAng, cnt);
    float medDist = _medianArr(vDist, cnt);

    float sx = 0, sy = 0, sd = 0, ss = 0, sa = 0, sw = 0, sp = 0;
    int inliers = 0;
    for (int i = 0; i < cnt; i++) {
        if (fabsf(vAng[i] - medAng) <= 4.0f && fabsf(vDist[i] - medDist) <= 40.0f) {
            sx += vX[i]; sy += vY[i]; sd += vDist[i]; ss += vSurf[i];
            sa += vAng[i]; sw += vW[i]; sp += (float)vPts[i];
            inliers++;
        }
    }

    out.nalezena = true;
    if (inliers == 0) {
        out.x            = _medianArr(vX, cnt);
        out.y            = _medianArr(vY, cnt);
        out.distStredMm  = medDist;
        out.distPovrchMm = _medianArr(vSurf, cnt);
        out.uhelDeg      = medAng;
        out.sirkaMm      = _medianArr(vW, cnt);
        out.pocetBodu    = vPts[0];
    } else {
        out.x            = sx / inliers;
        out.y            = sy / inliers;
        out.distStredMm  = sd / inliers;
        out.distPovrchMm = ss / inliers;
        out.uhelDeg      = sa / inliers;
        out.sirkaMm      = sw / inliers;
        out.pocetBodu    = (int)lroundf(sp / inliers);
    }
    return out;
}

// ============================================================================
//  Rychlý antikolizní LiDAR nárazník ("Bacha, nebouráš!") za jízdy
//  Kontroluje obdélníkový koridor před (nebo za) robotem o šířce ±halfWidthMm.
//  Vyžaduje min. 3 platné body s dostatečnou intenzitou, aby nereagoval na 1 šum.
// ============================================================================
inline bool jePrekazkaPredRobotem(const LidarPoint* pts, int count,
                                  float stopDistMm,
                                  float halfWidthMm = 145.0f,
                                  float* outMinY = nullptr) {
    int hits = 0;
    float minY = 9999.0f;
    for (int i = 0; i < count; i++) {
        if (pts[i].dist_mm < 130.0f || pts[i].intensity < 15) continue;
        if (pts[i].y >= 130.0f && pts[i].y <= stopDistMm && fabsf(pts[i].x) <= halfWidthMm) {
            hits++;
            if (pts[i].y < minY) minY = pts[i].y;
        }
    }
    if (outMinY) *outMinY = minY;
    return hits >= 3;
}

inline bool jePrekazkaZaRobotem(const LidarPoint* pts, int count,
                                float stopDistMm = 210.0f,
                                float halfWidthMm = 145.0f) {
    int hits = 0;
    for (int i = 0; i < count; i++) {
        if (pts[i].dist_mm < 130.0f || pts[i].intensity < 15) continue;
        if (pts[i].y <= -130.0f && pts[i].y >= -stopDistMm && fabsf(pts[i].x) <= halfWidthMm) {
            hits++;
        }
    }
    return hits >= 3;
}
