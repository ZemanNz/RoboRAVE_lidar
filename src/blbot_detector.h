#pragma once
#include <Arduino.h>
#include <math.h>
#include "d200_types.h"

// ============================================================================
//  blbot_detector.h
//  Jednoduchý detektor pro režim "Blbot" (větev mod_blby_robot):
//    - Žádná detekce hřiště, žádné bounding boxy, žádné kotvy, žádná mapa!
//    - Hledá krátké rovné panely stěn u svíček (170–470 mm) s dělením v rozích
//      (takže L-roh i U-box rozdělí na jednotlivé ~30 cm stěny)
//    - Odfiltruje dlouhé zdi místnosti i jejich kolineární úlomky
//    - Najde i izolované volné svíčky (14–90 mm)
//    - Při objíždění stěny do kruhu sleduje boční odstup + volnou svíčku
//
//  Souřadný systém (shodný s d200_types.h):
//    +X = doprava, +Y = dopředu, angle_deg: 0° dopředu, +90° doprava
// ============================================================================

namespace blbot {

static constexpr int MAX_SEG_CANDS  = 32;
static constexpr int MAX_OUT_WALLS  = 10;
static constexpr int MAX_OUT_ROOM   = 8;
static constexpr int MAX_OUT_CANDS  = 6;
static constexpr int MAX_SORT_PTS   = 1024;

struct DetectorConfig {
    float   minRangeMm       = 130.0f;
    float   maxRangeMm       = 2200.0f; // bezpečný limit bez IR senzorů
    uint8_t minIntensity     = 15;
    float   minWallLenMm     = 170.0f;
    float   maxWallLenMm     = 470.0f;
    float   maxWallFlatErrMm = 26.0f;
    float   splitDistMm      = 28.0f;   // dělení L-rohu / U-boxu v 90° zlomu
    float   soloMaxRangeMm   = 1650.0f;
    float   minCandleWidthMm = 14.0f;
    float   maxCandleWidthMm = 90.0f;
    float   candleCenterOff  = 20.0f;   // poloměr Ø 50 mm svíčky * 0.8
};

struct WallSeg {
    float   x1, y1, x2, y2;
    float   cx, cy;
    float   dx, dy;        // jednotkový směrový vektor úsečky
    float   lenMm;
    float   distMm;
    float   angDeg;        // relativní úhel středu (-180..+180, + = vpravo)
    float   maxErrMm;
    int     pts;
    bool    hasCorner;     // sousedí v ~90° rohu (L-roh / U-box!)
    bool    isRoomWall;    // dlouhá stěna místnosti / úlomek zdi (ignorovat)
    float   score;
};

struct CandleCand {
    float   x, y;          // odhadovaný střed svíčky
    float   distMm;
    float   angDeg;
    float   widthMm;
    int     pts;
    bool    isolated;
};

enum TargetType : uint8_t {
    TGT_NONE        = 0,
    TGT_WALL        = 1,
    TGT_SOLO_CANDLE = 2,
    TGT_CORNER      = 3   // Spojený L-roh (2 stěny) nebo U-box (3 stěny) se spočítaným úhlem nájezdu!
};

struct WallCorner {
    bool  valid      = false;
    bool  isU        = false; // true = 3 stěny (U-box), false = 2 stěny (L-roh)
    bool  onOpenSide = false; // true = stojíme na otevřené straně -> rovnou na nájezdový bod!
    float vx = 0.0f, vy = 0.0f;           // spojený vrchol rohu (u U-boxu střed zadní stěny)
    float candleX = 0.0f, candleY = 0.0f; // odhadovaný střed svíčky uvnitř L/U
    float wpX = 0.0f, wpY = 0.0f;         // ideální 45° (nebo 0° u U) nájezdový bod
    float dirX = 0.0f, dirY = 0.0f;       // jednotkový vektor do otevřené strany (od rohu ven)
    float distMm = 0.0f;
    float angDeg = 0.0f;
    int   wallA = -1, wallB = -1;
};

struct SideCheckResult {
    bool  candleFound;
    bool  wallBlocked;
    float sideDistMm;       // nejbližší bod v bočním sektoru (pro udržení poloměru oblouku)
    float sideNearestAng;
    float wallEdgeClearDeg; // úhlová rezerva od nejbližší hrany stěny (větší = lepší úhel!)
    float candleX, candleY;
    float candleDistMm;
    float candleAngDeg;     // relativní úhel (- = vlevo, + = vpravo)
    int   candlePts;
};

struct DetectionResult {
    WallSeg    walls[MAX_OUT_WALLS];
    int        wallCount = 0;

    WallSeg    roomWalls[MAX_OUT_ROOM];
    int        roomWallCount = 0;

    CandleCand candles[MAX_OUT_CANDS];
    int        candleCount = 0;

    WallCorner bestCorner;

    TargetType bestType = TGT_NONE;
    int        bestIdx  = -1; // index do walls[] nebo candles[]
    float      targetX  = 0.0f;
    float      targetY  = 0.0f;
    float      targetDistMm = 0.0f;
    float      targetAngDeg = 0.0f;
};

inline float wrap180(float a) {
    while (a > 180.0f)   a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

inline float norm360(float a) {
    while (a >= 360.0f) a -= 360.0f;
    while (a < 0.0f)    a += 360.0f;
    return a;
}

class BlbotDetector {
public:
    DetectorConfig cfg;

    DetectionResult process(const LidarPoint* pts, int count, bool preferForwardOnly = false) {
        DetectionResult res;
        _ptCount = 0;

    // 1. Sběr platných bodů v bezpečném dosahu (bez IR omezujeme maxRangeMm)
        for (int i = 0; i < count && _ptCount < MAX_SORT_PTS; ++i) {
            if (pts[i].dist_mm < cfg.minRangeMm || pts[i].dist_mm > cfg.maxRangeMm) continue;
            if (pts[i].intensity < cfg.minIntensity) continue;
            uint16_t aCd = (uint16_t)(norm360(pts[i].angle_deg) * 100.0f + 0.5f);
            if (aCd >= 36000) aCd = 0;
            _pts[_ptCount++] = {
                aCd,
                (uint16_t)lroundf(pts[i].dist_mm),
                (int16_t)lroundf(pts[i].x),
                (int16_t)lroundf(pts[i].y)
            };
        }
        if (_ptCount < 3) return res;

        // Seřazení podle úhlu [0..360)
        for (int i = 1; i < _ptCount; ++i) {
            SortPt key = _pts[i];
            int j = i - 1;
            while (j >= 0 && _pts[j].angCd > key.angCd) {
                _pts[j + 1] = _pts[j];
                --j;
            }
            _pts[j + 1] = key;
        }

        // 2. Shlukování sousedních bodů s adaptivním prahem + přechod přes 360°->0°
        int clStart[MAX_SEG_CANDS * 2];
        int clEnd[MAX_SEG_CANDS * 2];
        int clCount = 0;

        int s = 0;
        for (int i = 1; i <= _ptCount; ++i) {
            bool cont = false;
            if (i < _ptCount) {
                float d = hypotf((float)(_pts[i].x - _pts[i - 1].x), (float)(_pts[i].y - _pts[i - 1].y));
                float thr = 52.0f + 0.012f * (0.5f * ((float)_pts[i].dist + (float)_pts[i - 1].dist));
                if (d <= thr) cont = true;
            }
            if (!cont) {
                if (clCount < MAX_SEG_CANDS * 2) {
                    clStart[clCount] = s;
                    clEnd[clCount]   = i - 1;
                    clCount++;
                }
                s = i;
            }
        }

        // Sloučení prvního a posledního shluku přes hranici 360°->0°
        bool wrapMerged = false;
        int wrapCount = 0;
        if (clCount >= 2) {
            const SortPt& pLast  = _pts[clEnd[clCount - 1]];
            const SortPt& pFirst = _pts[clStart[0]];
            float dWrap = hypotf((float)(pLast.x - pFirst.x), (float)(pLast.y - pFirst.y));
            float thrWrap = 52.0f + 0.012f * (0.5f * ((float)pLast.dist + (float)pFirst.dist));
            if (dWrap <= thrWrap) {
                wrapMerged = true;
                int nTail = clEnd[clCount - 1] - clStart[clCount - 1] + 1;
                int nHead = clEnd[0] - clStart[0] + 1;
                if (nTail + nHead <= MAX_SORT_PTS) {
                    for (int k = clStart[clCount - 1]; k <= clEnd[clCount - 1]; ++k) {
                        _wrapBuf[wrapCount++] = _pts[k];
                    }
                    for (int k = clStart[0]; k <= clEnd[0]; ++k) {
                        _wrapBuf[wrapCount++] = _pts[k];
                    }
                }
            }
        }

        // 3. Split-and-Fit (rozdělí L-rohy a U-boxy na rovné úsečky)
        _segCount = 0;
        _candCount = 0;

        if (wrapMerged && wrapCount >= 2) {
            splitAndClassify(_wrapBuf, 0, wrapCount - 1, 0);
        }
        int cFrom = wrapMerged ? 1 : 0;
        int cTo   = wrapMerged ? clCount - 1 : clCount;
        for (int c = cFrom; c < cTo; ++c) {
            splitAndClassify(_pts, clStart[c], clEnd[c], 0);
        }

        // 4. Rozlišení krátkých panelů svíček vs. dlouhých zdí místnosti a L/U rohů
        for (int i = 0; i < _segCount; ++i) {
            WallSeg& a = _segs[i];
            if (a.lenMm > cfg.maxWallLenMm) {
                a.isRoomWall = true;
                continue;
            }
            if (a.lenMm < cfg.minWallLenMm || a.maxErrMm > cfg.maxWallFlatErrMm || a.pts < 4) {
                continue;
            }

            // Zkontroluj vztah ke všem ostatním delším segmentům
            for (int j = 0; j < _segCount; ++j) {
                if (i == j) continue;
                const WallSeg& b = _segs[j];
                if (b.lenMm < 95.0f || b.pts < 3) continue;

                float endGap = minEndpointDist(a, b);
                if (endGap > 280.0f) continue;

                float dot = fabsf(a.dx * b.dx + a.dy * b.dy);
                if (dot >= 0.90f) {
                    // Téměř rovnoběžné — zkontroluj, jestli leží na stejné přímce (úlomek zdi místnosti!)
                    float perpB = fabsf(-(b.cx - a.cx) * a.dy + (b.cy - a.cy) * a.dx);
                    if (perpB <= 42.0f) {
                        // Celkový rozsah promítnutý na přímku a
                        float t1 = (b.x1 - a.cx) * a.dx + (b.y1 - a.cy) * a.dy;
                        float t2 = (b.x2 - a.cx) * a.dx + (b.y2 - a.cy) * a.dy;
                        float minT = fminf(-0.5f * a.lenMm, fminf(t1, t2));
                        float maxT = fmaxf( 0.5f * a.lenMm, fmaxf(t1, t2));
                        if (maxT - minT > 520.0f) {
                            a.isRoomWall = true;
                            break;
                        }
                    }
                } else if (dot <= 0.55f && endGap <= 135.0f) {
                    // Úhel cca 57°–123° těsně u konce = L-ROH nebo U-BOX!
                    a.hasCorner = true;
                }
            }
        }

        // Vyexportuj zdi svíček i zdi místnosti (pro vizualizér)
        for (int i = 0; i < _segCount; ++i) {
            const WallSeg& seg = _segs[i];
            if (seg.isRoomWall) {
                if (res.roomWallCount < MAX_OUT_ROOM) {
                    res.roomWalls[res.roomWallCount++] = seg;
                }
            } else if (seg.lenMm >= cfg.minWallLenMm && seg.lenMm <= cfg.maxWallLenMm &&
                       seg.maxErrMm <= cfg.maxWallFlatErrMm && seg.pts >= 4) {
                if (res.wallCount < MAX_OUT_WALLS) {
                    res.walls[res.wallCount++] = seg;
                }
            }
        }

        // 5. Izolované volné svíčky (ověř, že nejsou nalepené na jiné dlouhé stěně)
        for (int i = 0; i < _candCount && res.candleCount < MAX_OUT_CANDS; ++i) {
            CandleCand c = _cands[i];
            if (c.distMm > cfg.soloMaxRangeMm) continue;
            // Svíčka musí být dál od jiných velkých segmentů (stěnovou svíčku najdeme přes objíždění stěny)
            bool nearWall = false;
            for (int j = 0; j < _segCount; ++j) {
                if (_segs[j].lenMm < 120.0f) continue;
                float d = pointToSegDist(c.x, c.y, _segs[j]);
                if (d < 170.0f) {
                    nearWall = true;
                    break;
                }
            }
            c.isolated = !nearWall;
            if (c.isolated) {
                res.candles[res.candleCount++] = c;
            }
        }

        // 5b. Spojení dvojic kolmých stěn do L-rohu (příp. 3 stěn do U-boxu) + výpočet 45° nájezdu!
        res.bestCorner = detectBestCorner(res, preferForwardOnly);

        // 6. Výběr nejlepšího cíle (BEZ paměti souřadnic!):
        //    Priorita 1: blízká jasná volná svíčka (< 1,1 m vpředu)
        //    Priorita 2: spojený L-roh / U-box (známe přesný úhel nájezdu!)
        //    Priorita 3: samostatná stěna 17–47 cm
        float bestWallScore = 1e9f;
        int bestWallIdx = -1;
        for (int i = 0; i < res.wallCount; ++i) {
            WallSeg& w = res.walls[i];
            if (preferForwardOnly && fabsf(w.angDeg) > 90.0f) continue;
            // Mírná penalizace pro směr přímo za zády (>135°), odkud jsme právě přijeli!
            float backPenalty = (fabsf(w.angDeg) > 135.0f) ? 650.0f : 0.0f;
            float sidePenalty = fabsf(w.angDeg) * 2.2f;
            float cornerBonus = w.hasCorner ? -140.0f : 0.0f;
            // Ideální délka panelu je ~300 mm
            float lenPenalty  = fabsf(w.lenMm - 300.0f) * 0.4f;
            w.score = w.distMm + sidePenalty + backPenalty + lenPenalty + cornerBonus;
            if (w.score < bestWallScore) {
                bestWallScore = w.score;
                bestWallIdx = i;
            }
        }

        float bestSoloScore = 1e9f;
        int bestSoloIdx = -1;
        for (int i = 0; i < res.candleCount; ++i) {
            const CandleCand& c = res.candles[i];
            if (preferForwardOnly && fabsf(c.angDeg) > 90.0f) continue;
            float backPenalty = (fabsf(c.angDeg) > 135.0f) ? 650.0f : 0.0f;
            float sc = c.distMm + fabsf(c.angDeg) * 2.0f + backPenalty;
            if (sc < bestSoloScore) {
                bestSoloScore = sc;
                bestSoloIdx = i;
            }
        }

        bool useCorner = res.bestCorner.valid &&
                         (!preferForwardOnly || fabsf(res.bestCorner.angDeg) <= 90.0f);

        // Dobrý blízký kulatý shluk (volnou svíčku) sfoukneme hned přednostně!
        bool takeSoloFirst = (bestSoloIdx >= 0) &&
                             ((bestWallIdx < 0 && !useCorner) ||
                              (res.candles[bestSoloIdx].distMm < 1100.0f &&
                               res.candles[bestSoloIdx].pts >= 3 &&
                               fabsf(res.candles[bestSoloIdx].angDeg) <= 90.0f));

        if (takeSoloFirst) {
            const CandleCand& c = res.candles[bestSoloIdx];
            res.bestType     = TGT_SOLO_CANDLE;
            res.bestIdx      = bestSoloIdx;
            res.targetX      = c.x;
            res.targetY      = c.y;
            res.targetDistMm = c.distMm;
            res.targetAngDeg = c.angDeg;
        } else if (useCorner) {
            const WallCorner& lc = res.bestCorner;
            res.bestType     = TGT_CORNER;
            res.bestIdx      = lc.wallA;
            // Na otevřené straně jedeme rovnou na 45° nájezdový bod, zezadu ke vrcholu rohu!
            res.targetX      = lc.onOpenSide ? lc.wpX : lc.vx;
            res.targetY      = lc.onOpenSide ? lc.wpY : lc.vy;
            res.targetDistMm = hypotf(res.targetX, res.targetY);
            res.targetAngDeg = atan2f(res.targetX, res.targetY) * 180.0f / (float)M_PI;
        } else if (bestWallIdx >= 0) {
            const WallSeg& w = res.walls[bestWallIdx];
            res.bestType     = TGT_WALL;
            res.bestIdx      = bestWallIdx;
            res.targetX      = w.cx;
            res.targetY      = w.cy;
            res.targetDistMm = w.distMm;
            res.targetAngDeg = w.angDeg;
        }

        return res;
    }

    // Kontrola boku při plynulém objíždění stěny do kruhu:
    //   orbitSide = -1 -> střed kruhu je VLEVO  (kontroluje úhly [-135° .. -45°])
    //   orbitSide = +1 -> střed kruhu je VPRAVO (kontroluje úhly [+45° .. +135°])
    SideCheckResult checkSideForOrbit(const LidarPoint* pts, int count, int8_t orbitSide,
                                      float maxRangeMm = 900.0f) {
        SideCheckResult out = {};
        out.sideDistMm = 9999.0f;
        out.candleDistMm = 9999.0f;
        out.wallEdgeClearDeg = 0.0f;

        float sideSign = (orbitSide >= 0) ? 1.0f : -1.0f;
        int sc = 0;

        for (int i = 0; i < count && sc < MAX_SORT_PTS; ++i) {
            if (pts[i].dist_mm < cfg.minRangeMm || pts[i].dist_mm > maxRangeMm) continue;
            if (pts[i].intensity < cfg.minIntensity) continue;
            float rel = wrap180(pts[i].angle_deg);
            float sideAng = rel * sideSign; // +40..+140 = požadovaná strana
            if (sideAng >= 40.0f && sideAng <= 140.0f) {
                _pts[sc++] = {
                    (uint16_t)lroundf(sideAng * 100.0f),
                    (uint16_t)lroundf(pts[i].dist_mm),
                    (int16_t)lroundf(pts[i].x),
                    (int16_t)lroundf(pts[i].y)
                };
                if (sideAng >= 60.0f && sideAng <= 122.0f && pts[i].dist_mm < out.sideDistMm) {
                    out.sideDistMm     = pts[i].dist_mm;
                    out.sideNearestAng = rel;
                }
            }
        }
        if (sc < 3) return out;

        // Seřadit podle sideAng (od 40° do 140°) — sdílí buffer _pts (šetří 8 KB RAM!)
        for (int i = 1; i < sc; ++i) {
            SortPt key = _pts[i];
            int j = i - 1;
            while (j >= 0 && _pts[j].angCd > key.angCd) {
                _pts[j + 1] = _pts[j];
                --j;
            }
            _pts[j + 1] = key;
        }

        // Uložit široké stěnové shluky pro kontrolu zákrytu
        struct WallSpan { float minAng, maxAng, minDist; };
        WallSpan wSpans[12];
        int wCnt = 0;

        CandleCand bestC = {};
        bool foundC = false;

        int st = 0;
        for (int i = 1; i <= sc; ++i) {
            bool cont = false;
            if (i < sc) {
                float d = hypotf((float)(_pts[i].x - _pts[i - 1].x), (float)(_pts[i].y - _pts[i - 1].y));
                if (d <= 55.0f) cont = true;
            }
            if (!cont) {
                int en = i - 1;
                int n  = en - st + 1;
                if (n >= 2) {
                    float w = hypotf((float)(_pts[en].x - _pts[st].x), (float)(_pts[en].y - _pts[st].y));
                    float minD = 9999.0f;
                    float sx = 0.0f, sy = 0.0f;
                    for (int k = st; k <= en; ++k) {
                        sx += (float)_pts[k].x;
                        sy += (float)_pts[k].y;
                        if ((float)_pts[k].dist < minD) minD = (float)_pts[k].dist;
                    }
                    if (w > 90.0f && n >= 4) {
                        if (wCnt < 12) {
                            wSpans[wCnt++] = {_pts[st].angCd * 0.01f, _pts[en].angCd * 0.01f, minD};
                        }
                    } else if (w >= 10.0f && w <= 85.0f && (n >= 3 || (minD > 650.0f && n >= 2))) {
                        float mx = sx / n;
                        float my = sy / n;
                        float dp = hypotf(mx, my);
                        float cx = mx + (dp > 1.0f ? (mx / dp) * cfg.candleCenterOff : 0.0f);
                        float cy = my + (dp > 1.0f ? (my / dp) * cfg.candleCenterOff : 0.0f);
                        float dc = dp + cfg.candleCenterOff;
                        float angAbs = atan2f(cx, cy) * 180.0f / (float)M_PI;
                        float sideAngC = angAbs * sideSign;
                        // Svíčku bereme v dobrém bočním okně (62°..118°), kolmo na robota!
                        if (sideAngC >= 62.0f && sideAngC <= 118.0f && dc <= 820.0f) {
                            if (!foundC || dc < bestC.distMm) {
                                foundC = true;
                                bestC.x = cx;
                                bestC.y = cy;
                                bestC.distMm = dc;
                                bestC.angDeg = angAbs;
                                bestC.widthMm = w;
                                bestC.pts = n;
                            }
                        }
                    }
                }
                st = i;
            }
        }

        if (wCnt > 0 && !foundC) {
            out.wallBlocked = true;
        }
        if (foundC) {
            float cSideAng = bestC.angDeg * sideSign;
            bool occluded = false;
            float minEdgeGap = 90.0f;
            for (int w = 0; w < wCnt; ++w) {
                if (wSpans[w].minDist < bestC.distMm + 50.0f) {
                    if (cSideAng >= wSpans[w].minAng - 10.0f &&
                        cSideAng <= wSpans[w].maxAng + 10.0f &&
                        wSpans[w].minDist < bestC.distMm + 25.0f) {
                        occluded = true;
                        minEdgeGap = 0.0f;
                        break;
                    }
                    float g1 = fabsf(cSideAng - wSpans[w].minAng);
                    float g2 = fabsf(cSideAng - wSpans[w].maxAng);
                    float g = fminf(g1, g2);
                    if (g < minEdgeGap) minEdgeGap = g;
                }
            }
            out.wallBlocked = occluded;
            out.wallEdgeClearDeg = minEdgeGap;
            if (!occluded) {
                out.candleFound  = true;
                out.candleX      = bestC.x;
                out.candleY      = bestC.y;
                out.candleDistMm = bestC.distMm;
                out.candleAngDeg = bestC.angDeg;
                out.candlePts    = bestC.pts;
            }
        }
        return out;
    }

private:
    struct SortPt {
        uint16_t angCd; // 0.01° [0..35999]
        uint16_t dist;  // mm
        int16_t  x;     // mm
        int16_t  y;     // mm
    }; // jen 8 B na bod -> polovina RAM!

    SortPt     _pts[MAX_SORT_PTS];
    SortPt     _wrapBuf[MAX_SORT_PTS];
    int        _ptCount = 0;

    WallSeg    _segs[MAX_SEG_CANDS];
    int        _segCount = 0;

    CandleCand _cands[MAX_OUT_CANDS * 2];
    int        _candCount = 0;

    static float pointToSegDist(float px, float py, const WallSeg& s) {
        float vx = s.x2 - s.x1;
        float vy = s.y2 - s.y1;
        float len2 = vx * vx + vy * vy;
        if (len2 < 1e-4f) return hypotf(px - s.x1, py - s.y1);
        float t = ((px - s.x1) * vx + (py - s.y1) * vy) / len2;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        float qx = s.x1 + t * vx;
        float qy = s.y1 + t * vy;
        return hypotf(px - qx, py - qy);
    }

    static float minEndpointDist(const WallSeg& a, const WallSeg& b) {
        float d1 = hypotf(a.x1 - b.x1, a.y1 - b.y1);
        float d2 = hypotf(a.x1 - b.x2, a.y1 - b.y2);
        float d3 = hypotf(a.x2 - b.x1, a.y2 - b.y1);
        float d4 = hypotf(a.x2 - b.x2, a.y2 - b.y2);
        return fminf(fminf(d1, d2), fminf(d3, d4));
    }

    // Spojí dvojici blízkých kolmých stěn do L-rohu (příp. 3 do U-boxu) a spočítá osu 45° nájezdu
    static WallCorner detectBestCorner(const DetectionResult& res, bool preferForwardOnly) {
        WallCorner best;
        float bestScore = 1e9f;

        for (int i = 0; i < res.wallCount; ++i) {
            for (int j = i + 1; j < res.wallCount; ++j) {
                const WallSeg& a = res.walls[i];
                const WallSeg& b = res.walls[j];
                float dot = fabsf(a.dx * b.dx + a.dy * b.dy);
                if (dot > 0.55f) continue; // není ~90° roh

                // Najdi nejbližší dvojici koncových bodů = vrchol L-rohu
                float ax[2] = {a.x1, a.x2}, ay[2] = {a.y1, a.y2};
                float bx[2] = {b.x1, b.x2}, by[2] = {b.y1, b.y2};
                int ai = 0, bi = 0;
                float minD = 1e9f;
                for (int p = 0; p < 2; ++p) {
                    for (int q = 0; q < 2; ++q) {
                        float d = hypotf(ax[p] - bx[q], ay[p] - by[q]);
                        if (d < minD) { minD = d; ai = p; bi = q; }
                    }
                }
                if (minD > 140.0f) continue;

                float vx = 0.5f * (ax[ai] + bx[bi]);
                float vy = 0.5f * (ay[ai] + by[bi]);
                float distV = hypotf(vx, vy);
                float angV  = atan2f(vx, vy) * 180.0f / (float)M_PI;
                if (preferForwardOnly && fabsf(angV) > 90.0f) continue;

                // Vektory jdoucí od vrcholu V podél obou stěn
                float uax = ax[1 - ai] - vx, uay = ay[1 - ai] - vy;
                float ubx = bx[1 - bi] - vx, uby = by[1 - bi] - vy;
                float la = hypotf(uax, uay), lb = hypotf(ubx, uby);
                if (la < 90.0f || lb < 90.0f) continue;
                uax /= la; uay /= la;
                ubx /= lb; uby /= lb;

                // Osa vnitřního 45° rohu (směrem DO otevřeného prostoru kolem svíčky)
                float sx = uax + ubx, sy = uay + uby;
                float sl = hypotf(sx, sy);
                if (sl < 0.25f) continue;
                float bxDir = sx / sl, byDir = sy / sl;

                WallCorner c;
                c.valid = true;
                c.isU = false;
                c.vx = vx;
                c.vy = vy;
                c.dirX = bxDir;
                c.dirY = byDir;
                // Svíčka sedí uvnitř L-rohu ~215 mm od vrcholu podél osy 45°; nájezdový bod 580 mm!
                c.candleX = vx + bxDir * 215.0f;
                c.candleY = vy + byDir * 215.0f;
                c.wpX     = vx + bxDir * 580.0f;
                c.wpY     = vy + byDir * 580.0f;
                c.wallA   = i;
                c.wallB   = j;

                // Zkontroluj 3. stěnu pro U-box (tvoří další ~90° roh s wallA nebo wallB)
                for (int k = 0; k < res.wallCount; ++k) {
                    if (k == i || k == j) continue;
                    const WallSeg& w3 = res.walls[k];
                    bool touchA = minEndpointDist(a, w3) <= 140.0f && fabsf(a.dx * w3.dx + a.dy * w3.dy) <= 0.55f;
                    bool touchB = minEndpointDist(b, w3) <= 140.0f && fabsf(b.dx * w3.dx + b.dy * w3.dy) <= 0.55f;
                    if (touchA || touchB) {
                        const WallSeg& mid  = touchA ? a : b;
                        const WallSeg& side1 = touchA ? b : a;
                        // Osa otevření U-boxu jde rovnoběžně s boční stěnou směrem od střední stěny
                        float ox = side1.cx - mid.cx, oy = side1.cy - mid.cy;
                        float sideDot = ox * side1.dx + oy * side1.dy;
                        float ux = (sideDot >= 0.0f) ? side1.dx : -side1.dx;
                        float uy = (sideDot >= 0.0f) ? side1.dy : -side1.dy;
                        c.isU     = true;
                        c.vx      = mid.cx;
                        c.vy      = mid.cy;
                        c.dirX    = ux;
                        c.dirY    = uy;
                        c.candleX = mid.cx + ux * 155.0f;
                        c.candleY = mid.cy + uy * 155.0f;
                        c.wpX     = mid.cx + ux * 540.0f;
                        c.wpY     = mid.cy + uy * 540.0f;
                        break;
                    }
                }

                // Jsme už na otevřené straně rohu? (robot je v (0,0), vektor od rohu k robotovi je (-vx,-vy))
                float toRobDot = (-vx) * c.dirX + (-vy) * c.dirY;
                c.onOpenSide = (toRobDot > (c.isU ? 120.0f : 40.0f));
                c.distMm = distV;
                c.angDeg = angV;

                float backPen  = (fabsf(angV) > 135.0f) ? 650.0f : 0.0f;
                float openBonus = c.onOpenSide ? -180.0f : 0.0f;
                float uBonus    = c.isU ? -120.0f : 0.0f;
                float sc = distV + fabsf(angV) * 2.0f + backPen + openBonus + uBonus;
                if (sc < bestScore) {
                    bestScore = sc;
                    best = c;
                }
            }
        }
        return best;
    }

    void fitSegment(const SortPt* arr, int st, int en, WallSeg& seg) {
        int n = en - st + 1;
        float mx = 0.0f, my = 0.0f;
        for (int i = st; i <= en; ++i) {
            mx += arr[i].x;
            my += arr[i].y;
        }
        mx /= n;
        my /= n;

        // 2x2 kovarianční matice -> hlavní osa (ortogonální nejmenší čtverce)
        float cxx = 0.0f, cyy = 0.0f, cxy = 0.0f;
        for (int i = st; i <= en; ++i) {
            float dx = arr[i].x - mx;
            float dy = arr[i].y - my;
            cxx += dx * dx;
            cyy += dy * dy;
            cxy += dx * dy;
        }
        float theta = 0.5f * atan2f(2.0f * cxy, cxx - cyy);
        float ux = cosf(theta);
        float uy = sinf(theta);

        float minT = 1e9f, maxT = -1e9f, maxErr = 0.0f;
        for (int i = st; i <= en; ++i) {
            float dx = arr[i].x - mx;
            float dy = arr[i].y - my;
            float t = dx * ux + dy * uy;
            float e = fabsf(-dx * uy + dy * ux);
            if (t < minT) minT = t;
            if (t > maxT) maxT = t;
            if (e > maxErr) maxErr = e;
        }

        seg.x1 = mx + minT * ux;
        seg.y1 = my + minT * uy;
        seg.x2 = mx + maxT * ux;
        seg.y2 = my + maxT * uy;
        seg.cx = mx + 0.5f * (minT + maxT) * ux;
        seg.cy = my + 0.5f * (minT + maxT) * uy;
        seg.dx = ux;
        seg.dy = uy;
        seg.lenMm = maxT - minT;
        seg.distMm = hypotf(seg.cx, seg.cy);
        seg.angDeg = atan2f(seg.cx, seg.cy) * 180.0f / (float)M_PI;
        seg.maxErrMm = maxErr;
        seg.pts = n;
        seg.hasCorner = false;
        seg.isRoomWall = false;
        seg.score = 0.0f;
    }

    void splitAndClassify(const SortPt* arr, int st, int en, int depth) {
        int n = en - st + 1;
        if (n < 2) return;

        // Nejdřív zkontroluj malý kompaktní shluk (kandidát na svíčku)
        float chord = hypotf(arr[en].x - arr[st].x, arr[en].y - arr[st].y);
        if (n <= 40 && chord >= cfg.minCandleWidthMm && chord <= cfg.maxCandleWidthMm) {
            float mx = 0.0f, my = 0.0f;
            for (int i = st; i <= en; ++i) {
                mx += arr[i].x;
                my += arr[i].y;
            }
            mx /= n;
            my /= n;
            float dp = hypotf(mx, my);
            if ((n >= 3 || (dp > 700.0f && n >= 2)) && _candCount < MAX_OUT_CANDS * 2) {
                float cx = mx + (dp > 1.0f ? (mx / dp) * cfg.candleCenterOff : 0.0f);
                float cy = my + (dp > 1.0f ? (my / dp) * cfg.candleCenterOff : 0.0f);
                CandleCand& c = _cands[_candCount++];
                c.x = cx;
                c.y = cy;
                c.distMm = dp + cfg.candleCenterOff;
                c.angDeg = atan2f(cx, cy) * 180.0f / (float)M_PI;
                c.widthMm = chord;
                c.pts = n;
                c.isolated = false;
                return;
            }
        }

        if (n < 4 || depth > 5) return;

        // Najdi bod s největší kolmou vzdáleností od spojnice konců (ostré dělení L-rohu / U-boxu!)
        float vx = arr[en].x - arr[st].x;
        float vy = arr[en].y - arr[st].y;
        float vlen = hypotf(vx, vy);
        float maxD = 0.0f;
        int splitIdx = -1;

        if (vlen > 1.0f) {
            float nx = -vy / vlen;
            float ny =  vx / vlen;
            for (int i = st + 1; i < en; ++i) {
                float d = fabsf((arr[i].x - arr[st].x) * nx + (arr[i].y - arr[st].y) * ny);
                if (d > maxD) {
                    maxD = d;
                    splitIdx = i;
                }
            }
        } else {
            // Uzavřený tvar / ostré U -> děl v nejvzdálenějším bodě
            for (int i = st + 1; i < en; ++i) {
                float d = hypotf(arr[i].x - arr[st].x, arr[i].y - arr[st].y);
                if (d > maxD) {
                    maxD = d;
                    splitIdx = i;
                }
            }
        }

        if (maxD > cfg.splitDistMm && splitIdx > st && splitIdx < en) {
            splitAndClassify(arr, st, splitIdx, depth + 1);
            splitAndClassify(arr, splitIdx, en, depth + 1);
            return;
        }

        if (_segCount < MAX_SEG_CANDS) {
            WallSeg seg;
            fitSegment(arr, st, en, seg);
            if (seg.lenMm >= 90.0f) {
                _segs[_segCount++] = seg;
            }
        }
    }
};

} // namespace blbot
