#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "field_detector.h"

#ifdef ARDUINO
#include "d200_types.h"
#endif

// =============================================================================
//  unified_candle_tracker.h — 1:1 C++ port ověřené detekce z field_viz.py + pipeline_viz.py
//
//  Obsahuje:
//    1. InsideCandleExtractor:
//       - Shlukování vyčištěných bodů uvnitř pole -> TOP 4 bounding boxy
//       - RANSAC + PCA stěny (až 490 mm, max_gap 150 mm, min_pts 4)
//       - Přicvaknutí L-rohu k průsečíku (corner_gap = 0 mm)
//       - Tvarový a izolační filtr svíčky (nikdy ve stěně, min_dw >= 72 mm)
//       - Bezpečný odhad zastíněné svíčky uvnitř pole
//    2. UnifiedAnchorTracker:
//       - Max 4 kotvy (středy boxů v souřadnicích pole)
//       - 2D rigidní lokalizace podle kotev + kontrola neprotínání zdí
//       - Pravidlo "zblízka vidíme líp" + trvalé potvrzení L-rohu (>= 3 zásahy)
//       - Tvrdý invariant: žádná stěna < 68 mm od svíčky
//       - Nájezdová šipka (38 -> 20 cm) vždy přepočítaná na správnou stranu svíčky
// =============================================================================

namespace uct {

static constexpr float WAYPOINT_DIST_MM = 380.0f;
static constexpr float APPROACH_END_MM  = 200.0f;
static constexpr float CANDLE_EDGE_MIN  = 210.0f;
static constexpr float MIN_CANDLE_SEP   = 560.0f;
static constexpr int   MAX_BOXES        = 4;
static constexpr int   MAX_IN_PTS       = 480;
static constexpr int   MAX_BANS         = 8;

struct UWall {
    float x1, y1, x2, y2;
    float length_mm;
    float angle_deg; // [0, 180)
};

struct UTarget {
    int id = 0;
    uint8_t type = 0; // 0=SOLO, 1=WALL, 2=CORNER
    float candle_x = 0.0f, candle_y = 0.0f; // v souřadnicích aktuálního robota
    float field_x  = 0.0f, field_y  = 0.0f; // v souřadnicích pole
    bool  candle_seen = false;
    int   wall_count = 0;
    UWall walls[2];
    float wp_x = 0.0f, wp_y = 0.0f;
    float end_x = 0.0f, end_y = 0.0f;
    float box_min_x = 0.0f, box_max_x = 0.0f;
    float box_min_y = 0.0f, box_max_y = 0.0f;
    int   point_count = 0;
    int   hits = 1;
};

struct UBox {
    float cx, cy;
    float min_x, max_x, min_y, max_y;
    float span_mm;
    int   point_count;
    int16_t idx_start;
    int16_t idx_count;
};

static inline float pointToSegDist(float px, float py, float x1, float y1, float x2, float y2) {
    float dx = x2 - x1, dy = y2 - y1;
    float l2 = dx * dx + dy * dy;
    if (l2 < 1e-6f) return hypotf(px - x1, py - y1);
    float t = ((px - x1) * dx + (py - y1) * dy) / l2;
    if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;
    return hypotf(px - (x1 + t * dx), py - (y1 + t * dy));
}

static inline bool lineIntersection(float x1, float y1, float x2, float y2,
                                    float x3, float y3, float x4, float y4,
                                    float& ox, float& oy) {
    float denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
    if (fabsf(denom) < 1e-4f) return false;
    float a = x1 * y2 - y1 * x2;
    float b = x3 * y4 - y3 * x4;
    ox = (a * (x3 - x4) - (x1 - x2) * b) / denom;
    oy = (a * (y3 - y4) - (y1 - y2) * b) / denom;
    return true;
}

static inline bool pcaFitWall(const float* px, const float* py, const int16_t* idxs, int n, UWall& out, float& rmseOut) {
    if (n < 3) return false;
    float mx = 0.0f, my = 0.0f;
    for (int i = 0; i < n; ++i) { mx += px[idxs[i]]; my += py[idxs[i]]; }
    mx /= n; my /= n;
    float sxx = 0.0f, sxy = 0.0f, syy = 0.0f;
    for (int i = 0; i < n; ++i) {
        float dx = px[idxs[i]] - mx, dy = py[idxs[i]] - my;
        sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
    }
    float th = 0.5f * atan2f(2.0f * sxy, sxx - syy);
    float ux = cosf(th), uy = sinf(th);
    float nx = -uy, ny = ux;
    float minT = 1e9f, maxT = -1e9f, errSq = 0.0f;
    for (int i = 0; i < n; ++i) {
        float dx = px[idxs[i]] - mx, dy = py[idxs[i]] - my;
        float t = dx * ux + dy * uy;
        float e = dx * nx + dy * ny;
        if (t < minT) minT = t;
        if (t > maxT) maxT = t;
        errSq += e * e;
    }
    out.x1 = mx + minT * ux; out.y1 = my + minT * uy;
    out.x2 = mx + maxT * ux; out.y2 = my + maxT * uy;
    out.length_mm = maxT - minT;
    out.angle_deg = fd::normAngle180(th * fd::FD_RAD2DEG);
    rmseOut = sqrtf(errSq / n);
    return true;
}

// =============================================================================
//  1. InsideCandleExtractor — stěny, L-rohy, svíčky a nájezdové šipky uvnitř pole
// =============================================================================
class InsideCandleExtractor {
public:
    float edgeMinMm  = CANDLE_EDGE_MIN;
    float minSepMm   = MIN_CANDLE_SEP;
    float clusterRMm = 245.0f;

    // Extrahuje max 4 cíle z vyčištěných bodů uvnitř pole (souřadnice aktuálního robota)
    int extract(
        const float* inX, const float* inY, int nIn,
        const fd::FieldFit& curFit,
        UTarget* outTargets, int maxOut,
        UBox* outBoxes = nullptr, int* outBoxCount = nullptr
    ) {
        if (outBoxCount) *outBoxCount = 0;
        if (!curFit.valid || nIn < 2 || maxOut <= 0) return 0;

        int n = std::min(nIn, MAX_IN_PTS);
        memcpy(px_, inX, n * sizeof(float));
        memcpy(py_, inY, n * sizeof(float));

        // 1. BFS shlukování čistých vnitřních bodů
        memset(vis_, 0, n);
        int rawN = 0;
        int poolTop = 0;
        float r2 = clusterRMm * clusterRMm;

        for (int a = 0; a < n && rawN < 24; ++a) {
            if (vis_[a]) continue;
            int qh = 0, qt = 0;
            q_[qt++] = (int16_t)a;
            vis_[a] = 1;
            int startTop = poolTop;
            while (qh < qt) {
                int cur = q_[qh++];
                if (poolTop < MAX_IN_PTS) pool_[poolTop++] = (int16_t)cur;
                float cx0 = px_[cur], cy0 = py_[cur];
                for (int b = 0; b < n; ++b) {
                    if (vis_[b]) continue;
                    float dx = px_[b] - cx0, dy = py_[b] - cy0;
                    if (dx * dx + dy * dy <= r2) {
                        vis_[b] = 1;
                        q_[qt++] = (int16_t)b;
                    }
                }
            }
            int cnt = poolTop - startTop;
            if (cnt < 2) { poolTop = startTop; continue; }
            float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f, sx = 0.0f, sy = 0.0f;
            for (int k = 0; k < cnt; ++k) {
                float x = px_[pool_[startTop + k]], y = py_[pool_[startTop + k]];
                sx += x; sy += y;
                if (x < minX) minX = x;
                if (x > maxX) maxX = x;
                if (y < minY) minY = y;
                if (y > maxY) maxY = y;
            }
            float span = hypotf(maxX - minX, maxY - minY);
            if (span > 680.0f) { poolTop = startTop; continue; }
            rawBoxes_[rawN++] = {sx / cnt, sy / cnt, minX, maxX, minY, maxY, span, cnt, (int16_t)startTop, (int16_t)cnt};
        }

        // 2. Dopárování blízkých částí téhož cíle (svíčka + deska / 2 desky)
        float pairMaxD = std::min(350.0f, minSepMm * 0.78f);
        uint8_t merged[24];
        memset(merged, 0, rawN);
        int boxN = 0;
        int mPoolTop = 0;

        for (int i = 0; i < rawN && boxN < 24; ++i) {
            if (merged[i]) continue;
            int st = mPoolTop;
            auto appendBox = [&](const UBox& b) {
                for (int k = 0; k < b.idx_count && mPoolTop < MAX_IN_PTS; ++k) {
                    mPool_[mPoolTop++] = pool_[b.idx_start + k];
                }
            };
            appendBox(rawBoxes_[i]);
            for (int j = i + 1; j < rawN; ++j) {
                if (merged[j]) continue;
                float dc = hypotf(rawBoxes_[i].cx - rawBoxes_[j].cx, rawBoxes_[i].cy - rawBoxes_[j].cy);
                if (dc <= pairMaxD) {
                    float mnX = std::min(rawBoxes_[i].min_x, rawBoxes_[j].min_x);
                    float mxX = std::max(rawBoxes_[i].max_x, rawBoxes_[j].max_x);
                    float mnY = std::min(rawBoxes_[i].min_y, rawBoxes_[j].min_y);
                    float mxY = std::max(rawBoxes_[i].max_y, rawBoxes_[j].max_y);
                    if (hypotf(mxX - mnX, mxY - mnY) <= 620.0f) {
                        appendBox(rawBoxes_[j]);
                        merged[j] = 1;
                    }
                }
            }
            int cnt = mPoolTop - st;
            float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f, sx = 0.0f, sy = 0.0f;
            for (int k = 0; k < cnt; ++k) {
                float x = px_[mPool_[st + k]], y = py_[mPool_[st + k]];
                sx += x; sy += y;
                if (x < minX) minX = x;
                if (x > maxX) maxX = x;
                if (y < minY) minY = y;
                if (y > maxY) maxY = y;
            }
            boxes_[boxN++] = {sx / cnt, sy / cnt, minX, maxX, minY, maxY, hypotf(maxX - minX, maxY - minY), cnt, (int16_t)st, (int16_t)cnt};
        }

        // 3. Filtr okrajů + výběr TOP 4 s rozestupem >= minSepMm
        int valIdx[24], valN = 0;
        for (int i = 0; i < boxN; ++i) {
            if (boxes_[i].point_count < 2) continue;
            float bfx, bfy;
            fd::robotToField(curFit, boxes_[i].cx, boxes_[i].cy, bfx, bfy);
            float reqM = (boxes_[i].point_count >= 3) ? edgeMinMm : (edgeMinMm + 90.0f);
            if (bfx >= reqM && bfx <= curFit.field_w_mm - reqM &&
                bfy >= reqM && bfy <= curFit.field_h_mm - reqM) {
                valIdx[valN++] = i;
            }
        }
        std::sort(valIdx, valIdx + valN, [&](int a, int b) {
            bool a3 = boxes_[a].point_count >= 3, b3 = boxes_[b].point_count >= 3;
            if (a3 != b3) return a3 > b3;
            if (boxes_[a].point_count != boxes_[b].point_count) return boxes_[a].point_count > boxes_[b].point_count;
            return hypotf(boxes_[a].cx, boxes_[a].cy) < hypotf(boxes_[b].cx, boxes_[b].cy);
        });

        int selIdx[MAX_BOXES], selN = 0;
        for (int i = 0; i < valN && selN < MAX_BOXES; ++i) {
            const UBox& b = boxes_[valIdx[i]];
            bool ok = true;
            for (int j = 0; j < selN; ++j) {
                if (hypotf(b.cx - boxes_[selIdx[j]].cx, b.cy - boxes_[selIdx[j]].cy) < minSepMm) {
                    ok = false; break;
                }
            }
            if (ok) selIdx[selN++] = valIdx[i];
        }

        if (outBoxes && outBoxCount) {
            *outBoxCount = selN;
            for (int i = 0; i < selN; ++i) outBoxes[i] = boxes_[selIdx[i]];
        }

        // 4. Extrakce stěn + svíčky uvnitř každého boxu
        int outN = 0;
        for (int i = 0; i < selN && outN < maxOut; ++i) {
            UTarget tgt;
            if (extractOneTarget(boxes_[selIdx[i]], curFit, tgt)) {
                float cLim = tgt.candle_seen ? std::max(40.0f, edgeMinMm - 30.0f) : 110.0f;
                if (tgt.field_x >= cLim && tgt.field_x <= curFit.field_w_mm - cLim &&
                    tgt.field_y >= cLim && tgt.field_y <= curFit.field_h_mm - cLim) {
                    outTargets[outN++] = tgt;
                }
            }
        }
        std::sort(outTargets, outTargets + outN, [](const UTarget& a, const UTarget& b) {
            return hypotf(a.candle_x, a.candle_y) < hypotf(b.candle_x, b.candle_y);
        });
        for (int i = 0; i < outN; ++i) outTargets[i].id = i + 1;
        return outN;
    }

private:
    struct Proj { float t; int16_t idx; };
    float   px_[MAX_IN_PTS], py_[MAX_IN_PTS];
    uint8_t vis_[MAX_IN_PTS];
    int16_t q_[MAX_IN_PTS];
    int16_t pool_[MAX_IN_PTS];
    int16_t mPool_[MAX_IN_PTS];
    int16_t bestInl_[MAX_IN_PTS];
    Proj    proj_[MAX_IN_PTS];
    int16_t rem_[MAX_IN_PTS];
    int16_t rem2_[MAX_IN_PTS];
    UBox    rawBoxes_[24];
    UBox    boxes_[24];

    bool fitBestWall(const int16_t* idxs, int n, bool hasRef, float refAng, bool wantPerp,
                     float minLen, float maxLen, int minPts, float maxGap, float maxRmse,
                     UWall& outWall) {
        if (n < minPts) return false;
        int bestN = 0;
        float bestScore = -1.0f;
        int step = (n > 100) ? 3 : ((n > 45) ? 2 : 1);

        for (int ai = 0; ai < n; ai += step) {
            float ax = px_[idxs[ai]], ay = py_[idxs[ai]];
            for (int bi = ai + 1; bi < n; bi += step) {
                float dx = px_[idxs[bi]] - ax, dy = py_[idxs[bi]] - ay;
                float dab = hypotf(dx, dy);
                if (dab < 55.0f || dab > maxLen + 40.0f) continue;
                if (hasRef) {
                    float ang = fd::normAngle180(atan2f(dy, dx) * fd::FD_RAD2DEG);
                    float da = fd::angleDiff180(ang, refAng);
                    if (wantPerp ? (fabsf(da - 90.0f) > 22.0f) : (da > 22.0f)) continue;
                }
                float ux = dx / dab, uy = dy / dab;
                float nx = -uy, ny = ux;
                int pn = 0;
                for (int k = 0; k < n; ++k) {
                    float vx = px_[idxs[k]] - ax, vy = py_[idxs[k]] - ay;
                    if (fabsf(vx * nx + vy * ny) <= 22.0f) {
                        proj_[pn++] = {vx * ux + vy * uy, idxs[k]};
                    }
                }
                if (pn < minPts) continue;
                std::sort(proj_, proj_ + pn, [](const Proj& a, const Proj& b) { return a.t < b.t; });

                int rStart = 0;
                for (int k = 1; k <= pn; ++k) {
                    if (k == pn || (proj_[k].t - proj_[k - 1].t) > maxGap) {
                        int subN = k - rStart;
                        if (subN >= minPts) {
                            float span = proj_[k - 1].t - proj_[rStart].t;
                            if (span >= minLen && span <= maxLen) {
                                float lenBonus = 1.0f - std::min(1.0f, fabsf(span - 320.0f) / 300.0f);
                                float sc = subN * 12.0f + span * 0.14f + lenBonus * 35.0f;
                                if (sc > bestScore) {
                                    bestScore = sc;
                                    bestN = subN;
                                    for (int j = 0; j < subN; ++j) bestInl_[j] = proj_[rStart + j].idx;
                                }
                            }
                        }
                        rStart = k;
                    }
                }
            }
        }
        if (bestN < minPts) return false;
        float rmse = 999.0f;
        if (!pcaFitWall(px_, py_, bestInl_, bestN, outWall, rmse)) return false;
        if (rmse > maxRmse || outWall.length_mm < minLen || outWall.length_mm > maxLen + 25.0f) return false;
        return true;
    }

    int stripWallPts(const int16_t* in, int n, const UWall& seg, int16_t* out, float perpTol = 28.0f, float endPad = 55.0f) {
        float dx = seg.x2 - seg.x1, dy = seg.y2 - seg.y1;
        float ln = std::max(1.0f, hypotf(dx, dy));
        float ux = dx / ln, uy = dy / ln;
        int outN = 0;
        for (int i = 0; i < n; ++i) {
            float vx = px_[in[i]] - seg.x1, vy = py_[in[i]] - seg.y1;
            float t = vx * ux + vy * uy;
            float dp = fabsf(vx * (-uy) + vy * ux);
            if (dp <= perpTol && t >= -endPad && t <= ln + endPad) continue;
            out[outN++] = in[i];
        }
        return outN;
    }

    bool extractOneTarget(const UBox& box, const fd::FieldFit& fit, UTarget& out) {
        int remN = box.idx_count;
        memcpy(rem_, &mPool_[box.idx_start], remN * sizeof(int16_t));

        UWall walls[2];
        int wN = 0;

        // 1. stěna (až 490 mm)
        UWall seg1;
        if (fitBestWall(rem_, remN, false, 0.0f, false, 115.0f, 490.0f, 4, 150.0f, 24.0f, seg1)) {
            walls[wN++] = seg1;
            remN = stripWallPts(rem_, remN, seg1, rem2_, 28.0f, 55.0f);
            memcpy(rem_, rem2_, remN * sizeof(int16_t));

            // 2. stěna (kolmá -> L-roh, min_pts=4 proti falešné stěně přes svíčku!)
            UWall seg2;
            if (fitBestWall(rem_, remN, true, seg1.angle_deg, true, 110.0f, 490.0f, 4, 150.0f, 24.0f, seg2)) {
                float dCorner = std::min(
                    std::min(pointToSegDist(seg2.x1, seg2.y1, seg1.x1, seg1.y1, seg1.x2, seg1.y2),
                             pointToSegDist(seg2.x2, seg2.y2, seg1.x1, seg1.y1, seg1.x2, seg1.y2)),
                    std::min(pointToSegDist(seg1.x1, seg1.y1, seg2.x1, seg2.y1, seg2.x2, seg2.y2),
                             pointToSegDist(seg1.x2, seg1.y2, seg2.x1, seg2.y1, seg2.x2, seg2.y2))
                );
                if (dCorner <= 190.0f) {
                    float ix, iy;
                    if (lineIntersection(seg1.x1, seg1.y1, seg1.x2, seg1.y2,
                                         seg2.x1, seg2.y1, seg2.x2, seg2.y2, ix, iy)) {
                        auto snap = [&](UWall& s) {
                            float d1 = hypotf(s.x1 - ix, s.y1 - iy);
                            float d2 = hypotf(s.x2 - ix, s.y2 - iy);
                            if (std::min(d1, d2) <= 150.0f) {
                                if (d1 <= d2) { s.x1 = ix; s.y1 = iy; }
                                else          { s.x2 = ix; s.y2 = iy; }
                                s.length_mm = hypotf(s.x2 - s.x1, s.y2 - s.y1);
                            }
                        };
                        snap(walls[0]);
                        snap(seg2);
                    }
                    walls[wN++] = seg2;
                    remN = stripWallPts(rem_, remN, seg2, rem2_, 28.0f, 55.0f);
                    memcpy(rem_, rem2_, remN * sizeof(int16_t));
                }
            }
        }

        // Hledání kompaktní izolované svíčky v `rem`
        bool seen = false;
        float cx = box.cx, cy = box.cy;
        if (wN == 0) {
            seen = true;
        } else {
            bool hasL = false;
            float lIx = 0.0f, lIy = 0.0f, lBdx = 0.0f, lBdy = 0.0f;
            if (wN == 2 && lineIntersection(walls[0].x1, walls[0].y1, walls[0].x2, walls[0].y2,
                                            walls[1].x1, walls[1].y1, walls[1].x2, walls[1].y2, lIx, lIy)) {
                float mx0 = 0.5f * (walls[0].x1 + walls[0].x2), my0 = 0.5f * (walls[0].y1 + walls[0].y2);
                float mx1 = 0.5f * (walls[1].x1 + walls[1].x2), my1 = 0.5f * (walls[1].y1 + walls[1].y2);
                float v0x = mx0 - lIx, v0y = my0 - lIy, v1x = mx1 - lIx, v1y = my1 - lIy;
                float l0 = std::max(1.0f, hypotf(v0x, v0y)), l1 = std::max(1.0f, hypotf(v1x, v1y));
                float bx = v0x / l0 + v1x / l1, by = v0y / l0 + v1y / l1;
                float bl = std::max(1.0f, hypotf(bx, by));
                lBdx = bx / bl; lBdy = by / bl;
                hasL = true;
            }

            int bestCnt = 0;
            float bestCx = 0.0f, bestCy = 0.0f;
            for (int i = 0; i < remN; ++i) {
                float pxi = px_[rem_[i]], pyi = py_[rem_[i]];
                int cnt = 0;
                float sx = 0.0f, sy = 0.0f;
                for (int j = 0; j < remN; ++j) {
                    if (hypotf(px_[rem_[j]] - pxi, py_[rem_[j]] - pyi) <= 60.0f) {
                        sx += px_[rem_[j]]; sy += py_[rem_[j]]; cnt++;
                    }
                }
                if (cnt <= bestCnt) continue;
                float nx = sx / cnt, ny = sy / cnt;

                // Izolační test: 120mm okolí nesmí tvořit protáhlou čáru (> 125 mm)
                float mnX = 1e9f, mxX = -1e9f, mnY = 1e9f, mxY = -1e9f;
                for (int j = 0; j < remN; ++j) {
                    float qx = px_[rem_[j]], qy = py_[rem_[j]];
                    if (hypotf(qx - nx, qy - ny) <= 120.0f) {
                        if (qx < mnX) mnX = qx;
                        if (qx > mxX) mxX = qx;
                        if (qy < mnY) mnY = qy;
                        if (qy > mxY) mxY = qy;
                    }
                }
                if (hypotf(mxX - mnX, mxY - mnY) > 125.0f) continue;

                float minDw = 9999.0f;
                bool onExt = false;
                for (int w = 0; w < wN; ++w) {
                    float d = pointToSegDist(nx, ny, walls[w].x1, walls[w].y1, walls[w].x2, walls[w].y2);
                    if (d < minDw) minDw = d;
                    if (fd::pointToLineDist(nx, ny, walls[w].x1, walls[w].y1, walls[w].x2, walls[w].y2) < 42.0f) {
                        onExt = true;
                    }
                }
                if (minDw < 72.0f || minDw > 265.0f || onExt) continue;
                if (hasL && ((nx - lIx) * lBdx + (ny - lIy) * lBdy) < 40.0f) continue;

                bestCnt = cnt; bestCx = nx; bestCy = ny;
            }

            if (bestCnt >= 2) {
                cx = bestCx; cy = bestCy; seen = true;
            } else if (wN == 1) {
                const UWall& w0 = walls[0];
                float mx0 = 0.5f * (w0.x1 + w0.x2), my0 = 0.5f * (w0.y1 + w0.y2);
                float dx = w0.x2 - w0.x1, dy = w0.y2 - w0.y1;
                float ln = std::max(1.0f, hypotf(dx, dy));
                float nx = -dy / ln, ny = dx / ln;
                if (nx * mx0 + ny * my0 < 0.0f) { nx = -nx; ny = -ny; }
                float cxa = mx0 + nx * 150.0f, cya = my0 + ny * 150.0f;
                float cxb = mx0 - nx * 150.0f, cyb = my0 - ny * 150.0f;
                float fxa, fya, fxb, fyb;
                fd::robotToField(fit, cxa, cya, fxa, fya);
                fd::robotToField(fit, cxb, cyb, fxb, fyb);
                float ma = std::min(std::min(fxa, fit.field_w_mm - fxa), std::min(fya, fit.field_h_mm - fya));
                float mb = std::min(std::min(fxb, fit.field_w_mm - fxb), std::min(fyb, fit.field_h_mm - fyb));
                if (ma < 180.0f && mb > ma + 120.0f) { cx = cxb; cy = cyb; }
                else                                 { cx = cxa; cy = cya; }
            } else if (hasL) {
                cx = lIx + lBdx * 210.0f;
                cy = lIy + lBdy * 210.0f;
            }
        }

        // Výpočet směru nájezdu (vždy na straně svíčky!)
        float ax = 0.0f, ay = -1.0f;
        if (wN == 0) {
            float ln = std::max(1.0f, hypotf(cx, cy));
            ax = -cx / ln; ay = -cy / ln;
        } else if (wN == 1) {
            float dx = walls[0].x2 - walls[0].x1, dy = walls[0].y2 - walls[0].y1;
            float ln = std::max(1.0f, hypotf(dx, dy));
            float nx = -dy / ln, ny = dx / ln;
            float mx = 0.5f * (walls[0].x1 + walls[0].x2), my = 0.5f * (walls[0].y1 + walls[0].y2);
            if ((cx - mx) * nx + (cy - my) * ny < 0.0f) { nx = -nx; ny = -ny; }
            ax = nx; ay = ny;
        } else {
            float ix, iy;
            if (lineIntersection(walls[0].x1, walls[0].y1, walls[0].x2, walls[0].y2,
                                 walls[1].x1, walls[1].y1, walls[1].x2, walls[1].y2, ix, iy)) {
                float vx = cx - ix, vy = cy - iy;
                float ln = std::max(1.0f, hypotf(vx, vy));
                ax = vx / ln; ay = vy / ln;
            }
        }

        out = UTarget();
        out.type = (uint8_t)wN;
        out.candle_x = cx; out.candle_y = cy;
        fd::robotToField(fit, cx, cy, out.field_x, out.field_y);
        out.candle_seen = seen;
        out.wall_count = wN;
        for (int w = 0; w < wN; ++w) out.walls[w] = walls[w];
        out.wp_x = cx + ax * WAYPOINT_DIST_MM;
        out.wp_y = cy + ay * WAYPOINT_DIST_MM;
        out.end_x = cx + ax * APPROACH_END_MM;
        out.end_y = cy + ay * APPROACH_END_MM;
        out.box_min_x = box.min_x; out.box_max_x = box.max_x;
        out.box_min_y = box.min_y; out.box_max_y = box.max_y;
        out.point_count = box.point_count;
        return true;
    }
};

// =============================================================================
//  2. UnifiedAnchorTracker — kotvy, 2D lokalizace + zblízka vidíme líp + L-roh
// =============================================================================
class UnifiedAnchorTracker {
public:
    struct Item {
        float fx = 0.0f, fy = 0.0f;           // referenční střed boxu (kotva) ve světě pole
        float cx = 0.0f, cy = 0.0f;           // střed svíčky ve světě pole
        uint8_t type = 0;
        int   wall_count = 0;
        UWall world_walls[2];
        float world_wp_x = 0.0f, world_wp_y = 0.0f;
        float world_end_x = 0.0f, world_end_y = 0.0f;
        float best_view_mm = 9999.0f;
        float wall_votes[3] = {0.0f, 0.0f, 0.0f};
        int   l_confirm_hits = 0;
        bool  confirmed_l = false;
        bool  seen = false;
        int   hits = 0;
    };

    void reset() {
        itemCount_ = 0;
        locked_ = false;
        lockedCount_ = 0;
        banCount_ = 0;
        totalUpdates_ = 0;
        locOk_ = false;
        lastK_ = 0;
        lastErrMm_ = 999.0f;
        conf_ = 0.0f;
        poseX_ = poseY_ = poseHdg_ = 0.0f;
    }

    bool isLocked() const { return locked_; }
    int  itemCount() const { return itemCount_; }
    int  anchorCount() const { return locked_ ? lockedCount_ : itemCount_; }
    int  anchorPairs() const { int n = anchorCount(); return n * (n - 1) / 2; }
    bool locOk() const { return locOk_; }
    int  lastK() const { return lastK_; }
    float lastErrMm() const { return lastErrMm_; }
    float confidence() const { return conf_; }
    uint32_t totalUpdates() const { return totalUpdates_; }
    float poseFieldX() const { return poseX_; }
    float poseFieldY() const { return poseY_; }
    float poseFieldHdg() const { return poseHdg_; } // CW od +Y
    const Item& item(int i) const { return items_[i]; }

    void setInitialPose(float fx, float fy, float hdgDeg) {
        poseX_ = fx; poseY_ = fy; poseHdg_ = fmodf(hdgDeg + 360.0f, 360.0f);
    }

    bool lock() {
        // Seřaď sestupně podle hits a ponech max 4 nejsilnější
        for (int i = 0; i < itemCount_; ++i) {
            for (int j = i + 1; j < itemCount_; ++j) {
                if (items_[j].hits > items_[i].hits) std::swap(items_[i], items_[j]);
            }
        }
        if (itemCount_ > MAX_BOXES) itemCount_ = MAX_BOXES;
        if (itemCount_ < 2) return false;
        lockedCount_ = itemCount_;
        for (int i = 0; i < lockedCount_; ++i) {
            ancX_[i] = items_[i].fx;
            ancY_[i] = items_[i].fy;
        }
        locked_ = true;
        return true;
    }

    void unlock() {
        locked_ = false;
        lockedCount_ = 0;
        locOk_ = false;
        conf_ = 0.0f;
    }

    void banNear(float fieldX, float fieldY, float radiusMm = 360.0f) {
        if (banCount_ < MAX_BANS) {
            banX_[banCount_] = fieldX;
            banY_[banCount_] = fieldY;
            banCount_++;
        }
        for (int i = 0; i < itemCount_; ) {
            if (hypotf(items_[i].cx - fieldX, items_[i].cy - fieldY) < radiusMm) {
                items_[i] = items_[--itemCount_];
            } else {
                ++i;
            }
        }
        if (locked_) {
            for (int i = 0; i < lockedCount_; ) {
                if (hypotf(ancX_[i] - fieldX, ancY_[i] - fieldY) < radiusMm) {
                    ancX_[i] = ancX_[--lockedCount_];
                    ancY_[i] = ancY_[lockedCount_];
                } else {
                    ++i;
                }
            }
        }
    }

    bool isBanned(float fieldX, float fieldY, float radiusMm = 360.0f) const {
        for (int i = 0; i < banCount_; ++i) {
            if (hypotf(banX_[i] - fieldX, banY_[i] - fieldY) < radiusMm) return true;
        }
        return false;
    }

    // 2D rigidní lokalizace podle zamčených kotev + ochrana proti průniku zdí
    bool estimatePose(
        const float* obsX, const float* obsY, int obsN,
        float fieldW, float fieldH,
        bool useGyroHint = false, float gyroFieldHdg = 0.0f,
        const float* wallPx = nullptr, const float* wallPy = nullptr, int wallN = 0
    ) {
        if (!locked_ || lockedCount_ < 2 || obsN < 2) {
            locOk_ = false; lastK_ = 0; conf_ *= 0.85f;
            return false;
        }
        int minKReq = (lockedCount_ >= 3 && !useGyroHint) ? 3 : 2;
        float bestSc = -1e18f;
        int bestK = 0;
        float bestErr = 999.0f, bestRx = poseX_, bestRy = poseY_, bestHdg = poseHdg_;
        bool found = false;

        int wStep = (wallN > 45) ? (wallN / 45) : 1;

        for (int i = 0; i < lockedCount_; ++i) {
            for (int j = i + 1; j < lockedCount_; ++j) {
                float dwx = ancX_[j] - ancX_[i], dwy = ancY_[j] - ancY_[i];
                float dw = hypotf(dwx, dwy);
                if (dw < 300.0f) continue;
                float angW = atan2f(dwy, dwx);
                for (int a = 0; a < obsN; ++a) {
                    for (int b = 0; b < obsN; ++b) {
                        if (a == b) continue;
                        float dox = obsX[b] - obsX[a], doy = obsY[b] - obsY[a];
                        float doL = hypotf(dox, doy);
                        if (fabsf(doL - dw) > 125.0f) continue;
                        float theta = angW - atan2f(doy, dox);
                        float cs = cosf(theta), sn = sinf(theta);
                        float rx = ancX_[i] - (obsX[a] * cs - obsY[a] * sn);
                        float ry = ancY_[i] - (obsX[a] * sn + obsY[a] * cs);
                        if (rx < -160.0f || rx > fieldW + 160.0f || ry < -160.0f || ry > fieldH + 160.0f) continue;

                        int wallIntr = 0;
                        if (wallPx && wallPy && wallN > 0) {
                            for (int wi = 0; wi < wallN; wi += wStep) {
                                float fx = rx + wallPx[wi] * cs - wallPy[wi] * sn;
                                float fy = ry + wallPx[wi] * sn + wallPy[wi] * cs;
                                if (fx >= 190.0f && fx <= fieldW - 190.0f && fy >= 190.0f && fy <= fieldH - 190.0f) {
                                    wallIntr++;
                                }
                            }
                            if (wallIntr > 2) continue;
                        }

                        uint8_t usedR[MAX_BOXES] = {0};
                        int k = 0;
                        float errSum = 0.0f;
                        for (int oi = 0; oi < obsN; ++oi) {
                            float wx = rx + obsX[oi] * cs - obsY[oi] * sn;
                            float wy = ry + obsX[oi] * sn + obsY[oi] * cs;
                            float bd = 125.0f;
                            int bi = -1;
                            for (int ri = 0; ri < lockedCount_; ++ri) {
                                if (usedR[ri]) continue;
                                float d = hypotf(wx - ancX_[ri], wy - ancY_[ri]);
                                if (d < bd) { bd = d; bi = ri; }
                            }
                            if (bi >= 0) { usedR[bi] = 1; errSum += bd; k++; }
                        }
                        if (k < 2) continue;
                        float err = errSum / k;
                        if (err > 95.0f) continue;

                        float hdg = fmodf(-theta * fd::FD_RAD2DEG + 720.0f, 360.0f);
                        float dPrev = hypotf(rx - poseX_, ry - poseY_);
                        float dHdg = fabsf(fd::angleDiffSigned(hdg, useGyroHint ? gyroFieldHdg : poseHdg_));
                        if (k < minKReq && (dPrev > 380.0f || dHdg > 35.0f)) continue;
                        if (useGyroHint && dHdg > 32.0f) continue;

                        float sc = k * 1200.0f - err * 4.0f - wallIntr * 350.0f - dPrev * 0.25f - dHdg * 3.0f;
                        if (sc > bestSc) {
                            bestSc = sc; bestK = k; bestErr = err;
                            bestRx = rx; bestRy = ry; bestHdg = hdg;
                            found = true;
                        }
                    }
                }
            }
        }

        if (!found) {
            locOk_ = false; lastK_ = 0; conf_ = std::max(0.0f, conf_ - 0.12f);
            return false;
        }
        float dpos = hypotf(bestRx - poseX_, bestRy - poseY_);
        float alpha = (dpos > 120.0f) ? 0.55f : 0.35f;
        poseX_ = poseX_ * (1.0f - alpha) + bestRx * alpha;
        poseY_ = poseY_ * (1.0f - alpha) + bestRy * alpha;
        poseHdg_ = fmodf(poseHdg_ + alpha * fd::angleDiffSigned(bestHdg, poseHdg_) + 360.0f, 360.0f);
        locOk_ = true;
        lastK_ = bestK;
        lastErrMm_ = bestErr;
        conf_ = std::min(1.0f, conf_ * 0.6f + 0.4f * (bestK >= 3 ? 1.0f : 0.8f));
        return true;
    }

    // Aktualizace dlouhodobé mapy ("zblízka vidíme líp" + trvalý L-roh + invariant stěny >= 68 mm)
    void update(const UTarget* targets, int n, const fd::FieldFit& curFit) {
        if (!curFit.valid) return;
        totalUpdates_++;
        uint8_t matched[MAX_BOXES] = {0};

        for (int ti = 0; ti < n; ++ti) {
            const UTarget& t = targets[ti];
            if (isBanned(t.field_x, t.field_y, 360.0f)) continue;
            float bcx = 0.5f * (t.box_min_x + t.box_max_x);
            float bcy = 0.5f * (t.box_min_y + t.box_max_y);
            float bfx, bfy;
            fd::robotToField(curFit, bcx, bcy, bfx, bfy);

            int bestI = -1;
            float bestD = 320.0f;
            for (int i = 0; i < itemCount_; ++i) {
                if (matched[i]) continue;
                float d = hypotf(items_[i].fx - bfx, items_[i].fy - bfy);
                if (d < bestD) { bestD = d; bestI = i; }
            }

            if (bestI >= 0) {
                Item& it = items_[bestI];
                matched[bestI] = 1;
                float dCurr = hypotf(t.candle_x, t.candle_y);
                bool isClose = (dCurr <= 1450.0f) || (dCurr <= it.best_view_mm + 220.0f);
                if (dCurr < it.best_view_mm) it.best_view_mm = dCurr;

                float alpha = (locked_ && isClose) ? 0.25f : (locked_ ? 0.12f : 0.22f);
                if (!locked_) {
                    it.fx = (1.0f - alpha) * it.fx + alpha * bfx;
                    it.fy = (1.0f - alpha) * it.fy + alpha * bfy;
                }
                if ((t.candle_seen && isClose) || !it.seen) {
                    it.cx = (1.0f - alpha) * it.cx + alpha * t.field_x;
                    it.cy = (1.0f - alpha) * it.cy + alpha * t.field_y;
                }
                it.hits++;
                it.seen = it.seen || t.candle_seen;

                UWall candW[2];
                int curW = std::min(2, t.wall_count);
                bool wallsClear = true;
                for (int w = 0; w < curW; ++w) {
                    fd::robotToField(curFit, t.walls[w].x1, t.walls[w].y1, candW[w].x1, candW[w].y1);
                    fd::robotToField(curFit, t.walls[w].x2, t.walls[w].y2, candW[w].x2, candW[w].y2);
                    candW[w].length_mm = hypotf(candW[w].x2 - candW[w].x1, candW[w].y2 - candW[w].y1);
                    candW[w].angle_deg = fd::normAngle180(atan2f(candW[w].y2 - candW[w].y1, candW[w].x2 - candW[w].x1) * fd::FD_RAD2DEG);
                    if (pointToSegDist(it.cx, it.cy, candW[w].x1, candW[w].y1, candW[w].x2, candW[w].y2) < 68.0f) {
                        wallsClear = false;
                    }
                }
                bool oldBad = false;
                for (int w = 0; w < it.wall_count; ++w) {
                    if (pointToSegDist(it.cx, it.cy, it.world_walls[w].x1, it.world_walls[w].y1,
                                       it.world_walls[w].x2, it.world_walls[w].y2) < 68.0f) {
                        oldBad = true;
                    }
                }

                if (wallsClear && curW >= 2) {
                    it.l_confirm_hits += (isClose ? 2 : 1);
                }
                // Zblízka (<= 1.15 m) rychle utlumíme staré hlasy z dálky, ať se L-roh potvrdí hned na 1. zastávce!
                bool isVeryClose = (dCurr <= 1150.0f);
                if (isClose || !it.confirmed_l) {
                    float decay = isVeryClose ? 0.72f : 0.90f;
                    for (int k = 0; k < 3; ++k) it.wall_votes[k] *= decay;
                    float baseGain = isVeryClose ? 2.8f : (isClose ? 1.6f : 0.75f);
                    float gain = baseGain * (t.candle_seen ? 1.2f : 0.85f);
                    it.wall_votes[curW] += gain;
                }
                int bestW = 0;
                if (it.wall_votes[1] > it.wall_votes[bestW]) bestW = 1;
                if (it.wall_votes[2] > it.wall_votes[bestW]) bestW = 2;

                if (it.l_confirm_hits >= 3 && curW >= 2 && wallsClear) it.confirmed_l = true;

                bool allowUpdate = false;
                if (wallsClear) {
                    if (curW >= 2 && it.l_confirm_hits >= 3) allowUpdate = true;
                    else if (it.confirmed_l) allowUpdate = (curW >= it.wall_count && isClose);
                    else if (curW == bestW || oldBad || it.wall_count == 0) allowUpdate = true;
                }

                if (allowUpdate) {
                    it.type = (uint8_t)curW;
                    it.wall_count = curW;
                    for (int w = 0; w < curW; ++w) it.world_walls[w] = candW[w];
                } else if (oldBad) {
                    int kept = 0;
                    for (int w = 0; w < it.wall_count; ++w) {
                        if (pointToSegDist(it.cx, it.cy, it.world_walls[w].x1, it.world_walls[w].y1,
                                           it.world_walls[w].x2, it.world_walls[w].y2) >= 68.0f) {
                            it.world_walls[kept++] = it.world_walls[w];
                        }
                    }
                    it.wall_count = kept;
                    it.type = (uint8_t)kept;
                    if (kept < 2) { it.confirmed_l = false; it.l_confirm_hits = 0; }
                }
                recomputeWorldApproach(it, curFit.robot_x_mm, curFit.robot_y_mm);
            } else if (itemCount_ < MAX_BOXES) {
                Item& it = items_[itemCount_++];
                it = Item();
                it.fx = bfx; it.fy = bfy;
                it.cx = t.field_x; it.cy = t.field_y;
                it.hits = 1;
                it.seen = t.candle_seen;
                it.best_view_mm = hypotf(t.candle_x, t.candle_y);
                int curW = std::min(2, t.wall_count);
                it.wall_count = curW;
                it.type = (uint8_t)curW;
                it.l_confirm_hits = (curW >= 2) ? 1 : 0;
                it.wall_votes[curW] = 1.0f;
                for (int w = 0; w < curW; ++w) {
                    fd::robotToField(curFit, t.walls[w].x1, t.walls[w].y1, it.world_walls[w].x1, it.world_walls[w].y1);
                    fd::robotToField(curFit, t.walls[w].x2, t.walls[w].y2, it.world_walls[w].x2, it.world_walls[w].y2);
                    it.world_walls[w].length_mm = hypotf(it.world_walls[w].x2 - it.world_walls[w].x1,
                                                         it.world_walls[w].y2 - it.world_walls[w].y1);
                }
                recomputeWorldApproach(it, curFit.robot_x_mm, curFit.robot_y_mm);
            }
        }
    }

#ifdef ARDUINO
    // Převod potvrzených cílů do start-robot souřadnic (přesný formát pro MissionSim & sim_viz.py!)
    int exportStartRelTargets(const fd::FieldFit& startFit, TargetDetail* out, int maxOut, int minHits = 4) const {
        int n = 0;
        for (int i = 0; i < itemCount_ && n < maxOut; ++i) {
            const Item& it = items_[i];
            if (it.hits < minHits) continue;
            TargetDetail& td = out[n];
            memset(&td, 0, sizeof(td));
            td.id = n + 1;
            td.type = (it.type == 0) ? TARGET_SOLO : ((it.type == 1) ? TARGET_WALL : TARGET_CORNER);
            fd::fieldToRobot(startFit, it.cx, it.cy, td.candle_x, td.candle_y);
            fd::fieldToRobot(startFit, it.world_wp_x, it.world_wp_y, td.waypoint_x, td.waypoint_y);
            float adx = td.candle_x - td.waypoint_x, ady = td.candle_y - td.waypoint_y;
            float al = std::max(1.0f, hypotf(adx, ady));
            td.approach_dx = adx / al;
            td.approach_dy = ady / al;
            td.travel_dist_mm = hypotf(td.waypoint_x, td.waypoint_y);
            td.wall_count = std::min(2, it.wall_count);
            for (int w = 0; w < td.wall_count; ++w) {
                fd::fieldToRobot(startFit, it.world_walls[w].x1, it.world_walls[w].y1, td.walls[w].x1, td.walls[w].y1);
                fd::fieldToRobot(startFit, it.world_walls[w].x2, it.world_walls[w].y2, td.walls[w].x2, td.walls[w].y2);
                td.walls[w].length_mm = it.world_walls[w].length_mm;
            }
            fd::fieldToRobot(startFit, it.fx, it.fy, td.box.cx, td.box.cy);
            td.is_visible = it.seen;
            td.hits = it.hits;
            n++;
        }
        return n;
    }

    int exportStartRelAnchors(const fd::FieldFit& startFit, float* ax, float* ay, int maxOut) const {
        int n = locked_ ? std::min(lockedCount_, maxOut) : std::min(itemCount_, maxOut);
        for (int i = 0; i < n; ++i) {
            float wx = locked_ ? ancX_[i] : items_[i].fx;
            float wy = locked_ ? ancY_[i] : items_[i].fy;
            fd::fieldToRobot(startFit, wx, wy, ax[i], ay[i]);
        }
        return n;
    }

    void exportStartRelPose(const fd::FieldFit& startFit, float& rx, float& ry, float& rdeg) const {
        fd::fieldToRobot(startFit, poseX_, poseY_, rx, ry);
        float startHdg = fmodf(-startFit.field_theta_deg + 360.0f, 360.0f);
        rdeg = fmodf(poseHdg_ - startHdg + 360.0f, 360.0f);
    }
#endif

private:
    Item     items_[MAX_BOXES];
    int      itemCount_ = 0;
    bool     locked_ = false;
    int      lockedCount_ = 0;
    float    ancX_[MAX_BOXES] = {0}, ancY_[MAX_BOXES] = {0};
    float    banX_[MAX_BANS] = {0}, banY_[MAX_BANS] = {0};
    int      banCount_ = 0;
    uint32_t totalUpdates_ = 0;
    bool     locOk_ = false;
    int      lastK_ = 0;
    float    lastErrMm_ = 999.0f;
    float    conf_ = 0.0f;
    float    poseX_ = 0.0f, poseY_ = 0.0f, poseHdg_ = 0.0f;

    static void recomputeWorldApproach(Item& it, float robFx, float robFy) {
        float ax = 0.0f, ay = -1.0f;
        if (it.wall_count == 1) {
            const UWall& w = it.world_walls[0];
            float dx = w.x2 - w.x1, dy = w.y2 - w.y1;
            float ln = std::max(1.0f, hypotf(dx, dy));
            float nx = -dy / ln, ny = dx / ln;
            float mx = 0.5f * (w.x1 + w.x2), my = 0.5f * (w.y1 + w.y2);
            if ((it.cx - mx) * nx + (it.cy - my) * ny < 0.0f) { nx = -nx; ny = -ny; }
            ax = nx; ay = ny;
        } else if (it.wall_count >= 2) {
            float ix, iy;
            if (lineIntersection(it.world_walls[0].x1, it.world_walls[0].y1, it.world_walls[0].x2, it.world_walls[0].y2,
                                 it.world_walls[1].x1, it.world_walls[1].y1, it.world_walls[1].x2, it.world_walls[1].y2, ix, iy)) {
                float vx = it.cx - ix, vy = it.cy - iy;
                float ln = std::max(1.0f, hypotf(vx, vy));
                ax = vx / ln; ay = vy / ln;
            }
        } else {
            float vx = robFx - it.cx, vy = robFy - it.cy;
            float ln = std::max(1.0f, hypotf(vx, vy));
            ax = vx / ln; ay = vy / ln;
        }
        it.world_wp_x  = it.cx + ax * WAYPOINT_DIST_MM;
        it.world_wp_y  = it.cy + ay * WAYPOINT_DIST_MM;
        it.world_end_x = it.cx + ax * APPROACH_END_MM;
        it.world_end_y = it.cy + ay * APPROACH_END_MM;
    }
};

} // namespace uct
