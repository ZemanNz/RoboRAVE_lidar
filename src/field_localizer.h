#pragma once
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "d200_types.h"

// ============================================================================
//  field_localizer.h
//  Port osvědčené lokalizace podle kotev (RobotLocalizer) a kumulativní
//  statické mapy hřiště (GlobalFieldMap) z lidar_viz.py přímo na ESP32.
//
//  1. RobotLocalizer:
//     - Zamkne referenční boxy (kotvy) ze startu.
//     - Hledá nejlepší shodu K = 4 -> 3 -> 2 s kontrolou tříd velikostí,
//       párových vzdáleností (<= 130 mm) a orientovaných úhlů (<= 14°).
//     - Analytická 2D rigidní transformace (Procrustes / Kabsch) určí (x, y, úhel).
//     - EMA filtr + ochrana proti skokům (jump streak) + auto re-lock po zastavení.
//
//  2. GlobalFieldMap:
//     - Kumulativně drží až 4 potvrzené svíčky ve světových souřadnicích startu.
//     - Pravidlo "ZBLÍZKA VIDÍME LÍP": cíl se zpřesňuje jen z menší vzdálenosti
//       nebo v zóně <= 1000 mm, jinak zůstává zamrzlý.
//     - Zastíněné cíle z mapy nikdy nemizí; SNAPSHOT bere jen odfiltrované cíle.
// ============================================================================

enum BoxSizeClass : uint8_t {
    BOX_SMALL  = 0,  // Samotná svíčka (span < 160 mm nebo is_solo_candle)
    BOX_MEDIUM = 1,  // 1 stěna (protáhlý box)
    BOX_LARGE  = 2   // L-roh (2 stěny)
};

inline BoxSizeClass classifyBoxSize(const BoundingBox& b) {
    if (b.is_solo_candle || b.span_mm < 160.0f) return BOX_SMALL;
    if ((b.width >= 170.0f && b.height >= 170.0f) || b.span_mm >= 365.0f) return BOX_LARGE;
    return BOX_MEDIUM;
}

inline float flWrapDeg180(float d) {
    d = fmodf(d + 180.0f, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return d - 180.0f;
}

inline float flWrapDeg360(float a) {
    a = fmodf(a, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a;
}

// ============================================================================
//  1. RobotLocalizer — invariantní Map-to-Map lokalizace podle kotev
// ============================================================================
class RobotLocalizer {
public:
    static const int MAX_REFS = MAX_DETECTED_BOXES; // 4

    void unlock() {
        _locked = false;
        _refCount = 0;
        _robotX = _robotY = _robotDeg = 0.0f;
        _confidence = 0.0f;
        _lastK = 0;
        _lastErr = 9999.0f;
        _hasPendingJump = false;
        _jumpStreak = 0;
        _hasMovedSinceLock = false;
        _stationaryFrames = 0;
        _relockCount = 0;
        _lastRelockX = _lastRelockY = 0.0f;
        _prevX = _prevY = _prevDeg = 0.0f;
    }

    bool lockMap(const BoundingBox* boxes, int n) {
        unlock();
        if (n < 2) return false;
        _refCount = (n > MAX_REFS) ? MAX_REFS : n;
        for (int i = 0; i < _refCount; i++) {
            _refs[i] = boxes[i];
            _refSizes[i] = classifyBoxSize(boxes[i]);
        }
        _locked = true;
        _confidence = 1.0f;
        return true;
    }

    bool relockMapFromField(const BoundingBox* curBoxes, int n) {
        if (!_locked || n < 2) return false;
        float rad = _robotDeg * (float)M_PI / 180.0f;
        float c = cosf(rad), s = sinf(rad);

        BoundingBox newRefs[MAX_REFS];
        BoxSizeClass newSizes[MAX_REFS];
        int cnt = 0;

        for (int i = 0; i < n && cnt < MAX_REFS; i++) {
            float wx = _robotX + curBoxes[i].cx * c + curBoxes[i].cy * s;
            float wy = _robotY - curBoxes[i].cx * s + curBoxes[i].cy * c;
            if (wy < -400.0f || wy > 4200.0f || fabsf(wx) > 2200.0f) continue;

            BoundingBox rb = curBoxes[i];
            float hw = rb.width * 0.5f, hh = rb.height * 0.5f;
            rb.cx = wx; rb.cy = wy;
            rb.min_x = wx - hw; rb.max_x = wx + hw;
            rb.min_y = wy - hh; rb.max_y = wy + hh;
            rb.dist_mm = hypotf(wx, wy);
            newRefs[cnt] = rb;
            newSizes[cnt] = classifyBoxSize(curBoxes[i]);
            cnt++;
        }
        if (cnt < 2) return false;

        _refCount = cnt;
        for (int i = 0; i < cnt; i++) {
            _refs[i] = newRefs[i];
            _refSizes[i] = newSizes[i];
        }
        _relockCount++;
        _hasMovedSinceLock = false;
        _stationaryFrames = 0;
        _lastRelockX = _robotX;
        _lastRelockY = _robotY;
        return true;
    }

    // Doplní nově objevený stabilní BoundingBox v poli jako 4. kotvu (STŘED BOXU na STŘED BOXU!).
    // Původní startovní kotvy se NIKDY nepřepisují.
    bool tryAddConfirmedBoxAnchor(const BoundingBox& worldBox) {
        if (!_locked || _refCount >= MAX_REFS) return false;
        if (worldBox.cy < 20.0f || worldBox.cy > 3800.0f || fabsf(worldBox.cx) > 2600.0f) return false;
        for (int i = 0; i < _refCount; i++) {
            if (hypotf(worldBox.cx - _refs[i].cx, worldBox.cy - _refs[i].cy) < 600.0f) {
                return false;
            }
        }
        _refs[_refCount] = worldBox;
        _refSizes[_refCount] = classifyBoxSize(worldBox);
        _refCount++;
        return true;
    }

    // Odstraní kotvu, pokud byla daná pozice po 5 zaseknutích vyřazena jako falešná svíčka
    void removeAnchorNear(float wx, float wy, float radiusMm = 380.0f) {
        if (!_locked) return;
        int writeIdx = 0;
        for (int i = 0; i < _refCount; i++) {
            if (hypotf(_refs[i].cx - wx, _refs[i].cy - wy) > radiusMm) {
                if (writeIdx != i) {
                    _refs[writeIdx] = _refs[i];
                    _refSizes[writeIdx] = _refSizes[i];
                }
                writeIdx++;
            }
        }
        _refCount = writeIdx;
        if (_refCount < 2) _locked = false;
    }

    bool estimatePose(const BoundingBox* curBoxes, int n,
                      bool hasGyroPrior = false, float gyroRelDeg = 0.0f) {
        if (!_locked || _refCount < 2 || n < 2) return false;
        if (n > MAX_REFS) n = MAX_REFS;

        BoxSizeClass candSizes[MAX_REFS];
        for (int i = 0; i < n; i++) candSizes[i] = classifyBoxSize(curBoxes[i]);

        int maxK = (_refCount < n) ? _refCount : n;
        if (maxK > 4) maxK = 4;

        bool  foundBest = false;
        float bestScore = -1e9f;
        float bestTx = 0, bestTy = 0, bestTh = 0, bestErr = 9999.0f;
        int   bestInliers = 0, bestK = 0;

        int refComb[4];
        int candPerm[4];

        for (int k = maxK; k >= 2; k--) {
            // Procházíme kombinace k referencí (max C(4,k) <= 6)
            for (int rMask = 0; rMask < (1 << _refCount); rMask++) {
                if (__builtin_popcount(rMask) != k) continue;
                int rc = 0;
                for (int i = 0; i < _refCount; i++) if (rMask & (1 << i)) refComb[rc++] = i;

                // Procházíme všechny k-tice (variace) kandidátů
                bool used[4] = {false, false, false, false};
                searchPerms(0, k, n, refComb, candPerm, used, curBoxes, candSizes,
                            hasGyroPrior, gyroRelDeg,
                            foundBest, bestScore, bestTx, bestTy, bestTh, bestErr, bestInliers, bestK);
            }
            if (foundBest && bestK >= 3) break;
        }

        if (!foundBest || bestInliers < 2) {
            _confidence = fmaxf(0.0f, _confidence - 0.05f);
            return false;
        }

        float candDeg = flWrapDeg360(bestTh * 180.0f / (float)M_PI);
        float dJump   = hypotf(bestTx - _robotX, bestTy - _robotY);
        float degDiff = fabsf(flWrapDeg180(candDeg - _robotDeg));
        bool  accept  = false;

        if (_confidence < 0.35f) {
            accept = true;
            _robotX = bestTx; _robotY = bestTy; _robotDeg = candDeg;
            _hasPendingJump = false; _jumpStreak = 0;
        } else if (dJump <= 220.0f && degDiff <= 28.0f) {
            accept = true;
            _hasPendingJump = false; _jumpStreak = 0;
            const float alpha = 0.35f;
            _robotX = (1.0f - alpha) * _robotX + alpha * bestTx;
            _robotY = (1.0f - alpha) * _robotY + alpha * bestTy;
            _robotDeg = flWrapDeg360(_robotDeg + alpha * flWrapDeg180(candDeg - _robotDeg));
        } else {
            if (_hasPendingJump && hypotf(bestTx - _pendX, bestTy - _pendY) < 90.0f) {
                _jumpStreak++;
            } else {
                _pendX = bestTx; _pendY = bestTy; _pendDeg = candDeg;
                _hasPendingJump = true;
                _jumpStreak = 1;
            }
            int reqStreak = (bestK >= 3 && bestErr < 50.0f) ? 2 : 4;
            if (_jumpStreak >= reqStreak) {
                accept = true;
                _robotX = bestTx; _robotY = bestTy; _robotDeg = candDeg;
                _hasPendingJump = false; _jumpStreak = 0;
            }
        }

        if (accept) {
            _lastK = bestK;
            _lastErr = bestErr;
            float quality = fminf(1.0f, (float)bestInliers / (float)((_refCount > 2) ? _refCount : 2));
            _confidence = fminf(1.0f, _confidence * 0.7f + quality * 0.3f + 0.1f);

            float dFrame   = hypotf(_robotX - _prevX, _robotY - _prevY);
            float degFrame = fabsf(flWrapDeg180(_robotDeg - _prevDeg));
            _prevX = _robotX; _prevY = _robotY; _prevDeg = _robotDeg;

            if (hypotf(_robotX - _lastRelockX, _robotY - _lastRelockY) > 350.0f && dFrame > 15.0f) {
                _hasMovedSinceLock = true;
                _stationaryFrames = 0;
            }
            if (dFrame <= 10.0f && degFrame <= 1.5f) _stationaryFrames++;
            else _stationaryFrames = 0;

            // Původní startovní kotvy se za jízdy nepřepisují (zabrání plovoucímu driftu etalonu!)
            return true;
        }

        _confidence = fmaxf(0.25f, _confidence - 0.02f);
        return true;
    }

    bool  isLocked() const     { return _locked; }
    int   refCount() const     { return _refCount; }
    float refX(int i) const    { return (i >= 0 && i < _refCount) ? _refs[i].cx : 0.0f; }
    float refY(int i) const    { return (i >= 0 && i < _refCount) ? _refs[i].cy : 0.0f; }
    int   anchorPairs() const  { return (_refCount * (_refCount - 1)) / 2; }
    float robotX() const       { return _robotX; }
    float robotY() const       { return _robotY; }
    float robotDeg() const     { return _robotDeg; }
    float confidence() const   { return _confidence; }
    int   lastK() const        { return _lastK; }
    float lastErrorMm() const  { return _lastErr; }
    int   relockCount() const  { return _relockCount; }

private:
    bool         _locked = false;
    BoundingBox  _refs[MAX_REFS];
    BoxSizeClass _refSizes[MAX_REFS];
    int          _refCount = 0;

    float _robotX = 0.0f, _robotY = 0.0f, _robotDeg = 0.0f;
    float _confidence = 0.0f;
    int   _lastK = 0;
    float _lastErr = 9999.0f;

    bool  _hasPendingJump = false;
    float _pendX = 0.0f, _pendY = 0.0f, _pendDeg = 0.0f;
    int   _jumpStreak = 0;

    bool  _hasMovedSinceLock = false;
    int   _stationaryFrames = 0;
    int   _relockCount = 0;
    float _lastRelockX = 0.0f, _lastRelockY = 0.0f;
    float _prevX = 0.0f, _prevY = 0.0f, _prevDeg = 0.0f;

    // 2D Procrustes / Kabsch (+Y dopředu, +X doprava, theta kladně doprava)
    static void rigidTransform2D(const float* sx, const float* sy,
                                 const float* dx, const float* dy, int k,
                                 float& tx, float& ty, float& th) {
        float cxs = 0, cys = 0, cxd = 0, cyd = 0;
        for (int i = 0; i < k; i++) {
            cxs += sx[i]; cys += sy[i];
            cxd += dx[i]; cyd += dy[i];
        }
        cxs /= k; cys /= k; cxd /= k; cyd /= k;

        float A = 0.0f, B = 0.0f;
        for (int i = 0; i < k; i++) {
            float scx = sx[i] - cxs, scy = sy[i] - cys;
            float dcx = dx[i] - cxd, dcy = dy[i] - cyd;
            A += (dcx * scx + dcy * scy);
            B += (dcx * scy - dcy * scx);
        }
        th = atan2f(B, A);
        float c = cosf(th), s = sinf(th);
        tx = cxd - (cxs * c + cys * s);
        ty = cyd - (-cxs * s + cys * c);
    }

    void searchPerms(int depth, int k, int nCands,
                     const int* refComb, int* candPerm, bool* used,
                     const BoundingBox* curBoxes, const BoxSizeClass* candSizes,
                     bool hasGyroPrior, float gyroRelDeg,
                     bool& foundBest, float& bestScore,
                     float& bestTx, float& bestTy, float& bestTh,
                     float& bestErr, int& bestInliers, int& bestK) const {
        if (depth == k) {
            evalCandidate(k, nCands, refComb, candPerm, curBoxes, candSizes,
                          hasGyroPrior, gyroRelDeg,
                          foundBest, bestScore, bestTx, bestTy, bestTh, bestErr, bestInliers, bestK);
            return;
        }
        for (int c = 0; c < nCands; c++) {
            if (used[c]) continue;
            // Průběžná kontrola tříd velikostí (MALÝ se nikdy nesmí párovat se STŘEDNÍ/VELKÝ)
            BoxSizeClass rs = _refSizes[refComb[depth]];
            BoxSizeClass cs = candSizes[c];
            if ((rs == BOX_SMALL) != (cs == BOX_SMALL)) continue;

            used[c] = true;
            candPerm[depth] = c;
            searchPerms(depth + 1, k, nCands, refComb, candPerm, used, curBoxes, candSizes,
                        hasGyroPrior, gyroRelDeg,
                        foundBest, bestScore, bestTx, bestTy, bestTh, bestErr, bestInliers, bestK);
            used[c] = false;
        }
    }

    void evalCandidate(int k, int nCands,
                       const int* refComb, const int* candPerm,
                       const BoundingBox* curBoxes, const BoxSizeClass* candSizes,
                       bool hasGyroPrior, float gyroRelDeg,
                       bool& foundBest, float& bestScore,
                       float& bestTx, float& bestTy, float& bestTh,
                       float& bestErr, int& bestInliers, int& bestK) const {
        float sizePenalty = 0.0f;
        for (int i = 0; i < k; i++) {
            if (_refSizes[refComb[i]] != candSizes[candPerm[i]]) sizePenalty += 1200.0f;
        }

        // 1. Párové vzdálenosti kotev (invariantní)
        for (int i = 0; i < k; i++) {
            for (int j = i + 1; j < k; j++) {
                int ri = refComb[i], rj = refComb[j];
                int ci = candPerm[i], cj = candPerm[j];
                float dRef = hypotf(_refs[ri].cx - _refs[rj].cx, _refs[ri].cy - _refs[rj].cy);
                float dCur = hypotf(curBoxes[ci].cx - curBoxes[cj].cx, curBoxes[ci].cy - curBoxes[cj].cy);
                if (fabsf(dCur - dRef) > 130.0f) return;
            }
        }

        // 2. Orientované vnitřní úhly pro k >= 3 (zakáže zrcadlení i 180° přetočení)
        if (k >= 3) {
            const float maxAngRad = 14.0f * (float)M_PI / 180.0f;
            for (int p = 0; p < k; p++) {
                int rp = refComb[p], cp = candPerm[p];
                for (int a = 0; a < k; a++) {
                    if (a == p) continue;
                    int ra = refComb[a], ca = candPerm[a];
                    for (int b = a + 1; b < k; b++) {
                        if (b == p) continue;
                        int rb = refComb[b], cb = candPerm[b];

                        float urx = _refs[ra].cx - _refs[rp].cx, ury = _refs[ra].cy - _refs[rp].cy;
                        float vrx = _refs[rb].cx - _refs[rp].cx, vry = _refs[rb].cy - _refs[rp].cy;
                        float angRef = atan2f(urx * vry - ury * vrx, urx * vrx + ury * vry);

                        float ucx = curBoxes[ca].cx - curBoxes[cp].cx, ucy = curBoxes[ca].cy - curBoxes[cp].cy;
                        float vcx = curBoxes[cb].cx - curBoxes[cp].cx, vcy = curBoxes[cb].cy - curBoxes[cp].cy;
                        float angCur = atan2f(ucx * vcy - ucy * vcx, ucx * vcx + ucy * vcy);

                        float diff = fabsf(atan2f(sinf(angCur - angRef), cosf(angCur - angRef)));
                        if (diff > maxAngRad) return;
                    }
                }
            }
        }

        // 3. Rigidní transformace
        float sx[4], sy[4], dx[4], dy[4];
        for (int i = 0; i < k; i++) {
            sx[i] = curBoxes[candPerm[i]].cx;
            sy[i] = curBoxes[candPerm[i]].cy;
            dx[i] = _refs[refComb[i]].cx;
            dy[i] = _refs[refComb[i]].cy;
        }
        float tx, ty, th;
        rigidTransform2D(sx, sy, dx, dy, k, tx, ty, th);

        // 3b. Pomoc kalibrovaného gyra POUZE pro k == 2 (vyloučí 180° přetočení u 2 kotev;
        //     u k >= 3 je orientovaný trojúhelník geometricky jednoznačný a gyro ho nikdy nezahodí!)
        float penalty = 0.0f;
        if (k == 2 && hasGyroPrior) {
            float degCur = flWrapDeg360(th * 180.0f / (float)M_PI);
            float gyroDiff = fabsf(flWrapDeg180(degCur - gyroRelDeg));
            if (gyroDiff > 35.0f) return;
            penalty += gyroDiff * 12.0f;
        }

        // 4. Ochrana pro k == 2 proti otočení o 180°
        if (k == 2) {
            if (tx < -1800.0f || tx > 1800.0f || ty < -400.0f || ty > 3800.0f) {
                penalty += 4000.0f;
            }
            if (_confidence > 0.2f) {
                float degCur = flWrapDeg360(th * 180.0f / (float)M_PI);
                float degDiff = fabsf(flWrapDeg180(degCur - _robotDeg));
                float dJump = hypotf(tx - _robotX, ty - _robotY);
                if (degDiff > 40.0f) penalty += 3500.0f + degDiff * 35.0f;
                if (dJump > 240.0f)  penalty += 3000.0f + dJump * 6.0f;
            }
        }

        // 5. Počet inlierů
        float c = cosf(th), s = sinf(th);
        int inliers = 0;
        float errSum = 0.0f;
        for (int ci = 0; ci < nCands; ci++) {
            float wx = tx + curBoxes[ci].cx * c + curBoxes[ci].cy * s;
            float wy = ty - curBoxes[ci].cx * s + curBoxes[ci].cy * c;
            float minD = 9999.0f;
            for (int ri = 0; ri < _refCount; ri++) {
                if ((_refSizes[ri] == BOX_SMALL) != (candSizes[ci] == BOX_SMALL)) continue;
                float d = hypotf(wx - _refs[ri].cx, wy - _refs[ri].cy);
                if (d < minD) minD = d;
            }
            if (minD < 160.0f) {
                inliers++;
                errSum += minD;
            }
        }
        if (inliers < 2) return;

        float avgErr = errSum / (float)inliers;
        float baseBonus = (k >= 4) ? 6000.0f : ((k == 3) ? 3500.0f : 1000.0f);
        float score = baseBonus + inliers * 500.0f - avgErr * 2.0f - penalty - sizePenalty;

        if (!foundBest || score > bestScore) {
            foundBest = true;
            bestScore = score;
            bestTx = tx; bestTy = ty; bestTh = th;
            bestErr = avgErr;
            bestInliers = inliers;
            bestK = k;
        }
    }
};

// ============================================================================
//  2. GlobalFieldMap — kumulativní statická mapa ("ZBLÍZKA VIDÍME LÍP")
// ============================================================================
class GlobalFieldMap {
public:
    static const int MAX_TARGETS = MAX_DETECTED_BOXES; // 4

    GlobalFieldMap() { reset(); }

    void reset() {
        _count = 0;
        _banCount = 0;
        _totalUpdates = 0;
        for (int i = 0; i < MAX_TARGETS; i++) {
            memset(&_items[i], 0, sizeof(_items[i]));
            _items[i].bestViewDistMm = 99999.0f;
        }
    }

    // Trvale vyřadí falešnou / nedostupnou svíčku z GlobalFieldMap a uvolní slot pro hledání nové!
    void banAndRemove(float wx, float wy, float radiusMm = 380.0f) {
        if (_banCount < MAX_BANNED) {
            _banX[_banCount] = wx;
            _banY[_banCount] = wy;
            _banCount++;
        }
        int writeIdx = 0;
        for (int i = 0; i < _count; i++) {
            if (hypotf(_items[i].target.candle_x - wx, _items[i].target.candle_y - wy) > radiusMm) {
                if (writeIdx != i) _items[writeIdx] = _items[i];
                _items[writeIdx].target.id = writeIdx + 1;
                writeIdx++;
            }
        }
        _count = writeIdx;
    }

    bool isBanned(float wx, float wy, float radiusMm = 360.0f) const {
        for (int i = 0; i < _banCount; i++) {
            if (hypotf(wx - _banX[i], wy - _banY[i]) < radiusMm) return true;
        }
        return false;
    }

    int   banCount() const     { return _banCount; }
    float banX(int i) const    { return (i >= 0 && i < _banCount) ? _banX[i] : 0.0f; }
    float banY(int i) const    { return (i >= 0 && i < _banCount) ? _banY[i] : 0.0f; }

    // Přijme aktuální lokální cíle ze StaticMapTracker a zanese je do světové mapy
    void ingestTargets(const TargetDetail* localTargets, int n,
                       float rx, float ry, float rdeg) {
        _totalUpdates++;
        float rad = rdeg * (float)M_PI / 180.0f;
        float c = cosf(rad), s = sinf(rad);

        auto toWorld = [&](float lx, float ly, float& wx, float& wy) {
            wx = rx + lx * c + ly * s;
            wy = ry - lx * s + ly * c;
        };

        for (int i = 0; i < _count; i++) _items[i].target.is_visible = false;
        bool matched[MAX_TARGETS] = {false, false, false, false};

        for (int i = 0; i < n; i++) {
            const TargetDetail& loc = localTargets[i];
            float cx, cy, wpx, wpy;
            toWorld(loc.candle_x, loc.candle_y, cx, cy);
            toWorld(loc.waypoint_x, loc.waypoint_y, wpx, wpy);

            // Hrubý filtr mimo hřiště + filtr vyřazených (zabanovaných) svíček
            if (cy < 20.0f || cy > 3800.0f || fabsf(cx) > 2600.0f) continue;
            if (isBanned(cx, cy, 360.0f)) continue;

            float dCurr = hypotf(cx - rx, cy - ry);

            int bestIdx = -1;
            float bestD = 340.0f;
            for (int j = 0; j < _count; j++) {
                if (matched[j]) continue;
                float dm = hypotf(_items[j].target.candle_x - cx, _items[j].target.candle_y - cy);
                if (dm < bestD) { bestD = dm; bestIdx = j; }
            }

            if (bestIdx >= 0) {
                Item& it = _items[bestIdx];
                matched[bestIdx] = true;
                it.hits++;
                it.target.hits = it.hits;
                it.target.is_visible = true;

                // Pravidlo ZBLÍZKA VIDÍME LÍP (ustálení prvních 6 snímků / zóna <= 1.1 m / blíže než dřív)
                bool isWarmup    = (it.hits <= 6);
                bool inCloseZone = (dCurr <= 1100.0f);
                bool isCloser    = (dCurr < it.bestViewDistMm + 35.0f);

                if (isWarmup || inCloseZone || isCloser) {
                    if (dCurr < it.bestViewDistMm) it.bestViewDistMm = dCurr;

                    // Při náhlém objevení další stěny zblízka (např. 1 stěna -> L-roh po zastavení)
                    // aktualizuj stěny i směr nájezdu OKAMŽITĚ (nečekej 10 skenů přes pomalou EMA)!
                    bool newWallFound = (loc.wall_count > it.target.wall_count) || (loc.type > it.target.type);
                    const float alpha = (inCloseZone && newWallFound) ? 0.85f : (inCloseZone ? 0.35f : 0.18f);
                    it.target.candle_x = (1.0f - alpha) * it.target.candle_x + alpha * cx;
                    it.target.candle_y = (1.0f - alpha) * it.target.candle_y + alpha * cy;

                    // Ulož také světový střed BoundingBoxu (pro případné přidání 4. kotvy)
                    float bcx, bcy;
                    toWorld(loc.box.cx, loc.box.cy, bcx, bcy);
                    it.target.box = loc.box;
                    it.target.box.cx = (1.0f - alpha) * it.worldBoxCx + alpha * bcx;
                    it.target.box.cy = (1.0f - alpha) * it.worldBoxCy + alpha * bcy;
                    it.worldBoxCx = it.target.box.cx;
                    it.worldBoxCy = it.target.box.cy;

                    float adx = loc.approach_dx * c + loc.approach_dy * s;
                    float ady = -loc.approach_dx * s + loc.approach_dy * c;
                    if (it.target.approach_dx * adx + it.target.approach_dy * ady < -0.3f) {
                        it.target.approach_dx = adx;
                        it.target.approach_dy = ady;
                    } else {
                        it.target.approach_dx = (1.0f - alpha) * it.target.approach_dx + alpha * adx;
                        it.target.approach_dy = (1.0f - alpha) * it.target.approach_dy + alpha * ady;
                    }
                    float al = hypotf(it.target.approach_dx, it.target.approach_dy);
                    if (al > 0.05f) {
                        it.target.approach_dx /= al;
                        it.target.approach_dy /= al;
                    } else {
                        it.target.approach_dx = adx;
                        it.target.approach_dy = ady;
                    }
                    // Waypoint VŽDY přesně na kružnici 380 mm od svíčky (nikdy se tětivově nevtáhne pod 240 mm!)
                    it.target.waypoint_x = it.target.candle_x - it.target.approach_dx * 380.0f;
                    it.target.waypoint_y = it.target.candle_y - it.target.approach_dy * 380.0f;

                    // Hierarchie tvarů: potvrzený ROH (2 stěny) ani potvrzená STĚNA se po ustálení neshazují na SOLO
                    if (loc.type == TARGET_CORNER) {
                        it.target.type = TARGET_CORNER;
                    } else if (loc.type == TARGET_WALL) {
                        if (!(it.target.type == TARGET_CORNER && !isWarmup && it.target.wall_count >= 2)) {
                            it.target.type = TARGET_WALL;
                        }
                    } else {
                        if (isWarmup || it.target.wall_count == 0) {
                            it.target.type = TARGET_SOLO;
                        }
                    }

                    if (loc.wall_count >= 2) {
                        it.target.wall_count = 2;
                        for (int w = 0; w < 2; w++) {
                            toWorld(loc.walls[w].x1, loc.walls[w].y1, it.target.walls[w].x1, it.target.walls[w].y1);
                            toWorld(loc.walls[w].x2, loc.walls[w].y2, it.target.walls[w].x2, it.target.walls[w].y2);
                            it.target.walls[w].length_mm = loc.walls[w].length_mm;
                        }
                    } else if (loc.wall_count == 1) {
                        if (it.target.type != TARGET_CORNER || it.target.wall_count < 2) {
                            it.target.wall_count = 1;
                            toWorld(loc.walls[0].x1, loc.walls[0].y1, it.target.walls[0].x1, it.target.walls[0].y1);
                            toWorld(loc.walls[0].x2, loc.walls[0].y2, it.target.walls[0].x2, it.target.walls[0].y2);
                            it.target.walls[0].length_mm = loc.walls[0].length_mm;
                        }
                    } else if (it.target.type == TARGET_SOLO) {
                        it.target.wall_count = 0;
                    }
                    it.target.travel_dist_mm = hypotf(it.target.waypoint_x, it.target.waypoint_y);
                }
            } else if (_count < MAX_TARGETS) {
                // Pravidla soutěže: min. rozestup svíček je 800 mm -> 600 mm spolehlivě zakáže falešné duplikáty u stěn!
                bool tooClose = false;
                for (int j = 0; j < _count; j++) {
                    if (hypotf(cx - _items[j].target.candle_x, cy - _items[j].target.candle_y) < 600.0f) {
                        tooClose = true;
                        break;
                    }
                }
                if (!tooClose) {
                    Item& it = _items[_count];
                    memset(&it, 0, sizeof(it));
                    it.target = loc;
                    it.target.id = _count + 1;
                    it.target.candle_x = cx;
                    it.target.candle_y = cy;
                    it.target.waypoint_x = wpx;
                    it.target.waypoint_y = wpy;
                    toWorld(loc.box.cx, loc.box.cy, it.worldBoxCx, it.worldBoxCy);
                    it.target.box.cx = it.worldBoxCx;
                    it.target.box.cy = it.worldBoxCy;
                    it.target.approach_dx = loc.approach_dx * c + loc.approach_dy * s;
                    it.target.approach_dy = -loc.approach_dx * s + loc.approach_dy * c;
                    if (loc.type == TARGET_SOLO) {
                        it.target.wall_count = 0;
                    } else {
                        for (int w = 0; w < loc.wall_count && w < 2; w++) {
                            toWorld(loc.walls[w].x1, loc.walls[w].y1, it.target.walls[w].x1, it.target.walls[w].y1);
                            toWorld(loc.walls[w].x2, loc.walls[w].y2, it.target.walls[w].x2, it.target.walls[w].y2);
                        }
                    }
                    it.target.travel_dist_mm = hypotf(wpx, wpy);
                    it.target.is_visible = true;
                    it.target.hits = 1;
                    it.hits = 1;
                    it.bestViewDistMm = dCurr;
                    matched[_count] = true;
                    _count++;
                }
            }
        }
    }

    // Vrátí potvrzené cíle ze statické mapy (v souřadnicích startu — ideální pro SNAPSHOT!)
    int getConfirmed(TargetDetail* out, int maxOut, int minHits = 5) const {
        int n = 0;
        for (int i = 0; i < _count && n < maxOut; i++) {
            if (_items[i].hits >= minHits) {
                out[n] = _items[i].target;
                out[n].id = n + 1;
                n++;
            }
        }
        return n;
    }

    int      count() const        { return _count; }
    uint32_t totalUpdates() const { return _totalUpdates; }

private:
    static const int MAX_BANNED = 8;
    struct Item {
        TargetDetail target;
        int          hits;
        float        bestViewDistMm;
        float        worldBoxCx;
        float        worldBoxCy;
    };
    Item     _items[MAX_TARGETS];
    int      _count = 0;
    float    _banX[MAX_BANNED] = {0};
    float    _banY[MAX_BANNED] = {0};
    int      _banCount = 0;
    uint32_t _totalUpdates = 0;
};
