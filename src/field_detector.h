#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#ifdef ARDUINO
#include "d200_types.h"
#endif

// =============================================================================
//  field_detector.h — Sjednocená automatická detekce hrací plochy (ESP32 + PC)
//
//  Určí obdélník pole z prvních ~10 plných 360° skenů na startu a ZAMKNE ho:
//    1. Časová paměť (720 úhlových binů × 10 skenů, medián + IQR jitter_mm)
//    2. Split-and-Merge úsečky + dominantní úhly (mod 90°) + protažené zdi přes stíny
//    3. AUTO výběr:
//       - VOLNÝ PROSTOR (0 zdí, <110 bodů, <=4 malé shluky)
//       - MÍSTNOST (rovné zdi na >=3 stranách, zastropováno max na 3.5×2.4 m)
//       - OBÁLKA OKOLÍ (boty, nohy diváků, 1–2 zdi + boty, tělocvična s halo pásmem)
//         s preferencí na největší čistý obdélník a měkký poměr stran 3.5 : 2.4
//    4. Po zamčení poskytuje rychlou masku isInsideField() pro ořez všeho vně pole
//       před stávajícím jádrem BoxDetector / TargetExtractor / StaticMapTracker.
//
//  Bez dynamické alokace (nulová fragmentace heapu na ESP32).
//  Všechna pracovní pole jsou členy třídy (minimální zátěž stacku).
// =============================================================================

namespace fd {

static constexpr float FD_PI = 3.14159265358979323846f;
static constexpr float FD_DEG2RAD = FD_PI / 180.0f;
static constexpr float FD_RAD2DEG = 180.0f / FD_PI;

static constexpr float FD_MAX_SHORT_MM = 2400.0f;
static constexpr float FD_MAX_LONG_MM  = 3500.0f;
static constexpr float FD_TARGET_RATIO = FD_MAX_LONG_MM / FD_MAX_SHORT_MM; // ~1.4583

static constexpr int FD_ACC_BINS   = 540; // ~0.67° rozlišení (přesné i pro 30cm stěny na 3.5 m, jen 16 KB RAM)
static constexpr int FD_ACC_WINDOW = 10;
static constexpr int FD_MAX_PTS    = 720;
static constexpr int FD_MAX_SEGS   = 48;
static constexpr int FD_MAX_EWALLS = 10;
static constexpr int FD_MAX_CLUST  = 40;
static constexpr int FD_MAX_EVAL   = 220;
static constexpr int FD_MAX_CHAINS = 48;
static constexpr int FD_MAX_PIECES = 12;

enum EnvType : uint8_t {
    FD_ENV_NONE     = 0,
    FD_ENV_OPEN     = 1, // čistý volný prostor (jen <=4 svíčky)
    FD_ENV_ROOM     = 2, // rovné zdi místnosti (>=3 strany)
    FD_ENV_ENVELOPE = 3  // obálka okolí (boty, diváci, 1–2 zdi + boty)
};

static inline const char* envTypeName(EnvType e) {
    switch (e) {
        case FD_ENV_OPEN:     return "VOLNO";
        case FD_ENV_ROOM:     return "MISTNOST";
        case FD_ENV_ENVELOPE: return "OBALKA";
        default:              return "NEZNAMO";
    }
}

struct FDPoint {
    float x, y;
    float angle_deg;
    float dist_mm;
    float jitter_mm;
    uint8_t intensity;
};

struct FDLineSeg {
    float x1, y1, x2, y2;
    float length_mm;
    float rmse_mm;
    float angle_deg; // [0, 180)
    int idx_start;   // rozsah v pracovním poli segIdxPool
    int idx_count;
};

struct FDExtWall {
    float x1, y1, x2, y2;
    float visible_len_mm;
    float span_len_mm;
    float angle_deg; // [0, 180)
    int piece_count;
};

struct FDCluster {
    float cx, cy;
    float min_x, max_x, min_y, max_y;
    float span_mm;
    float med_jitter_mm;
    int point_count;
    bool is_large;
    int idx_start;   // rozsah v clustIdxPool
    int idx_count;
};

struct FieldFit {
    bool valid = false;
    bool locked = false;
    bool long_wall_start = false;
    bool capped_to_max = false;
    EnvType env_type = FD_ENV_NONE;

    float field_w_mm = FD_MAX_SHORT_MM;
    float field_h_mm = FD_MAX_LONG_MM;
    float robot_x_mm = FD_MAX_SHORT_MM * 0.5f;
    float robot_y_mm = 150.0f;
    float field_theta_deg = 0.0f; // otočení pole vůči robotu (stejná konvence jako field_viz.py)

    float score = -1e18f;
    float wall_align_score = 0.0f;
    float confidence = 0.0f; // 0..1
    int stable_hits = 0;
    int wall_intrusions = 0;
    int occluded_checks = 0;
    int inside_objects = 0;
    int ext_wall_count = 0;
    int cluster_count = 0;
    uint32_t calc_time_us = 0;
};

// ---- Pomocné úhlové a geometrické funkce ----
static inline float normAngle180(float a) {
    a = fmodf(a, 180.0f);
    if (a < 0.0f) a += 180.0f;
    return a;
}

static inline float angleDiffSigned(float a, float b) {
    float d = fmodf(a - b + 540.0f, 360.0f) - 180.0f;
    return d;
}

static inline float angleDiff90(float a, float b) {
    float d = fabsf(fmodf(a - b, 90.0f));
    if (d > 45.0f) d = 90.0f - d;
    return d;
}

static inline float angleDiff180(float a, float b) {
    float d = fabsf(normAngle180(a) - normAngle180(b));
    if (d > 90.0f) d = 180.0f - d;
    return d;
}

static inline float pointToLineDist(float px, float py, float x1, float y1, float x2, float y2) {
    float dx = x2 - x1;
    float dy = y2 - y1;
    float ln = sqrtf(dx * dx + dy * dy);
    if (ln < 1e-4f) return sqrtf((px - x1) * (px - x1) + (py - y1) * (py - y1));
    return fabsf(dy * px - dx * py + x2 * y1 - y2 * x1) / ln;
}

// Převod bodu ze souřadnic startovního robota (X doprava, Y dopředu) do pole (X podél start. stěny, Y do pole)
static inline void robotToField(const FieldFit& fit, float rx, float ry, float& fx, float& fy) {
    float rad = fit.field_theta_deg * FD_DEG2RAD;
    float uxx = cosf(rad), uxy = -sinf(rad);
    float uyx = sinf(rad), uyy =  cosf(rad);
    fx = fit.robot_x_mm + rx * uxx + ry * uxy;
    fy = fit.robot_y_mm + rx * uyx + ry * uyy;
}

// Převod bodu z pole zpět do souřadnic startovního robota
static inline void fieldToRobot(const FieldFit& fit, float fx, float fy, float& rx, float& ry) {
    float rad = fit.field_theta_deg * FD_DEG2RAD;
    float uxx = cosf(rad), uxy = -sinf(rad);
    float uyx = sinf(rad), uyy =  cosf(rad);
    float dx = fx - fit.robot_x_mm;
    float dy = fy - fit.robot_y_mm;
    rx = dx * uxx + dy * uyx;
    ry = dx * uxy + dy * uyy;
}

// =============================================================================
//  Vrstva 1 paměti: Úhlový mediánový akumulátor (720 binů × 10 skenů, bez heapu)
// =============================================================================
class ScanAccumulator {
public:
    float minRangeMm = 130.0f;
    uint8_t minIntensity = 15;

    ScanAccumulator() { reset(); }

    void reset() {
        memset(distBuf_, 0, sizeof(distBuf_));
        memset(intBuf_, 0, sizeof(intBuf_));
        head_ = 0;
        count_ = 0;
        lastGoodPts_ = 0;
    }

    int scanCount() const { return count_; }

    // Přijme 1 plný 360° sken (vynechá očividně useknutý půl-sken, pokud už máme plný)
    bool pushRaw(const float* anglesDeg, const float* distsMm, const uint8_t* intens, int nPts) {
        if (nPts < 20) return false;
        if (lastGoodPts_ >= 500 && nPts < (lastGoodPts_ * 72) / 100) {
            return false; // ochrana proti useknutým půl-skenům typu 348/624 bodů
        }
        if (nPts >= 450) lastGoodPts_ = nPts;

        int slot = head_;
        head_ = (head_ + 1) % FD_ACC_WINDOW;
        if (count_ < FD_ACC_WINDOW) count_++;

        memset(distBuf_[slot], 0, sizeof(distBuf_[slot]));
        memset(intBuf_[slot], 0, sizeof(intBuf_[slot]));

        constexpr float binScale = (float)FD_ACC_BINS / 360.0f;
        for (int i = 0; i < nPts; ++i) {
            float a = fmodf(anglesDeg[i], 360.0f);
            if (a < 0.0f) a += 360.0f;
            int b = (int)(a * binScale) % FD_ACC_BINS;
            float d = distsMm[i];
            if (d <= 0.0f) {
                continue;
            } else if (d >= minRangeMm && intens[i] >= minIntensity && d < 65000.0f) {
                uint16_t d16 = (uint16_t)(d + 0.5f);
                // Ponecháme nejbližší platný zásah v binu, pokud by spadly 2 body do téhož 0.5° okna
                if (distBuf_[slot][b] == 0 || d16 < distBuf_[slot][b]) {
                    distBuf_[slot][b] = d16;
                    intBuf_[slot][b] = intens[i];
                }
            }
        }
        return true;
    }

    int getStabilized(FDPoint* outPts, int maxOut) const {
        if (count_ == 0 || maxOut <= 0) return 0;
        const int minHits = (count_ == 1) ? 1 : std::max(2, (int)ceilf(count_ * 0.38f));
        const float stepDeg = 360.0f / (float)FD_ACC_BINS;

        int outN = 0;
        float ds[FD_ACC_WINDOW];
        uint8_t is[FD_ACC_WINDOW];

        for (int b = 0; b < FD_ACC_BINS && outN < maxOut; ++b) {
            int hits = 0;
            for (int s = 0; s < count_; ++s) {
                if (distBuf_[s][b] > 0) {
                    ds[hits] = (float)distBuf_[s][b];
                    is[hits] = intBuf_[s][b];
                    hits++;
                }
            }
            if (hits < minHits) continue;

            for (int a = 1; a < hits; ++a) {
                float kd = ds[a]; int bpos = a - 1;
                while (bpos >= 0 && ds[bpos] > kd) { ds[bpos + 1] = ds[bpos]; bpos--; }
                ds[bpos + 1] = kd;
                uint8_t ki = is[a]; int cpos = a - 1;
                while (cpos >= 0 && is[cpos] > ki) { is[cpos + 1] = is[cpos]; cpos--; }
                is[cpos + 1] = ki;
            }
            float medD = ds[hits / 2];
            float p25  = ds[hits / 4];
            float p75  = ds[(hits * 3) / 4];
            float spread = p75 - p25;
            uint8_t medI = is[hits / 2];

            float thr = std::max(60.0f, 0.028f * medD);
            float sumIn = 0.0f;
            int cntIn = 0;
            for (int k = 0; k < hits; ++k) {
                if (fabsf(ds[k] - medD) <= thr) {
                    sumIn += ds[k];
                    cntIn++;
                }
            }

            float finalD = -1.0f;
            if (cntIn >= minHits) {
                finalD = sumIn / (float)cntIn;
            } else if (count_ > 1 && spread > 45.0f) {
                finalD = medD;
            }
            if (finalD > 0.0f) {
                float ang = (b + 0.5f) * stepDeg;
                float rad = ang * FD_DEG2RAD;
                outPts[outN].angle_deg = ang;
                outPts[outN].dist_mm   = finalD;
                outPts[outN].x         = finalD * sinf(rad);
                outPts[outN].y         = finalD * cosf(rad);
                outPts[outN].intensity = medI;
                outPts[outN].jitter_mm = spread;
                outN++;
            }
        }
        return outN;
    }

private:
    uint16_t distBuf_[FD_ACC_WINDOW][FD_ACC_BINS];
    uint8_t  intBuf_[FD_ACC_WINDOW][FD_ACC_BINS];
    int head_ = 0;
    int count_ = 0;
    int lastGoodPts_ = 0;
};

// =============================================================================
//  Vrstva 2 paměti: Stabilizátor obdélníku (EMA + hystereze proti problikávání)
// =============================================================================
class FieldStabilizer {
public:
    void reset() {
        hasStable_ = false;
        hasPending_ = false;
        pendingCount_ = 0;
        stable_ = FieldFit();
        pending_ = FieldFit();
    }

    static bool isClose(const FieldFit& a, const FieldFit& b) {
        if (a.long_wall_start != b.long_wall_start) return false;
        if (fabsf(angleDiffSigned(a.field_theta_deg, b.field_theta_deg)) > 10.0f) return false;
        float dr = hypotf(a.robot_x_mm - b.robot_x_mm, a.robot_y_mm - b.robot_y_mm);
        if (dr > 280.0f) return false;
        if (fabsf(a.field_w_mm - b.field_w_mm) > 220.0f) return false;
        if (fabsf(a.field_h_mm - b.field_h_mm) > 220.0f) return false;
        return true;
    }

    FieldFit update(const FieldFit& cand) {
        if (!cand.valid) return hasStable_ ? stable_ : cand;

        if (!hasStable_) {
            stable_ = cand;
            stable_.stable_hits = 1;
            stable_.confidence = 0.25f;
            hasStable_ = true;
            return stable_;
        }

        if (isClose(stable_, cand)) {
            float alpha = (stable_.stable_hits >= 5) ? 0.16f : 0.30f;
            stable_.field_w_mm = stable_.field_w_mm * (1.0f - alpha) + cand.field_w_mm * alpha;
            stable_.field_h_mm = stable_.field_h_mm * (1.0f - alpha) + cand.field_h_mm * alpha;
            stable_.robot_x_mm = stable_.robot_x_mm * (1.0f - alpha) + cand.robot_x_mm * alpha;
            stable_.robot_y_mm = stable_.robot_y_mm * (1.0f - alpha) + cand.robot_y_mm * alpha;
            float dth = angleDiffSigned(cand.field_theta_deg, stable_.field_theta_deg);
            stable_.field_theta_deg = angleDiffSigned(stable_.field_theta_deg + alpha * dth, 0.0f);
            stable_.score = stable_.score * (1.0f - alpha) + cand.score * alpha;
            stable_.capped_to_max   = cand.capped_to_max;
            stable_.env_type        = cand.env_type;
            stable_.wall_intrusions = cand.wall_intrusions;
            stable_.occluded_checks = cand.occluded_checks;
            stable_.wall_align_score = cand.wall_align_score;
            stable_.inside_objects  = cand.inside_objects;
            stable_.ext_wall_count  = cand.ext_wall_count;
            stable_.cluster_count   = cand.cluster_count;
            stable_.stable_hits     = std::min(100, stable_.stable_hits + 1);
            stable_.confidence      = std::min(1.0f, stable_.stable_hits / 7.0f);
            hasPending_ = false;
            pendingCount_ = 0;
            return stable_;
        }

        bool muchBetter = (cand.score > stable_.score + 240.0f) ||
                          (cand.wall_intrusions + 3 < stable_.wall_intrusions);
        if (muchBetter) {
            if (hasPending_ && isClose(pending_, cand)) {
                pendingCount_++;
                pending_ = cand;
            } else {
                pending_ = cand;
                pendingCount_ = 1;
                hasPending_ = true;
            }
            if (pendingCount_ >= 5) {
                stable_ = cand;
                stable_.stable_hits = 3;
                stable_.confidence = 0.50f;
                hasPending_ = false;
                pendingCount_ = 0;
                return stable_;
            }
        } else {
            hasPending_ = false;
            pendingCount_ = 0;
        }

        stable_.confidence = std::max(0.35f, stable_.confidence - 0.03f);
        return stable_;
    }

private:
    bool hasStable_ = false;
    bool hasPending_ = false;
    int pendingCount_ = 0;
    FieldFit stable_;
    FieldFit pending_;
};

// =============================================================================
//  Hlavní třída FieldDetector (sjednocená detekce pole pro ESP32 + PC)
// =============================================================================
class FieldDetector {
public:
    // Parametry ladění (odpovídají ověřenému field_viz.py)
    float roomWallMinLenMm = 520.0f;
    float clusterMergeMm   = 205.0f;
    float largeObsSpanMm   = 560.0f;
    float wallMarginMm     = 140.0f;
    float edgeMinMm        = 210.0f;
    float minCandleSepMm   = 560.0f;
    float robotStartYMm    = 150.0f;

    // Elastický rozsah hřiště (automaticky od malých testovacích polí po max 3.5×2.4 m)
    float minShortMm = 1400.0f;
    float minLongMm  = 1800.0f;

    // Přijetí na startu a zamčení pole
    int   autoLockMinScans = 10;
    float autoLockMinConf  = 0.85f;

    FieldDetector() { reset(); }

    void reset() {
        acc_.reset();
        stab_.reset();
        locked_ = false;
        lockedFit_ = FieldFit();
        lastFit_ = FieldFit();
        lastStabCount_ = 0;
    }

    bool isLocked() const { return locked_; }
    const FieldFit& lockedFit() const { return lockedFit_; }
    const FieldFit& lastFit() const { return lastFit_; }
    int memoryScans() const { return acc_.scanCount(); }
    int lastStabilizedCount() const { return lastStabCount_; }

    void lockNow() {
        if (lastFit_.valid) {
            lockedFit_ = lastFit_;
            lockedFit_.locked = true;
            locked_ = true;
        }
    }

    void unlock() {
        locked_ = false;
        lockedFit_.locked = false;
    }

    // Přijme 1 sken, aktualizuje paměť a pokud není pole zamčené, přepočítá FieldFit
    const FieldFit& pushAndAnalyze(
        const float* anglesDeg,
        const float* distsMm,
        const uint8_t* intens,
        int nPts,
        bool autoLock = true
    ) {
        if (locked_) return lockedFit_;

        acc_.pushRaw(anglesDeg, distsMm, intens, nPts);
        lastStabCount_ = acc_.getStabilized(pts_, FD_MAX_PTS);

        if (lastStabCount_ < 4) {
            lastFit_ = FieldFit();
            return lastFit_;
        }

        // 1. Rovné úseky + dominantní úhly + protažené vnější zdi přes stíny
        segCount_ = 0;
        segIdxTop_ = 0;
        extractSegments();
        domCount_ = findDominantAngles();
        ewCount_ = buildExtendedWalls();

        // Označit body náležící k protaženým zdem místnosti
        memset(wallMask_, 0, lastStabCount_);
        for (int i = 0; i < ewCount_; ++i) {
            for (int k = 0; k < ewIdxCount_[i]; ++k) {
                int pi = ewIdx_[i][k];
                if (pi >= 0 && pi < lastStabCount_) wallMask_[pi] = 1;
            }
        }

        // 2. Před-shlukování volných bodů
        clustCount_ = 0;
        clustIdxTop_ = 0;
        extractClusters(clusterMergeMm);

        // 3. Sjednocený AUTO výběr: volno -> místnost (>=3 zdi) -> obálka okolí (boty/diváci/tělocvična)
        FieldFit cand;
        bool anyLarge = false;
        for (int i = 0; i < clustCount_; ++i) {
            if (clusters_[i].is_large) { anyLarge = true; break; }
        }

        if (ewCount_ == 0 && lastStabCount_ < 110 && clustCount_ <= 4 && !anyLarge) {
            cand = fitOpenSpace();
            cand.env_type = FD_ENV_OPEN;
        } else {
            cand = (ewCount_ >= 2 && domCount_ > 0) ? fitAutoRoom() : FieldFit();
            if (cand.valid) {
                cand.env_type = FD_ENV_ROOM;
            } else {
                cand = fitEnvelopeField();
                cand.env_type = (lastStabCount_ < 60) ? FD_ENV_OPEN : FD_ENV_ENVELOPE;
            }
        }
        cand.ext_wall_count = ewCount_;
        cand.cluster_count = clustCount_;

        lastFit_ = stab_.update(cand);
        lastFit_.ext_wall_count = ewCount_;
        lastFit_.cluster_count = clustCount_;

        if (autoLock && lastFit_.valid && acc_.scanCount() >= autoLockMinScans && lastFit_.confidence >= autoLockMinConf) {
            lockNow();
            return lockedFit_;
        }
        return lastFit_;
    }

#ifdef ARDUINO
    const FieldFit& pushAndAnalyze(const LidarPoint* pts, int nPts, bool autoLock = true) {
        int n = std::min(nPts, FD_MAX_PTS);
        if (nPts <= FD_MAX_PTS) {
            for (int i = 0; i < n; ++i) {
                inAng_[i] = pts[i].angle_deg;
                inDst_[i] = pts[i].valid ? pts[i].dist_mm : 0.0f;
                inInt_[i] = pts[i].intensity;
            }
        } else {
            // Při 3 Hz (~1300 bodů) rovnoměrně převzorkuj přes celých 360°, ať se neuřízne druhá polovina!
            for (int i = 0; i < FD_MAX_PTS; ++i) {
                int idx = (i * nPts) / FD_MAX_PTS;
                inAng_[i] = pts[idx].angle_deg;
                inDst_[i] = pts[idx].valid ? pts[idx].dist_mm : 0.0f;
                inInt_[i] = pts[idx].intensity;
            }
        }
        return pushAndAnalyze(inAng_, inDst_, inInt_, n, autoLock);
    }

    // Zneplatní (valid=false) všechny body vne zamčeného pole (odfiltruje zdi, boty, nohy diváků)
    int maskOutsidePoints(LidarPoint* pts, int nPts, float robotFieldX, float robotFieldY, float robotHeadingDeg, float marginMm = -1.0f) const {
        if (!locked_ && !lastFit_.valid) return nPts;
        const FieldFit& f = locked_ ? lockedFit_ : lastFit_;
        float m = (marginMm < 0.0f) ? wallMarginMm : marginMm;
        float hRad = robotHeadingDeg * FD_DEG2RAD;
        float sinH = sinf(hRad), cosH = cosf(hRad);
        int kept = 0;
        for (int i = 0; i < nPts; ++i) {
            if (!pts[i].valid) continue;
            // Transformace bodu z robota (X doprava, Y dopředu) do pole (fx, fy)
            float fx = robotFieldX + pts[i].x * cosH + pts[i].y * sinH;
            float fy = robotFieldY - pts[i].x * sinH + pts[i].y * cosH;
            if (fx < m || fx > f.field_w_mm - m || fy < m || fy > f.field_h_mm - m) {
                pts[i].valid = false;
            } else {
                kept++;
            }
        }
        return kept;
    }
#endif

    // Maska pro surový bod ve startovních souřadnicích robota
    bool isInsideStartField(float rx, float ry, float marginMm = -1.0f) const {
        const FieldFit& f = locked_ ? lockedFit_ : lastFit_;
        if (!f.valid) return true;
        float m = (marginMm < 0.0f) ? wallMarginMm : marginMm;
        float fx, fy;
        robotToField(f, rx, ry, fx, fy);
        return (fx >= m && fx <= f.field_w_mm - m && fy >= m && fy <= f.field_h_mm - m);
    }

private:
    ScanAccumulator acc_;
    FieldStabilizer stab_;
    bool locked_ = false;
    FieldFit lockedFit_;
    FieldFit lastFit_;
    int lastStabCount_ = 0;

    // Pracovní buffery (v objektu na heapu, nikoli na stacku!)
    FDPoint   pts_[FD_MAX_PTS];
    uint8_t   wallMask_[FD_MAX_PTS];

    FDLineSeg segs_[FD_MAX_SEGS];
    int       segCount_ = 0;
    int16_t   segIdxPool_[FD_MAX_PTS * 2];
    int       segIdxTop_ = 0;

    int16_t   chainStart_[FD_MAX_CHAINS];
    int16_t   chainLen_[FD_MAX_CHAINS];
    int16_t   chainPool_[FD_MAX_PTS];
    int       chainPoolTop_ = 0;
    int16_t   splitBuf_[FD_MAX_PTS];

    float     domAngles_[2];
    int       domCount_ = 0;

    FDExtWall extWalls_[FD_MAX_EWALLS];
    int       ewCount_ = 0;
    int16_t   ewIdx_[FD_MAX_EWALLS][180];
    int16_t   ewIdxCount_[FD_MAX_EWALLS];
    int16_t   ewPieces_[FD_MAX_EWALLS][FD_MAX_PIECES];
    int16_t   ewPieceCount_[FD_MAX_EWALLS];

    FDCluster clusters_[FD_MAX_CLUST];
    int       clustCount_ = 0;
    int16_t   clustIdxPool_[FD_MAX_PTS];
    int       clustIdxTop_ = 0;
    uint8_t   freeVisited_[FD_MAX_PTS];
    int16_t   freeIdxs_[FD_MAX_PTS];
    int16_t   bfsQueue_[FD_MAX_PTS];

    // Buffery pro fitEnvelopeField
    int16_t evalIdxs_[FD_MAX_EVAL];
    float   pxArr_[FD_MAX_EVAL], pyArr_[FD_MAX_EVAL], pdistArr_[FD_MAX_EVAL];
    int16_t psecArr_[FD_MAX_EVAL];
    int16_t origToEval_[FD_MAX_PTS];
    int16_t candleEvalStart_[FD_MAX_CLUST];
    int16_t candleEvalCount_[FD_MAX_CLUST];
    int16_t candleEvalPool_[FD_MAX_EVAL * 2];
    float   candleCx_[FD_MAX_CLUST], candleCy_[FD_MAX_CLUST];
    int16_t candlePCnt_[FD_MAX_CLUST];
    int     candleEvalN_ = 0;

#ifdef ARDUINO
    float   inAng_[FD_MAX_PTS];
    float   inDst_[FD_MAX_PTS];
    uint8_t inInt_[FD_MAX_PTS];
#endif

    // ---- PCA proložení úsečky z pole indexů ----
    bool pcaFitSegment(const int16_t* idxs, int n, FDLineSeg& out) {
        if (n < 3) return false;
        float mx = 0.0f, my = 0.0f;
        for (int i = 0; i < n; ++i) {
            mx += pts_[idxs[i]].x;
            my += pts_[idxs[i]].y;
        }
        mx /= n; my /= n;

        float sxx = 0.0f, sxy = 0.0f, syy = 0.0f;
        for (int i = 0; i < n; ++i) {
            float dx = pts_[idxs[i]].x - mx;
            float dy = pts_[idxs[i]].y - my;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        float th = 0.5f * atan2f(2.0f * sxy, sxx - syy);
        float ux = cosf(th), uy = sinf(th);
        float nx = -uy, ny = ux;

        float minT = 1e9f, maxT = -1e9f, errSq = 0.0f;
        for (int i = 0; i < n; ++i) {
            float dx = pts_[idxs[i]].x - mx;
            float dy = pts_[idxs[i]].y - my;
            float t = dx * ux + dy * uy;
            float e = dx * nx + dy * ny;
            if (t < minT) minT = t;
            if (t > maxT) maxT = t;
            errSq += e * e;
        }
        out.x1 = mx + minT * ux; out.y1 = my + minT * uy;
        out.x2 = mx + maxT * ux; out.y2 = my + maxT * uy;
        out.length_mm = maxT - minT;
        out.rmse_mm = sqrtf(errSq / n);
        out.angle_deg = normAngle180(th * FD_RAD2DEG);
        out.idx_start = 0;
        out.idx_count = n;
        return true;
    }

    // ---- Krok 1: Split-and-Merge ----
    void splitChain(const int16_t* idxs, int n, int depth = 0) {
        if (n < 4 || segCount_ >= FD_MAX_SEGS || depth > 14) return;
        const FDPoint& a = pts_[idxs[0]];
        const FDPoint& b = pts_[idxs[n - 1]];
        float maxD = -1.0f;
        int splitK = -1;
        for (int k = 1; k < n - 1; ++k) {
            float d = pointToLineDist(pts_[idxs[k]].x, pts_[idxs[k]].y, a.x, a.y, b.x, b.y);
            if (d > maxD) { maxD = d; splitK = k; }
        }
        float avgR = 0.5f * (a.dist_mm + b.dist_mm);
        float thresh = std::max(38.0f, std::min(80.0f, 0.013f * avgR + 20.0f));
        if (maxD > thresh && splitK > 0) {
            splitChain(idxs, splitK + 1, depth + 1);
            splitChain(idxs + splitK, n - splitK, depth + 1);
        } else {
            FDLineSeg seg;
            if (pcaFitSegment(idxs, n, seg) && seg.length_mm >= 120.0f && seg.rmse_mm <= 40.0f) {
                if (segIdxTop_ + n <= FD_MAX_PTS * 2) {
                    seg.idx_start = segIdxTop_;
                    memcpy(&segIdxPool_[segIdxTop_], idxs, n * sizeof(int16_t));
                    segIdxTop_ += n;
                    segs_[segCount_++] = seg;
                }
            }
        }
    }

    void extractSegments() {
        int n = lastStabCount_;
        if (n < 4) return;

        int nCh = 0;
        chainPoolTop_ = 0;
        int curStart = 0, curLen = 1;
        chainPool_[chainPoolTop_++] = 0;

        for (int i = 1; i < n; ++i) {
            const FDPoint& p0 = pts_[i - 1];
            const FDPoint& p1 = pts_[i];
            float da = p1.angle_deg - p0.angle_deg;
            float d  = hypotf(p1.x - p0.x, p1.y - p0.y);
            float maxGap = std::max(115.0f, 0.055f * std::min(p0.dist_mm, p1.dist_mm));
            if (da > 7.0f || d > maxGap) {
                if (curLen >= 4 && nCh < FD_MAX_CHAINS) {
                    chainStart_[nCh] = curStart;
                    chainLen_[nCh] = curLen;
                    nCh++;
                }
                curStart = chainPoolTop_;
                curLen = 0;
            }
            if (chainPoolTop_ < FD_MAX_PTS) {
                chainPool_[chainPoolTop_++] = i;
                curLen++;
            }
        }
        if (curLen >= 4 && nCh < FD_MAX_CHAINS) {
            chainStart_[nCh] = curStart;
            chainLen_[nCh] = curLen;
            nCh++;
        }

        // Spojení přes 0°/360°
        bool mergedWrap = false;
        if (nCh >= 2 && chainPool_[chainStart_[0]] == 0 &&
            chainPool_[chainStart_[nCh - 1] + chainLen_[nCh - 1] - 1] == n - 1) {
            const FDPoint& p0 = pts_[n - 1];
            const FDPoint& p1 = pts_[0];
            float da = (360.0f - p0.angle_deg) + p1.angle_deg;
            float d = hypotf(p1.x - p0.x, p1.y - p0.y);
            float maxGap = std::max(115.0f, 0.055f * std::min(p0.dist_mm, p1.dist_mm));
            if (da <= 7.0f && d <= maxGap) {
                int lLast = chainLen_[nCh - 1];
                int lFirst = chainLen_[0];
                if (lLast + lFirst <= FD_MAX_PTS) {
                    memcpy(splitBuf_, &chainPool_[chainStart_[nCh - 1]], lLast * sizeof(int16_t));
                    memcpy(splitBuf_ + lLast, &chainPool_[chainStart_[0]], lFirst * sizeof(int16_t));
                    splitChain(splitBuf_, lLast + lFirst);
                    nCh--;
                    mergedWrap = true;
                }
            }
        }
        for (int c = (mergedWrap ? 1 : 0); c < nCh; ++c) {
            splitChain(&chainPool_[chainStart_[c]], chainLen_[c]);
        }
    }

    int findDominantAngles() {
        float bins[45];
        memset(bins, 0, sizeof(bins));
        int candN = 0;
        for (int i = 0; i < segCount_; ++i) {
            if (segs_[i].length_mm < 220.0f) continue;
            candN++;
            float a90 = fmodf(segs_[i].angle_deg, 90.0f);
            if (a90 < 0.0f) a90 += 90.0f;
            int b = ((int)lroundf(a90 * 0.5f)) % 45;
            float lw = segs_[i].length_mm * 0.001f;
            bins[b] += lw * lw;
        }
        if (candN == 0) return 0;

        int found = 0;
        float usedAng[2] = {0.0f, 0.0f};
        for (int iter = 0; iter < 2; ++iter) {
            float bestV = 0.28f;
            int bestB = -1;
            for (int b = 0; b < 45; ++b) {
                float ang = b * 2.0f;
                if (found > 0 && angleDiff90(ang, usedAng[0]) <= 10.0f) continue;
                float v = bins[b] + 0.5f * bins[(b + 44) % 45] + 0.5f * bins[(b + 1) % 45];
                if (v > bestV) { bestV = v; bestB = b; }
            }
            if (bestB < 0) break;
            float peakAng = bestB * 2.0f;
            float sinS = 0.0f, cosS = 0.0f;
            for (int i = 0; i < segCount_; ++i) {
                if (segs_[i].length_mm < 220.0f) continue;
                float a90 = fmodf(segs_[i].angle_deg, 90.0f);
                if (a90 < 0.0f) a90 += 90.0f;
                if (angleDiff90(a90, peakAng) <= 8.0f) {
                    float lw = segs_[i].length_mm * 0.001f;
                    float w = lw * lw;
                    float rad4 = a90 * 4.0f * FD_DEG2RAD;
                    sinS += w * sinf(rad4);
                    cosS += w * cosf(rad4);
                }
            }
            float refined = fmodf((atan2f(sinS, cosS) * FD_RAD2DEG) * 0.25f, 90.0f);
            if (refined < 0.0f) refined += 90.0f;
            usedAng[found] = refined;
            domAngles_[found++] = refined;
        }
        return found;
    }

    int buildExtendedWalls() {
        int m = segCount_;
        if (m == 0) return 0;

        int parent[FD_MAX_SEGS];
        for (int i = 0; i < m; ++i) parent[i] = i;
        auto findRoot = [&](int x) {
            while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; }
            return x;
        };

        bool hasDom = (domCount_ > 0);
        float mainDom = hasDom ? domAngles_[0] : 0.0f;

        for (int i = 0; i < m; ++i) {
            for (int j = i + 1; j < m; ++j) {
                const FDLineSeg& si = segs_[i];
                const FDLineSeg& sj = segs_[j];
                bool aligned = hasDom && angleDiff90(si.angle_deg, mainDom) <= 10.0f &&
                               angleDiff90(sj.angle_deg, mainDom) <= 10.0f;
                if (angleDiff180(si.angle_deg, sj.angle_deg) > 9.0f) continue;
                const FDLineSeg& lo = (si.length_mm >= sj.length_mm) ? si : sj;
                const FDLineSeg& sh = (si.length_mm >= sj.length_mm) ? sj : si;
                float d1 = pointToLineDist(sh.x1, sh.y1, lo.x1, lo.y1, lo.x2, lo.y2);
                float d2 = pointToLineDist(sh.x2, sh.y2, lo.x1, lo.y1, lo.x2, lo.y2);
                if (std::max(d1, d2) > (aligned ? 105.0f : 80.0f)) continue;
                float gap = std::min(
                    std::min(hypotf(si.x1 - sj.x1, si.y1 - sj.y1), hypotf(si.x1 - sj.x2, si.y1 - sj.y2)),
                    std::min(hypotf(si.x2 - sj.x1, si.y2 - sj.y1), hypotf(si.x2 - sj.x2, si.y2 - sj.y2))
                );
                if (gap <= (aligned ? 2400.0f : 1500.0f)) {
                    int ri = findRoot(i), rj = findRoot(j);
                    if (ri != rj) parent[ri] = rj;
                }
            }
        }

        uint8_t seenRoot[FD_MAX_SEGS];
        memset(seenRoot, 0, sizeof(seenRoot));
        int ewN = 0;

        for (int i = 0; i < m && ewN < FD_MAX_EWALLS; ++i) {
            int rt = findRoot(i);
            if (seenRoot[rt]) continue;
            seenRoot[rt] = 1;

            int pCount = 0;
            float visLen = 0.0f;
            int allN = 0;
            int16_t mergedIdx[180];
            int16_t pieces[FD_MAX_PIECES];
            for (int j = 0; j < m; ++j) {
                if (findRoot(j) != rt) continue;
                if (pCount < FD_MAX_PIECES) pieces[pCount++] = (int16_t)j;
                visLen += segs_[j].length_mm;
                for (int k = 0; k < segs_[j].idx_count && allN < 180; ++k) {
                    mergedIdx[allN++] = segIdxPool_[segs_[j].idx_start + k];
                }
            }
            FDLineSeg mseg;
            if (!pcaFitSegment(mergedIdx, allN, mseg)) continue;

            bool aligned = hasDom && angleDiff90(mseg.angle_deg, mainDom) <= 10.0f;
            bool isSingle   = (pCount == 1 && visLen >= roomWallMinLenMm);
            bool isExtAlign = (aligned && pCount >= 2 && visLen >= 360.0f && mseg.length_mm >= 850.0f);
            bool isExtOther = (pCount >= 2 && visLen >= 520.0f && mseg.length_mm >= 950.0f);
            if (!(isSingle || isExtAlign || isExtOther)) continue;

            if (pCount >= 2) {
                float maxPErr = 0.0f;
                for (int q = 0; q < pCount; ++q) {
                    const FDLineSeg& ps = segs_[pieces[q]];
                    maxPErr = std::max(maxPErr, pointToLineDist(ps.x1, ps.y1, mseg.x1, mseg.y1, mseg.x2, mseg.y2));
                    maxPErr = std::max(maxPErr, pointToLineDist(ps.x2, ps.y2, mseg.x1, mseg.y1, mseg.x2, mseg.y2));
                }
                if (maxPErr > 110.0f) continue;
            }

            extWalls_[ewN] = {mseg.x1, mseg.y1, mseg.x2, mseg.y2, visLen, mseg.length_mm, mseg.angle_deg, pCount};
            ewIdxCount_[ewN] = (int16_t)allN;
            memcpy(ewIdx_[ewN], mergedIdx, allN * sizeof(int16_t));
            ewPieceCount_[ewN] = (int16_t)pCount;
            memcpy(ewPieces_[ewN], pieces, pCount * sizeof(int16_t));
            ewN++;
        }

        // Seřadit od nejdelšího rozpětí
        for (int i = 0; i < ewN; ++i) {
            for (int j = i + 1; j < ewN; ++j) {
                if (extWalls_[j].span_len_mm > extWalls_[i].span_len_mm) {
                    std::swap(extWalls_[i], extWalls_[j]);
                    std::swap(ewIdxCount_[i], ewIdxCount_[j]);
                    int16_t tmp[180];
                    memcpy(tmp, ewIdx_[i], sizeof(tmp));
                    memcpy(ewIdx_[i], ewIdx_[j], sizeof(tmp));
                    memcpy(ewIdx_[j], tmp, sizeof(tmp));
                }
            }
        }
        return ewN;
    }

    void extractClusters(float mergeMm) {
        int freeN = 0;
        for (int i = 0; i < lastStabCount_; ++i) {
            if (!wallMask_[i]) freeIdxs_[freeN++] = i;
        }
        if (freeN == 0) return;
        memset(freeVisited_, 0, freeN);
        float r2 = mergeMm * mergeMm;
        float jits[FD_MAX_PTS];

        for (int a = 0; a < freeN && clustCount_ < FD_MAX_CLUST; ++a) {
            if (freeVisited_[a]) continue;
            int qHead = 0, qTail = 0;
            bfsQueue_[qTail++] = a;
            freeVisited_[a] = 1;

            int startTop = clustIdxTop_;
            while (qHead < qTail) {
                int cur = bfsQueue_[qHead++];
                int pidx = freeIdxs_[cur];
                if (clustIdxTop_ < FD_MAX_PTS) clustIdxPool_[clustIdxTop_++] = pidx;
                float px = pts_[pidx].x, py = pts_[pidx].y;
                for (int b = 0; b < freeN; ++b) {
                    if (freeVisited_[b]) continue;
                    int qidx = freeIdxs_[b];
                    float dx = pts_[qidx].x - px;
                    float dy = pts_[qidx].y - py;
                    if (dx * dx + dy * dy <= r2) {
                        freeVisited_[b] = 1;
                        bfsQueue_[qTail++] = b;
                    }
                }
            }
            int cnt = clustIdxTop_ - startTop;
            if (cnt < 3) { clustIdxTop_ = startTop; continue; }

            float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
            float sx = 0.0f, sy = 0.0f;
            for (int k = 0; k < cnt; ++k) {
                const FDPoint& p = pts_[clustIdxPool_[startTop + k]];
                sx += p.x; sy += p.y;
                if (p.x < minX) minX = p.x;
                if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y;
                if (p.y > maxY) maxY = p.y;
                jits[k] = p.jitter_mm;
            }
            std::sort(jits, jits + cnt);
            float span = hypotf(maxX - minX, maxY - minY);
            clusters_[clustCount_++] = {
                sx / cnt, sy / cnt, minX, maxX, minY, maxY,
                span, jits[cnt / 2], cnt, (span > largeObsSpanMm), startTop, cnt
            };
        }
    }

    // ---- Krok 3A: Místnost se rovnými zdmi na >= 3 stranách (max 3.5×2.4 m) ----
    FieldFit fitAutoRoom() {
        FieldFit best;
        if (ewCount_ < 2 || domCount_ == 0) return best;

        float candTh[12];
        int thN = 0;
        for (int d = 0; d < domCount_; ++d) {
            float base = fmodf(90.0f - domAngles_[d], 90.0f);
            if (base < 0.0f) base += 90.0f;
            for (int k = -1; k <= 1; ++k) {
                float th = angleDiffSigned(base + k * 90.0f, 0.0f);
                if (th >= -52.0f && th <= 52.0f && thN < 12) {
                    bool dup = false;
                    for (int t = 0; t < thN; ++t) if (fabsf(th - candTh[t]) <= 2.0f) dup = true;
                    if (!dup) candTh[thN++] = th;
                }
            }
        }

        for (int ti = 0; ti < thN; ++ti) {
            float thetaDeg = candTh[ti];
            float rad = thetaDeg * FD_DEG2RAD;
            float uxx = cosf(rad), uxy = -sinf(rad);
            float uyx = sinf(rad), uyy =  cosf(rad);

            struct WallPos { float p, w; };
            WallPos lc[16], rc[16], bc[16], tc[16];
            int ln = 0, rn = 0, bn = 0, tn = 0;

            for (int i = 0; i < ewCount_; ++i) {
                const FDExtWall& w = extWalls_[i];
                float x1 = w.x1 * uxx + w.y1 * uxy;
                float y1 = w.x1 * uyx + w.y1 * uyy;
                float x2 = w.x2 * uxx + w.y2 * uxy;
                float y2 = w.x2 * uyx + w.y2 * uyy;
                float dx = fabsf(x2 - x1), dy = fabsf(y2 - y1);
                float wt = w.visible_len_mm + 0.40f * w.span_len_mm;
                if (dx < dy * 0.22f) {
                    float xm = 0.5f * (x1 + x2);
                    if (std::max(y1, y2) > -350.0f && std::min(y1, y2) < 4200.0f) {
                        if (xm < -150.0f && ln < 16) lc[ln++] = {xm, wt};
                        else if (xm > 150.0f && rn < 16) rc[rn++] = {xm, wt};
                    }
                } else if (dy < dx * 0.22f) {
                    float ym = 0.5f * (y1 + y2);
                    if (ym >= -600.0f && ym <= 120.0f && bn < 16) bc[bn++] = {ym, wt};
                    else if (ym >= 950.0f && ym <= 4800.0f && tn < 16) tc[tn++] = {ym, wt};
                }
            }

            int sides = (ln > 0) + (rn > 0) + (bn > 0) + (tn > 0);
            if (sides < 3) continue;

            auto pick = [](const WallPos* arr, int n, float& outPos, float& outW) {
                float bestSc = -1e9f; outPos = 0.0f; outW = 0.0f;
                for (int i = 0; i < n; ++i) {
                    float ws = 0.0f, ps = 0.0f;
                    for (int j = 0; j < n; ++j) {
                        if (fabsf(arr[j].p - arr[i].p) <= 170.0f) {
                            ws += arr[j].w;
                            ps += arr[j].p * arr[j].w;
                        }
                    }
                    float avg = ps / std::max(1.0f, ws);
                    float sc = ws - 0.12f * fabsf(avg);
                    if (sc > bestSc) { bestSc = sc; outPos = avg; outW = ws; }
                }
            };

            float yBot = -150.0f, wb = 0.0f;
            if (bn > 0) pick(bc, bn, yBot, wb);
            float yTop = yBot + FD_MAX_SHORT_MM, wt = 0.0f;
            if (tn > 0) pick(tc, tn, yTop, wt);
            float xLeft = -1500.0f, wl = 0.0f;
            if (ln > 0) pick(lc, ln, xLeft, wl);
            float xRight = xLeft + FD_MAX_LONG_MM, wr = 0.0f;
            if (rn > 0) pick(rc, rn, xRight, wr);

            const float pad = 35.0f;
            float xMin = xLeft + pad, xMax = xRight - pad;
            float yMin = yBot + pad, yMax = yTop - pad;
            float rawW = xMax - xMin, rawH = yMax - yMin;
            if (rawW < 1100.0f || rawH < 1100.0f) continue;

            bool longStart = (rawW >= rawH);
            float maxW = longStart ? FD_MAX_LONG_MM : FD_MAX_SHORT_MM;
            float maxH = longStart ? FD_MAX_SHORT_MM : FD_MAX_LONG_MM;
            bool capped = false;

            struct ClInfo { float ccu, ccv, uMin, uMax, vMin, vMax, qW; };
            ClInfo ci[FD_MAX_CLUST];
            int ciN = 0;
            for (int i = 0; i < clustCount_ && ciN < FD_MAX_CLUST; ++i) {
                const FDCluster& cl = clusters_[i];
                if (cl.is_large && !(cl.span_mm <= 660.0f && cl.point_count >= 9)) continue;
                float xs[2] = {cl.min_x, cl.max_x};
                float ys[2] = {cl.min_y, cl.max_y};
                float uMn = 1e9f, uMx = -1e9f, vMn = 1e9f, vMx = -1e9f;
                for (int a = 0; a < 2; ++a) {
                    for (int b = 0; b < 2; ++b) {
                        float u = xs[a] * uxx + ys[b] * uxy;
                        float v = xs[a] * uyx + ys[b] * uyy;
                        if (u < uMn) uMn = u;
                        if (u > uMx) uMx = u;
                        if (v < vMn) vMn = v;
                        if (v > vMx) vMx = v;
                    }
                }
                float bwc = uMx - uMn, bhc = vMx - vMn;
                float sp = std::max(cl.span_mm, hypotf(bwc, bhc));
                float qw = 1.0f;
                if (sp >= 240.0f && sp <= 650.0f && std::min(bwc, bhc) >= 130.0f && cl.point_count >= 9) {
                    qw = 5.0f; // L-roh / U-box (silná kotva pole)
                } else if (sp >= 165.0f && sp <= 520.0f && cl.point_count >= 6) {
                    qw = 2.8f; // 1-stěnová svíčka
                }
                ci[ciN++] = {cl.cx * uxx + cl.cy * uxy, cl.cx * uyx + cl.cy * uyy, uMn, uMx, vMn, vMx, qw};
            }

            if (rawH > maxH) { yMax = yMin + maxH; capped = true; }
            if (rawW > maxW) {
                const float fullM = wallMarginMm + 25.0f; // 165 mm proti uříznutí stěny svíčky!
                float loXl = xMin, hiXl = xMax - maxW;
                float midWallsXl = 0.5f * (loXl + hiXl);
                float candXl[6 + 2 * FD_MAX_CLUST];
                int cN = 0;
                candXl[cN++] = loXl;
                candXl[cN++] = hiXl;
                candXl[cN++] = midWallsXl;
                candXl[cN++] = std::max(loXl, std::min(hiXl, -0.5f * maxW));
                const float padC = 170.0f;
                float wUMin = 1e9f, wUMax = -1e9f;
                float aUMin = 1e9f, aUMax = -1e9f;
                for (int i = 0; i < ciN; ++i) {
                    if (ci[i].ccv >= yMin + 30.0f && ci[i].ccv <= yMax - 30.0f) {
                        if (ci[i].uMin < aUMin) aUMin = ci[i].uMin;
                        if (ci[i].uMax > aUMax) aUMax = ci[i].uMax;
                    }
                    if (ci[i].qW >= 2.5f && ci[i].ccv >= yMin - 40.0f && ci[i].ccv <= yMax + 40.0f) {
                        if (cN < 6 + 2 * FD_MAX_CLUST) candXl[cN++] = std::max(loXl, std::min(hiXl, ci[i].uMin - padC));
                        if (cN < 6 + 2 * FD_MAX_CLUST) candXl[cN++] = std::max(loXl, std::min(hiXl, ci[i].uMax + padC - maxW));
                        if (ci[i].uMin < wUMin) wUMin = ci[i].uMin;
                        if (ci[i].uMax > wUMax) wUMax = ci[i].uMax;
                    }
                }
                if (wUMax > wUMin && cN < 6 + 2 * FD_MAX_CLUST)
                    candXl[cN++] = std::max(loXl, std::min(hiXl, 0.5f * (wUMin + wUMax) - 0.5f * maxW));
                if (aUMax > aUMin && cN < 6 + 2 * FD_MAX_CLUST)
                    candXl[cN++] = std::max(loXl, std::min(hiXl, 0.5f * (aUMin + aUMax) - 0.5f * maxW));

                auto sortDesc = [](float* a, int n) {
                    for (int i = 1; i < n; ++i) {
                        float key = a[i];
                        int j = i - 1;
                        while (j >= 0 && a[j] < key) { a[j + 1] = a[j]; --j; }
                        a[j + 1] = key;
                    }
                };
                float bestXl = midWallsXl, bestWsc = -1e12f;
                for (int k = 0; k < cN; ++k) {
                    float xl = candXl[k], xr = xl + maxW;
                    float rxc = -xl;
                    if (rxc < 40.0f || rxc > maxW - 40.0f) continue;
                    float fullW[8], partW[8];
                    int fn = 0, pn = 0;
                    float clipPen = 0.0f;
                    float minClr = 1e9f;
                    float incUMin = 1e9f, incUMax = -1e9f;
                    for (int i = 0; i < ciN; ++i) {
                        if (ci[i].ccv < yMin + 30.0f || ci[i].ccv > yMax - 30.0f) continue;
                        if (ci[i].uMin >= xl + fullM && ci[i].uMax <= xr - fullM &&
                            ci[i].vMin >= yMin + 30.0f && ci[i].vMax <= yMax - 30.0f) {
                            if (fn < 8) fullW[fn++] = ci[i].qW;
                            float cc = std::min(ci[i].uMin - xl, xr - ci[i].uMax);
                            if (cc < minClr) minClr = cc;
                            if (ci[i].uMin < incUMin) incUMin = ci[i].uMin;
                            if (ci[i].uMax > incUMax) incUMax = ci[i].uMax;
                        } else if (ci[i].ccu >= xl + 50.0f && ci[i].ccu <= xr - 50.0f) {
                            if (pn < 8) partW[pn++] = ci[i].qW;
                            clipPen += (ci[i].qW >= 2.5f) ? 520.0f : 120.0f;
                        }
                    }
                    sortDesc(fullW, fn);
                    sortDesc(partW, pn);
                    float clrBonus = (fn > 0 ? (std::min(minClr, 600.0f) * 1.8f) : 0.0f);
                    float candMidPen = (fn > 0 ? (0.35f * fabsf(0.5f * (incUMin + incUMax) - 0.5f * (xl + xr))) : 0.0f);
                    float wallMidPen = 0.18f * fabsf(xl - midWallsXl);
                    float robMidPen = 0.10f * fabsf(rxc - 0.5f * maxW);
                    float wsc = clrBonus - clipPen - candMidPen - wallMidPen - robMidPen;
                    for (int i = 0; i < std::min(fn, 4); ++i) wsc += fullW[i] * 900.0f;
                    for (int i = 0; i < std::min(pn, 4); ++i) wsc += partW[i] * 260.0f;
                    if (wsc > bestWsc) { bestWsc = wsc; bestXl = xl; }
                }
                xMin = bestXl;
                xMax = bestXl + maxW;
                capped = true;
            }
            float wMm = xMax - xMin, hMm = yMax - yMin;
            float rx = -xMin, sy = -yMin;
            if (rx < 40.0f || rx > wMm - 40.0f || sy < 40.0f || sy > std::min(650.0f, hMm - 40.0f)) continue;

            int inObjs = 0;
            float inQW[FD_MAX_CLUST];
            int inQN = 0;
            float clipPenAll = 0.0f;
            for (int i = 0; i < ciN; ++i) {
                if (ci[i].ccu >= xMin + 45.0f && ci[i].ccu <= xMax - 45.0f &&
                    ci[i].ccv >= yMin + 45.0f && ci[i].ccv <= yMax - 45.0f) {
                    inObjs++;
                    bool fullIn = (ci[i].uMin >= xMin + 35.0f && ci[i].uMax <= xMax - 35.0f &&
                                   ci[i].vMin >= yMin + 30.0f && ci[i].vMax <= yMax - 30.0f);
                    inQW[inQN++] = fullIn ? ci[i].qW : (ci[i].qW * 0.45f);
                    if (!fullIn && ci[i].qW >= 2.5f) clipPenAll += 260.0f;
                }
            }
            std::sort(inQW, inQW + inQN, std::greater<float>());
            float inQSum = 0.0f;
            for (int i = 0; i < std::min(inQN, 4); ++i) inQSum += inQW[i];

            float wSup = wb + wt + wl + wr;
            float sc = wSup + sides * 700.0f + inQSum * 260.0f - clipPenAll - fabsf(thetaDeg) * 6.0f;
            if (sc > best.score) {
                best.valid = true;
                best.field_w_mm = wMm;
                best.field_h_mm = hMm;
                best.long_wall_start = longStart;
                best.capped_to_max = capped;
                best.robot_x_mm = rx;
                best.robot_y_mm = sy;
                best.field_theta_deg = thetaDeg;
                best.score = sc;
                best.wall_intrusions = 0;
                best.occluded_checks = 0;
                best.wall_align_score = wSup;
                best.inside_objects = inObjs;
            }
        }
        return best;
    }

    // ---- Krok 3B: Sjednocená obálka volného prostoru (boty, nohy, tělocvična, 1–2 zdi + boty) ----
    static int find1DPeaks(const float* coords, int n, float lo, float hi, int minCnt, int maxPeaks, float* outPeaks) {
        if (hi <= lo || n == 0 || maxPeaks <= 0) return 0;
        constexpr float binW = 90.0f;
        int nb = std::max(1, std::min(64, (int)((hi - lo) / binW) + 1));
        int hist[64];
        float sums[64];
        memset(hist, 0, nb * sizeof(int));
        memset(sums, 0, nb * sizeof(float));
        for (int i = 0; i < n; ++i) {
            float v = coords[i];
            if (v >= lo && v <= hi) {
                int b = (int)((v - lo) / binW);
                if (b >= 0 && b < nb) { hist[b]++; sums[b] += v; }
            }
        }
        struct PeakCand { float sc, mean; };
        PeakCand pc[64];
        int pn = 0;
        for (int b = 0; b < nb; ++b) {
            int cnt = hist[b] + (b > 0 ? hist[b - 1] : 0) + (b + 1 < nb ? hist[b + 1] : 0);
            if (cnt >= minCnt && hist[b] > 0) {
                int tn = hist[b]; float ts = sums[b];
                if (b > 0 && hist[b - 1] > 0) { tn += hist[b - 1]; ts += sums[b - 1]; }
                if (b + 1 < nb && hist[b + 1] > 0) { tn += hist[b + 1]; ts += sums[b + 1]; }
                float mv = ts / tn;
                pc[pn++] = {cnt - 0.0015f * fabsf(mv), mv};
            }
        }
        std::sort(pc, pc + pn, [](const PeakCand& a, const PeakCand& b) { return a.sc > b.sc; });
        int outN = 0;
        for (int i = 0; i < pn && outN < maxPeaks; ++i) {
            bool dup = false;
            for (int j = 0; j < outN; ++j) if (fabsf(pc[i].mean - outPeaks[j]) <= 190.0f) dup = true;
            if (!dup) outPeaks[outN++] = pc[i].mean;
        }
        return outN;
    }

    FieldFit fitEnvelopeField() {
        FieldFit best;
        float totalWallLen = 0.0f;
        for (int i = 0; i < ewCount_; ++i) totalWallLen += extWalls_[i].visible_len_mm;

        // Sestavení kandidátních úhlů
        float thetaSet[40];
        int thetaN = 0;
        auto addTheta = [&](float t) {
            for (int i = 0; i < thetaN; ++i) if (fabsf(t - thetaSet[i]) <= 0.7f) return;
            if (thetaN < 40) thetaSet[thetaN++] = t;
        };
        for (int d = 0; d < domCount_; ++d) {
            float base = fmodf(90.0f - domAngles_[d], 90.0f);
            if (base < 0.0f) base += 90.0f;
            for (int k = -1; k <= 1; ++k) {
                float c = angleDiffSigned(base + k * 90.0f, 0.0f);
                if (c >= -50.0f && c <= 50.0f) {
                    const float jits[5] = {0.0f, -1.5f, 1.5f, -3.0f, 3.0f};
                    for (float jt : jits) addTheta(c + jt);
                }
            }
        }
        if (thetaN == 0 || totalWallLen < 1500.0f) {
            for (int d = -44; d <= 44; d += 4) addTheta((float)d);
        }

        // Podvzorkování bodů na max ~180 pro bleskový výpočet na ESP32
        int evalStep = std::max(1, lastStabCount_ / 180);
        int nEval = 0;
        memset(origToEval_, -1, lastStabCount_ * sizeof(int16_t));
        for (int i = 0; i < lastStabCount_ && nEval < FD_MAX_EVAL; i += evalStep) {
            origToEval_[i] = nEval;
            evalIdxs_[nEval] = i;
            pxArr_[nEval] = pts_[i].x;
            pyArr_[nEval] = pts_[i].y;
            pdistArr_[nEval] = pts_[i].dist_mm;
            psecArr_[nEval] = ((int)(pts_[i].angle_deg / 3.0f)) % 120;
            nEval++;
        }

        // Namapování kandidátních svíček na podvzorkované indexy
        candleEvalN_ = 0;
        int poolTop = 0;
        for (int i = 0; i < clustCount_; ++i) {
            const FDCluster& cl = clusters_[i];
            if (cl.is_large || cl.span_mm > 530.0f || cl.med_jitter_mm > 40.0f) continue;
            candleCx_[candleEvalN_] = cl.cx;
            candleCy_[candleEvalN_] = cl.cy;
            candlePCnt_[candleEvalN_] = cl.point_count;
            candleEvalStart_[candleEvalN_] = poolTop;
            int cnt = 0;
            for (int k = 0; k < cl.idx_count && poolTop < FD_MAX_EVAL * 2; ++k) {
                int ev = origToEval_[clustIdxPool_[cl.idx_start + k]];
                if (ev >= 0) { candleEvalPool_[poolTop++] = ev; cnt++; }
            }
            candleEvalCount_[candleEvalN_] = cnt;
            candleEvalN_++;
        }

        const float maxShort = FD_MAX_SHORT_MM + 80.0f;
        const float maxLong  = FD_MAX_LONG_MM  + 80.0f;

        auto evalTheta = [&](float thetaDeg) {
            float rad = thetaDeg * FD_DEG2RAD;
            float uxx = cosf(rad), uxy = -sinf(rad);
            float uyx = sinf(rad), uyy =  cosf(rad);

            float uPts[FD_MAX_EVAL], vPts[FD_MAX_EVAL];
            float uNear[FD_MAX_EVAL], vNear[FD_MAX_EVAL];
            int unN = 0, vnN = 0;
            for (int i = 0; i < nEval; ++i) {
                float u = pxArr_[i] * uxx + pyArr_[i] * uxy;
                float v = pxArr_[i] * uyx + pyArr_[i] * uyy;
                uPts[i] = u; vPts[i] = v;
                if (v >= -250.0f && v <= maxLong + 100.0f) uNear[unN++] = u;
                if (u >= -maxLong && u <= maxLong) vNear[vnN++] = v;
            }

            struct CRot { float cu, cv; int pcnt, id; };
            CRot cr[FD_MAX_CLUST];
            for (int i = 0; i < candleEvalN_; ++i) {
                cr[i] = {
                    candleCx_[i] * uxx + candleCy_[i] * uxy,
                    candleCx_[i] * uyx + candleCy_[i] * uyy,
                    candlePCnt_[i], i
                };
            }
            std::sort(cr, cr + candleEvalN_, [](const CRot& a, const CRot& b) { return a.pcnt > b.pcnt; });

            int minPk = std::max(2, 4 / evalStep);
            float botPk[2], topPk[3], leftPk[3], rightPk[3];
            int bN = find1DPeaks(vNear, vnN, -480.0f, -55.0f, minPk, 2, botPk);
            int tN = find1DPeaks(vNear, vnN, 1050.0f, maxLong + 250.0f, minPk, 3, topPk);
            int lN = find1DPeaks(uNear, unN, -(maxLong + 150.0f), -130.0f, minPk, 3, leftPk);
            int rN = find1DPeaks(uNear, unN, 130.0f, maxLong + 150.0f, minPk, 3, rightPk);

            float yminC[3] = { -robotStartYMm };
            int ymN = 1;
            for (int i = 0; i < bN && ymN < 3; ++i) {
                float ym = botPk[i] + 30.0f;
                if (ym >= -420.0f && ym <= -55.0f) {
                    bool dup = false;
                    for (int j = 0; j < ymN; ++j) if (fabsf(ym - yminC[j]) <= 35.0f) dup = true;
                    if (!dup) yminC[ymN++] = ym;
                }
            }

            float domBonus = 0.0f;
            if (domCount_ > 0 && totalWallLen >= 1200.0f) {
                float base0 = fmodf(90.0f - domAngles_[0], 90.0f);
                if (base0 < 0.0f) base0 += 90.0f;
                if (angleDiff90(base0, thetaDeg) < 1.6f) domBonus = 650.0f;
            }

            for (int orient = 0; orient < 2; ++orient) {
                bool longStart = (orient == 1);
                float nomW = longStart ? FD_MAX_LONG_MM  : FD_MAX_SHORT_MM;
                float nomH = longStart ? FD_MAX_SHORT_MM : FD_MAX_LONG_MM;
                float wLo  = longStart ? minLongMm  : minShortMm;
                float wHi  = longStart ? maxLong    : maxShort;
                float hLo  = longStart ? minShortMm : minLongMm;
                float hHi  = longStart ? maxShort   : maxLong;

                float xL[16], xR[16];
                int dxN = 0;
                auto addX = [&](float xl, float xr) {
                    if (dxN >= 8) return;
                    for (int i = 0; i < dxN; ++i) {
                        if (fabsf(xl - xL[i]) <= 65.0f && fabsf(xr - xR[i]) <= 65.0f) return;
                    }
                    xL[dxN] = xl; xR[dxN] = xr; dxN++;
                };
                for (int i = 0; i < lN; ++i) {
                    float xl = leftPk[i] + 35.0f;
                    for (int j = 0; j < rN; ++j) {
                        float xr = rightPk[j] - 35.0f;
                        float w = xr - xl;
                        if (w >= wLo && w <= wHi && xl <= -80.0f && xr >= 80.0f) addX(xl, xr);
                    }
                }
                for (int i = 0; i < lN; ++i) {
                    float xl = leftPk[i] + 35.0f, xr = xl + nomW;
                    if (xl <= -80.0f && xr >= 80.0f) addX(xl, xr);
                }
                for (int j = 0; j < rN; ++j) {
                    float xr = rightPk[j] - 35.0f, xl = xr - nomW;
                    if (xl <= -80.0f && xr >= 80.0f) addX(xl, xr);
                }
                float fMinU = 1e9f, fMaxU = -1e9f;
                for (int i = 0; i < candleEvalN_; ++i) {
                    if (cr[i].cv >= -40.0f && fabsf(cr[i].cu) <= nomW) {
                        if (cr[i].cu < fMinU) fMinU = cr[i].cu;
                        if (cr[i].cu > fMaxU) fMaxU = cr[i].cu;
                    }
                }
                if (fMinU < fMaxU) {
                    float midU = 0.5f * (fMinU + fMaxU);
                    float xl = std::min(-100.0f, std::max(-(nomW - 100.0f), midU - 0.5f * nomW));
                    addX(xl, xl + nomW);
                }
                const float steps[4] = {0.18f, 0.38f, 0.58f, 0.80f};
                for (float st : steps) addX(-st * nomW, -st * nomW + nomW);

                float yB[8], yT[8];
                int dyN = 0;
                auto addY = [&](float yb, float yt) {
                    if (dyN >= 5) return;
                    for (int i = 0; i < dyN; ++i) {
                        if (fabsf(yb - yB[i]) <= 50.0f && fabsf(yt - yT[i]) <= 65.0f) return;
                    }
                    yB[dyN] = yb; yT[dyN] = yt; dyN++;
                };
                for (int i = 0; i < ymN; ++i) {
                    float ym = yminC[i];
                    for (int j = 0; j < tN; ++j) {
                        float yx = topPk[j] - 35.0f;
                        float h = yx - ym;
                        if (h >= hLo && h <= hHi) addY(ym, yx);
                    }
                    addY(ym, ym + nomH);
                }

                for (int xi = 0; xi < dxN; ++xi) {
                    float xMin = xL[xi], xMax = xR[xi];
                    float effW = xMax - xMin;
                    float ixLo = xMin + 45.0f,  ixHi = xMax - 45.0f;
                    float dxLo = xMin + 135.0f, dxHi = xMax - 135.0f;
                    float inXLo = xMin + edgeMinMm, inXHi = xMax - edgeMinMm;

                    for (int yi = 0; yi < dyN; ++yi) {
                        float yMin = yB[yi], yMax = yT[yi];
                        float effH = yMax - yMin;
                        float iyLo = yMin + 45.0f,  iyHi = yMax - 45.0f;
                        float dyLo = yMin + 135.0f, dyHi = yMax - 135.0f;
                        float inYLo = yMin + edgeMinMm, inYHi = yMax - edgeMinMm;

                        float vx[4], vy[4];
                        int vc = 0;
                        uint8_t exempt[FD_MAX_EVAL];
                        memset(exempt, 0, nEval);
                        float minCMargin = 350.0f;

                        for (int ci = 0; ci < candleEvalN_ && vc < 4; ++ci) {
                            float cu = cr[ci].cu, cv = cr[ci].cv;
                            if (cu >= inXLo && cu <= inXHi && cv >= inYLo && cv <= inYHi) {
                                bool okSep = true;
                                for (int k = 0; k < vc; ++k) {
                                    if (hypotf(cu - vx[k], cv - vy[k]) < minCandleSepMm) { okSep = false; break; }
                                }
                                if (!okSep) continue;
                                vx[vc] = cu; vy[vc] = cv; vc++;
                                float m = std::min(std::min(cu - xMin, xMax - cu), std::min(cv - yMin, yMax - cv));
                                if (m < minCMargin) minCMargin = m;
                                int id = cr[ci].id;
                                int st = candleEvalStart_[id];
                                for (int k = 0; k < candleEvalCount_[id]; ++k) {
                                    exempt[candleEvalPool_[st + k]] = 1;
                                }
                            }
                        }

                        // Biny podél 4 stran po 200 mm (bitmasky — ultrarychlé a bez alokace!)
                        uint32_t botMask = 0, topMask = 0, leftMask = 0, rightMask = 0;
                        uint32_t hTopMask = 0, hLeftMask = 0, hRightMask = 0;
                        uint32_t tBotMask = 0, tTopMask = 0, tLeftMask = 0, tRightMask = 0;

                        bool useCompHalo = (std::max(effW, effH) >= FD_MAX_LONG_MM - 120.0f) &&
                                           (std::min(effW, effH) >= FD_MAX_SHORT_MM - 120.0f);

                        float secMinR[120];
                        for (int s = 0; s < 120; ++s) secMinR[s] = 99999.0f;

                        int deepBad = 0, edgeBump = 0;
                        for (int i = 0; i < nEval; ++i) {
                            if (exempt[i]) continue;
                            float pu = uPts[i], pv = vPts[i];
                            float rp = pdistArr_[i];
                            if (rp > 220.0f) {
                                int s = psecArr_[i];
                                if (rp < secMinR[s]) secMinR[s] = rp;
                            }
                            if (pu > dxLo && pu < dxHi && pv > dyLo && pv < dyHi) {
                                deepBad += evalStep; continue;
                            }
                            if (pu > ixLo && pu < ixHi && pv > iyLo && pv < iyHi) {
                                edgeBump += evalStep; continue;
                            }
                            if (pu >= xMin - 60.0f && pu <= xMax + 60.0f) {
                                int bi = (int)floorf((pu - xMin) / 200.0f) + 2;
                                if (bi >= 0 && bi < 32) {
                                    uint32_t bit = 1u << bi;
                                    if (pv >= yMin - 160.0f && pv <= yMin + 38.0f) {
                                        botMask |= bit;
                                        if (pv >= yMin - 85.0f && pv <= yMin + 28.0f) tBotMask |= bit;
                                    } else if (pv >= yMax - 38.0f && pv <= yMax + 160.0f) {
                                        topMask |= bit;
                                        if (pv >= yMax - 28.0f && pv <= yMax + 85.0f) tTopMask |= bit;
                                    } else if (useCompHalo && pv > yMax + 160.0f && pv <= yMax + 460.0f) {
                                        hTopMask |= bit;
                                    }
                                }
                            }
                            if (pv >= yMin - 60.0f && pv <= yMax + 60.0f) {
                                int bi = (int)floorf((pv - yMin) / 200.0f) + 2;
                                if (bi >= 0 && bi < 32) {
                                    uint32_t bit = 1u << bi;
                                    if (pu >= xMin - 160.0f && pu <= xMin + 38.0f) {
                                        leftMask |= bit;
                                        if (pu >= xMin - 85.0f && pu <= xMin + 28.0f) tLeftMask |= bit;
                                    } else if (useCompHalo && pu >= xMin - 460.0f && pu < xMin - 160.0f) {
                                        hLeftMask |= bit;
                                    } else if (pu >= xMax - 38.0f && pu <= xMax + 160.0f) {
                                        rightMask |= bit;
                                        if (pu >= xMax - 28.0f && pu <= xMax + 85.0f) tRightMask |= bit;
                                    } else if (useCompHalo && pu > xMax + 160.0f && pu <= xMax + 460.0f) {
                                        hRightMask |= bit;
                                    }
                                }
                            }
                        }

                        int occluded = 0;
                        const float chkU[5] = { xMin + 210.0f, xMax - 210.0f, 0.5f * (xMin + xMax), xMin + 200.0f, xMax - 200.0f };
                        const float chkV[5] = { yMax - 180.0f, yMax - 180.0f, yMax - 160.0f, 0.55f * (yMin + yMax), 0.55f * (yMin + yMax) };
                        for (int k = 0; k < 5; ++k) {
                            float rc = hypotf(chkU[k], chkV[k]);
                            if (rc < 280.0f) continue;
                            float rxp = chkU[k] * uxx + chkV[k] * uyx;
                            float ryp = chkU[k] * uxy + chkV[k] * uyy;
                            float ang = fmodf(atan2f(rxp, ryp) * FD_RAD2DEG, 360.0f);
                            if (ang < 0.0f) ang += 360.0f;
                            int s = ((int)(ang / 3.0f)) % 120;
                            if (rc > secMinR[s] + 190.0f) occluded++;
                        }

                        int bC = __builtin_popcount(botMask);
                        int tC = __builtin_popcount(topMask);
                        int lC = __builtin_popcount(leftMask);
                        int rC = __builtin_popcount(rightMask);
                        int hC = __builtin_popcount(hTopMask) + __builtin_popcount(hLeftMask) + __builtin_popcount(hRightMask);
                        int tightC = __builtin_popcount(tBotMask) + __builtin_popcount(tTopMask) +
                                     __builtin_popcount(tLeftMask) + __builtin_popcount(tRightMask);
                        int activeBins = bC + tC + lC + rC;

                        int sidesSup = (bC >= 3) +
                                       (tC >= 3 || __builtin_popcount(hTopMask) >= 3) +
                                       (lC >= 3 || __builtin_popcount(hLeftMask) >= 3) +
                                       (rC >= 3 || __builtin_popcount(hRightMask) >= 3);
                        int longSides = (bC >= 5) + (tC >= 5) + (lC >= 5) + (rC >= 5);

                        float perimScore = activeBins * 95.0f + tightC * 85.0f + hC * 55.0f +
                                           sidesSup * 560.0f + longSides * 240.0f;
                        float candleScore = vc * 760.0f + (vc > 0 ? minCMargin * 0.70f : 0.0f);

                        // Jemný tah na největší čistou plochu + měkká preference poměru stran 3.5 : 2.4 (~1.46)
                        float areaM2 = (effW * effH) * 1e-6f;
                        float ratio = std::max(effW, effH) / std::max(1.0f, std::min(effW, effH));
                        float ratioPen = fabsf(ratio - FD_TARGET_RATIO) * 140.0f;

                        float dwEx = std::max(0.0f, fabsf(effW - nomW) - 180.0f);
                        float dhEx = std::max(0.0f, fabsf(effH - nomH) - 180.0f);
                        float sizePen = 0.24f * (dwEx + dhEx) + ratioPen;

                        float syRob = -yMin, rxRob = -xMin;
                        float centerPen = (lC == 0 && rC == 0 && vc == 0) ? (0.15f * fabsf(rxRob - 0.5f * effW)) : 0.0f;
                        float thetaPen = fabsf(thetaDeg) * (sidesSup >= 2 ? 0.6f : 5.0f);

                        float score = perimScore + candleScore + domBonus + areaM2 * 60.0f
                                    - deepBad * 72.0f
                                    - edgeBump * 44.0f
                                    - occluded * 850.0f
                                    - sizePen - centerPen - thetaPen
                                    - fabsf(syRob - robotStartYMm) * 0.45f
                                    - ((longStart && sidesSup == 0) ? 20.0f : 0.0f);

                        if (score > best.score) {
                            best.valid = true;
                            best.field_w_mm = effW;
                            best.field_h_mm = effH;
                            best.long_wall_start = longStart;
                            best.capped_to_max = (std::max(effW, effH) >= FD_MAX_LONG_MM - 40.0f);
                            best.robot_x_mm = rxRob;
                            best.robot_y_mm = syRob;
                            best.field_theta_deg = thetaDeg;
                            best.score = score;
                            best.wall_intrusions = deepBad;
                            best.occluded_checks = occluded;
                            best.wall_align_score = perimScore;
                            best.inside_objects = vc;
                        }
                    }
                }
            }
        };

        for (int i = 0; i < thetaN; ++i) evalTheta(thetaSet[i]);
        if (best.valid) {
            float baseTh = best.field_theta_deg;
            const float fine[4] = {-2.0f, -1.0f, 1.0f, 2.0f};
            for (float dth : fine) evalTheta(baseTh + dth);
        }
        return best;
    }

    // ---- Krok 3C: Čistý volný prostor (žádné stěny ani boty/diváci) ----
    FieldFit fitOpenSpace() {
        FieldFit best;
        float fx[FD_MAX_CLUST], fy[FD_MAX_CLUST];
        int fn = 0;
        for (int i = 0; i < clustCount_; ++i) {
            if (!clusters_[i].is_large && clusters_[i].cy >= -40.0f) {
                fx[fn] = clusters_[i].cx;
                fy[fn] = clusters_[i].cy;
                fn++;
            }
        }
        if (fn == 0) {
            best.valid = true;
            best.field_w_mm = FD_MAX_SHORT_MM;
            best.field_h_mm = FD_MAX_LONG_MM;
            best.long_wall_start = false;
            best.robot_x_mm = FD_MAX_SHORT_MM * 0.5f;
            best.robot_y_mm = robotStartYMm;
            best.field_theta_deg = 0.0f;
            best.score = 100.0f;
            return best;
        }
        for (int orient = 0; orient < 2; ++orient) {
            bool longStart = (orient == 1);
            float wMm = longStart ? FD_MAX_LONG_MM  : FD_MAX_SHORT_MM;
            float hMm = longStart ? FD_MAX_SHORT_MM : FD_MAX_LONG_MM;
            float minX = fx[0], maxX = fx[0], minY = fy[0], maxY = fy[0];
            for (int i = 1; i < fn; ++i) {
                if (fx[i] < minX) minX = fx[i];
                if (fx[i] > maxX) maxX = fx[i];
                if (fy[i] < minY) minY = fy[i];
                if (fy[i] > maxY) maxY = fy[i];
            }
            float rx = std::max(edgeMinMm, std::min(wMm - edgeMinMm, 0.5f * wMm - 0.5f * (minX + maxX)));
            float sy = robotStartYMm;
            int inC = 0;
            for (int i = 0; i < fn; ++i) {
                float u = rx + fx[i], v = sy + fy[i];
                if (u >= edgeMinMm && u <= wMm - edgeMinMm && v >= edgeMinMm && v <= hMm - edgeMinMm) inC++;
            }
            float sc = inC * 800.0f - (longStart ? 10.0f : 0.0f);
            if (sc > best.score) {
                best.valid = true;
                best.field_w_mm = wMm;
                best.field_h_mm = hMm;
                best.long_wall_start = longStart;
                best.robot_x_mm = rx;
                best.robot_y_mm = sy;
                best.field_theta_deg = 0.0f;
                best.score = sc;
                best.inside_objects = inC;
            }
        }
        return best;
    }
};

} // namespace fd
