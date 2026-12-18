#pragma once

#include "RBCX.h"
#include <Arduino.h>
#include <Wire.h>
#include <cmath>

// ============================================================================
//  gyro_mpu6050.h
//  Samostatný ovladač externího gyroskopu MPU-6050 / MPU-6500 (klon 0x70) přes I2C (Wire)
//  Přímé čtení přes Wire (bez striktní kontroly WHO_AM_I == 0x68 z Adafruit knihovny),
//  takže funguje s originálním MPU-6050 (0x68) i s MPU-6500 / klony (0x70, 0x71, ...).
//  - Automatická detekce I2C adresy (0x68 / 0x69)
//  - Počáteční kalibrace driftu (offset ze 100 vzorků v klidu) + LED signalizace
//  - Filtr extrémního I2C šumu (>1700 deg/s) + mrtvé pásmo (0.15 deg/s)
//  - FreeRTOS task na Core 1 (1000 Hz integrace úhlu + dolní propust rychlosti)
// ============================================================================

// I2C piny pro externí MPU-6050 / MPU-6500 na RBCX (potvrzeno I2C scanem)
constexpr int MPU_I2C_SDA_PIN = 21;
constexpr int MPU_I2C_SCL_PIN = 22;
constexpr uint32_t MPU_I2C_FREQ = 100000; // 100 kHz (spolehlivé na delších kabelech, 400 kHz vypadávalo)

// Registry MPU-6050 / MPU-6500
constexpr uint8_t MPU_REG_PWR_MGMT_1  = 0x6B;
constexpr uint8_t MPU_REG_CONFIG      = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_REG_GYRO_XOUT_H = 0x43;
constexpr uint8_t MPU_REG_WHO_AM_I    = 0x75;
// Rozsah ±2000 deg/s (GYRO_CONFIG = 0x18) -> 16.4 LSB / (deg/s)
constexpr float   MPU_GYRO_LSB_PER_DEG_S = 16.4f;

enum class GyroAxis {
    X,
    Y,
    Z
};

// 1. OSA GYROSKOPU: deska naležato -> osa Z
constexpr GyroAxis GYRO_AXIS = GyroAxis::Z;

// 2. SMĚR OSY (POLARITA):
//    Kompasový globální úhel:
//      - Otočení DOLEVA:  0° -> 270° (-90°) -> 180° -> 90° -> 0° (úhel KLESÁ)
//      - Otočení DOPRAVA: 0° -> 90° -> 180° -> 270° -> 0°        (úhel ROSTE)
//    Ověřeno testem na stole: při otočení DOPRAVA raw Z roste -> +1.0f.
constexpr float GYRO_DIRECTION = 1.0f;

// 3. KALIBRACE MĚŘÍTKA (proti přetáčení / nedotáčení – doladit podle testu BTN_UP):
//    - Pokud robot fyzicky PŘETOČÍ (otočí se o víc než 90°/180°), ZVYŠ toto číslo (např. 1.02f).
//    - Pokud robot fyzicky NEDOTOČÍ (otočí se o míň než 90°/180°), SNIŽ toto číslo (např. 0.98f).
constexpr float GYRO_SCALE_CORRECTION = 1.000f;

// Globální cílový směr robota v hřišti [0°, 360°)
inline float& globalHeadingRef() {
    static float heading = 0.0f;
    return heading;
}
#define global_heading (globalHeadingRef())

struct GyroState {
    uint8_t addr = 0;                    // 0x68 nebo 0x69
    uint8_t whoAmI = 0;
    float angle = 0.0f;
    float offset = 0.0f;
    float rawOffset = 0.0f;              // Offset v deg/s
    bool initialized = false;
    volatile bool calibrateRequested = false;
    volatile bool isCalibrating = false;

    float lastRawGyroX = 0.0f;           // deg/s
    float lastRawGyroY = 0.0f;           // deg/s
    float lastRawGyroZ = 0.0f;           // deg/s
    float lastRawGyro = 0.0f;            // zvolená osa v deg/s
    float lastFilteredGyro = 0.0f;       // deg/s po odečtení offsetu a filtru špiček
    float currentRateDegPerSec = 0.0f;   // filtrovaná úhlová rychlost se znaménkem (pro D-složku)
    float maxObservedRate = 0.0f;        // diagnostika maximální rychlosti otáčení
    bool lastReadOk = false;
};

inline GyroState& getGyroState() {
    static GyroState state;
    return state;
}

inline bool mpuWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission() == 0);
}

inline bool mpuReadReg(uint8_t addr, uint8_t reg, uint8_t &outVal) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)addr, (uint8_t)1) != 1) return false;
    outVal = Wire.read();
    return true;
}

// Normalizuje libovolný úhel do rozsahu [0°, 360°)
inline float normalizeAngle360(float angle) {
    float a = std::fmod(angle, 360.0f);
    if (a < 0.0f) a += 360.0f;
    if (a >= 360.0f) a -= 360.0f;
    return a;
}

// Nejkratší rozdíl úhlů (target - current) v rozsahu (-180°, +180°]
// Záporná hodnota (< 0) = cíl je VLEVO, kladná hodnota (> 0) = cíl je VPRAVO
inline float gyroAngleDiff(float target_deg, float current_deg) {
    float diff = std::fmod(target_deg - current_deg, 360.0f);
    if (diff > 180.0f) diff -= 360.0f;
    if (diff <= -180.0f) diff += 360.0f;
    return diff;
}

// Přečte 6 bajtů surových dat gyroskopu z MPU-6050/6500 a vrátí zvolenou osu v deg/s
inline bool gyroReadSampleDegPerSec(float &out_deg_s) {
    auto &state = getGyroState();
    if (state.addr == 0) {
        state.lastReadOk = false;
        return false;
    }

    Wire.beginTransmission(state.addr);
    Wire.write(MPU_REG_GYRO_XOUT_H);
    if (Wire.endTransmission(false) != 0) {
        state.lastReadOk = false;
        return false;
    }
    if (Wire.requestFrom((uint8_t)state.addr, (uint8_t)6) != 6) {
        state.lastReadOk = false;
        return false;
    }

    int16_t rawX = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t rawY = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t rawZ = (int16_t)((Wire.read() << 8) | Wire.read());

    state.lastReadOk = true;
    state.lastRawGyroX = (float)rawX / MPU_GYRO_LSB_PER_DEG_S;
    state.lastRawGyroY = (float)rawY / MPU_GYRO_LSB_PER_DEG_S;
    state.lastRawGyroZ = (float)rawZ / MPU_GYRO_LSB_PER_DEG_S;

    switch (GYRO_AXIS) {
        case GyroAxis::X: out_deg_s = state.lastRawGyroX; break;
        case GyroAxis::Y: out_deg_s = state.lastRawGyroY; break;
        case GyroAxis::Z:
        default:          out_deg_s = state.lastRawGyroZ; break;
    }
    return true;
}

// Pomocná LED signalizace odpočtu (blikání žluté LED po dobu durationMs)
inline void gyroBlinkYellowWait(uint32_t durationMs, uint32_t periodMs = 150) {
    auto &leds = rb::Manager::get().leds();
    leds.green(false);
    leds.red(false);
    uint32_t t0 = millis();
    bool on = false;
    while (millis() - t0 < durationMs) {
        on = !on;
        leds.yellow(on);
        vTaskDelay(pdMS_TO_TICKS(periodMs));
    }
    leds.yellow(false);
}

inline void gyroTask(void *pvParameters) {
    auto &state = getGyroState();
    unsigned long lastTime = micros();
    int task_loop_count = 0;

    while (true) {
        task_loop_count++;

        // Požadavek na znovuzkalibrování driftu za běhu
        if (state.calibrateRequested) {
            state.calibrateRequested = false;
            state.isCalibrating = true;
            auto &leds = rb::Manager::get().leds();
            Serial.println("[gyroTask] Prekalibrace za 2 s - NEHYBEJ ROBOTEM!");
            gyroBlinkYellowWait(2000, 150);
            leds.red(true);  // Červená = právě se měří 100 vzorků (modrá LED na desce nefunguje)
            float sum = 0.0f;
            const int samples = 100;
            int successful_reads = 0;
            for (int i = 0; i < samples; i++) {
                float g_deg_s = 0.0f;
                if (gyroReadSampleDegPerSec(g_deg_s)) {
                    successful_reads++;
                    sum += g_deg_s;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            leds.red(false);
            state.rawOffset = sum / (float)(successful_reads > 0 ? successful_reads : 1);
            state.angle = 0.0f;
            state.offset = 0.0f;
            state.lastFilteredGyro = 0.0f;
            state.currentRateDegPerSec = 0.0f;
            lastTime = micros();
            state.isCalibrating = false;
            // 2x zelené bliknutí = kalibrace hotová
            for (int i = 0; i < 2; i++) {
                leds.green(true);  vTaskDelay(pdMS_TO_TICKS(120));
                leds.green(false); vTaskDelay(pdMS_TO_TICKS(120));
            }
            leds.yellow(true);
            Serial.printf("[gyroTask] Prekalibrovano (%d/%d). Novy rawOffset: %.4f deg/s\n",
                          successful_reads, samples, state.rawOffset);
            continue;
        }

        unsigned long currentTime = micros();
        float dt = (float)(currentTime - lastTime) / 1000000.0f;
        if (dt > 0.05f) dt = 0.05f; // Omezení dt při systémové prodlevě
        lastTime = currentTime;

        float g_deg_s = 0.0f;
        if (gyroReadSampleDegPerSec(g_deg_s)) {
            state.lastRawGyro = g_deg_s;
            float raw_g = g_deg_s - state.rawOffset;

            // Široký filtr pro odhození extrémního I2C šumu (>1700 deg/s)
            float g_val = 0.0f;
            if (std::abs(raw_g) < 1700.0f) {
                g_val = raw_g;
                state.lastFilteredGyro = raw_g;
            } else {
                g_val = state.lastFilteredGyro; // Podržíme předchozí platnou hodnotu
            }

            // Jemné mrtvé pásmo pro eliminaci driftu v naprostém klidu (0.15 deg/s)
            if (std::abs(g_val) < 0.15f) g_val = 0.0f;

            if (std::abs(g_val) > state.maxObservedRate) {
                state.maxObservedRate = std::abs(g_val);
            }

            float corrected_rate = g_val * GYRO_SCALE_CORRECTION * GYRO_DIRECTION;
            state.currentRateDegPerSec = 0.6f * state.currentRateDegPerSec + 0.4f * corrected_rate;
            state.angle += corrected_rate * dt;
        } else {
            if (task_loop_count % 1000 == 0) {
                Serial.println("[gyroTask] CHYBA: Cteni z MPU-6050/6500 selhalo!");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1)); // 1000 Hz integrace na Core 1
    }
}

/**
 * \brief Inicializuje I2C sběrnici a externí MPU-6050 / MPU-6500 (0x68 / 0x69),
 *        nastaví rozsah +-2000 deg/s a DLPF ~20 Hz, zkalibruje offset v klidu
 *        ze 100 vzorků a spustí gyroTask na Core 1.
 */
inline bool gyroInit() {
    auto &state = getGyroState();
    if (state.initialized) {
        Serial.println("[gyroInit] Gyroskop uz je inicializovany.");
        return true;
    }

    Serial.printf("[gyroInit] Inicializace I2C Wire na pinech SDA=%d, SCL=%d (%lu Hz)...\n",
                  MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN, (unsigned long)MPU_I2C_FREQ);
    Wire.begin(MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN, MPU_I2C_FREQ);
    Wire.setTimeOut(20);
    delay(100);

    uint8_t detected_addr = 0;
    uint8_t who = 0;
    if (mpuReadReg(0x68, MPU_REG_WHO_AM_I, who)) {
        detected_addr = 0x68;
    } else if (mpuReadReg(0x69, MPU_REG_WHO_AM_I, who)) {
        detected_addr = 0x69;
    }

    if (detected_addr == 0) {
        Serial.println("=================================================================");
        Serial.printf("KRITICKA CHYBA: Externi MPU-6050/6500 nenalezen na 0x68 ani 0x69 (SDA=%d, SCL=%d)!\n",
                      MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN);
        Serial.println("=================================================================");
        rb::Manager::get().leds().red(true);
        rb::Manager::get().leds().yellow(false);
        return false;
    }

    state.addr = detected_addr;
    state.whoAmI = who;
    Serial.printf("[gyroInit] Senzor nalezen na 0x%02X (WHO_AM_I = 0x%02X).\n", detected_addr, who);

    // Probuzení čipu, rozsah +-2000 deg/s a filtr DLPF ~20 Hz (stejně jako Antenka)
    mpuWriteReg(detected_addr, MPU_REG_PWR_MGMT_1, 0x00);
    delay(50);
    mpuWriteReg(detected_addr, MPU_REG_CONFIG, 0x04);       // DLPF ~20 Hz
    mpuWriteReg(detected_addr, MPU_REG_GYRO_CONFIG, 0x18);  // ±2000 deg/s (16.4 LSB/deg/s)
    delay(50);

    auto &leds = rb::Manager::get().leds();
    Serial.println("=============================================");
    Serial.println("Kalibrace gyroskopu zacne za 3 s... POLOZ A NEHYBEJ ROBOTEM!");
    Serial.println("=============================================");
    gyroBlinkYellowWait(3000, 150);
    Serial.println("Kalibruji...");
    leds.red(true);

    float sum = 0.0f;
    const int samples = 100;
    int successful_reads = 0;

    for (int i = 0; i < samples; i++) {
        float g_deg_s = 0.0f;
        if (gyroReadSampleDegPerSec(g_deg_s)) {
            successful_reads++;
            sum += g_deg_s;
            if (i < 5) {
                Serial.printf("Sample %d: X=%.2f, Y=%.2f, Z=%.2f deg/s (zvolena osa: %.2f)\n",
                              i, state.lastRawGyroX, state.lastRawGyroY, state.lastRawGyroZ, g_deg_s);
            }
        } else {
            Serial.printf("Sample %d: READ FAILED!\n", i);
        }
        delay(10);
    }

    leds.red(false);
    state.rawOffset = sum / (float)(successful_reads > 0 ? successful_reads : 1);
    state.angle = 0.0f;
    state.offset = 0.0f;
    state.lastFilteredGyro = 0.0f;
    state.currentRateDegPerSec = 0.0f;
    state.initialized = true;
    global_heading = 0.0f;

    Serial.printf("Kalibrace hotova (%d/%d). rawOffset = %.4f deg/s\n",
                  successful_reads, samples, state.rawOffset);
    Serial.println("=============================================");

    // 3x zelené bliknutí = kalibrace úspěšně dokončena
    for (int i = 0; i < 3; i++) {
        leds.green(true);  delay(120);
        leds.green(false); delay(120);
    }
    leds.yellow(true);

    xTaskCreatePinnedToCore(
        gyroTask,
        "gyroTask",
        4096,
        NULL,
        2,
        NULL,
        1
    );

    return true;
}

inline float gyroGetAngle() {
    auto &state = getGyroState();
    return state.angle - state.offset;
}

inline float gyroGetRate() {
    return getGyroState().currentRateDegPerSec;
}

inline float gyroGetAngle360() {
    return normalizeAngle360(gyroGetAngle());
}

inline void gyroSetAngle(float known_global_angle) {
    auto &state = getGyroState();
    state.offset = state.angle - known_global_angle;
    global_heading = normalizeAngle360(known_global_angle);
    Serial.printf("[GYRO SET] Globalni uhel nastaven na: %.1f° (360: %.1f°)\n",
                  known_global_angle, global_heading);
}

inline void gyroReset() {
    gyroSetAngle(0.0f);
}

inline void gyroRequestCalibration() {
    auto &state = getGyroState();
    state.calibrateRequested = true;
}

inline void gyroDebugPrintAxes() {
    auto &state = getGyroState();
    Serial.printf("[GYRO AXES] raw X: %7.2f | Y: %7.2f | Z: %7.2f deg/s  ||  Angle360: %6.2f° (ok=%d)\n",
                  state.lastRawGyroX, state.lastRawGyroY, state.lastRawGyroZ,
                  gyroGetAngle360(), state.lastReadOk ? 1 : 0);
}
