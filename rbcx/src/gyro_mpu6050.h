#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <cmath>

// ============================================================================
//  gyro_mpu6050.h
//  Samostatný ovladač externího gyroskopu MPU-6050 přes I2C (Wire)
//  Portováno z projektu Antenka (2026_RD) pro použití s robot_pohyb.h na RBCX.
//  - Automatická detekce I2C adresy (0x68 / 0x69)
//  - Počáteční kalibrace driftu (offset ze 100 vzorků v klidu)
//  - Filtr extrémního I2C šumu (>1700 deg/s) + mrtvé pásmo (0.15 deg/s)
//  - FreeRTOS task na Core 1 (1000 Hz integrace úhlu + dolní propust rychlosti)
// ============================================================================

// I2C piny pro externí MPU-6050 (uprav podle fyzického zapojení na RBCX)
// Standardní ESP32 I2C: SDA = 21, SCL = 22 (Antenka měla 14 / 26)
constexpr int MPU_I2C_SDA_PIN = 21;
constexpr int MPU_I2C_SCL_PIN = 22;
constexpr uint32_t MPU_I2C_FREQ = 400000;

enum class GyroAxis {
    X,
    Y,
    Z
};

// 1. OSA GYROSKOPU: deska MPU-6050 naležato -> osa Z
constexpr GyroAxis GYRO_AXIS = GyroAxis::Z;

// 2. SMĚR OSY (POLARITA):
//    Kompasový globální úhel:
//      - Otočení DOLEVA:  0° -> 270° (-90°) -> 180° -> 90° -> 0° (úhel KLESÁ)
//      - Otočení DOPRAVA: 0° -> 90° -> 180° -> 270° -> 0°        (úhel ROSTE)
//    Pokud při otáčení DOLEVA raw úhel roste (+), nech -1.0f; jinak změň na +1.0f.
constexpr float GYRO_DIRECTION = -1.0f;

// 3. KALIBRACE MĚŘÍTKA (proti přetáčení / nedotáčení – doladit podle testu BTN_UP):
//    - Pokud robot fyzicky PŘETOČÍ (otočí se o víc než 90°/180°), ZVYŠ toto číslo (např. 1.02f).
//    - Pokud robot fyzicky NEDOTOČÍ (otočí se o míň než 90°/180°), SNIŽ toto číslo (např. 0.98f).
constexpr float GYRO_SCALE_CORRECTION = 1.000f;

// Převodní konstanta rad/s -> deg/s
constexpr float RAD_TO_DEG_F = 180.0f / 3.14159265358979323846f;

// Globální cílový směr robota v hřišti [0°, 360°)
inline float& globalHeadingRef() {
    static float heading = 0.0f;
    return heading;
}
#define global_heading (globalHeadingRef())

struct GyroState {
    Adafruit_MPU6050 mpu;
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

// Přečte vybranou osu z externího MPU-6050 a vrátí ji v deg/s
inline bool gyroReadSampleDegPerSec(float &out_deg_s) {
    auto &state = getGyroState();
    sensors_event_t a, g, temp;
    if (!state.mpu.getEvent(&a, &g, &temp)) {
        state.lastReadOk = false;
        return false;
    }

    state.lastReadOk = true;
    state.lastRawGyroX = g.gyro.x * RAD_TO_DEG_F;
    state.lastRawGyroY = g.gyro.y * RAD_TO_DEG_F;
    state.lastRawGyroZ = g.gyro.z * RAD_TO_DEG_F;

    switch (GYRO_AXIS) {
        case GyroAxis::X: out_deg_s = state.lastRawGyroX; break;
        case GyroAxis::Y: out_deg_s = state.lastRawGyroY; break;
        case GyroAxis::Z:
        default:          out_deg_s = state.lastRawGyroZ; break;
    }
    return true;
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
            state.rawOffset = sum / (float)(successful_reads > 0 ? successful_reads : 1);
            state.angle = 0.0f;
            state.offset = 0.0f;
            state.lastFilteredGyro = 0.0f;
            state.currentRateDegPerSec = 0.0f;
            lastTime = micros();
            state.isCalibrating = false;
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
                Serial.println("[gyroTask] CHYBA: Cteni z externiho MPU-6050 selhalo!");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1)); // 1000 Hz integrace na Core 1
    }
}

/**
 * \brief Inicializuje I2C sběrnici a externí MPU-6050 (0x68 / 0x69),
 *        nastaví rozsah +-2000 deg/s a DLPF 21 Hz, zkalibruje offset v klidu
 *        ze 100 vzorků a spustí gyroTask na Core 1.
 */
inline bool gyroInit() {
    auto &state = getGyroState();
    if (state.initialized) {
        Serial.println("[gyroInit] Externi MPU-6050 uz je inicializovany.");
        return true;
    }

    Serial.printf("[gyroInit] Inicializace I2C Wire na pinech SDA=%d, SCL=%d (%lu Hz)...\n",
                  MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN, (unsigned long)MPU_I2C_FREQ);
    Wire.begin(MPU_I2C_SDA_PIN, MPU_I2C_SCL_PIN, MPU_I2C_FREQ);
    Wire.setTimeOut(20);
    delay(100);

    bool status = false;
    uint8_t detected_addr = 0;

    if (state.mpu.begin(0x68, &Wire)) {
        status = true;
        detected_addr = 0x68;
    } else if (state.mpu.begin(0x69, &Wire)) {
        status = true;
        detected_addr = 0x69;
    }

    if (!status) {
        Serial.println("=================================================================");
        Serial.println("KRITICKA CHYBA: Externi MPU-6050 nenalezen na 0x68 ani 0x69!");
        Serial.println("Zkontroluj zapojeni SDA/SCL, napajeni 3.3V/5V a GND.");
        Serial.println("=================================================================");
        return false;
    }

    Serial.printf("[gyroInit] Externi MPU-6050 nalezen na adrese 0x%02X.\n", detected_addr);

    // Rozsah 2000 deg/s proti saturaci při rychlých pohybech + filtr 21 Hz (stejně jako Antenka)
    state.mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    state.mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
    state.mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    delay(100);

    Serial.println("=============================================");
    Serial.println("Kalibruji externi MPU-6050... NEHYBEJ ROBOTEM!");
    Serial.println("=============================================");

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

    state.rawOffset = sum / (float)(successful_reads > 0 ? successful_reads : 1);
    state.angle = 0.0f;
    state.offset = 0.0f;
    state.lastFilteredGyro = 0.0f;
    state.currentRateDegPerSec = 0.0f;
    state.initialized = true;
    global_heading = 0.0f;

    Serial.printf("MPU-6050 kalibrace hotova (%d/%d). rawOffset = %.4f deg/s\n",
                  successful_reads, samples, state.rawOffset);
    Serial.println("=============================================");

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
