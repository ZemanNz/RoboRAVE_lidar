#pragma once

#include "RBCX.h"
#include "gyro_mpu6050.h"
#include <Arduino.h>
#include <cmath>
#include <algorithm>

// ============================================================================
// HARDWAROVÁ KONFIGURACE PODVOZKU (upravit podle nového robota)
// ============================================================================
constexpr rb::MotorId MOTOR_LEFT_ID  = rb::MotorId::M4;
constexpr rb::MotorId MOTOR_RIGHT_ID = rb::MotorId::M1;

// Polarita motorů (otočeno z původního Cheesecaku, aby kladná rychlost jela DOPŘEDU):
constexpr bool POLARITY_SWITCH_LEFT  = false;
constexpr bool POLARITY_SWITCH_RIGHT = true;

// Rozměry převzaté z RBCX-VYSKOV-25 (robotka.h):
constexpr float LEFT_WHEEL_DIAMETER_MM  = 68.0f;
constexpr float RIGHT_WHEEL_DIAMETER_MM = 68.3f;
constexpr float WHEEL_BASE_MM           = 225.0f;    // 22.5 cm rozteč kol
constexpr float PREVOD_MOTORU           = 1983.3f;   // tiků na 1 otáčku kola (RBCX-VYSKOV-25: 1983.3)
// Změřeno na robotovi (7.82 V, RAW PWM 100 % i speed(7500)): L = 2569 tps, R = 2769 tps (~78–84 RPM).
// Nastaveno na 2500 tps (97 % maxima slabšího levého motoru) -> maximální možná rychlost BEZ saturace a uhýbání doleva!
constexpr float MOTOR_MAX_TICKS_PER_SEC = 2500.0f;

constexpr float WHEEL_CIRCUMFERENCE_LEFT_MM  = 3.14159265f * LEFT_WHEEL_DIAMETER_MM;
constexpr float WHEEL_CIRCUMFERENCE_RIGHT_MM = 3.14159265f * RIGHT_WHEEL_DIAMETER_MM;
constexpr float WHEEL_CIRCUMFERENCE_AVG_MM   = 3.14159265f * ((LEFT_WHEEL_DIAMETER_MM + RIGHT_WHEEL_DIAMETER_MM) / 2.0f);

// Sdílený příznak okamžitého přerušení pohybu (nastavuje UART příkaz ST)
inline volatile bool& motionAbortFlag() {
    static volatile bool flag = false;
    return flag;
}

// Reálně ujetá vzdálenost z posledního / běžícího pohybu (mm, se znaménkem)
inline volatile float& motionLastDistMm() {
    static volatile float dist = 0.0f;
    return dist;
}

inline void requestMotionAbort() {
    motionAbortFlag() = true;
}

inline void clearMotionAbort() {
    motionAbortFlag() = false;
}

/**
 * \brief Inicializuje motory (konfigurace koprocesoru) a externí MPU-6050 přes I2C
 *        (implementováno v gyro_mpu6050.h).
 */
inline void movementAndGyroInit() {
    auto &man = rb::Manager::get();

    // Konfigurace regulátoru motorů na STM32 koprocesoru
    if (man.coprocFwVersion().number >= 0x010100) {
        const MotorConfig motorConf = {
            .velEpsilon = 3,
            .posEpsilon = 8,
            .maxAccel = 50000,
        };
        man.motor(MOTOR_LEFT_ID).setConfig(motorConf);
        man.motor(MOTOR_RIGHT_ID).setConfig(motorConf);
    }

    // Inicializace externího MPU-6050 (I2C, kalibrace driftu, spuštění gyroTask)
    gyroInit();
}

// ============================================================================
// POMOCNÉ PŘEPOČTY MOTORŮ A ENKODÉRŮ
// ============================================================================

inline int16_t pctToSpeed(float pct) {
    pct = rb::clamp(pct, -100.0f, 100.0f);
    int32_t speed = static_cast<int32_t>((pct * MOTOR_MAX_TICKS_PER_SEC) / 100.0f);
    return rb::clamp(speed, -INT16_MAX, INT16_MAX);
}

inline int32_t mmToTicks(float mm) {
    return static_cast<int32_t>((mm / WHEEL_CIRCUMFERENCE_AVG_MM) * PREVOD_MOTORU);
}

/**
 * \brief Nastaví rychlost motorů přímo v desetinných procentech (float).
 *        Kladné číslo = dopředu, záporné = dozadu.
 */
inline void setMotorsSpeedFloat(float left_pct, float right_pct) {
    auto &man = rb::Manager::get();
    float l = POLARITY_SWITCH_LEFT ? -left_pct : left_pct;
    float r = POLARITY_SWITCH_RIGHT ? -right_pct : right_pct;
    man.motor(MOTOR_LEFT_ID).speed(pctToSpeed(l));
    man.motor(MOTOR_RIGHT_ID).speed(pctToSpeed(r));
}

inline void stopMotors() {
    auto &man = rb::Manager::get();
    man.motor(MOTOR_LEFT_ID).speed(0);
    man.motor(MOTOR_RIGHT_ID).speed(0);
    man.motor(MOTOR_LEFT_ID).power(0);
    man.motor(MOTOR_RIGHT_ID).power(0);
}

/**
 * \brief Hladká PD korekce směru podle gyroskopu pro přímou jízdu bez kmitání.
 */
inline float computeSmoothGyroCorrection(float target_heading, float &filtered_correction,
                                         float kp_gyro = 0.45f, float kd_gyro = 0.04f, float max_corr = 6.0f) {
    float heading_error = gyroAngleDiff(target_heading, gyroGetAngle());
    float rate = gyroGetRate();

    if (std::abs(heading_error) < 0.50f) {
        heading_error = 0.0f;
    }

    float raw_corr = (heading_error * kp_gyro) - (rate * kd_gyro);
    raw_corr = std::max(-max_corr, std::min(raw_corr, max_corr));

    // Rychlejší filtr (50/50), aby D-složka neměla fázové zpoždění a tlumila kmity
    filtered_correction = 0.50f * filtered_correction + 0.50f * raw_corr;
    return filtered_correction;
}

// ============================================================================
// PŘESNÉ OTÁČENÍ PODLE GYROSKOPU (turn_gyro + align_gyro)
// ============================================================================

inline void align_gyro(float target_global_angle, float speed = 4.5f, uint32_t timeout_ms = 1500) {
    auto &man = rb::Manager::get();
    unsigned long start_time = millis();
    int loop_count = 0;
    bool led_state = false;

    float base_align_speed = std::max(3.0f, std::min(std::abs(speed), 10.0f));
    float last_check_angle = gyroGetAngle();
    int stall_counter = 0;
    float boost = 0.0f;

    while (millis() - start_time < timeout_ms) {
        if (motionAbortFlag()) break;
        float current_angle = gyroGetAngle();
        float error = gyroAngleDiff(target_global_angle, current_angle); // <0 = doleva, >0 = doprava
        if (std::abs(error) < 0.8f) {
            break;
        }

        loop_count++;
        if (loop_count % 10 == 0) {
            led_state = !led_state;
            man.leds().green(led_state);

            if (std::abs(gyroAngleDiff(current_angle, last_check_angle)) < 0.08f) {
                stall_counter++;
                if (stall_counter >= 2) {
                    boost += 0.8f;
                    if (boost > 8.0f) boost = 8.0f;
                }
            } else {
                stall_counter = 0;
                boost = 0.0f;
            }
            last_check_angle = current_angle;
        }

        float active_speed = base_align_speed + boost;
        if (error < 0.0f) {
            setMotorsSpeedFloat(-active_speed, active_speed);
        } else {
            setMotorsSpeedFloat(active_speed, -active_speed);
        }
        delay(10);
    }

    stopMotors();
    man.leds().green(false);
}

/**
 * \brief Přesné otočení na místě na cílový globální úhel pomocí gyroskopu.
 *        Poznámka k Cheesecaku: rozteč kol je jen 145.65 mm, takže při 20–25 % se robot
 *        otáčí ~175–220 deg/s (bezpečně pod limitem 250 deg/s na STM32). Proto je strop 25 %.
 * \param target_global_angle Cílový globální úhel (0°, 270°, 180°, 90°).
 * \param speed Maximální rychlost otáčení v % (výchozí 20 %, strop 25 %).
 * \param timeout_ms Timeout v ms.
 * \param force_dir 0 = nejkratší cesta, -1 = vynutit DOLEVA, +1 = vynutit DOPRAVA.
 */
inline void turn_gyro(float target_global_angle, float speed = 20.0f, uint32_t timeout_ms = 5000, int force_dir = 0) {
    if (speed <= 0) return;

    global_heading = normalizeAngle360(target_global_angle);
    getGyroState().maxObservedRate = 0.0f;

    stopMotors();
    delay(40);

    float start_angle = gyroGetAngle();
    float delta_angle = gyroAngleDiff(target_global_angle, start_angle); // <0 = doleva, >0 = doprava

    if (force_dir < 0) {
        delta_angle = std::fmod(target_global_angle - start_angle, 360.0f);
        if (delta_angle > 0.0f) delta_angle -= 360.0f;
        if (delta_angle > -1.0f) delta_angle -= 360.0f;
    } else if (force_dir > 0) {
        delta_angle = std::fmod(target_global_angle - start_angle, 360.0f);
        if (delta_angle < 0.0f) delta_angle += 360.0f;
        if (delta_angle < 1.0f) delta_angle += 360.0f;
    }

    if (std::abs(delta_angle) < 0.5f) return;

    float continuous_target = start_angle + delta_angle;

    // MOTOR_MAX_TICKS_PER_SEC je zkalibrován na reálný strop motorů (2500 tps),
    // takže pro otočení můžeme využít až 100 % jejich skutečné rychlosti.
    float max_speed = std::abs(speed);
    if (max_speed > 100.0f) {
        max_speed = 100.0f;
    }

    float min_speed = 4.5f;
    float ramp_up_deg = 20.0f;
    float ramp_down_deg = (max_speed > 30.0f) ? 48.0f : 40.0f;
    const float offset_deg = 2.5f;

    bool turn_left = (delta_angle < 0.0f);
    unsigned long start_time = millis();

    int loop_counter = 0;
    float last_check_angle = start_angle;
    int stall_counter = 0;
    float min_speed_boost = 0.0f;

    Serial.printf("[GyroTurn] Start: %.2f° -> Target: %.1f° (delta: %.2f°, smer: %s)\n",
                  gyroGetAngle360(), global_heading, delta_angle, turn_left ? "DOLEVA" : "DOPRAVA");

    while (true) {
        if (motionAbortFlag()) break;
        loop_counter++;
        if (millis() - start_time > timeout_ms) {
            Serial.println("[GyroTurn] WARN: Timeout!");
            break;
        }

        float current_angle = gyroGetAngle();
        float signed_rem = continuous_target - current_angle;

        if (turn_left) {
            if (signed_rem >= -offset_deg) break;
        } else {
            if (signed_rem <= offset_deg) break;
        }

        float error = std::abs(signed_rem);
        float turned = std::abs(current_angle - start_angle);

        // Anti-stall kompenzace
        if (loop_counter % 10 == 0) {
            if (std::abs(current_angle - last_check_angle) < 0.08f) {
                stall_counter++;
                if (stall_counter >= 2) {
                    min_speed_boost += 0.8f;
                    if (min_speed_boost > 10.0f) min_speed_boost = 10.0f;
                }
            } else {
                stall_counter = 0;
                min_speed_boost = 0.0f;
            }
            last_check_angle = current_angle;
        }

        float active_min_speed = min_speed + min_speed_boost;
        if (active_min_speed > max_speed) active_min_speed = max_speed;

        // Rozjezdová rampa
        float speed_accel = max_speed;
        if (turned < ramp_up_deg) {
            speed_accel = active_min_speed + (max_speed - active_min_speed) * (turned / ramp_up_deg);
        }

        // Brzdná rampa
        float speed_decel = max_speed;
        if (error < ramp_down_deg) {
            if (error >= 7.0f) {
                speed_decel = active_min_speed + (max_speed - active_min_speed) * ((error - 7.0f) / (ramp_down_deg - 7.0f));
            } else {
                speed_decel = active_min_speed;
            }
        }

        float curr_speed = std::min(speed_accel, speed_decel);

        if (turn_left) {
            setMotorsSpeedFloat(-curr_speed, curr_speed);
        } else {
            setMotorsSpeedFloat(curr_speed, -curr_speed);
        }

        delay(5);
    }

    stopMotors();
    delay(80);

    if (!motionAbortFlag() && std::abs(gyroAngleDiff(target_global_angle, gyroGetAngle())) >= 1.0f) {
        align_gyro(target_global_angle, 4.5f, 1200);
    }

    Serial.printf("[GyroTurn] Finished: Final angle: %.2f° (target: %.1f°, error: %.2f°, MaxRawRate: %.1f deg/s)\n",
                  gyroGetAngle360(), global_heading, gyroAngleDiff(target_global_angle, gyroGetAngle()),
                  getGyroState().maxObservedRate);
}

inline void turn_gyro_left(float delta_deg = 90.0f, float speed = 20.0f) {
    global_heading = normalizeAngle360(global_heading - std::abs(delta_deg));
    turn_gyro(global_heading, speed, 5000, -1);
}

inline void turn_gyro_right(float delta_deg = 90.0f, float speed = 20.0f) {
    global_heading = normalizeAngle360(global_heading + std::abs(delta_deg));
    turn_gyro(global_heading, speed, 5000, +1);
}

// ============================================================================
// PŘÍMÁ JÍZDA PODLE GYROSKOPU (move_straight_gyro / forward_gyro / backward_gyro)
// ============================================================================

inline void move_straight_gyro(float mm, float speed, float target_heading = global_heading, uint32_t timeout_ms = 10000) {
    if (mm == 0 || speed == 0) return;

    auto &man = rb::Manager::get();
    bool reverse = (mm < 0.0f);
    float real_target_mm = std::abs(mm);
    int target_ticks = std::abs(mmToTicks(real_target_mm));

    man.motor(MOTOR_LEFT_ID).setCurrentPosition(0);
    man.motor(MOTOR_RIGHT_ID).setCurrentPosition(0);
    delay(20);

    // Limit rychlosti 100 % (při >50 % PD regulace přibrzďuje rychlejší kolo)
    float abs_target_speed = std::abs(speed);
    if (abs_target_speed < 10.0f) abs_target_speed = 10.0f;
    if (abs_target_speed > 100.0f) abs_target_speed = 100.0f;

    float min_drive_speed = std::min(12.0f, abs_target_speed);
    float accel_distance_mm = std::min(200.0f, real_target_mm * 0.30f);
    float decel_distance_mm = std::min(240.0f, real_target_mm * 0.35f);
    float speed_sign = reverse ? -1.0f : 1.0f;

    // Kompenzace rozdílu průměrů kol (UMBmark)
    float left_wheel_scale  = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_LEFT_MM;
    float right_wheel_scale = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_RIGHT_MM;

    unsigned long start_time = millis();
    float left_pos = 0.0f;
    float right_pos = 0.0f;
    float prev_left_pos = 0.0f;
    float prev_right_pos = 0.0f;
    unsigned long prev_tps_ms = start_time;
    float max_left_tps = 0.0f;
    float max_right_tps = 0.0f;
    float filtered_correction = 0.0f;

    Serial.printf("[GyroDrive] Start: %.0f mm | Speed: %.0f%% | TargetHeading: %.1f° | StartAngle: %.2f°\n",
                  mm, abs_target_speed, normalizeAngle360(target_heading), gyroGetAngle360());

    motionLastDistMm() = 0.0f;
    while (true) {
        if (motionAbortFlag()) break;
        unsigned long now = millis();
        if (now - start_time > timeout_ms) {
            Serial.println("[GyroDrive] WARN: Timeout!");
            break;
        }

        man.motor(MOTOR_LEFT_ID).requestInfo([&](rb::Motor& info) {
            left_pos = info.position();
        });
        man.motor(MOTOR_RIGHT_ID).requestInfo([&](rb::Motor& info) {
            right_pos = info.position();
        });
        delay(10);

        float avg_ticks = (std::abs(left_pos) + std::abs(right_pos)) / 2.0f;
        float real_pos_mm = (avg_ticks / PREVOD_MOTORU) * WHEEL_CIRCUMFERENCE_AVG_MM;
        motionLastDistMm() = real_pos_mm * speed_sign;

        // Diagnostika reálných maximálních tiků/s každého motoru
        unsigned long t_tps = millis();
        if (t_tps - prev_tps_ms >= 80) {
            float dt_s = (float)(t_tps - prev_tps_ms) / 1000.0f;
            float ltps = std::abs(left_pos - prev_left_pos) / dt_s;
            float rtps = std::abs(right_pos - prev_right_pos) / dt_s;
            if (ltps > max_left_tps) max_left_tps = ltps;
            if (rtps > max_right_tps) max_right_tps = rtps;
            prev_left_pos = left_pos;
            prev_right_pos = right_pos;
            prev_tps_ms = t_tps;
        }

        if (avg_ticks >= target_ticks || real_pos_mm >= real_target_mm) {
            break;
        }

        float dist_remaining = real_target_mm - real_pos_mm;

        // Rozjezdová S-křivka
        float speed_accel = abs_target_speed;
        if (real_pos_mm < accel_distance_mm && accel_distance_mm > 1.0f) {
            float p = std::max(0.0f, std::min(real_pos_mm / accel_distance_mm, 1.0f));
            float smooth = p * p * (3.0f - 2.0f * p);
            speed_accel = min_drive_speed + (abs_target_speed - min_drive_speed) * smooth;
        }

        // Brzdná S-křivka
        float speed_decel = abs_target_speed;
        if (dist_remaining < decel_distance_mm && decel_distance_mm > 1.0f) {
            float p = std::max(0.0f, std::min(dist_remaining / decel_distance_mm, 1.0f));
            float smooth = p * p * (3.0f - 2.0f * p);
            speed_decel = min_drive_speed + (abs_target_speed - min_drive_speed) * smooth;
        }

        float current_speed = std::min(speed_accel, speed_decel);

        // Silnější PD korekce pro přímou jízdu i na 95-100 % (když jeden motor narazí na strop, rychlejší kolo přibrzdí)
        float kp_use = (abs_target_speed >= 70.0f) ? 1.15f : 0.65f;
        float kd_use = (abs_target_speed >= 70.0f) ? 0.08f : 0.04f;
        float max_c  = (abs_target_speed >= 70.0f) ? 18.0f : 9.0f;
        float correction = computeSmoothGyroCorrection(target_heading, filtered_correction, kp_use, kd_use, max_c);
        if (reverse) {
            correction = -correction;
        }

        float speed_l = current_speed * left_wheel_scale;
        float speed_r = current_speed * right_wheel_scale;

        if (current_speed > 50.0f) {
            if (correction < 0.0f) {
                speed_l = std::max(0.0f, speed_l + 2.0f * correction);
            } else {
                speed_r = std::max(0.0f, speed_r - 2.0f * correction);
            }
        } else {
            speed_l += correction;
            speed_r -= correction;
        }

        setMotorsSpeedFloat(speed_l * speed_sign, speed_r * speed_sign);
    }

    stopMotors();
    Serial.printf("[GyroDrive] Finished: Angle: %.2f° (Target: %.1f°, Err: %+.2f°) | maxTPS L=%.0f R=%.0f\n",
                  gyroGetAngle360(), normalizeAngle360(target_heading),
                  gyroAngleDiff(target_heading, gyroGetAngle()),
                  max_left_tps, max_right_tps);
}

inline void forward_gyro(float mm, float speed = 45.0f, float target_heading = global_heading) {
    move_straight_gyro(std::abs(mm), speed, target_heading);
}

inline void backward_gyro(float mm, float speed = 40.0f, float target_heading = global_heading) {
    move_straight_gyro(-std::abs(mm), speed, target_heading);
}

/**
 * \brief Couvání ke stěně se zadními koncovými tlačítky Cheesecaku (buttons().left() a right()).
 *        Po sepnutí OBOU zadních tlačítek automaticky vynuluje drift gyroskopu na target_heading.
 */
inline void backward_until_wall_gyro(float speed = 35.0f, float target_heading = global_heading, uint32_t timeout_ms = 5000) {
    auto &man = rb::Manager::get();
    unsigned long start_time = millis();
    bool left_hit = false;
    bool right_hit = false;
    float filtered_correction = 0.0f;

    float abs_speed = std::max(15.0f, std::min(std::abs(speed), 50.0f));
    float left_wheel_scale  = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_LEFT_MM;
    float right_wheel_scale = WHEEL_CIRCUMFERENCE_AVG_MM / WHEEL_CIRCUMFERENCE_RIGHT_MM;

    while (millis() - start_time < timeout_ms) {
        if (motionAbortFlag()) break;
        if (man.buttons().left() == 1 && !left_hit) {
            left_hit = true;
            start_time = millis();
            timeout_ms = 2000; // max 2 s na doražení druhé strany
        }
        if (man.buttons().right() == 1 && !right_hit) {
            right_hit = true;
            start_time = millis();
            timeout_ms = 2000;
        }
        if (left_hit && right_hit) {
            delay(50);
            gyroSetAngle(target_heading);
            break;
        }

        float correction = 0.0f;
        if (!left_hit && !right_hit) {
            correction = -computeSmoothGyroCorrection(target_heading, filtered_correction, 0.45f, 0.04f, 5.0f);
        }

        float spd_l = left_hit  ? 10.0f : std::max(15.0f, abs_speed * left_wheel_scale + correction);
        float spd_r = right_hit ? 10.0f : std::max(15.0f, abs_speed * right_wheel_scale - correction);

        setMotorsSpeedFloat(-spd_l, -spd_r);
        delay(10);
    }

    stopMotors();
}
