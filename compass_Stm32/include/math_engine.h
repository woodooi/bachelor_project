#ifndef MATH_ENGINE_H
#define MATH_ENGINE_H

#include <Arduino.h>
#include <math.h>

struct SNRInfo {
    float snr_x_lin, snr_x_db, sigma_phi_x;
    float snr_y_lin, snr_y_db, sigma_phi_y;
    float snr_z_lin, snr_z_db, sigma_phi_z;
    float s_xy, s_zy, s_zx; // фазові похибки пар
};

struct HealthScore {
    int score;
    const char* status; // "GREEN", "YELLOW", "RED"
    float max_phase_err;
    float f_ripple;
    float f_abs_diff;
};

float math_min(const float* arr, int size);
float math_max(const float* arr, int size);

class MathEngine {
public:
    // Нормалізує кут до [0; 360)
    static float norm_deg(float d);
    
    // Різниця кутів в межах [-180, 180]
    static float wrap_deg180(float a);
    
    // Зсув фаз [0, 180]
    static float p_diff(float a, float b);

    // ДПФ для розрахунку фаз (повертає 3 фази в градусах)
    static void calculate_phase(float* x, float* y, float* z, float* deg, int n, float out_phases[3]);
    
    // Аналог evaluate_quality та _norm_score
    static HealthScore evaluate_health(float* f_plot, int n, float f_ref, float out_phases[3], SNRInfo* snr);

    // L-BFGS-B Заміна: Простий Градієнтний спуск для знаходження Gain Scalars
    // Повертає {sx, sy, sz}. Функція модифікує сирі дані in_place, якщо apply == true
    static void calibrate_gain_scalars(int32_t* raw_x, int32_t* raw_y, int32_t* raw_z, int n, float offsets[3], float out_scalars[3]);

    // Допоміжні функції
    static float calculate_snr(float* raw_axis, float* deg, int n, float& out_db, float& out_sigma_phi);
    static float norm_score(float value, float good, float bad);
};

#endif
