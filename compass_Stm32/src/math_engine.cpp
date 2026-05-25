#include "math_engine.h"

float MathEngine::norm_deg(float d) {
    float res = fmod(d, 360.0f); //modulo for float
    if (res < 0) res += 360.0f;
    return res;
}

float MathEngine::wrap_deg180(float a) {
    return norm_deg(a + 180.0f) - 180.0f;
}

float MathEngine::p_diff(float a, float b) {
    float d = norm_deg(a - b);
    if (d > 180.0f) d = 360.0f - d;
    return d;
}

float math_min(const float* arr, int size) {
    float min_val = arr[0];
    for (int i = 1; i < size; i++) {
        if (arr[i] < min_val) min_val = arr[i];
    }
    return min_val;
}

float math_max(const float* arr, int size) {
    float max_val = arr[0];
    for (int i = 1; i < size; i++) {
        if (arr[i] > max_val) max_val = arr[i];
    }
    return max_val;
}

void MathEngine::calculate_phase(float* x, float* y, float* z, float* deg, int n, float out_phases[3]) {
    // В C++ ми не групуємо за унікальними кутами динамічно (щоб уникнути аллокацій).
    // Але оскільки ми беремо рівно 1 оберт мотора, точки вже розподілені рівномірно.
    
    float px_I = 0, px_Q = 0;
    float py_I = 0, py_Q = 0;
    float pz_I = 0, pz_Q = 0;

    for (int i = 0; i < n; i++) {
        float r = (deg[i] * 2.0f * (float)M_PI) / 360.0f;
        float c = cosf(r);
        float s = sinf(r);

        px_I += x[i] * c; px_Q += x[i] * s;
        py_I += y[i] * c; py_Q += y[i] * s;
        pz_I += z[i] * c; pz_Q += z[i] * s;
    }

    float phase_x = atan2f(px_Q, px_I) * 180.0f / (float)M_PI;
    float phase_y = atan2f(py_Q, py_I) * 180.0f / (float)M_PI;
    float phase_z = atan2f(pz_Q, pz_I) * 180.0f / (float)M_PI;

    out_phases[0] = p_diff(phase_x, phase_y);
    out_phases[1] = p_diff(phase_y, phase_z);
    out_phases[2] = p_diff(phase_z, phase_x);
}

float MathEngine::calculate_snr(float* raw_axis, float* deg, int n, float& out_db, float& out_sigma_phi) {
    float signal_sq = 0;
    float noise_sq = 0;

    float p_I = 0, p_Q = 0;
    for (int i = 0; i < n; i++) {
        float r = (deg[i] * 2.0f * (float)M_PI) / 360.0f;
        p_I += raw_axis[i] * cosf(r);
        p_Q += raw_axis[i] * sinf(r);
    }
    p_I *= (2.0f / n);
    p_Q *= (2.0f / n);
    
    float sum = 0;
    for (int i = 0; i < n; i++) sum += raw_axis[i];
    float mu = sum / n;
    
    for (int i = 0; i < n; i++) {
        float r = (deg[i] * 2.0f * (float)M_PI) / 360.0f;
        float ideal = mu + p_I * cosf(r) + p_Q * sinf(r);
        float rmsErr = raw_axis[i] - ideal; 
        
        float sigVal = ideal - mu;
        signal_sq += sigVal * sigVal;
        noise_sq += rmsErr * rmsErr;
    }
                
    float snr_lin = (noise_sq > 0.0001f) ? (signal_sq / noise_sq) : 999999.0f;
    out_db = 10.0f * log10f(snr_lin);
    
    // В C++ snr_lin це відношення потужностей (Power SNR) = (A^2 / 2) / sigma^2
    // У Python ти рахував snr_lin як відношення амплітуд: A / sigma
    // Тому python_snr = sqrt(cpp_snr * 2).
    // Формула похибки оцінки фази після ДПФ для N точок: sigma_phi = (180/pi) * sqrt(2/N) / python_snr
    // Якщо підставити сюди наш cpp_snr: sigma_phi = (180/pi) * sqrt(2/N) / sqrt(cpp_snr * 2)
    // Двійки скорочуються, отримуємо: sigma_phi = (180/pi) * (1 / sqrt(cpp_snr * N))
    out_sigma_phi = (1.0f / sqrtf(snr_lin * n)) * (180.0f / (float)M_PI);
    
    return snr_lin;
}

float MathEngine::norm_score(float value, float good, float bad) {
    if (value <= good) return 100.0f;
    if (value >= bad) return 0.0f;
    return 100.0f * (bad - value) / (bad - good);
}

void MathEngine::calibrate_gain_scalars(int32_t* raw_x, int32_t* raw_y, int32_t* raw_z, int n, float offsets[3], float out_scalars[3]) {
    float sx = 1.0f, sy = 1.0f, sz = 1.0f;
    float lr = 0.5f; // Тепер LR великий, бо ми нормалізуємо градієнт
    
    // Алгоритм Градієнтного Спуску (Gradient Descent) на 100 ітерацій
    for (int iter = 0; iter < 100; iter++) {
        float F_sum = 0.0f;
        
        // 1. Шукаємо поточне середнє значення F
        for (int i = 0; i < n; i++) {
            float dx = (raw_x[i] - offsets[0]) * sx;
            float dy = (raw_y[i] - offsets[1]) * sy;
            float dz = (raw_z[i] - offsets[2]) * sz;
            F_sum += sqrtf(dx*dx + dy*dy + dz*dz);
        }
        float F_mean = F_sum / n;

        float grad_sx = 0, grad_sy = 0, grad_sz = 0;

        // 2. Рахуємо градієнти (похідну дисперсії по кожному скейлеру)
        for (int i = 0; i < n; i++) {
            float vx = (raw_x[i] - offsets[0]);
            float vy = (raw_y[i] - offsets[1]);
            float vz = (raw_z[i] - offsets[2]);
            
            float F_i = sqrtf(vx*vx*sx*sx + vy*vy*sy*sy + vz*vz*sz*sz);
            if (F_i < 1.0f) F_i = 1.0f; // захист від ділення на 0

            float err = F_i - F_mean; // наскільки точка відхиляється від середньої сфери
            float fx = (vx * vx * sx) / F_i; // похідна за sx
            float fy = (vy * vy * sy) / F_i; // похідна за sy
            float fz = (vz * vz * sz) / F_i; // похідна за sz

            grad_sx += 2.0f * err * fx; // похідна від Loss func - дисперсії F
            grad_sy += 2.0f * err * fy;
            grad_sz += 2.0f * err * fz;
        }

        // 3. Нормалізуємо градієнт (щоб він не залежав від гігантських LSB значень)
        float norm = n * F_mean * F_mean;
        if (norm < 1.0f) norm = 1.0f;

        // 4. Робимо крок спуску
        sx -= lr * (grad_sx / norm);
        sy -= lr * (grad_sy / norm);
        sz -= lr * (grad_sz / norm);

        // 5. Накладаємо Bounds (Обмеження 0.8 ... 1.2)
        if (sx < 0.8f) sx = 0.8f; if (sx > 1.2f) sx = 1.2f;
        if (sy < 0.8f) sy = 0.8f; if (sy > 1.2f) sy = 1.2f;
        if (sz < 0.8f) sz = 0.8f; if (sz > 1.2f) sz = 1.2f;
    }

    out_scalars[0] = sx;
    out_scalars[1] = sy;
    out_scalars[2] = sz;
}
