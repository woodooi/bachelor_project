#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>

#include "hw.h"
#include "ui.h"
#include "math_engine.h"
#include "accel.h"
#include "compass.h"

// --- EEPROM Адреси ---
#define EEPROM_ADDR_CAL_VALUE 0

// --- Налаштування Мотора ---
#define STEPS_PER_REV 3200
#define F_BOUND 7.0f
#define PHASE_BOUND 5.0f
#define SAMPLING_RATE 8


// --- Глобальні змінні ---
enum AppState {
    STATE_IDLE,
    STATE_TESTING_CW,
    STATE_TESTING_CCW,
    STATE_CALIBRATING
};

AppState current_state = STATE_IDLE;

#define MAX_POINTS (STEPS_PER_REV/SAMPLING_RATE + 1)
#define BINS 360
float bin_cw_sum_x[BINS], bin_cw_sum_y[BINS], bin_cw_sum_z[BINS];
uint8_t bin_cw_count[BINS];

float bin_ccw_sum_x[BINS], bin_ccw_sum_y[BINS], bin_ccw_sum_z[BINS];
uint8_t bin_ccw_count[BINS];

// Зберігаємо оригінальні масиви raw_*, бо їх очікує process_scan_data
float raw_x[BINS];
float raw_y[BINS];
float raw_z[BINS];
float degs[BINS];
int point_count = 0;
long lastPos = -1; 

TestResults last_res;

float active_scalars[3] = {1.0f, 1.0f, 1.0f}; // Не зберігаються в EEPROM
float current_offsets[3] = {0.0f, 0.0f, 0.0f};
TwoWire WireOLED(PB3, PB10);
TwoWire WireSensor(PB7, PB6);

int32_t init_hx = 0, init_hy = 0, init_hz = 0;
int current_page = 1;
bool pa0_last = HIGH;
unsigned long pa0_db = 0;

// --- Функції ---

void loadEEPROM() { // get Fcal from EEPROM - the single use of EEPROM
    EEPROM.get(EEPROM_ADDR_CAL_VALUE, last_res.fcal_value);
    if (isnan(last_res.fcal_value) || last_res.fcal_value < 0 || last_res.fcal_value > 100.0f) {
        last_res.has_fcal_value = false;
        last_res.fcal_value = 0.0f;
    } else {
        last_res.has_fcal_value = true;
    }
}

void saveEEPROM() {
    EEPROM.put(EEPROM_ADDR_CAL_VALUE, last_res.fcal_value);
}

void setup() {
    Serial.begin(115200);
    WireSensor.begin();
    WireOLED.begin();
    EEPROM.begin();

    Hardware::init();
    accel_init();
    compass_init(); // <--- забули ініціалізувати компас!
    pinMode(PA0, INPUT_PULLUP);

    if (!UI::init()) {
        Serial.println("OLED Init Failed");
    }

    loadEEPROM();

    // Init display state
    last_res.msg = "READY";
    last_res.status = "GREEN";
    last_res.sx = active_scalars[0];
    last_res.sy = active_scalars[1];
    last_res.sz = active_scalars[2];
    last_res.wmm_value = 48.0f; // Приблизно для України
    current_page = 1;
    UI::showResultsScreen(last_res, current_page);
    Hardware::set_led(LED_GREEN);
    Hardware::set_led(LED_GREEN);
}

void fill_gaps(float* arr, uint8_t* counts) {
    for (int i = 0; i < BINS; i++) {
        if (counts[i] == 0) {
            int prev = i, next = i;
            int dist_prev = 0, dist_next = 0;
            
            while (counts[prev] == 0 && dist_prev < BINS) {
                prev--;
                if (prev < 0) prev = BINS - 1;
                dist_prev++;
            }
            
            while (counts[next] == 0 && dist_next < BINS) {
                next++;
                if (next >= BINS) next = 0;
                dist_next++;
            }
            
            if (dist_prev < BINS) {
                float ratio = (float)dist_prev / (float)(dist_prev + dist_next);
                arr[i] = arr[prev] + ratio * (arr[next] - arr[prev]);
            }
        }
    }
}

void start_scan(AppState next_state) {
    compass_init(); // reset/reinit sensor just in case it's in a weird state
    
    if (!is_compass_connected()) {
        last_res.msg = "COMPASS NOT FOUND";
        last_res.status = "RED";
        current_page = 1;
        UI::showResultsScreen(last_res, current_page);
        Hardware::set_led(LED_RED);
        return;
    }

    // Health check logic
    String errMsg = "";
    if (!perform_initial_health_check(init_hx, init_hy, init_hz, errMsg)) {
        last_res.msg = errMsg;
        last_res.status = "RED";
        current_page = 1;
        UI::showResultsScreen(last_res, current_page);
        Hardware::set_led(LED_RED);
        return;
    }
    
    current_state = next_state;
    point_count = 0;
    
    // Очищаємо кошики перед скануванням
    for(int i = 0; i < BINS; i++) {
        bin_cw_sum_x[i] = 0; bin_cw_sum_y[i] = 0; bin_cw_sum_z[i] = 0; bin_cw_count[i] = 0;
        bin_ccw_sum_x[i] = 0; bin_ccw_sum_y[i] = 0; bin_ccw_sum_z[i] = 0; bin_ccw_count[i] = 0;
    }
    
    UI::showTestingScreen(next_state == STATE_CALIBRATING ? "Calibrating..." : "Scanning CW...", init_hx, init_hy, init_hz);
    Hardware::set_led(LED_YELLOW);

    stepper.moveTo(STEPS_PER_REV);
    lastPos = stepper.currentPosition();
}

void process_scan_data() {
    Serial.println("--- PROCESS SCAN DATA ---");
    Serial.print("Total points: "); Serial.println(point_count);
    if (point_count == 0) return;

    // 1. Calculate offsets (max+min)/2
    float min_x = math_min(raw_x, point_count);
    float max_x = math_max(raw_x, point_count);
    float min_y = math_min(raw_y, point_count);
    float max_y = math_max(raw_y, point_count);
    float min_z = math_min(raw_z, point_count);
    float max_z = math_max(raw_z, point_count);
    
    current_offsets[0] = (max_x + min_x) / 2.0f;
    current_offsets[1] = (max_y + min_y) / 2.0f;
    current_offsets[2] = (max_z + min_z) / 2.0f;

    Serial.print("Offsets: X="); Serial.print(current_offsets[0]);
    Serial.print(" Y="); Serial.print(current_offsets[1]);
    Serial.print(" Z="); Serial.println(current_offsets[2]);

    // 2. Run Gradient Descent ALWAYS (every test gets its own SI calibration)
    int32_t rx[MAX_POINTS], ry[MAX_POINTS], rz[MAX_POINTS];
    for(int i=0; i<point_count; i++) {
        rx[i] = (int32_t)raw_x[i];
        ry[i] = (int32_t)raw_y[i];
        rz[i] = (int32_t)raw_z[i];
    }
    Serial.println("Running Gradient Descent...");
    MathEngine::calibrate_gain_scalars(rx, ry, rz, point_count, current_offsets, active_scalars);
    Serial.print("Scalars: sX="); Serial.print(active_scalars[0]);
    Serial.print(" sY="); Serial.print(active_scalars[1]);
    Serial.print(" sZ="); Serial.println(active_scalars[2]);
    
    // 2.5 Calculate F_shift to match Python exactly
    float sum_raw_norm = 0;
    float sum_centered_norm = 0;
    for (int i=0; i<point_count; i++) {
        sum_raw_norm += sqrtf(raw_x[i]*raw_x[i] + raw_y[i]*raw_y[i] + raw_z[i]*raw_z[i]);
        
        float cx = raw_x[i] - current_offsets[0];
        float cy = raw_y[i] - current_offsets[1];
        float cz = raw_z[i] - current_offsets[2];
        sum_centered_norm += sqrtf(cx*cx + cy*cy + cz*cz);
    }
    float f_shift = (sum_raw_norm - sum_centered_norm) / point_count;

    // 3. Process Data (apply offsets and scalars, and convert to uT)
    float proc_x[MAX_POINTS], proc_y[MAX_POINTS], proc_z[MAX_POINTS], F_arr[MAX_POINTS];
    float sum_F = 0, min_F = 99999.0f, max_F = -99999.0f;

    for (int i=0; i<point_count; i++) {
        // Центруємо і скейлимо (без повернення offset, як у Python)
        proc_x[i] = (raw_x[i] - current_offsets[0]) * active_scalars[0];
        proc_y[i] = (raw_y[i] - current_offsets[1]) * active_scalars[1];
        proc_z[i] = (raw_z[i] - current_offsets[2]) * active_scalars[2];

        // Довжина центрованого вектора + f_shift (переводимо в uT)
        float F_val = (sqrtf(proc_x[i]*proc_x[i] + proc_y[i]*proc_y[i] + proc_z[i]*proc_z[i]) + f_shift) / 75.0f;
        F_arr[i] = F_val;
        sum_F += F_val;
        if (F_val < min_F) min_F = F_val;
        if (F_val > max_F) max_F = F_val;
    }
    
    last_res.f_mean = sum_F / point_count;
    // Ripple обчислюється як RMS-відхилення модуля поля від середнього
    float sum_sq_dev = 0.0f;
    for (int i=0; i<point_count; i++) {
        float dev = F_arr[i] - last_res.f_mean;
        sum_sq_dev += dev * dev;
    }
    last_res.f_rms = sqrtf(sum_sq_dev / point_count);
    Serial.print("Max F : "); Serial.println(max_F);
    Serial.print("Min F : "); Serial.println(min_F);

    // 4. Calculate Phase
    float phases[3];
    MathEngine::calculate_phase(proc_x, proc_y, proc_z, degs, point_count, phases);
    last_res.px = phases[0];
    last_res.py = phases[1];
    last_res.pz = phases[2];
    
    Serial.print("Phases: pX="); Serial.print(phases[0]);
    Serial.print(" pY="); Serial.print(phases[1]);
    Serial.print(" pZ="); Serial.println(phases[2]);

    Serial.print("F_mean: "); Serial.print(last_res.f_mean);
    Serial.print(" F_rms: "); Serial.println(last_res.f_rms);
    
    // Simulate bounds
    last_res.px_ok = (fabs(90.0f - last_res.px) < PHASE_BOUND);
    last_res.py_ok = (fabs(180.0f - last_res.py) < PHASE_BOUND);
    last_res.pz_ok = (fabs(90.0f - last_res.pz) < PHASE_BOUND);
    
    float ref = last_res.has_fcal_value ? last_res.fcal_value : last_res.wmm_value;
    float f_diff = last_res.f_mean - ref;
    
    last_res.f_ok = (fabs(f_diff) < F_BOUND);
    last_res.rms_ok = (last_res.f_rms < 0.5f);
    
    float db_x, sp_x, db_y, sp_y, db_z, sp_z;
    MathEngine::calculate_snr(proc_x, degs, point_count, db_x, sp_x);
    MathEngine::calculate_snr(proc_y, degs, point_count, db_y, sp_y);
    MathEngine::calculate_snr(proc_z, degs, point_count, db_z, sp_z);
    
    float max_err = sp_x;
    if (sp_y > max_err) max_err = sp_y;
    if (sp_z > max_err) max_err = sp_z;
    
    last_res.ph_err = max_err;
    Serial.print("Max Phase Err (sigma_phi): "); Serial.println(max_err);
    
    // Status and Detailed Error Msg
    // For curve error, we check if phases are close to 90 degrees (XY, YZ, ZX)
    float curve_err_x = fabs(90.0f - phases[0]);
    float curve_err_y = fabs(180.0f - phases[1]);
    float curve_err_z = fabs(90.0f - phases[2]);
    
    last_res.sx = active_scalars[0];
    last_res.sy = active_scalars[1];
    last_res.sz = active_scalars[2];

    if (!last_res.px_ok) {
        last_res.msg = "FAIL: Curve XY " + String(curve_err_x, 1) + String((char)247);
        last_res.status = "RED";
        Hardware::set_led(LED_RED);
    } else if (!last_res.py_ok) {
        last_res.msg = "FAIL: Curve YZ " + String(curve_err_y, 1) + String((char)247);
        last_res.status = "RED";
        Hardware::set_led(LED_RED);
    } else if (!last_res.pz_ok) {
        last_res.msg = "FAIL: Curve ZX " + String(curve_err_z, 1) + String((char)247);
        last_res.status = "RED";
        Hardware::set_led(LED_RED);
    } else if (!last_res.rms_ok) {
        last_res.msg = "FAIL: F jitter " + String(last_res.f_rms, 1) + "uT";
        last_res.status = "RED";
        Hardware::set_led(LED_RED);
    } else if (!last_res.f_ok) {
        last_res.msg = "FAIL: F value " + String(fabs(f_diff), 1) + "uT";
        last_res.status = "RED";
        Hardware::set_led(LED_RED);
    } else {
        last_res.msg = "PASS";
        last_res.status = "GREEN";
        Hardware::set_led(LED_GREEN);
    }

    current_page = 1;
    UI::showResultsScreen(last_res, current_page);
}

void loop() {
    ButtonEvent btn = Hardware::poll_button();

    if (current_state == STATE_IDLE) {
        if (btn == BTN_SHORT_PRESS) {
            start_scan(STATE_TESTING_CW);
        } else if (btn == BTN_LONG_PRESS) {
            // Instant save of last Fcal
            if (last_res.f_mean > 0) {
                last_res.fcal_value = last_res.f_mean;
                last_res.has_fcal_value = true;
                saveEEPROM();
                last_res.status = "GREEN";
                last_res.msg = "Fcal SAVED";
                current_page = 1;
                UI::showResultsScreen(last_res, current_page);
                Hardware::set_led(LED_GREEN);
            }
        }
        
        // Handle PA0 pagination
        bool pa0_curr = digitalRead(PA0);
        if (pa0_curr == LOW && pa0_last == HIGH && (millis() - pa0_db > 50)) {
            pa0_db = millis();
            current_page = (current_page == 1) ? 2 : 1;
            UI::showResultsScreen(last_res, current_page);
        }
        pa0_last = pa0_curr;
    } 
    else if (current_state == STATE_TESTING_CW) {
        if (stepper.distanceToGo() != 0) {
            // stepper.run() тепер у таймері
            // Take measurement periodically
            long currentPos = stepper.currentPosition();
            if (currentPos - lastPos >= SAMPLING_RATE) {
                int32_t x, y, z;
                if (take_raw_measurement(x, y, z)) {
                    int deg = (int)((currentPos * 360.0f) / STEPS_PER_REV) % BINS;
                    if (deg < 0) deg += BINS;
                    bin_cw_sum_x[deg] += x;
                    bin_cw_sum_y[deg] += y;
                    bin_cw_sum_z[deg] += z;
                    bin_cw_count[deg]++;
                }
                lastPos = currentPos;
            }
        } else {
            // CW Scan finished
            Serial.println("[CW] Scan finished. Waiting...");
            delay(200); // пауза щоб заспокоїлась вібрація
            current_state = STATE_TESTING_CCW;
            lastPos = stepper.currentPosition();
            UI::showTestingScreen("Scanning CCW...");
            stepper.moveTo(0); // крутимо назад
        }
    }
    else if (current_state == STATE_TESTING_CCW) {
        if (stepper.distanceToGo() != 0) {
            // stepper.run() тепер у таймері
            // Take measurement periodically
            long currentPos = stepper.currentPosition();
            if (lastPos - currentPos >= SAMPLING_RATE) {
                int32_t x, y, z;
                if (take_raw_measurement(x, y, z)) {
                    int deg = (int)((currentPos * 360.0f) / STEPS_PER_REV) % BINS;
                    if (deg < 0) deg += BINS;
                    bin_ccw_sum_x[deg] += x;
                    bin_ccw_sum_y[deg] += y;
                    bin_ccw_sum_z[deg] += z;
                    bin_ccw_count[deg]++;
                }
                lastPos = currentPos;
            }
        } else {
            // Усереднення CW та CCW (Binning + Інтерполяція порожніх кутів)
            Serial.println("[CCW] Scan finished. Interpolating bins...");
            
            // 1. Усереднюємо комірки, де є дані
            for (int i = 0; i < BINS; i++) {
                if (bin_cw_count[i] > 0) {
                    bin_cw_sum_x[i] /= bin_cw_count[i];
                    bin_cw_sum_y[i] /= bin_cw_count[i];
                    bin_cw_sum_z[i] /= bin_cw_count[i];
                }
                if (bin_ccw_count[i] > 0) {
                    bin_ccw_sum_x[i] /= bin_ccw_count[i];
                    bin_ccw_sum_y[i] /= bin_ccw_count[i];
                    bin_ccw_sum_z[i] /= bin_ccw_count[i];
                }
            }
            
            // 2. Заповнюємо порожні комірки (інтерполяція)
            fill_gaps(bin_cw_sum_x, bin_cw_count);
            fill_gaps(bin_cw_sum_y, bin_cw_count);
            fill_gaps(bin_cw_sum_z, bin_cw_count);
            
            fill_gaps(bin_ccw_sum_x, bin_ccw_count);
            fill_gaps(bin_ccw_sum_y, bin_ccw_count);
            fill_gaps(bin_ccw_sum_z, bin_ccw_count);

            // 3. Фінальне усереднення CW та CCW
            point_count = BINS;
            for (int i = 0; i < BINS; i++) {
                raw_x[i] = (bin_cw_sum_x[i] + bin_ccw_sum_x[i]) / 2.0f;
                raw_y[i] = (bin_cw_sum_y[i] + bin_ccw_sum_y[i]) / 2.0f;
                raw_z[i] = (bin_cw_sum_z[i] + bin_ccw_sum_z[i]) / 2.0f;
                degs[i] = (float)i;
            }
            
            Serial.println("Averaging complete. Triggering process_scan_data()");
            process_scan_data();
            current_state = STATE_IDLE;
        }
    }
}