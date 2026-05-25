# Додаток В: Ключові алгоритми математичної обробки (C++ та Python)

Нижче наведено порівняння трьох головних математичних алгоритмів, реалізованих як на мікроконтролері STM32 (робочий код), так і в еталонній моделі на мові Python. Ці алгоритми вирішують проблеми компенсації Hard/Soft Iron, оцінки фазових похибок та усунення механічного гістерезису.

## 1. Калібрування масштабних коефіцієнтів (Soft Iron Gradient Descent)
> [!NOTE]
> Цей алгоритм підбирає масштабні коефіцієнти осей $S_x, S_y, S_z$ так, щоб перетворити виміряний еліпсоїд на ідеальну сферу. У Python використовується L-BFGS-B (метод квазі-Ньютона), а на C++ реалізовано ручний градієнтний спуск.

**C++ (math_engine.cpp)**
```cpp
void MathEngine::calibrate_gain_scalars(int32_t* raw_x, int32_t* raw_y, int32_t* raw_z, int n, float offsets[3], float out_scalars[3]) {
    float sx = 1.0f, sy = 1.0f, sz = 1.0f;
    float lr = 0.5f; 
    
    // Алгоритм Градієнтного Спуску (Gradient Descent) на 100 ітерацій
    for (int iter = 0; iter < 100; iter++) {
        float F_sum = 0.0f;
        for (int i = 0; i < n; i++) {
            float dx = (raw_x[i] - offsets[0]) * sx;
            float dy = (raw_y[i] - offsets[1]) * sy;
            float dz = (raw_z[i] - offsets[2]) * sz;
            F_sum += sqrtf(dx*dx + dy*dy + dz*dz);
        }
        float F_mean = F_sum / n;

        float grad_sx = 0, grad_sy = 0, grad_sz = 0;

        for (int i = 0; i < n; i++) {
            float vx = (raw_x[i] - offsets[0]);
            float vy = (raw_y[i] - offsets[1]);
            float vz = (raw_z[i] - offsets[2]);
            
            float F_i = sqrtf(vx*vx*sx*sx + vy*vy*sy*sy + vz*vz*sz*sz);
            if (F_i < 1.0f) F_i = 1.0f;

            float err = F_i - F_mean; // відхилення від середньої сфери
            float fx = (vx * vx * sx) / F_i; // похідна за sx
            float fy = (vy * vy * sy) / F_i; // похідна за sy
            float fz = (vz * vz * sz) / F_i; // похідна за sz

            grad_sx += err * fx;
            grad_sy += err * fy;
            grad_sz += err * fz;
        }

        sx -= lr * (grad_sx / n);
        sy -= lr * (grad_sy / n);
        sz -= lr * (grad_sz / n);
    }
    
    // Нормалізація
    float avg_s = (sx + sy + sz) / 3.0f;
    out_scalars[0] = sx / avg_s;
    out_scalars[1] = sy / avg_s;
    out_scalars[2] = sz / avg_s;
}
```

**Python (magnetometer_math.py)**
```python
def calculate_gain_scalars(x_raw, y_raw, z_raw, offsets):
    from scipy.optimize import minimize
    
    x = np.array(x_raw) - offsets[0]
    y = np.array(y_raw) - offsets[1]
    z = np.array(z_raw) - offsets[2]
    
    def cost_func(s):
        sx, sy, sz = s
        f_sq = (x * sx)**2 + (y * sy)**2 + (z * sz)**2
        return np.var(np.sqrt(f_sq))
        
    # Забороняємо оптимізатору змінювати Gain більше ніж на ±20%
    bnds = ((0.8, 1.2), (0.8, 1.2), (0.8, 1.2))
    res = minimize(cost_func, [1.0, 1.0, 1.0], method='L-BFGS-B', bounds=bnds)
    s = np.abs(res.x)
    
    # Нормалізація
    avg_s = np.mean(s)
    s = s / avg_s
    
    return np.diag(s)
```

---

## 2. Квадратурний детектор та обчислення фаз
> [!TIP]
> Алгоритм використовує принципи дискретного перетворення Фур'є для виділення In-Phase (косинус) та Quadrature (синус) компонентів магнітного поля, що дозволяє з високою точністю визначати фазовий зсув осей та співвідношення сигнал-шум (SNR).

**C++ (math_engine.cpp)**
```cpp
float MathEngine::calculate_snr(float* arr, float* degs, int n, float& out_db, float& out_sigma_phi, float& out_phase_deg) {
    float mu = math_mean(arr, n);

    float s_I = 0.0f;
    float s_Q = 0.0f;
    
    for (int i = 0; i < n; i++) {
        float val = arr[i] - mu;
        float r = degs[i] * (float)M_PI / 180.0f;
        s_I += val * cosf(r);
        s_Q += val * sinf(r);
    }
    
    float p_I = (2.0f / n) * s_I;
    float p_Q = (2.0f / n) * s_Q;

    // Фаза сигналу
    out_phase_deg = atan2f(p_Q, p_I) * 180.0f / (float)M_PI;
    if (out_phase_deg < 0) out_phase_deg += 360.0f;

    // Обчислення потужності шуму та SNR
    float signal_power = (p_I * p_I + p_Q * p_Q) / 2.0f;
    float noise_power = 0.0f;
    for (int i = 0; i < n; i++) {
        float r = degs[i] * (float)M_PI / 180.0f;
        float ideal = mu + p_I * cosf(r) + p_Q * sinf(r);
        float err = arr[i] - ideal;
        noise_power += err * err;
    }
    noise_power /= n;

    float snr_lin = signal_power / (noise_power + 1e-12f);
    out_db = 10.0f * log10f(snr_lin);
    out_sigma_phi = (1.0f / sqrtf(snr_lin * n)) * (180.0f / (float)M_PI);
    
    return snr_lin;
}
```

**Python (magnetometer_math.py)**
```python
def calculate_snr_and_phase_uncertainty(x_raw, y_raw, z_raw, deg_data, steps_per_rev):
    import numpy as np
    deg_rad = np.radians(deg_data)
    
    def axis_metrics(sig):
        mu = np.mean(sig)
        sig_centered = sig - mu
        
        # Quadrature detection (ДПФ)
        p_I = (2.0 / len(sig)) * np.sum(sig_centered * np.cos(deg_rad))
        p_Q = (2.0 / len(sig)) * np.sum(sig_centered * np.sin(deg_rad))
        
        phase = np.degrees(np.arctan2(p_Q, p_I)) % 360
        A = np.sqrt(p_I**2 + p_Q**2)
        
        ideal = mu + A * np.cos(deg_rad - np.radians(phase))
        noise = sig - ideal
        sigma_noise = np.std(noise)
        
        snr_linear = A / (sigma_noise + 1e-12)
        snr_db = 20 * np.log10(snr_linear)
        return phase, snr_linear, snr_db

    p_x, snr_x, db_x = axis_metrics(x_raw)
    p_y, snr_y, db_y = axis_metrics(y_raw)
    p_z, snr_z, db_z = axis_metrics(z_raw)
```

---

## 3. Алгоритм усунення механічного гістерезису (Binning)
> [!IMPORTANT]
> Через люфт валу та затримки читання I2C прямий та зворотний оберти дають різні фази. Цей алгоритм сортує дані у "кошики" по 360 градусах, інтерполює пропущені точки і усереднює CW/CCW для отримання ідеального сигналу.

**C++ (main.cpp)**
```cpp
void fill_gaps(int32_t* arr, int* counts) {
    for (int i = 0; i < BINS; i++) {
        if (counts[i] == 0) {
            int left = i - 1;
            while (left >= 0 && counts[left] == 0) left--;
            int right = i + 1;
            while (right < BINS && counts[right] == 0) right++;

            if (left >= 0 && right < BINS) {
                float dist = right - left;
                float ratio = (i - left) / dist;
                arr[i] = arr[left] + ratio * (arr[right] - arr[left]);
            } else if (left >= 0) {
                arr[i] = arr[left];
            } else if (right < BINS) {
                arr[i] = arr[right];
            }
        }
    }
}

// В циклі після завершення сканування (STATE_TESTING_CCW)
fill_gaps(bin_cw_sum_x, bin_cw_count);
fill_gaps(bin_ccw_sum_z, bin_ccw_count);

for (int i = 0; i < BINS; i++) {
    raw_x[i] = (bin_cw_sum_x[i] + bin_ccw_sum_x[i]) / 2.0f;
    raw_y[i] = (bin_cw_sum_y[i] + bin_ccw_sum_y[i]) / 2.0f;
    raw_z[i] = (bin_cw_sum_z[i] + bin_ccw_sum_z[i]) / 2.0f;
    degs[i] = (float)i;
}
```

**Python (magnetometer_math.py)**
```python
def average_directional_scans(cw_deg, cw_x, cw_y, cw_z, ccw_deg, ccw_x, ccw_y, ccw_z):
    cw_deg_mod = np.array(cw_deg) % 360.0
    ccw_deg_mod = np.array(ccw_deg) % 360.0

    # Сортування
    cw_idx = np.argsort(cw_deg_mod)
    cw_deg_srt = cw_deg_mod[cw_idx]
    cw_x_srt = np.array(cw_x)[cw_idx]
    
    ccw_idx = np.argsort(ccw_deg_mod)
    ccw_deg_srt = ccw_deg_mod[ccw_idx]
    ccw_x_srt = np.array(ccw_x)[ccw_idx]

    # Інтерполяція
    target_deg = np.linspace(0, 360, 360, endpoint=False)
    
    cw_x_in = np.interp(target_deg, cw_deg_srt, cw_x_srt, period=360)
    ccw_x_in = np.interp(target_deg, ccw_deg_srt, ccw_x_srt, period=360)
    
    # Усереднення
    avg_x = (cw_x_in + ccw_x_in) / 2.0
    
    return target_deg.tolist(), avg_x.tolist()
```

---

## 4. Неблокуюча архітектура (Апаратний таймер vs Фоновий потік)
> [!NOTE]
> Основна проблема збору даних у реальному часі — блокування виконання. На мікроконтролері читання I2C блокувало генерацію кроків двигуна. Рішення — перенесення кроків у HardwareTimer (переривання). У програмі на ПК зависання графічного інтерфейсу (GUI) вирішено перенесенням роботи з COM-портом в окремий потік (Thread) з використанням Callback-функцій.

**C++ (accel.cpp) — Апаратне переривання таймера**
```cpp
void TimerHandler() {
    stepper.run(); // Виконується кожні 50 мкс незалежно від loop()
}

void accel_init() {
    stepper.setMaxSpeed(3000); 
    stepper.setAcceleration(1000);
    stepper.setCurrentPosition(0);

    // Створюємо апаратний таймер (TIM2) на 20 кГц 
    HardwareTimer *MyTim = new HardwareTimer(TIM2);
    MyTim->setOverflow(20000, HERTZ_FORMAT); 
    MyTim->attachInterrupt(TimerHandler);
    MyTim->resume();
}
```

**Python (serial_controller.py) — Фоновий потік та Callbacks**
```python
import threading

class SerialController:
    def start_reading(self, target_steps, on_data_cb, on_finished_cb, on_error_cb):
        """
        Запускає фоновий потік читання даних, щоб не блокувати Tkinter GUI.
        """
        self.running = True
        self.thread = threading.Thread(
            target=self._reading_loop, 
            args=(target_steps, on_data_cb, on_finished_cb, on_error_cb),
            daemon=True
        )
        self.thread.start()

    def _reading_loop(self, target_steps, on_data_cb, on_finished_cb, on_error_cb):
        while self.running:
            try:
                line = self.ser.readline().decode('utf-8').strip()
                if not line:
                    continue
                
                # Парсимо рядок і передаємо дані в головний потік через колбек
                if line.startswith("DATA"):
                    parts = line.split(',')
                    step = int(parts[1])
                    x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
                    
                    on_data_cb(step, x, y, z) 
                    
                elif line.startswith("[CW]") or line.startswith("[CCW]"):
                    on_finished_cb(line)
                    
            except Exception as e:
                on_error_cb(f"Error: {e}")
                break
```
