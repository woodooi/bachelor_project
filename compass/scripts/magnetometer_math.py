import numpy as np
import datetime
from pygeomag import GeoMag, decimal_year_from_date

class MagnetometerMath:
    @staticmethod
    def average_directional_scans(cw_deg, cw_x, cw_y, cw_z, ccw_deg, ccw_x, ccw_y, ccw_z):
        """
        Directional Averaging: Take datasets from CW and CCW scans and calculate 
        their average for each axis (X, Y, Z) to eliminate dynamic phase lag.
        """
        # перетворення на нампай масиви
        cw_deg_arr, ccw_deg_arr = np.array(cw_deg), np.array(ccw_deg)
        cw_x_arr, cw_y_arr, cw_z_arr = np.array(cw_x), np.array(cw_y), np.array(cw_z)
        ccw_x_arr, ccw_y_arr, ccw_z_arr = np.array(ccw_x), np.array(ccw_y), np.array(ccw_z)

        # перетворення кутів на 0 - 360
        cw_deg_mod = cw_deg_arr % 360.0
        ccw_deg_mod = ccw_deg_arr % 360.0

        cw_idx = np.argsort(cw_deg_mod) # індекси градусів по порядку
        cw_deg_srt = cw_deg_mod[cw_idx] # сортовані від 0 до 360 градуси
        cw_x_srt, cw_y_srt, cw_z_srt = cw_x_arr[cw_idx], cw_y_arr[cw_idx], cw_z_arr[cw_idx] # відповідні сортованим градусам значення

        ccw_idx = np.argsort(ccw_deg_mod)
        ccw_deg_srt = ccw_deg_mod[ccw_idx]
        ccw_x_srt, ccw_y_srt, ccw_z_srt = ccw_x_arr[ccw_idx], ccw_y_arr[ccw_idx], ccw_z_arr[ccw_idx]

        target_deg = np.linspace(0, 360, 360, endpoint=False) # x-axis

        cw_x_in = np.interp(target_deg, cw_deg_srt, cw_x_srt, period=360) # інтерполяція значень X Y Z для ідеального масиву кутів (target_deg) на основі даних з cw та cww
        cw_y_in = np.interp(target_deg, cw_deg_srt, cw_y_srt, period=360)
        cw_z_in = np.interp(target_deg, cw_deg_srt, cw_z_srt, period=360)

        ccw_x_in = np.interp(target_deg, ccw_deg_srt, ccw_x_srt, period=360) 
        ccw_y_in = np.interp(target_deg, ccw_deg_srt, ccw_y_srt, period=360)
        ccw_z_in = np.interp(target_deg, ccw_deg_srt, ccw_z_srt, period=360)

        avg_x = (cw_x_in + ccw_x_in) / 2.0
        avg_y = (cw_y_in + ccw_y_in) / 2.0
        avg_z = (cw_z_in + ccw_z_in) / 2.0

        return target_deg.tolist(), avg_x.tolist(), avg_y.tolist(), avg_z.tolist()

    # @staticmethod
    # def _robust_center_and_radius(raw_data):
    #     """Initial HI guess from min/max and robust radius estimate."""
    #     mins = np.min(raw_data, axis=0)
    #     maxs = np.max(raw_data, axis=0)
    #     center = (mins + maxs) / 2.0
    #     radius = float(np.median(np.linalg.norm(raw_data - center, axis=1)))
    #     return center, max(radius, 1e-3)

    # @staticmethod
    # def _spatial_filter_points(raw_data, approx_radius):
    #     """
    #     PX4-style spatial thinning to avoid over-weighting clustered samples.
    #     """
    #     n = raw_data.shape[0]
    #     if n < 20:
    #         return raw_data

    #     min_sample_dist = abs(5.4 * approx_radius / np.sqrt(float(n))) / 3.0
    #     accepted = []

    #     for p in raw_data:
    #         if not accepted:
    #             accepted.append(p)
    #             continue

    #         dist = np.linalg.norm(np.asarray(accepted) - p, axis=1)
    #         if np.all(dist >= min_sample_dist):
    #             accepted.append(p)

    #     filtered = np.asarray(accepted)
    #     # Never return too few points for the fit.
    #     if filtered.shape[0] < 30:
    #         return raw_data
    #     return filtered

    # @staticmethod
    # def _fit_ellipsoid_linear(raw_data):
    #     """
    #     Algebraic ellipsoid fit:
    #         x^T A x + 2 b^T x = 1
    #     Returns center, quadratic-form matrix M where:
    #         (x - center)^T M (x - center) = 1
    #     """
    #     x = raw_data[:, 0]
    #     y = raw_data[:, 1]
    #     z = raw_data[:, 2]

    #     D = np.column_stack([
    #         x * x,
    #         y * y,
    #         z * z,
    #         2.0 * x * y,
    #         2.0 * x * z,
    #         2.0 * y * z,
    #         2.0 * x,
    #         2.0 * y,
    #         2.0 * z,
    #     ])

    #     ones = np.ones(raw_data.shape[0])
    #     v, _, _, _ = np.linalg.lstsq(D, ones, rcond=None)

    #     A = np.array([
    #         [v[0], v[3], v[4]],
    #         [v[3], v[1], v[5]],
    #         [v[4], v[5], v[2]],
    #     ], dtype=float)
    #     b = np.array([v[6], v[7], v[8]], dtype=float)

    #     center = -np.linalg.solve(A, b)
    #     k = 1.0 + float(center.T @ A @ center)
    #     M = A / max(k, 1e-9)

    #     # Symmetrize numerically.
    #     M = (M + M.T) * 0.5
    #     return center, M

    # @staticmethod
    # def _robust_ellipsoid(raw_data):
    #     """
    #     Robust ellipsoid fit with iterative inlier refinement.
    #     Returns center, M and inliers used for final fit.
    #     """
    #     inliers = raw_data

    #     for _ in range(3):
    #         center, M = MagnetometerMath._fit_ellipsoid_linear(inliers)

    #         evals = np.linalg.eigvalsh(M)
    #         if np.any(evals <= 1e-9):
    #             raise ValueError("Ellipsoid fit is not positive-definite")

    #         centered = raw_data - center
    #         q = np.einsum('ni,ij,nj->n', centered, M, centered)
    #         residual = np.abs(q - 1.0)

    #         med = float(np.median(residual))
    #         mad = float(np.median(np.abs(residual - med))) + 1e-9
    #         threshold = med + 3.0 * 1.4826 * mad

    #         new_inliers = raw_data[residual <= max(threshold, 0.02)]

    #         if new_inliers.shape[0] < 30:
    #             break

    #         if new_inliers.shape[0] == inliers.shape[0]:
    #             inliers = new_inliers
    #             break

    #         inliers = new_inliers

    #     center, M = MagnetometerMath._fit_ellipsoid_linear(inliers)
    #     evals = np.linalg.eigvalsh(M)
    #     if np.any(evals <= 1e-9):
    #         raise ValueError("Final ellipsoid fit is not positive-definite")

    #     return center, M, inliers

    # @staticmethod
    # def _matrix_sqrt_spd(M):
    #     evals, evecs = np.linalg.eigh(M)
    #     evals = np.maximum(evals, 1e-12)
    #     return evecs @ np.diag(np.sqrt(evals)) @ evecs.T

    # @staticmethod
    # def _validate_calibration(offsets, si_matrix, target_radius):
    #     values = np.concatenate((offsets.flatten(), si_matrix.flatten(), np.array([target_radius])))
    #     if not np.all(np.isfinite(values)):
    #         raise ValueError("Calibration contains non-finite values")

    #     if target_radius < 10.0 or target_radius > 100.0:
    #         raise ValueError(f"Field magnitude looks invalid: {target_radius:.2f} uT")

    #     if np.linalg.norm(offsets) > 3.0 * target_radius:
    #         raise ValueError("Offsets are implausibly large")

    #     if np.linalg.det(si_matrix) <= 0.0:
    #         raise ValueError("Scale matrix determinant must be positive")

    @staticmethod
    def get_wmm_reference(lat, lon, alt):
        """Розрахунок еталонної інтенсивності поля (WMM) для заданих координат."""
        try:
            geo_mag = GeoMag()
            d_date = decimal_year_from_date(datetime.date.today())
            result = geo_mag.calculate(lat, lon, alt, d_date)
            return result.total_intensity / 1000.0  # Перевід у мкТл
        except Exception:
            return 43.87  # Дефолтне значення для України

    @staticmethod
    def calculate_hi_offsets(x_raw, y_raw, z_raw):
        """Hard Iron Calibration: зм"""
        if not x_raw: return np.zeros(3)
        return np.array([
            (max(x_raw) + min(x_raw)) / 2,
            (max(y_raw) + min(y_raw)) / 2,
            (max(z_raw) + min(z_raw)) / 2
        ])

    @staticmethod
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
        # Це не дасть йому сплющити осі до 0.1 або розтягнути до 3.0
        bnds = ((0.8, 1.2), (0.8, 1.2), (0.8, 1.2))
        res = minimize(cost_func, [1.0, 1.0, 1.0], method='L-BFGS-B', bounds=bnds) # метод, який орієнтується на градієнти, а не шукає мінімум в сліпу. має bounds
        s = np.abs(res.x)
        
        # Normalize so average is 1.0
        avg_s = np.mean(s)
        s = s / avg_s
        
        si_matrix = np.diag(s)
        
        raw_data = np.column_stack((x_raw, y_raw, z_raw))
        centered_data = np.column_stack((x, y, z))
        calibrated_temp = centered_data @ si_matrix.T
        f_shift = np.mean(np.linalg.norm(raw_data, axis=1)) - np.mean(np.linalg.norm(calibrated_temp, axis=1))
        
        return si_matrix, float(f_shift) # повертає значення з minimize і застосований офсет для відображення справжнього F

    @staticmethod
    def process_data_point(v_raw, offsets, si_matrix, f_shift):
        """Прикладення калібрування до однієї точки (вектора)."""
        v_p = (np.array(v_raw) - offsets) @ si_matrix.T
        f = np.linalg.norm(v_p) + f_shift
        return v_p, f

    @staticmethod
    def calculate_phase(x_plot, y_plot, z_plot, deg_data, steps_per_rev):
        """Обчислення різниці фаз між осями (ортогональність).
        Дані мають бути попередньо відкалібровані (HI/SI).
        Для точного розрахунку Фур'є береться рівно один період (без дубліката 360°)."""
        if len(x_plot) < 50:
            return 90.0, 180.0, 90.0 
            
        x, y, z = np.array(x_plot), np.array(y_plot), np.array(z_plot) 
        d = np.array(deg_data)
        
        # Групуємо значення за унікальними кутами [0; 360), щоб усунути дублікати (наприклад 0° і 360°),
        # які порушують ортогональність базису Фур'є через надлишкову точку, що зсуває фазу.
        d_norm = np.round(d % 360, 2)
        unique_angles =                    np.unique(d_norm)
        
        x = np.array([np.mean(x[d_norm == ang]) for ang in unique_angles]) #array з mean values for each unique degree in XYZ. if the value is unique too, than just that value. 
        y = np.array([np.mean(y[d_norm == ang]) for ang in unique_angles])
        z = np.array([np.mean(z[d_norm == ang]) for ang in unique_angles])
        s = unique_angles * (steps_per_rev / 360.0)
        
        def get_p(sig, stp):
            r = (stp * 2 * np.pi) / steps_per_rev # кут в радіанах
            # Використання дискретного перетворення Фур'є для пошуку фази
            # Оскільки база унікальна, ми уникаємо "зайвих" точок, сума cos(r) == 0.
            return np.degrees(np.arctan2(np.sum(sig * np.cos(r)), np.sum(sig * np.sin(r)))) # повертає фазу сигналу (синусоїди) відносно нуля
        
        px, py, pz = get_p(x, s), get_p(y, s), get_p(z, s)
        
        # Забезпечуємо уніфікований формат: ~90°, ~180°, ~90° незалежно від напрямку сканування
        def p_diff(a, b): # різниця фаз
            d = abs(a - b) % 360.0
            if d > 180.0:
                d = 360.0 - d
            return d
            
        return p_diff(px, py), p_diff(py, pz), p_diff(pz, px)

    @staticmethod
    def calculate_snr_and_phase_uncertainty(x_raw, y_raw, z_raw, deg_data, steps_per_rev):
        """
        Оцінка SNR для кожної осі та очікуваної випадкової похибки різниці фаз.
        Повертає dict:
            {
              "snr_linear": {"x":..., "y":..., "z":...},
              "snr_db": {"x":..., "y":..., "z":...},
              "phase_sigma_deg": {"x":..., "y":..., "z":...},
              "pair_phase_sigma_deg": {"xy":..., "zy":..., "zx":...},
              "n_samples": N
            }
        """
        n = len(deg_data)
        if n < 50:
            return {
                "snr_linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                "snr_db": {"x": float("-inf"), "y": float("-inf"), "z": float("-inf")},
                "phase_sigma_deg": {"x": float("inf"), "y": float("inf"), "z": float("inf")},
                "pair_phase_sigma_deg": {"xy": float("inf"), "zy": float("inf"), "zx": float("inf")},
                "n_samples": n
            } # дефолт

        theta = (np.array(deg_data, dtype=float) * 2.0 * np.pi) / 360.0 # r

        def axis_metrics(sig):
            v = np.array(sig, dtype=float)
            mu = float(np.mean(v))

            c = (2.0 / n) * np.sum(v * np.cos(theta))
            s = (2.0 / n) * np.sum(v * np.sin(theta))
            amp = float(np.sqrt(c * c + s * s))

            v_hat = mu + c * np.cos(theta) + s * np.sin(theta) # ідеальний сигнал (відтворений з X та Y першої гармоніки)
            noise_rms = float(np.sqrt(np.mean((v - v_hat) ** 2))) # rms між сигналом і ідеальним сигналом

            snr_lin = amp / max(noise_rms, 1e-12) #signal to noise ratio
            snr_db = 20.0 * np.log10(max(snr_lin, 1e-12))#to db

            # sigma_phi ≈ (180/pi) * sqrt(2/N) / SNR
            sigma_phi = (180.0 / np.pi) * np.sqrt(2.0 / n) / max(snr_lin, 1e-12) 
            return snr_lin, snr_db, sigma_phi

        sx_lin, sx_db, sx_phi = axis_metrics(x_raw)
        sy_lin, sy_db, sy_phi = axis_metrics(y_raw)
        sz_lin, sz_db, sz_phi = axis_metrics(z_raw)

        # Для різниці фаз: sigma_delta = sqrt(sigma_a^2 + sigma_b^2)
        s_xy = float(np.sqrt(sx_phi * sx_phi + sy_phi * sy_phi))
        s_zy = float(np.sqrt(sz_phi * sz_phi + sy_phi * sy_phi))
        s_zx = float(np.sqrt(sz_phi * sz_phi + sx_phi * sx_phi))

        return {
            "snr_linear": {"x": float(sx_lin), "y": float(sy_lin), "z": float(sz_lin)},
            "snr_db": {"x": float(sx_db), "y": float(sy_db), "z": float(sz_db)},
            "phase_sigma_deg": {"x": float(sx_phi), "y": float(sy_phi), "z": float(sz_phi)},
            "pair_phase_sigma_deg": {"xy": s_xy, "zy": s_zy, "zx": s_zx},
            "n_samples": n
        }

    @staticmethod
    def evaluate_quality(f_plot, phases):
        """
        Метрологічна оцінка якості сенсора - Основний критерій відбраковки.
        Повертає (verdict: str, reasons: list). Сетить статус GREEN/YELLOW/RED
        згідно з thresholds.md
        """
        if len(f_plot) < 50:
            return "red", ["Недостатньо даних"]

        p_yx, p_zy, p_xz = phases
        err_yx, err_zy, err_xz = abs(p_yx - 90.0), abs(p_zy - 180.0), abs(p_xz - 90.0)
        max_phase_err = max(err_yx, err_zy, err_xz)
        
        # Ripple обчислюється як напіврозмах (max - min) / 2.0
        f_var = (max(f_plot) - min(f_plot)) / 2.0
        f_mean = np.mean(f_plot)

        reasons = []
        statuses = []
        
        # 1. Phase Check
        status_phase = "green"
        if max_phase_err > 5.0:
            status_phase = "red"
            reasons.append(f"Фаза відхиляється на {max_phase_err:.1f}° (> 5°)")
        elif max_phase_err > 3.0:
            status_phase = "yellow"
            reasons.append(f"Фаза відхиляється на {max_phase_err:.1f}° (> 3°)")
        statuses.append(status_phase)
            
        # 2. F_mean Check (LTL=36.2, UTL=54.9)
        status_f_mean = "green"
        if f_mean < 36.2 or f_mean > 54.9:
            status_f_mean = "red"
            reasons.append(f"F_mean ({f_mean:.1f} мкТл) поза межами [36.2..54.9]")
        statuses.append(status_f_mean)

        # 3. F Ripple (Half-variance) Check
        status_f_var = "green"
        if f_var > 1.0:
            status_f_var = "red"
            reasons.append(f"Високі пульсації F: {f_var:.2f} мкТл (> 1.0)")
        elif f_var > 0.5:
            status_f_var = "yellow"
            reasons.append(f"Підвищені пульсації F: {f_var:.2f} мкТл (> 0.5)")
        statuses.append(status_f_var)

        # Aggregate Verdict
        if "red" in statuses:
            verdict = "red"
        elif "yellow" in statuses:
            verdict = "yellow"
        else:
            verdict = "green"

        return verdict, reasons

    @staticmethod
    def _norm_score(value, good, bad):
        """Linear score 100..0 where good is best and bad is worst."""
        if value <= good:
            return 100.0
        if value >= bad:
            return 0.0
        return 100.0 * (bad - value) / (bad - good) # лінійна інтерполяція

    @staticmethod
    def calculate_health_index(f_plot, f_ref, phases, snr_info):
        """
        Обчислює інтегральний Health Index (0..100) та підметрики. Містить критерії для якості компаса на проміжку від 0 до 100.
        Повертає dict:
            {
              "score": int,
              "status": "green|yellow|red",
              "components": {...},
              "diagnostics": {...},
              "notes": [...]
            }
        """
        if len(f_plot) < 50:
            return {
                "score": 0,
                "status": "red",
                "components": {
                    "phase": 0.0,
                    "ripple": 0.0,
                    "wmm": 0.0,
                    "snr": 0.0,
                },
                "diagnostics": {
                    "max_phase_err_deg": float("inf"),
                    "f_ripple_uT": float("inf"),
                    "f_wmm_diff_uT": float("inf"),
                    "snr_min_db": float("-inf"),
                },
                "notes": ["Недостатньо даних для Health Index"],
            }

        p_yx, p_zy, p_xz = phases
        max_phase_err = max(abs(p_yx - 90.0), abs(p_zy - 180.0), abs(p_xz - 90.0))
        f_ripple = (max(f_plot) - min(f_plot)) / 2.0
        f_abs_diff = abs(np.mean(f_plot) - f_ref)

        snr_db = snr_info.get("snr_db", {})
        snr_min_db = min(float(snr_db.get("x", -120.0)), float(snr_db.get("y", -120.0)), float(snr_db.get("z", -120.0)))

        # Component scores (0..100).
        phase_score = MagnetometerMath._norm_score(max_phase_err, good=1.5, bad=6.0) #межі для висновку на 100 бальній шкалі
        ripple_score = MagnetometerMath._norm_score(f_ripple, good=0.25, bad=2.5)
        wmm_score = MagnetometerMath._norm_score(f_abs_diff, good=2.0, bad=12.0)
        # For SNR, larger is better.
        snr_score = MagnetometerMath._norm_score(-snr_min_db, good=-20.0, bad=-8.0)

        # Weighted sum. Ваги характеристик компаса
        score = (
            0.30 * phase_score
            + 0.25 * ripple_score
            + 0.20 * wmm_score
            + 0.25 * snr_score
        )

        score_int = int(round(score))
        if score_int >= 85:
            status = "green"
        elif score_int >= 65:
            status = "yellow"
        else:
            status = "red"

        notes = []
        if phase_score < 60:
            notes.append(f"Висока фазова помилка: {max_phase_err:.2f}°")
        if ripple_score < 60:
            notes.append(f"Високий ripple поля: {f_ripple:.2f} uT")
        if wmm_score < 60:
            notes.append(f"Велике відхилення від WMM: {f_abs_diff:.2f} uT")
        if snr_score < 60:
            notes.append(f"Низький мінімальний SNR: {snr_min_db:.1f} dB")

        return {
            "score": score_int,
            "status": status,
            "components": {
                "phase": float(phase_score),
                "ripple": float(ripple_score),
                "wmm": float(wmm_score),
                "snr": float(snr_score),
            },
            "diagnostics": {
                "max_phase_err_deg": float(max_phase_err),
                "f_ripple_uT": float(f_ripple),
                "f_wmm_diff_uT": float(f_abs_diff),
                "snr_min_db": float(snr_min_db),
            },
            "notes": notes,
        }
