import tkinter as tk
import numpy as np
import os
import signal
import datetime

import settings
from magnetometer_math import MagnetometerMath as mmath
from serial_controller import SerialController
from app_gui import CompassGUI

class MultiAxisAnalyzerApp:
    def __init__(self):
        self.root = tk.Tk()
        
        # Сховище сирих та оброблених даних
        self.deg_data = []
        self.x_raw, self.y_raw, self.z_raw = [], [], []
        self.x_plot, self.y_plot, self.z_plot, self.f_plot = [], [], [], []
        
        # Параметри калібрування 
        self.offsets = np.zeros(3)
        self.si_matrix = np.eye(3)
        self.f_shift = 0.0
        
        # Отримуємо WMM reference при старті
        self.wmm_ref = mmath.get_wmm_reference(settings.LAT, settings.LON, settings.ALT)
        self.f_ref = self.wmm_ref

        # Ініціалізуємо серійний контролер
        self.serial = SerialController(settings.BAUD_RATE)
        
        self.post_scan_job = None
        self.last_target_deg = 0 #last final position
        self.full_check_results = {} #?
        
        # State flags and data dicts
        self.is_scanning = False
        self.scan_finished_flag = False
        self.last_plot_update_idx = 0
        self.cw_data = {}
        self.ccw_data = {}
        self.last_poll_data = None

        # Колбеки для GUI
        gui_callbacks = {
            'on_scan_cw': lambda: self.start_scan(self.last_target_deg + 360, skip_health_check=True),
            'on_scan_ccw': lambda: self.start_scan(self.last_target_deg - 360, skip_health_check=True),
            'on_full_check': self.start_full_check,
            'on_refresh_ports': self.refresh_ports,
            'on_apply_hi': self.apply_hi_calibration,
            'on_apply_si': lambda: (self.apply_si_calibration(), self.manual_export()),
            'on_calibrate': self.calibrate_reference_f,
            'on_manual_export': self.manual_export,
            'on_export_excel': self.export_to_excel,
            'on_reset': self.reset_to_initial_state
        }
        
        # Ініціалізуємо GUI
        self.gui = CompassGUI(self.root, gui_callbacks, f_ref_default=self.f_ref)
        
        # Встановлюємо іконку
        try:
            self.root.iconbitmap(settings.resource_path(settings.ICON_NAME))
        except: pass

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.refresh_ports()

    def refresh_ports(self):
        """looks for available ports, connects to the first one automatically.
        """
        ports = self.serial.list_ports()
        self.gui.cb_com['values'] = ports
        if ports: self.gui.cb_com.set(ports[0])
        else: self.gui.log("Порти не знайдені!")

    def serial_check(self, selected_port):
        """
        Checks whether selected port corresponds to the port saved in SerialContorller 

        Args:
            selected_port (_type_): _description_

        Returns:
            _type_: _description_
        """
        return self.serial.ser is not None and self.serial.ser.is_open and self.serial.ser.port == selected_port

    @staticmethod
    def _wrap_deg180(angle):
        return ((angle + 180.0) % 360.0) - 180.0

    def _phase_error_components(self, phases):
        """deviation from perfect phase delta values

        Args:
            phases (_type_): _description_

        Returns:
            _type_: _description_
        """
        p_xy, p_yz, p_zx = phases
        return {
            "xy": self._wrap_deg180(p_xy - 90.0), # self можна юзати замість назви класу для виклику статік метод
            "yz": self._wrap_deg180(p_yz - 180.0),
            "zx": self._wrap_deg180(p_zx - 90.0),
        }

    def start_scan(self, target_deg, skip_health_check=False):
        """
        1. Checks for port connecion
        2. Performs initial health check (coil presence)
        3. Updates plots (calls scan_polling)
        Args:
            target_deg (int): final motor position (in degrees)
            skip_health_check (bool, optional): permit to perform a health scan. Defaults to False, but is set to True on the CWW scan.
        """
        ui_vals = self.gui.get_settings()
        selected_port = ui_vals['port']
        
        if not selected_port:
            self.gui.log("Помилка: Виберіть порт!")
            return

        if not self.serial_check(selected_port):
            self.gui.log(f"Підключення до {selected_port}...")
            success, msg = self.serial.connect(selected_port)
            if not success:
                self.gui.log(f"Помилка підключення: {msg}")
                return
            # Скидаємо внутрішню позицію плати в нуль при новому підключенні апки
            if not self.serial.send_raw_command("G92 X0\n"):
                self.gui.log("Помилка відправки G92 (порт завис або не той пристрій).")
                self.serial.disconnect()
                return
            self.gui.log("Motor position reset to 0 internally.")

        if not skip_health_check:
            h_status, h_msg, h_poll = self.serial.check_health()
            
            if not h_status:
                self.gui.log(f"HEALTH CHECK FAILED: {h_msg}")
                self.gui.set_status("HEALTH FAILED", "red")
                self.gui.update_health_indicator(h_status, h_poll)
                return
            else:
                self.gui.log(f"HEALTH CHECK {h_msg}. Initial Poll: {h_poll}")
                self.gui.update_health_indicator(h_status, h_poll)
            self.last_poll_data = h_poll

        # Кожен новий скан стартує без попередніх корекцій.
        self.offsets = np.zeros(3)
        self.si_matrix = np.eye(3)
        self.f_shift = 0.0

        self.clear_data()
        self.gui.set_status(f"SCANNING -> {target_deg}°", "blue")
        self.gui.log("Calibration state reset for new scan (HI/SI/F-shift).")
        
        target_steps = int(target_deg * settings.STEPS_PER_REV / 360)
        
        self.last_target_deg = target_deg
        self.gui.log(f"Starting scan -> {target_deg}°")
        
        self.serial.prepare_scan()
        
        self.serial.send_scan_command(target_steps)
        
        self.is_scanning = True
        self.scan_finished_flag = False
        self.last_plot_update_idx = 0
        
        self.serial.start_reading(
            target_steps,
            on_data_cb=self.handle_incoming_data,
            on_finished_cb=self.finalize_scan,
            on_error_cb=lambda e: self.gui.log(f"Serial Error: {e}")
        )

        self.scan_polling()


    def handle_incoming_data(self, step, x, y, z):
        """
        callback func
        processes data for update_ui_charts by updating _plot and deg_data lists and calculating F.

        Args:
            step (int): motor pos
            x (float): x_raw
            y (float): y_raw
            z (float): z_raw
        """
        self.x_raw.append(x); self.y_raw.append(y); self.z_raw.append(z)
        self.deg_data.append((step * 360.0) / settings.STEPS_PER_REV)
        
        v_proc, f = mmath.process_data_point([x, y, z], self.offsets, self.si_matrix, self.f_shift) # for unification of _plot/_data use: 
        # update_ui_charts always plots from _plot lists. it also calculates F for real-time displaying
        # it DOESN'T apply HI/SI offsets, as they are set to 1 before scanning.
        
        self.x_plot.append(v_proc[0]); self.y_plot.append(v_proc[1]); self.z_plot.append(v_proc[2])
        self.f_plot.append(f)
        
    def scan_polling(self):
        """samples update_ui_chart calls
        """
        try:
            if not self.is_scanning and not self.scan_finished_flag:
                return

            current_len = len(self.deg_data)
            
            if current_len > 0 and current_len > self.last_plot_update_idx: 
                if current_len % 20 == 0 or current_len == 1 or self.scan_finished_flag: # sampling plot update
                    self.update_ui_charts()
                    self.last_plot_update_idx = current_len # last plot update was at this motor pos

            if self.scan_finished_flag:
                self.gui.log(f"Scan finished at {self.last_target_deg}°. Data ready.")
                self.gui.set_status("DATA READY", "orange")
                self.update_ui_charts()
                self.is_scanning = False
                self.scan_finished_flag = False
                
                if self.post_scan_job:
                    self.gui.log(f"Planning post-scan job in 500ms...")
                    self.root.after(100, self.do_post_scan_job)
                else:
                    self.gui.log("Scan finished. No post-job.")
                return

        except Exception as e:
            self.gui.log(f"Polling Error: {e}")
            self.is_scanning = False

        self.root.after(10, self.scan_polling) # delay

    def do_post_scan_job(self):
        """exec post_scan_job
           set to None after execution
        """
        if self.post_scan_job:
            job = self.post_scan_job
            self.post_scan_job = None
            job()

    def update_ui_charts(self):
        """collects all necessary data for update_plots
        """
        min_len = min(len(self.deg_data), len(self.x_plot), len(self.y_plot), len(self.z_plot), len(self.f_plot))
        if min_len == 0:
            return
            
        deg_slice = self.deg_data[:min_len] # slice every list to the min_len value
        x_slice = self.x_plot[:min_len]
        y_slice = self.y_plot[:min_len]
        z_slice = self.z_plot[:min_len]
        f_slice = self.f_plot[:min_len]
        
        phases = mmath.calculate_phase(x_slice, y_slice, z_slice, deg_slice, settings.STEPS_PER_REV) #?
        datasets = [x_slice, y_slice, z_slice, f_slice]
        self.gui.update_plots(deg_slice, datasets, self.f_shift, phases)

    def finalize_scan(self):
        """callback func
        """
        self.scan_finished_flag = True

    def start_full_check(self):
        """Повний тест: один прохід на 360° CW, потім CCW, і усереднення.
           sets post_scan_job for cw, calls start_scan.
        """
        if self.is_scanning or self.serial.running:
            self.gui.log("FULL CHECK busy: scan is currently running.")
            return
        
        # annulement
        self.full_check_results = {}
        self.cw_data = {}
        self.ccw_data = {}
        
        start_deg = self.last_target_deg
        # 1-й крок: CW
        target_deg_cw = start_deg + 360
        self.gui.log(f"=== FULL CHECK: CW ({start_deg} -> {target_deg_cw}°) ===")
        self.post_scan_job = lambda: self._full_check_after_cw(start_deg, target_deg_cw)
        self.start_scan(target_deg_cw)

    def _full_check_after_cw(self, start_deg, target_deg_cw):
        """post CCW scan job
           saves CW data, updates target deg ccw as its starting point (as the test returns the motor in its initial pos in the end)
           sets post job for CCW, start CCW scanning with target deg ccw
        Args:
            start_deg (int): start pos 
            target_deg_cw (int): final pos
        """
        try:
            pts = len(self.x_raw)
            self.gui.log(f"CW Scan finished (Points: {pts})")
            if pts < 50:
                self.gui.log("Not enough data for CW scan. Aborting full check.")
                return

            # Зберігаємо CW дані
            self.cw_data = {
                'deg': list(self.deg_data),
                'x': list(self.x_raw),
                'y': list(self.y_raw),
                'z': list(self.z_raw),
            }

            # 2-й крок: CCW
            target_deg_ccw = start_deg
            self.gui.log(f"=== FULL CHECK: CCW ({target_deg_cw} -> {target_deg_ccw}°) ===")
            self.post_scan_job = lambda: self._full_check_after_ccw() #DELETED ARGS!!!
            self.start_scan(target_deg_ccw, skip_health_check=True)
        except Exception as e:
            self.gui.log(f"Full Check CW Error: {e}")

    def _full_check_after_ccw(self):
        """post CCW scan job 
        saves CCW data
        performs averaging, saves them to _raw/_data lists, immitating a singular absolute scan 
        applies HI/SI
        updates full_check_results dictionary 
        Args: TODO
            target_deg_cw (_type_): _description_
            target_deg_ccw (_type_): _description_ 
        """
        try:
            pts = len(self.x_raw)
            self.gui.log(f"CCW Scan finished (Points: {pts})")
            if pts < 50:
                self.gui.log("Not enough data for CCW scan. Aborting full check.")
                return

            self.ccw_data = {
                'deg': list(self.deg_data),
                'x': list(self.x_raw),
                'y': list(self.y_raw),
                'z': list(self.z_raw),
            }

            self.gui.log("=== FULL CHECK: DIRECTIONAL AVERAGING ===")
            
            # Усереднюємо дані
            avg_deg, avg_x, avg_y, avg_z = mmath.average_directional_scans(
                self.cw_data['deg'], self.cw_data['x'], self.cw_data['y'], self.cw_data['z'],
                self.ccw_data['deg'], self.ccw_data['x'], self.ccw_data['y'], self.ccw_data['z']
            )

            # Перезаписуємо всі дані усередненими (імітуючи єдиний ідеальний скан)
            self.deg_data = avg_deg
            self.x_raw = avg_x
            self.y_raw = avg_y
            self.z_raw = avg_z

            avg_pts = len(self.x_raw)
            if avg_pts >= 50:
                self.apply_hi_calibration()
                self.apply_si_calibration()
            else:
                self.gui.log("Averaged data invalid (points < 50).")

            scan_label = "CW+CCW_AVG"
            self.full_check_results = self.manual_export(scan_label)
            
            self.gui.log("=== FULL CHECK COMPLETE ===")
        except Exception as e:
            self.gui.log(f"Full Check CCW Error: {e}")

    def apply_hi_calibration(self):
        """applies offsets (centers the data circle)
        Separated from SI for versatility
        """
        if len(self.x_raw) < 50: return
        self.offsets = mmath.calculate_hi_offsets(self.x_raw, self.y_raw, self.z_raw)
        
        # Щоб F не "стрибало" і мало сенс після HI (до застосування SI),
        # зберігаємо середній рівень "сирого" поля за допомогою f_shift.
        raw_data = np.vstack((self.x_raw, self.y_raw, self.z_raw)).T
        centered_data = raw_data - self.offsets
        self.f_shift = float(np.mean(np.linalg.norm(raw_data, axis=1)) - np.mean(np.linalg.norm(centered_data, axis=1)))
        
        self.gui.log(f"HI Applied: {self.offsets}")
        self.recalculate_and_refresh()

    def apply_si_calibration(self):
        """apllies SI calibration
        calls recalculate_and_refresh()
        """
        if len(self.x_raw) < 50: return
        self.si_matrix, self.f_shift = mmath.calculate_gain_scalars(
            self.x_raw, self.y_raw, self.z_raw, self.offsets
        )
        self.gui.log(f"Gain Scalars Applied: X={self.si_matrix[0][0]:.3f}, Y={self.si_matrix[1][1]:.3f}, Z={self.si_matrix[2][2]:.3f}")
        self.recalculate_and_refresh()

    def recalculate_and_refresh(self):
        """
        refills _plot lists with newly processed data
        updates plots
        """
        self.x_plot, self.y_plot, self.z_plot, self.f_plot = [], [], [], []
        for i in range(len(self.x_raw)):
            v_p, f = mmath.process_data_point([self.x_raw[i], self.y_raw[i], self.z_raw[i]], 
                                             self.offsets, self.si_matrix, self.f_shift)
            self.x_plot.append(v_p[0]); self.y_plot.append(v_p[1]); self.z_plot.append(v_p[2])
            self.f_plot.append(f)
        self.update_ui_charts()

    def _calculate_current_metrics(self):
        """Centralized calculation of all metrics based on _plot/_data lists."""
        if not self.x_plot:
            return None
            
        phases = mmath.calculate_phase(self.x_plot, self.y_plot, self.z_plot, self.deg_data, settings.STEPS_PER_REV)
        snr_info = mmath.calculate_snr_and_phase_uncertainty(
            self.x_plot, self.y_plot, self.z_plot, self.deg_data, settings.STEPS_PER_REV
        )
        health = mmath.calculate_health_index(self.f_plot, self.f_ref, phases, snr_info)
        verdict, reasons = mmath.evaluate_quality(self.f_plot, phases)
        
        f_mean = float(np.mean(self.f_plot)) if self.f_plot else 0.0
        f_var = float(max(self.f_plot) - min(self.f_plot)) if self.f_plot else 0.0
        
        err = self._phase_error_components(phases)
        phase_err_avg = (abs(err["xy"]) + abs(err["yz"]) + abs(err["zx"])) / 3.0

        return {
            "phases": phases,
            "phase_err": err,
            "phase_err_avg": float(phase_err_avg),
            "snr_info": snr_info,
            "health": health,
            "health_score": int(health["score"]),
            "verdict": verdict,
            "reasons": reasons,
            "f_mean": f_mean,
            "f_var": f_var
        }

    def _log_metrics(self, metrics):
        """Handles logging metrics to the UI console and the status bar"""
        verdict = metrics["verdict"]
        color = {"green": "#27ae60", "yellow": "#f39c12", "red": "#c0392b"}[verdict]
        
        self.gui.set_status(verdict.upper(), color)
        if metrics["reasons"]: 
            self.gui.log(f"QC {verdict.upper()}: {metrics['reasons']}")

        snr_db = metrics["snr_info"]["snr_db"]
        pair_sigma = metrics["snr_info"]["pair_phase_sigma_deg"]
        health = metrics["health"]

        self.gui.log(
            "SNR[dB] X/Y/Z="
            f"{snr_db['x']:.1f}/{snr_db['y']:.1f}/{snr_db['z']:.1f}; "
            "Expected dPhase sigma[deg] XY/ZY/ZX="
            f"{pair_sigma['xy']:.2f}/{pair_sigma['zy']:.2f}/{pair_sigma['zx']:.2f}"
        )
        self.gui.log(
            "HEALTH INDEX="
            f"{health['score']}/100 ({health['status'].upper()}); "
            "Comp[phase/ripple/wmm/snr]="
            f"{health['components']['phase']:.0f}/{health['components']['ripple']:.0f}/"
            f"{health['components']['wmm']:.0f}/{health['components']['snr']:.0f}"
        )
        if health["notes"]:
            self.gui.log(f"Health Notes: {health['notes']}")

    def manual_export(self, scan_label=None):
        """Generates plot image, saves it, and returns finalizing metrics dictionary.
           Gets the file saving path, generates a filename for export.
        """
        metrics = self._calculate_current_metrics()
        if not metrics:
            return {}
            
        self._log_metrics(metrics)
        
        p_xy, p_yz, p_zx = metrics["phases"]
        sx, sy, sz = self.si_matrix[0][0], self.si_matrix[1][1], self.si_matrix[2][2]
        snr_db = metrics["snr_info"]["snr_db"]
        pair_sigma = metrics["snr_info"]["pair_phase_sigma_deg"]
        
        info_text = (
            f"STATUS: {metrics['verdict'].upper()}\n"
            f"Phase Err: XY={abs(p_xy-90):.1f} YZ={abs(p_yz-180):.1f} ZX={abs(p_zx-90):.1f}\n"
            f"Gain: Sx={sx:.3f} Sy={sy:.3f} Sz={sz:.3f}\n"
            f"SNR[dB] X/Y/Z={snr_db['x']:.1f}/{snr_db['y']:.1f}/{snr_db['z']:.1f}\n"
            f"Exp dPhase sigma[deg] XY={pair_sigma['xy']:.2f} YZ={pair_sigma['zy']:.2f} ZX={pair_sigma['zx']:.2f}\n"
            f"Field F: {metrics['f_mean']:.2f} uT, Var: {metrics['f_var']:.2f} uT (Ref: {self.f_ref:.2f})"
        )
        
        txt_artist = self.gui.fig.text(0.5, 0.02, info_text, ha='center', fontsize=10, 
                                       bbox=dict(facecolor='white', alpha=0.8, edgecolor='gray'))
        
        root_path = self.gui.get_settings()['path']
        target_dir = os.path.join(root_path, metrics['verdict'] if metrics['verdict'] != "yellow" else "redo")
        os.makedirs(target_dir, exist_ok=True)
        
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        suffix = f"_{scan_label}" if scan_label else ""
        fname = os.path.join(target_dir, f"RM3100{suffix}_{metrics['verdict'].upper()}_{ts}.png")
        self.gui.fig.savefig(fname)
        
        txt_artist.remove()
        self.gui.canvas.draw_idle()
        
        self.gui.log(f"Експортовано: {fname}")
        
        metrics["path"] = fname
        return metrics

    def export_to_excel(self):
        try:
            import openpyxl
            from openpyxl.styles import PatternFill
        except ImportError:
            self.gui.log("openpyxl is not installed. Run: pip install openpyxl")
            return
            
        settings_dict = self.gui.get_settings()
        compass_name = settings_dict.get('compass_name', 'Unknown')
        if not compass_name:
            compass_name = 'Unknown'
            
        if len(self.f_plot) < 50:
            self.gui.log("Not enough data to export to Excel.")
            return

        metrics = self._calculate_current_metrics()
        verdict = metrics['verdict']
        f_mean = metrics['f_mean']
        f_var = metrics['f_var']
        f_ripple = f_var / 2.0
        p_xy, p_yz, p_zx = metrics['phases']
        
        if verdict == "green":
            fill = PatternFill(start_color="FF92D050", end_color="FF92D050", fill_type="solid")
        else:
            fill = PatternFill(start_color="FF996633", end_color="FF996633", fill_type="solid")
            
        excel_path = os.path.join("scripts", "results.xlsx")
        
        try:
            if not os.path.exists(excel_path):
                wb = openpyxl.Workbook()
                ws = wb.active
                ws.append(["Compass Name", "F (µT)", "F ripple (µT)", "ΔXY", "ΔYZ", "ΔZX", "Timestamp", "Init X", "Init Y", "Init Z"])
            else:
                wb = openpyxl.load_workbook(excel_path)
                ws = wb.active
                
            if ws.cell(row=1, column=7).value in [None, "None", ""]:
                ws.cell(row=1, column=7, value="Timestamp")
            if ws.cell(row=1, column=8).value in [None, "None", ""]:
                ws.cell(row=1, column=8, value="Init X")
                ws.cell(row=1, column=9, value="Init Y")
                ws.cell(row=1, column=10, value="Init Z")
                
            ts = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            
            init_x = self.last_poll_data[0] if self.last_poll_data else ""
            init_y = self.last_poll_data[1] if self.last_poll_data else ""
            init_z = self.last_poll_data[2] if self.last_poll_data else ""

            row_data = [
                compass_name,
                round(f_mean, 2),
                round(f_ripple, 2),
                round(p_xy, 1),
                round(p_yz, 1),
                round(p_zx, 1),
                ts,
                init_x,
                init_y,
                init_z
            ]
            
            ws.append(row_data)
            
            new_row_idx = ws.max_row
            for col_idx in range(1, 11):
                ws.cell(row=new_row_idx, column=col_idx).fill = fill
                
            wb.save(excel_path)
            self.gui.log(f"Exported to {excel_path} [{compass_name}, {verdict.upper()}]")
        except Exception as e:
            self.gui.log(f"Failed to save Excel file: {e}")

    def clear_data(self):
        """used in start_scan and reset to clear _raw and _plot lists.
        """
        self.deg_data.clear()
        self.x_raw.clear(); self.y_raw.clear(); self.z_raw.clear()
        self.x_plot.clear(); self.y_plot.clear(); self.z_plot.clear(); self.f_plot.clear()

    def calibrate_reference_f(self):
        """calculates and sets new f_ref based on f_plot
        IF abs(new_f_ref - wwm.ref) > 7 - prints error
        """
        if len(self.f_plot) < 50:
            self.gui.log("INVALID CALIBRATION ERROR: not enough data points for calibration.")
            self.gui.set_status("INVALID CALIBRATION", "#c0392b")
            return

        new_f_ref = float(np.mean(self.f_plot))
        wmm_delta = abs(new_f_ref - self.wmm_ref)
        if wmm_delta > 7.0:
            self.gui.log(
                f"INVALID CALIBRATION ERROR: |F_new - WMM| = {wmm_delta:.2f} uT (> 7.00 uT)."
            )
            self.gui.set_status("INVALID CALIBRATION", "#c0392b")
            return

        self.f_ref = new_f_ref
        self.gui.set_reference_f(self.f_ref)
        self.gui.set_status("CALIBRATED", "#27ae60")
        self.gui.log(
            f"Reference F calibrated: {self.f_ref:.2f} uT (WMM {self.wmm_ref:.2f} uT, delta {wmm_delta:.2f} uT)."
        )

    def reset_to_initial_state(self):
        """resets all flags and clears _plot/_raw lists.
        handles resetting while scanning
        """
        was_scanning = self.is_scanning or self.serial.running

        self.serial.stop_reading()
        self.is_scanning = False
        self.scan_finished_flag = False
        self.last_plot_update_idx = 0
        self.post_scan_job = None
        self.full_check_results = {}

        self.offsets = np.zeros(3)
        self.si_matrix = np.eye(3)
        self.f_shift = 0.0
        self.clear_data()

        if self.serial.ser and self.serial.ser.is_open:
            self.serial.ser.reset_input_buffer()

        self.gui.reset_view()
        if was_scanning:
            self.gui.log("RESET: scan canceled, plots and calibration state cleared. COM connection preserved.")
        else:
            self.gui.log("RESET: plots and calibration state cleared. COM connection preserved.")

    def on_close(self):
        self.serial.disconnect()
        os._exit(0)

if __name__ == "__main__":
    signal.signal(signal.SIGINT, lambda s, f: os._exit(0)) # ctrl+c handling
    app = MultiAxisAnalyzerApp()
    app.root.mainloop()