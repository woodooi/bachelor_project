import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog
import datetime
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np

class CompassGUI:
    def __init__(self, root, callbacks, f_ref_default=43.87):
        self.root = root
        self.callbacks = callbacks
        self.f_ref = f_ref_default
        
        # Налаштування вікна
        self.root.title("RM3100 Multi-Axis Analyzer")
        self.root.geometry("1200x1000")
        
        # Головний контейнер
        self.main_container = ttk.Frame(self.root, padding="10")
        self.main_container.pack(fill="both", expand=True)

        self._setup_ui()

    def _setup_ui(self):
        """Ініціалізація всіх блоків інтерфейсу"""
        self._setup_control_frame()
        self._setup_analysis_frame()
        self._setup_console_frame()
        self._setup_plot_frame()

    def _setup_control_frame(self):
        """Блок налаштувань та кнопок керування"""
        ctrl_frame = ttk.LabelFrame(self.main_container, text="Керування та Експорт", padding="10")
        ctrl_frame.pack(fill="x", side="top", pady=5)

        # Рядок 1: Шлях експорту
        path_frame = ttk.Frame(ctrl_frame)
        path_frame.pack(fill="x", side="top", pady=2)
        ttk.Label(path_frame, text="Шлях:").pack(side="left")
        self.ent_path = ttk.Entry(path_frame) # окреме поле для зберігання значення цього ентрі
        self.ent_path.insert(0, r"C:\Users\admin\Documents\Compass_Tests")
        self.ent_path.pack(side="left", fill="x", expand=True, padx=5)
        ttk.Button(path_frame, text="Огляд", command=self._browse_folder).pack(side="left")

        # Рядок 2: Порт та Параметри
        settings_frame = ttk.Frame(ctrl_frame)
        settings_frame.pack(fill="x", side="top", pady=5)
        
        ttk.Label(settings_frame, text="COM:").pack(side="left")
        self.cb_com = ttk.Combobox(settings_frame, width=15, state="readonly")
        self.cb_com.pack(side="left", padx=5)
        ttk.Button(settings_frame, text="🔄", width=3, command=self.callbacks['on_refresh_ports']).pack(side="left")

        # Кнопки сканування
        ttk.Button(settings_frame, text="ROTATE 360° CW", width=14, command=self.callbacks['on_scan_cw']).pack(side="left", padx=(20, 2))
        ttk.Button(settings_frame, text="ROTATE 360° CCW", width=14, command=self.callbacks['on_scan_ccw']).pack(side="left", padx=2)

        # Рядок 3: Кнопки дій
        btn_frame = ttk.Frame(ctrl_frame)
        btn_frame.pack(fill="x", side="top", pady=5)
        
        ttk.Button(btn_frame, text="HI (OFFSETS)", command=self.callbacks['on_apply_hi']).pack(side="left", padx=2)
        ttk.Button(btn_frame, text="GAIN (DIAGONAL)", command=self.callbacks['on_apply_si']).pack(side="left", padx=2)
        ttk.Button(btn_frame, text="CALIBRATE", command=self.callbacks['on_calibrate']).pack(side="left", padx=2)
        ttk.Button(btn_frame, text="RESET", command=self.callbacks['on_reset']).pack(side="left", padx=10)

        label_style = ttk.Style()
        label_style.configure("My.TButton",          
                    font=('Times new roman', 12),   
                    foreground="#3F0303",     
                    padding=3,              
                    background="#930E0E")   

        ttk.Button(btn_frame, text="FULL CHECK", command=self.callbacks['on_full_check'], style="My.TButton").pack(side="left", padx=20)

        # Рядок 4: Експорт до Excel
        export_frame = ttk.Frame(ctrl_frame)
        export_frame.pack(fill="x", side="top", pady=5)
        
        ttk.Label(export_frame, text="Назва компаса:").pack(side="left")
        self.ent_compass = ttk.Entry(export_frame, width=20)
        self.ent_compass.pack(side="left", padx=5)
        
        export_style = ttk.Style()
        export_style.configure("Export.TButton",          
                    font=('Consolas', 10, 'bold'),   
                    foreground="#004d00",     
                    padding=2)   
                    
        ttk.Button(export_frame, text="ЕКСПОРТ EXCEL", command=self.callbacks.get('on_export_excel', lambda: None), style="Export.TButton").pack(side="left", padx=10)

    def _setup_analysis_frame(self):
        """Блок відображення результатів аналізу"""
        analysis_frame = ttk.LabelFrame(self.main_container, text="Аналіз фаз та поля", padding="10")
        analysis_frame.pack(fill="x", side="top", pady=5)

        self.lbl_status = tk.Label(analysis_frame, text="STATUS: WAITING", font=("Consolas", 12, "bold"), 
                                   bg="gray", fg="white", width=20)
        self.lbl_status.pack(side="left", padx=5)

        self.lbl_health = tk.Label(analysis_frame, text="HEALTH: ---", font=("Consolas", 10, "bold"), fg="#8e44ad")
        self.lbl_health.pack(side="left", padx=10)

        self.lbl_phase = tk.Label(analysis_frame, text="Δφ: ---", font=("Consolas", 10, "bold"), fg="#2980b9")
        self.lbl_phase.pack(side="left", padx=20)

        self.lbl_f_val = tk.Label(analysis_frame, text=f"Real F: --- uT (Ref: {self.f_ref:.2f})", 
                                  font=("Consolas", 11, "bold"), fg="#c0392b")
        self.lbl_f_val.pack(side="right", padx=10)

        self._initial_phase_text = "Δφ: ---"
        self._initial_f_text = f"Real F: --- uT (Ref: {self.f_ref:.2f})"
        self._initial_health_text = "HEALTH: ---"

    def _setup_console_frame(self):
        """Консоль для повідомлень"""
        self.console = scrolledtext.ScrolledText(self.main_container, height=6, font=("Consolas", 9), 
                                                 state='disabled', bg="#f8f9fa")
        self.console.pack(fill="x", pady=5)

    def _setup_plot_frame(self):
        """Графіки Matplotlib"""
        self.fig, self.axs = plt.subplots(2, 2, figsize=(10, 8), dpi=90)
        self.fig.tight_layout(pad=4.0)
        self.axs_flat = self.axs.flatten()
        self.lines = []
        
        titles = ["X Axis (uT)", "Y Axis (uT)", "Z Axis (uT)", "Total Intensity F (uT)"]
        for i, ax in enumerate(self.axs_flat):
            ax.set_title(titles[i], fontsize=9)
            line, = ax.plot([], [], 'b-' if i < 3 else 'r-', linewidth=1)
            self.lines.append(line)
            ax.grid(True, linestyle=':', alpha=0.6)
            if i == 3: 
                self.ref_line = ax.axhline(y=self.f_ref, color='g', linestyle='--')

        self.canvas = FigureCanvasTkAgg(self.fig, master=self.main_container)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    # --- Методи оновлення інтерфейсу (викликаються з main.py) ---

    def update_plots(self, deg_data, datasets, f_shift, phases):
        if not deg_data: return # Якщо градусів немає, нічого не малюємо

        for i, ax in enumerate(self.axs_flat):
            if not datasets[i]: continue # Пропускаємо порожні набори даних
            
            self.lines[i].set_data(deg_data, datasets[i]) # малює по графіку
            
            if i == 3: # Графік F
                if datasets[i]:
                    f_mean = np.mean(datasets[i])
                    ax.set_ylim(f_mean - 5, f_mean + 5)
            
            ax.relim()
            ax.autoscale_view() #рескейлінг графіків
    
        # Оновлення текстових міток
        if phases:
            p_xy, p_yz, p_zx = phases
            self.lbl_phase.config(text=f"Δφ: XY={p_xy:.1f}° YZ={p_yz:.1f}° ZX={p_zx:.1f}°")

        if datasets[3]:
            f_mean = sum(datasets[3]) / len(datasets[3])
            f_var = (max(datasets[3]) - min(datasets[3])) / 2
            self.lbl_f_val.config(text=f"F: {f_mean:.2f} uT, Var: +-{f_var:.2f} uT (Ref: {self.f_ref:.2f})")

        self.canvas.draw_idle()

    def set_status(self, text, color="gray"):
        self.lbl_status.config(text=f"STATUS: {text}", bg=color)

    def update_health_indicator(self, status, poll_data):
        if status:
            self.lbl_health.config(text=f"HEALTH: OK {poll_data}", fg="green")
        else:
            self.lbl_health.config(text=f"HEALTH: FAIL", fg="red")

    def set_reference_f(self, new_f_ref):
        """Оновлює еталон F в GUI та допоміжних елементах графіка."""
        self.f_ref = float(new_f_ref)
        self._initial_f_text = f"Real F: --- uT (Ref: {self.f_ref:.2f})"
        self.lbl_f_val.config(text=f"F: --- uT (Ref: {self.f_ref:.2f})")
        self.ref_line.set_ydata([self.f_ref, self.f_ref])
        self.canvas.draw_idle()

    def reset_view(self):
        """Повертає GUI до початкового стану без зміни COM-підключення."""
        self.set_status("WAITING", "gray")
        self.lbl_health.config(text=self._initial_health_text, fg="#8e44ad")
        self.lbl_phase.config(text=self._initial_phase_text)
        self.lbl_f_val.config(text=self._initial_f_text)

        for line in self.lines:
            line.set_data([], [])

        for i, ax in enumerate(self.axs_flat):
            ax.relim()
            ax.autoscale_view()
            if i == 3:
                ax.set_ylim(self.f_ref - 5, self.f_ref + 5)

        self.canvas.draw_idle()                                                                                                            

    def log(self, text):
        """Вивід повідомлення в консоль GUI"""
        now = datetime.datetime.now().strftime("%H:%M:%S")
        self.console.config(state='normal')
        self.console.insert(tk.END, f"[{now}] {text}\n")
        self.console.see(tk.END)
        self.console.config(state='disabled')

    def get_settings(self):
        """Повертає поточні налаштування з полів вводу"""
        return {
            'port': self.cb_com.get(),
            'path': self.ent_path.get(),
            'compass_name': getattr(self, 'ent_compass', None).get().strip() if getattr(self, 'ent_compass', None) else ""
        }

    def _browse_folder(self):
        folder = filedialog.askdirectory()
        if folder:
            self.ent_path.delete(0, tk.END)
            self.ent_path.insert(0, folder)