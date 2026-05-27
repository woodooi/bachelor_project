# 5. Діаграма класів еталонної моделі Python

Діаграма відображає ООП-архітектуру програми збору даних та аналітики на комп'ютері.

```mermaid
classDiagram
    class AppGUI {
        -root: tk.Tk
        -serial_controller: SerialController
        -f_plot: list
        -phases: tuple
        +start_scan(target_deg)
        +update_plots(deg, datasets, f_shift, phases)
        +apply_hi_calibration()
        +apply_si_calibration()
        +export_to_excel()
        +update_health_indicator()
    }
    
    class SerialController {
        -ser: serial.Serial
        -thread: threading.Thread
        -running: bool
        +connect(port)
        +send_scan_command(steps)
        +start_reading(on_data_cb, on_finished_cb)
        -_reading_loop()
    }
    
    class MagnetometerMath {
        <<static>>
        +average_directional_scans()
        +calculate_gain_scalars()
        +calculate_snr_and_phase_uncertainty()
        +evaluate_quality()
        +calculate_health_index()
    }
    
    AppGUI "1" --> "1" SerialController : Управління портом
    AppGUI ..> MagnetometerMath : Викликає математичні методи
```
