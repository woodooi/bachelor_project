# 3. Діаграма послідовності внутрішньої логіки Python (Threads)

Ця діаграма демонструє роботу багатопотоковості в еталонній Python-моделі для запобігання зависанню графічного інтерфейсу (GUI) під час очікування даних.

```mermaid
sequenceDiagram
    participant GUI as AppGUI (Main Thread)
    participant SC as SerialController (Main Thread)
    participant Thread as Reading Daemon (Background)
    participant Math as MagnetometerMath
    
    GUI->>SC: start_scan(400)
    SC->>SC: send_raw_command("SCAN:400")
    SC->>Thread: Запуск _reading_loop(daemon)
    activate Thread
    
    loop Поки йде сканування
        Thread->>Thread: serial.readline()
        Thread-->>GUI: on_data_cb(step, x, y, z)
        GUI->>GUI: Оновлення графіків Matplotlib в реальному часі
    end
    
    Thread-->>GUI: on_finished_cb()
    deactivate Thread
    
    GUI->>Math: average_directional_scans(CW, CCW)
    Math-->>GUI: Згладжені дані масивів (Binning)
    
    GUI->>Math: calculate_gain_scalars(X, Y, Z)
    Math-->>GUI: Матриця трансформації (Soft Iron)
    
    GUI->>Math: evaluate_quality(f_plot, phases)
    Math-->>GUI: Вердикт (PASS / WARNING / FAIL)
    
    GUI->>GUI: Фінальне оновлення інтерфейсу
```
