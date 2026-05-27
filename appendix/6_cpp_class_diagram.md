# 6. Діаграма архітектурних модулів STM32 (C++)

Оскільки код на STM32 процедурний, ця діаграма відображає логічний поділ коду на функціональні простори імен (namespaces) та модулі, виконуючи роль діаграми класів для Firmware.

```mermaid
classDiagram
    class MainApp {
        <<module>>
        +state: AppState
        +raw_x, raw_y, raw_z: float[]
        +setup()
        +loop()
        +fill_gaps()
    }
    
    class CompassHW {
        <<namespace>>
        +init_compass()
        +read_compass_blocking()
        +read_compass_continuous()
    }
    
    class MathEngine {
        <<namespace>>
        +calibrate_gain_scalars()
        +calculate_snr()
        +math_mean()
    }
    
    class AccelControl {
        <<namespace>>
        -MyTim: HardwareTimer
        +accel_init()
        +accel_set_target()
        +TimerHandler()
    }
    
    class UI {
        <<namespace>>
        -display: Adafruit_SSD1306
        +init()
        +showTestingScreen()
        +showResultsScreen()
    }
    
    MainApp ..> CompassHW : Отримує I2C дані
    MainApp ..> MathEngine : Передає масиви на обчислення
    MainApp ..> AccelControl : Керує перериваннями таймера
    MainApp ..> UI : Оновлює екран
```
