# 1. Діаграма станів мікроконтролера (STM32)

Ця діаграма демонструє, як C++ прошивка перемикається між станами під час роботи, забезпечуючи чітку логіку калібрування компаса.

```mermaid
stateDiagram-v2
    [*] --> STATE_INIT
    
    STATE_INIT --> STATE_IDLE : Ініціалізація успішна (I2C, OLED, Таймери)
    
    STATE_IDLE --> STATE_TESTING_CW : Команда "SCAN" від ПК
    
    STATE_TESTING_CW --> STATE_TESTING_CCW : Двигун зробив 360° (CW Done)
    
    STATE_TESTING_CCW --> STATE_POST_CALC : Двигун повернувся на 0° (CCW Done)
    
    STATE_POST_CALC --> STATE_IDLE : Математичні обчислення завершено
    
    note right of STATE_IDLE : Очікування команд по UART
    note right of STATE_TESTING_CW : Двигун крутиться за годинниковою.<br>Читання даних RM3100 по I2C.
    note left of STATE_TESTING_CCW : Двигун крутиться проти годинникової.<br>Читання даних RM3100 по I2C.
    note left of STATE_POST_CALC : Градієнтний спуск (SI).<br>Квадратурний детектор (Фаза).
```
