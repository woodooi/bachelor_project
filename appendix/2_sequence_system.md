# 2. Діаграма послідовності взаємодії системи (Sequence Diagram)

Ця діаграма демонструє неблокуючу архітектуру комунікації між комп'ютером (Python) та мікроконтролером (STM32) з апаратурою.

```mermaid
sequenceDiagram
    participant PC as Python App (PC)
    participant STM32 as STM32 Firmware
    participant Motor as Stepper Motor
    participant RM3100 as RM3100 Sensor
    
    PC->>STM32: Команда "SCAN:400" (через UART)
    activate STM32
    STM32->>PC: "ACK" (Підтвердження)
    STM32->>STM32: Перехід у STATE_TESTING_CW
    
    loop Кожен тік Апаратного Таймера (20 кГц)
        STM32->>Motor: Генерація кроку (STEP/DIR)
        STM32->>RM3100: Запит I2C даних
        RM3100-->>STM32: Значення X, Y, Z
        STM32->>PC: Відправка "DATA,step,X,Y,Z"
    end
    
    STM32->>PC: "[CW] Done"
    STM32->>STM32: Перехід у STATE_TESTING_CCW
    
    loop Кожен тік Апаратного Таймера
        STM32->>Motor: Генерація реверсного кроку
        STM32->>RM3100: Запит I2C даних
        RM3100-->>STM32: Значення X, Y, Z
        STM32->>PC: Відправка "DATA,step,X,Y,Z"
    end
    
    STM32->>PC: "[CCW] Done"
    STM32->>STM32: Перехід у STATE_POST_CALC
    STM32->>STM32: Алгоритм Binning та Градієнтний Спуск
    STM32->>PC: "DONE"
    deactivate STM32
```
