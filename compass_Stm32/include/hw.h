#ifndef HW_H
#define HW_H

#include <Arduino.h>

enum ButtonEvent {
    BTN_NONE = 0,
    BTN_SHORT_PRESS,
    BTN_LONG_PRESS
};

enum LedColor {
    LED_OFF,
    LED_GREEN,
    LED_RED,
    LED_YELLOW
};

class Hardware {
private:
    static const uint8_t PIN_BTN = PB9;
    static const uint8_t PIN_LED_R = PB0;
    static const uint8_t PIN_LED_G = PB1;
    static const unsigned long HOLD_TIME = 2000;

    static unsigned long btn_press_time;
    static bool btn_is_pressed;
    static bool btn_long_triggered;

public:
    static void init();
    static ButtonEvent poll_button();
    static void set_led(LedColor color);
};

#endif
