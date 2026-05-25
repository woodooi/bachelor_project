#include "hw.h"

unsigned long Hardware::btn_press_time = 0; //init static vars
bool Hardware::btn_is_pressed = false;
bool Hardware::btn_long_triggered = false;

void Hardware::init() {
    pinMode(PIN_BTN, INPUT_PULLUP);
    
    pinMode(PIN_LED_R, OUTPUT);
    pinMode(PIN_LED_G, OUTPUT);
    
    set_led(LED_OFF);
}

void Hardware::set_led(LedColor color) {
    // RGB LED with Common Anode: LOW means ON, HIGH means OFF
    switch(color) {
        case LED_OFF:
            digitalWrite(PIN_LED_R, HIGH);
            digitalWrite(PIN_LED_G, HIGH);
            break;
        case LED_GREEN:
            digitalWrite(PIN_LED_R, HIGH);
            digitalWrite(PIN_LED_G, LOW);
            break;
        case LED_RED:
            digitalWrite(PIN_LED_R, LOW);
            digitalWrite(PIN_LED_G, HIGH);
            break;
        case LED_YELLOW:
            digitalWrite(PIN_LED_R, LOW);
            digitalWrite(PIN_LED_G, LOW);
            break;
    }
}

ButtonEvent Hardware::poll_button() {
    bool current_state = (digitalRead(PIN_BTN) == LOW); // LOW means pressed due to PULLUP
    unsigned long now = millis();

    if (current_state && !btn_is_pressed) {
        // Just pressed
        btn_is_pressed = true;
        btn_press_time = now;
        btn_long_triggered = false;
    } 
    else if (current_state && btn_is_pressed) {
        // Holding
        if (!btn_long_triggered && (now - btn_press_time > Hardware::HOLD_TIME)) {
            btn_long_triggered = true;
            return BTN_LONG_PRESS;
        }
    } 
    else if (!current_state && btn_is_pressed) {
        // Just released
        btn_is_pressed = false;
        unsigned long duration = now - btn_press_time;
        
        if (!btn_long_triggered && duration > 50) { // 50ms debounce
            return BTN_SHORT_PRESS;
        }
    }

    return BTN_NONE;
}
