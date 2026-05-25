#ifndef UI_H
#define UI_H

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define SCREEN_ADDRESS 0x3C

struct TestResults {
    bool has_fcal_value;
    float fcal_value;
    float wmm_value;
    
    float px, py, pz;
    bool px_ok, py_ok, pz_ok;
    float ph_err;
    
    float f_mean;
    bool f_ok;
    float f_var;
    bool var_ok;
    
    float sx, sy, sz; // gain scalars
    
    const char* status; // "GREEN", "YELLOW", "RED"
    String msg;
};

class UI {
private:
    static Adafruit_SSD1306 display;
    
    // Helper to center text
    static void printCentered(int y, const char* text);

public:
    static bool init();
    
    // Екран завантаження/сканування
    static void showTestingScreen(const char* bottomMsg, int32_t hx = 0, int32_t hy = 0, int32_t hz = 0);
    
    // Головний екран результатів
    static void showResultsScreen(const TestResults& res, int page = 1);
};

#endif
