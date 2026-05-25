#include "ui.h"

extern TwoWire WireOLED;
Adafruit_SSD1306 UI::display(SCREEN_WIDTH, SCREEN_HEIGHT, &WireOLED, OLED_RESET);

bool UI::init() {
    if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        return false;
    }
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.display();
    return true;
}

void UI::printCentered(int y, const char* text) {
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(text, 0, y, &x1, &y1, &w, &h);
    display.setCursor((SCREEN_WIDTH - w) / 2, y);
    display.print(text);
}

void UI::showTestingScreen(const char* bottomMsg, int32_t hx, int32_t hy, int32_t hz) {
    display.clearDisplay();
    
    // Top Yellow Zone (0-15 px)
    display.setTextSize(1, 1);
    display.setCursor(0, 0);
    display.print("Init Poll:");
    display.setCursor(0, 8);
    display.print(hx); display.print(","); display.print(hy); display.print(","); display.print(hz);
    
    display.drawLine(0, 15, 128, 15, SSD1306_WHITE); // Separator

    display.setTextSize(2);
    printCentered(25, "Testing...");
    
    display.setTextSize(1, 1);
    printCentered(50, bottomMsg);
    
    display.display();
}

void UI::showResultsScreen(const TestResults& res, int page) {
    display.clearDisplay();
    display.setTextSize(1);
    
    // --- TOP HEADER (Yellow zone: 0-15 px) ---
    display.setCursor(0, 0);
    display.print("RM3100");
    
    display.setCursor(55, 0);
    if (res.has_fcal_value) {
        display.print("F "); display.print(res.fcal_value, 1); display.print("/"); display.print(res.wmm_value, 1);
    } else {
        display.print("F -/"); display.print(res.wmm_value, 1);
    }

    // F and Variance in Yellow Zone
    float ref = res.has_fcal_value ? res.fcal_value : res.wmm_value;
    float f_diff = res.f_mean - ref;
    
    display.setCursor(0, 8);
    display.print("F="); display.print(res.f_mean, 1); display.print("uT(");
    if (f_diff > 0) display.print("+");
    display.print(f_diff, 1); display.print(") "); 
    display.print(res.f_ok ? "OK" : "FAIL");

    // --- BODY (Blue zone: 16-63 px) ---
    if (page == 1) {
        display.setCursor(0, 18);
        display.print("Fvar+-"); display.print(res.f_var, 2); display.print("uT "); display.print(res.var_ok ? "OK" : "FAIL");
        
        // XY, YZ, ZX and phase error
        display.setCursor(0, 28);
        display.print("XY "); display.print(res.px, 1); display.print((char)247); display.print(" "); display.print(res.px_ok ? "OK" : "FAIL");

        display.setCursor(0, 38);
        display.print("YZ "); display.print(res.py, 1); display.print((char)247); display.print(" "); display.print(res.py_ok ? "OK" : "FAIL");

        display.setCursor(0, 48);
        display.print("ZX "); display.print(res.pz, 1); display.print((char)247); display.print(" "); display.print(res.pz_ok ? "OK" : "FAIL");
        
        display.setCursor(104, 56);
        display.print("[P1]");
    } else {
        // Page 2: Error msg
        display.setCursor(0, 20);
        display.setTextSize(1);
        display.print("Message:");
        
        display.setCursor(0, 32);
        display.setTextSize(1);
        display.print(res.msg);
        
        // Scalars under phases on P2
        display.setCursor(0, 48);
        display.print("sc:"); display.print(res.sx, 2); display.print(" "); display.print(res.sy, 2); display.print(" "); display.print(res.sz, 2);

        // Phase error instead of Status on P2
        display.setCursor(0, 56);
        display.print("Ph Err: "); display.print(res.ph_err, 2); display.print((char)247);
        
        display.setCursor(104, 56);
        display.setTextSize(1);
        display.print("[P2]");
    }

    display.display();
}
