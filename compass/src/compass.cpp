#include <Arduino.h>
#include <Wire.h>
#include <math.h>

const uint8_t ADDR = 0x20;
const float GAIN = 75.0; 
const uint32_t DRDY_TIMEOUT_MS = 60;

char buffer[40];

// --- Базові функції I2C з робочого тесту ---
bool take_raw_measurement(int32_t& x, int32_t& y, int32_t& z);
bool is_compass_connected();

bool writeReg8(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool writeReg16(uint8_t regMsb, uint16_t value) {
    Wire.beginTransmission(ADDR);
    Wire.write(regMsb);
    Wire.write((uint8_t)(value >> 8));
    Wire.write((uint8_t)(value & 0xFF));
    return Wire.endTransmission() == 0;
}
// writes to the out buffer
bool readReg(uint8_t reg, uint8_t* out, uint8_t len) {
    Wire.beginTransmission(ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false; // repeated start, send buffer
    
    if (Wire.requestFrom((uint8_t)ADDR, len) != len) return false;
    
    for (uint8_t i = 0; i < len; i++) {
        out[i] = Wire.read();
    }
    return true;
}

int32_t signExtend24(uint8_t msb, uint8_t mid, uint8_t lsb) {
    int32_t v = ((int32_t)msb << 16) | ((int32_t)mid << 8) | lsb;
    if (v & 0x00800000L) v |= 0xFF000000L; // sign extention
    return v;
}

// --- Основна логіка ---

void compass_init() {
    Wire.begin();
    Wire.setClock(100000);

    // 1. Пробуємо достукатись
    Wire.beginTransmission(ADDR);
    if (Wire.endTransmission() != 0) {
        Serial.println("[COMPASS] RM3100 NOT FOUND! Check wiring.");
        return;
    }

    // 2. Ініціалізація 1-в-1 як у compassTest.ino
    bool ok = true;
    ok &= writeReg16(0x04, 200); // CCX cycle count
    ok &= writeReg16(0x06, 200); // CCY
    ok &= writeReg16(0x08, 200); // CCZ
    ok &= writeReg8(0x0B, 0x94); // TMRC (на всяк випадок)
    ok &= writeReg8(0x01, 0x00); // CMM (КРИТИЧНО: вимкнути Continuous Mode) - SMM

    if (ok) {
        Serial.println("[COMPASS] Configured OK (CC=200, CMM=0)");
    } else {
        Serial.println("[COMPASS] Config failed! I2C write error.");
    }
}

int readCompass() { //scales raw measurements from take_raw_measurement() according to GAIN and writes them to buffer
    int32_t x, y, z;

    if (!take_raw_measurement(x, y, z)) {
        return -1;
    }

    double uT_x = (double)x / GAIN;
    double uT_y = (double)y / GAIN;
    double uT_z = (double)z / GAIN;

    char sx[10], sy[10], sz[10];
    dtostrf(uT_x, 6, 2, sx); //double to string
    dtostrf(uT_y, 6, 2, sy);
    dtostrf(uT_z, 6, 2, sz);
    
    return snprintf(buffer, sizeof(buffer), "%s,%s,%s", sx, sy, sz); //write to buffer
}

bool is_compass_connected() { 
    Wire.beginTransmission(ADDR);
    return (Wire.endTransmission() == 0);
}

bool take_raw_measurement(int32_t& x, int32_t& y, int32_t& z) {
    // returns false, if DRDY = 0. returns ture, if DRDY = 1. writes sign extended data to x y z.
    if (!writeReg8(0x00, 0x70)) return false; //SMM
    uint32_t startMs = millis();
    bool ready = false;
    while (millis() - startMs < DRDY_TIMEOUT_MS) {
        uint8_t status = 0;
        if (readReg(0x34, &status, 1)) { // write to status
            if (status & 0x80) { //DRDY true - data ready, polling finished
                ready = true;
                break;
            }
        }
        delay(1);
    }
    if (!ready) return false;
    
    uint8_t raw[9];
    if (!readReg(0x24, raw, 9)) return false;
    
    x = signExtend24(raw[0], raw[1], raw[2]);
    y = signExtend24(raw[3], raw[4], raw[5]);
    z = signExtend24(raw[6], raw[7], raw[8]);
    return true;
}

bool perform_initial_health_check() {
    bool passed = true;
    int32_t x, y, z;
    
    if (take_raw_measurement(x, y, z)) {
        Serial.print("[HEALTH] POLL: X="); Serial.print(x);
        Serial.print(", Y="); Serial.print(y);
        Serial.print(", Z="); Serial.println(z);

        float mag = sqrt((float)x * (float)x + (float)y * (float)y + (float)z * (float)z);

        if (mag < 500) {
            Serial.print("[HEALTH] FAIL: Vector magnitude too low (");
            Serial.print(mag, 0);
            Serial.println(")");
            passed = false;
        } else if (mag > 25000) {
            Serial.print("[HEALTH] FAIL: Vector magnitude abnormally high (");
            Serial.print(mag, 0);
            Serial.println(")");
            passed = false;
        } else if (x == 0 || y == 0 || z == 0) {
            Serial.println("[HEALTH] FAIL: Missing/Dead coil detected (value exactly 0)");
            passed = false;
        }
    } else {
        Serial.println("[HEALTH] FAIL: No DRDY");
        passed = false;
    }

    if (passed) {
        Serial.println("[HEALTH] PASS: Ready");
    }
    return passed;
}
