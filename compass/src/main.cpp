#include <Arduino.h>
#include "compass.h"
#include "accel.h"
#include <Wire.h>

long lastPos = -1; 
bool motion_active = false;
const int SAMPLING_INTERVAL = 16; 

enum SystemState { SEARCHING, HEALTH_CHECK, READY };
SystemState currentState = SEARCHING;
uint32_t lastSearchTime = 0;
uint32_t lastCheckTime = 0;

void setup() {
    Serial.begin(115200); 
    delay(1000);
    Wire.begin();
    accel_init();
    Serial.println("#System started. Waiting for compass...");
}

void loop() {
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        processCommand(input);
        if (input.startsWith("M99")) {
            currentState = HEALTH_CHECK; // if m99 received - perform health check (for health check before FULL TEST)
        } else if (currentState == READY) {
            compass_init();
            delay(5);
        }
    }

    if (currentState == SEARCHING) {
        if (millis() - lastSearchTime > 500) {
            lastSearchTime = millis();
            if (is_compass_connected()) { // 0x20 search
                currentState = HEALTH_CHECK; // automatic health check
            }
        }
    } 
    else if (currentState == HEALTH_CHECK) {
        compass_init();
        perform_initial_health_check(); 
        currentState = READY;
        Serial.println("#System Ready. Send G1 X2000 to start streaming.");
    } 
    else if (currentState == READY) {
        // Periodically check if still connected when not actively moving
        if (stepper.distanceToGo() == 0 && (millis() - lastCheckTime > 1000)) {
            lastCheckTime = millis();
            if (!is_compass_connected()) { 
                Serial.println("[COMPASS] Disconnected. Searching...");
                currentState = SEARCHING;
                return;
            }
        }

        stepper.run(); 

        long currentPos = stepper.currentPosition();
        
        if (stepper.distanceToGo() != 0) {
            if (abs(currentPos - lastPos) >= SAMPLING_INTERVAL) {
                
                // Читаємо компас
                if (readCompass() >= 0) { 
                    Serial.print(currentPos);
                    Serial.print(",");
                    Serial.print(buffer);
                    Serial.println("|");
                } else {
                    if (!is_compass_connected()) {
                        Serial.println("[COMPASS] Disconnected during read. Searching...");
                        currentState = SEARCHING;
                    }
                }
                lastPos = currentPos; 
            }
        }
        
        if (motion_active && stepper.distanceToGo() == 0 && currentPos == stepper.targetPosition()) {
            Serial.println("#G1 Done.");
            motion_active = false;
            lastPos = -1; 
        }
    }
}
