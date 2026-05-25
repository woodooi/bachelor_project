#include "accel.h"

// Blackpill wiring
#define STEP_PIN PA8
#define DIR_PIN PA9
#define ENABLE_PIN PA10

AccelStepper stepper(1, STEP_PIN, DIR_PIN);

void accel_init() {
    pinMode(ENABLE_PIN, OUTPUT);
    digitalWrite(ENABLE_PIN, LOW); // Увімкнути драйвери
    //pinMode(X_LIMIT_PIN, INPUT_PULLUP);
    
    stepper.setMaxSpeed(10000);
    stepper.setAcceleration(2000);
}

void processCommand(String cmd) {
    cmd.toUpperCase();
    cmd.trim();

    // ПІДТВЕРДЖЕННЯ: Відправляємо отриману команду назад
    Serial.print("ACK: Received command -> "); 
    Serial.println(cmd);
    // initial position reset to targetPos
    if (cmd.startsWith("G92")) {
        int xIndex = cmd.indexOf('X');
        if (xIndex != -1) {
            float targetPos = cmd.substring(xIndex + 1).toFloat();
            stepper.setCurrentPosition((long)targetPos);
            Serial.print("#G92 Position Reset: "); Serial.println(targetPos);
        }
    } else if (cmd.startsWith("G0") || cmd.startsWith("G1")) { // both g0 & g1 are acceptable
        int xIndex = cmd.indexOf('X');
        int fIndex = cmd.indexOf('F');
        
        if (xIndex != -1) {
            float targetPos = cmd.substring(xIndex + 1, (fIndex != -1 ? fIndex : cmd.length())).toFloat(); //number after X
            
            if (fIndex != -1) {
                float speed = cmd.substring(fIndex + 1).toFloat();//number after Y
                stepper.setMaxSpeed(speed);
            }

            // Просто встановлюємо ціль і виходимо. Рух відбудеться в loop()
            stepper.moveTo((long)targetPos);
            Serial.print("#Scanning to: "); Serial.println(targetPos);
        }
    }
}