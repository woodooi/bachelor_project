#ifndef ACCEL_H
#define ACCEL_H

#include <Arduino.h>
#include <AccelStepper.h>

// Експортуємо об'єкт мотора, щоб main міг бачити його стан
extern AccelStepper stepper;

void accel_init();
void processCommand(String cmd);

#endif