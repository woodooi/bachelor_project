#ifndef COMPASS_H
#define COMPASS_H

#include <Arduino.h>

extern TwoWire WireSensor;
extern char buffer[40]; // Дозволяємо іншим файлам бачити цей масив
void compass_init();
int readCompass();
bool is_compass_connected();
bool take_raw_measurement(int32_t& x, int32_t& y, int32_t& z);
bool perform_initial_health_check(int32_t& out_x, int32_t& out_y, int32_t& out_z, String& errMsg);

#endif