#ifndef COMPASS_H
#define COMPASS_H

#include <Arduino.h>

extern char buffer[40]; // Дозволяємо іншим файлам бачити цей масив
void compass_init();
int readCompass();
bool is_compass_connected();
bool perform_initial_health_check();

#endif