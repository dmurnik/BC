#ifndef DWINDISPLAY_H
#define DWINDISPLAY_H

#include <Arduino.h>

// Свободные пины на ESP32-S3-N16R8 (проверьте по вашей разводке платы)
#define DWIN_RX_PIN 7   // Подключить к TX2 дисплея DWIN
#define DWIN_TX_PIN 15  // Подключить к RX2 дисплея DWIN
#define DWIN_BAUDRATE 115200

// Адрес VP вашей 4-байтовой переменной в DGUS
#define DWIN_VP_COUNTER 0x1000

void dwinInitialize();
void dwinSendCounter(uint16_t vpAddress, uint32_t value);
void dwinHandler();

#endif
