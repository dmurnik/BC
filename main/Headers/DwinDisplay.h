#ifndef DWINDISPLAY_H
#define DWINDISPLAY_H

#include <Arduino.h>

#define DWIN_RX_PIN 7   // Подключить к TX2 дисплея DWIN
#define DWIN_TX_PIN 15  // Подключить к RX2 дисплея DWIN
#define DWIN_BAUDRATE 115200

// Адреса VP ваших 4-байтовых переменных в DGUS (HEX)
#define DWIN_VP_COUNTER_COMMON  0x1000
#define DWIN_VP_COUNTER_DIRECT  0x1010
#define DWIN_VP_COUNTER_REVERSE 0x1020

// Новые адреса VP для сетевых настроек
#define DWIN_VP_MODBUS_TCP_STR  0x1030 // Text Display (строка IP:Port)
#define DWIN_VP_MODBUS_RTU_ADDR 0x1040 // Data Variables (2 байта / Int, 1..247)

// Адрес VP и коды кнопок сброса (Return Key Code)
#define DWIN_VP_RESET_BTN       0x1100
#define DWIN_KEY_RESET_DIRECT   0x0001
#define DWIN_KEY_RESET_REVERSE  0x0002

void dwinInitialize();
void dwinSendCounter(uint16_t vpAddress, uint32_t value);
void dwinSendUint16(uint16_t vpAddress, uint16_t value);
void dwinSendText(uint16_t vpAddress, const char* text, uint8_t maxLen);
void dwinHandler();

#endif
