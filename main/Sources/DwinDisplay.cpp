#include "Headers/DwinDisplay.h"
#include "Headers/IODataSD.h"

// Храним последнее отправленное значение. 
// Инициализируем максимальным числом, чтобы при старте сразу отправился текущий счет (даже если он 0)
static uint32_t lastSentCounter = 0xFFFFFFFF;

void dwinInitialize() {
  // Используем третий аппаратный UART (Serial2)
  Serial2.begin(DWIN_BAUDRATE, SERIAL_8N1, DWIN_RX_PIN, DWIN_TX_PIN);
}

void dwinSendCounter(uint16_t vpAddress, uint32_t value) {
  uint8_t frame[10];

  frame[0] = 0x5A; // Заголовок
  frame[1] = 0xA5;
  frame[2] = 0x07; // Длина хвоста (1 байт команды + 2 байта адреса + 4 байта числа)
  frame[3] = 0x82; // Команда записи в VP

  // Адрес VP (Big-Endian)
  frame[4] = (vpAddress >> 8) & 0xFF;
  frame[5] = vpAddress & 0xFF;

  // Значение счетчика 4 байта (Big-Endian)
  frame[6] = (value >> 24) & 0xFF;
  frame[7] = (value >> 16) & 0xFF;
  frame[8] = (value >> 8) & 0xFF;
  frame[9] = value & 0xFF;

  Serial2.write(frame, 10);
}

void dwinHandler() {
  // Читаем актуальное значение общего счетчика (или totalizerDirect, если нужен прямой)
  uint32_t currentCounter = deviceDataObject.totalizerCommon;

  // Отправляем пакет ТОЛЬКО если значение изменилось (включая сброс в 0)
  if (currentCounter != lastSentCounter) {
    dwinSendCounter(DWIN_VP_COUNTER, currentCounter);
    lastSentCounter = currentCounter;
  }
}
