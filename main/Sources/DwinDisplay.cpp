#include "Headers/DwinDisplay.h"
#include "Headers/IODataSD.h"
#include "Headers/Modbus.h"
#include "Headers/UI.h"

static uint32_t lastSentCommon   = 0xFFFFFFFF;
static uint32_t lastSentDirect   = 0xFFFFFFFF;
static uint32_t lastSentReverse  = 0xFFFFFFFF;
static uint16_t lastSentRtuAddr  = 0xFFFF;
static char     lastSentTcpStr[24] = {0};

static portMUX_TYPE dwinMux = portMUX_INITIALIZER_UNLOCKED;

static void dwinExecuteReset(uint16_t keyCode) {
  portENTER_CRITICAL(&dwinMux);
  if (keyCode == DWIN_KEY_RESET_DIRECT) {
    deviceDataObject.totalizerDirect = 0;
  } else if (keyCode == DWIN_KEY_RESET_REVERSE) {
    deviceDataObject.totalizerReverse = 0;
  }
  portEXIT_CRITICAL(&dwinMux);

  modbusHandlerResponse();
  if (UIDisplaySectionListObject == sectionDefault) {
    UIDisplayNeedClear = true;
  }
}

static void dwinReadIncoming() {
  while (Serial2.available() >= 9) {
    if (Serial2.read() != 0x5A) continue;
    if (Serial2.peek() != 0xA5) continue;
    Serial2.read(); // 0xA5

    uint8_t dataLen = Serial2.read();

    unsigned long startWait = millis();
    while (Serial2.available() < dataLen && (millis() - startWait < 10)) {
      delayMicroseconds(50);
    }
    if (Serial2.available() < dataLen) return;

    uint8_t cmd = Serial2.read();
    if (cmd == 0x83 && dataLen >= 6) {
      uint16_t vpAddr = ((uint16_t)Serial2.read() << 8) | Serial2.read();
      uint8_t wordLen = Serial2.read();
      uint16_t keyVal = ((uint16_t)Serial2.read() << 8) | Serial2.read();

      for (int i = 5; i < dataLen; i++) {
        Serial2.read();
      }

      if (vpAddr == DWIN_VP_RESET_BTN && wordLen >= 1) {
        dwinExecuteReset(keyVal);
      }
    } else {
      for (int i = 1; i < dataLen; i++) {
        Serial2.read();
      }
    }
  }
}

void dwinInitialize() {
  Serial2.begin(DWIN_BAUDRATE, SERIAL_8N1, DWIN_RX_PIN, DWIN_TX_PIN);
}

void dwinSendCounter(uint16_t vpAddress, uint32_t value) {
  uint8_t frame[10];

  frame[0] = 0x5A;
  frame[1] = 0xA5;
  frame[2] = 0x07;
  frame[3] = 0x82;

  frame[4] = (vpAddress >> 8) & 0xFF;
  frame[5] = vpAddress & 0xFF;

  frame[6] = (value >> 24) & 0xFF;
  frame[7] = (value >> 16) & 0xFF;
  frame[8] = (value >> 8) & 0xFF;
  frame[9] = value & 0xFF;

  Serial2.write(frame, 10);
}

void dwinSendUint16(uint16_t vpAddress, uint16_t value) {
  uint8_t frame[8];

  frame[0] = 0x5A;
  frame[1] = 0xA5;
  frame[2] = 0x05;
  frame[3] = 0x82;

  frame[4] = (vpAddress >> 8) & 0xFF;
  frame[5] = vpAddress & 0xFF;

  frame[6] = (value >> 8) & 0xFF;
  frame[7] = value & 0xFF;

  Serial2.write(frame, 8);
}

void dwinSendText(uint16_t vpAddress, const char* text, uint8_t maxLen) {
  if (maxLen > 32) maxLen = 32;

  uint8_t frame[6 + 32];
  frame[0] = 0x5A;
  frame[1] = 0xA5;
  frame[2] = 3 + maxLen;
  frame[3] = 0x82;

  frame[4] = (vpAddress >> 8) & 0xFF;
  frame[5] = vpAddress & 0xFF;

  memset(&frame[6], 0x00, maxLen);
  size_t textLen = strlen(text);
  if (textLen > maxLen) textLen = maxLen;
  memcpy(&frame[6], text, textLen);

  Serial2.write(frame, 6 + maxLen);
}

void dwinHandler() {
  // 1. Проверяем нажатия на экране
  dwinReadIncoming();

  // 2. Читаем текущие значения счетчиков
  uint32_t currentCommon;
  uint32_t currentDirect;
  uint32_t currentReverse;

  portENTER_CRITICAL(&dwinMux);
  currentCommon  = deviceDataObject.totalizerCommon;
  currentDirect  = deviceDataObject.totalizerDirect;
  currentReverse = deviceDataObject.totalizerReverse;
  portEXIT_CRITICAL(&dwinMux);

  // 3. Отправляем изменившиеся значения счетчиков
  if (currentCommon != lastSentCommon) {
    dwinSendCounter(DWIN_VP_COUNTER_COMMON, currentCommon);
    lastSentCommon = currentCommon;
  }

  if (currentDirect != lastSentDirect) {
    dwinSendCounter(DWIN_VP_COUNTER_DIRECT, currentDirect);
    lastSentDirect = currentDirect;
  }

  if (currentReverse != lastSentReverse) {
    dwinSendCounter(DWIN_VP_COUNTER_REVERSE, currentReverse);
    lastSentReverse = currentReverse;
  }

  // 4 и 5. Проверяем изменения настроек сети и RTU раз в 500 мс
  static unsigned long lastNetUpdate = 0;
  if (millis() - lastNetUpdate >= 500) {
    lastNetUpdate = millis();

    uint16_t currentRtuAddr = (uint16_t)deviceDataObject.modbusSlaveAddress;
    if (currentRtuAddr != lastSentRtuAddr) {
      dwinSendUint16(DWIN_VP_MODBUS_RTU_ADDR, currentRtuAddr);
      lastSentRtuAddr = currentRtuAddr;
    }

    char currentTcpStr[24];
    if (ethIsConnected()) {
      IPAddress ip = ethGetCurrentIp();
      snprintf(currentTcpStr, sizeof(currentTcpStr), "%u.%u.%u.%u:502", ip[0], ip[1], ip[2], ip[3]);
    } else {
      snprintf(currentTcpStr, sizeof(currentTcpStr), "No cable");
    }

    if (strcmp(currentTcpStr, lastSentTcpStr) != 0) {
      dwinSendText(DWIN_VP_MODBUS_TCP_STR, currentTcpStr, 24);
      strncpy(lastSentTcpStr, currentTcpStr, sizeof(lastSentTcpStr));
    }
  }
}
