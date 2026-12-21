#include "../Headers/Headers.h"

deviceData deviceDataObject;
deviceDataChar deviceDataCharObject;
deviceDataShadow deviceDataShadowObject;

volatile bool deviceDataObjectIsBusy = true;
volatile bool watchdogRefreshRequested = false;

volatile uint32_t autSvdTim = 0;  // Таймер проверки изменений для автосохранения
unsigned long intervalSD = 1000;  // Интервал проверки (1 сек)

const unsigned long watchdogTimeout = 5000;
volatile unsigned long watchdogTimeSignalRefresh = 0;

// Мьютекс для безопасного чтения переменных, меняющихся в прерываниях (ESP32-S3)
static portMUX_TYPE counterMux = portMUX_INITIALIZER_UNLOCKED;

// Адреса двух независимых банков в FRAM (0x50)
#define FRAM_I2C_ADDR     0x50
#define FRAM_BANK_A_ADDR  0x0000
#define FRAM_BANK_B_ADDR  0x0100
#define FRAM_MAGIC_WORD   0x4457494E // Сигнатура "DWIN"

// Флаг аппаратной ошибки FRAM (блокирует запись нулей при сбое чтения на старте)
static bool framHardwareError = false;
static uint32_t currentSequenceNumber = 0;

// Упакованная структура для хранения в FRAM с контрольной суммой
struct __attribute__((packed)) FramStoragePacket {
  uint32_t magic;
  uint32_t seqNumber;
  uint32_t totalizerCommon;
  uint32_t totalizerDirect;
  uint32_t totalizerReverse;
  uint32_t modbusBaudrate;
  uint32_t modbusSlaveAddress;
  uint8_t  counterMode;
  uint8_t  counterManualDirection;
  uint8_t  modbusParity;
  uint8_t  ethDhcp;
  uint8_t  ethIp[4];
  uint32_t crc32;
};

static FramStoragePacket lastSavedPacket;
static bool hasLastSavedPacket = false;

// Расчет контрольной суммы CRC32
static uint32_t calculateCRC32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xEDB88320;
      } else {
        crc >>= 1;
      }
    }
  }
  return ~crc;
}

// Надежная запись блока байт в FRAM (для FRAM delay не нужен)
static bool framWriteBlock(uint16_t memAddr, const uint8_t *buffer, size_t len) {
  // На ESP32 буфер Wire по умолчанию 128 байт, наш пакет ~36 байт — влезает за 1 транзакцию
  Wire.beginTransmission(FRAM_I2C_ADDR);
  Wire.write((uint8_t)(memAddr >> 8));
  Wire.write((uint8_t)(memAddr & 0xFF));
  Wire.write(buffer, len);
  return (Wire.endTransmission() == 0);
}

// Надежное чтение блока байт из FRAM с повторными попытками
static bool framReadBlock(uint16_t memAddr, uint8_t *buffer, size_t len) {
  for (int attempt = 0; attempt < 5; attempt++) {
    Wire.beginTransmission(FRAM_I2C_ADDR);
    Wire.write((uint8_t)(memAddr >> 8));
    Wire.write((uint8_t)(memAddr & 0xFF));
    if (Wire.endTransmission(false) == 0) {
      size_t received = Wire.requestFrom((uint8_t)FRAM_I2C_ADDR, (uint8_t)len);
      if (received == len) {
        for (size_t i = 0; i < len; i++) {
          buffer[i] = Wire.read();
        }
        return true;
      }
    }
    delay(2); // Небольшая пауза только при ошибке I2C перед повтором
  }
  return false;
}

// Проверка валидности прочитанного пакета
static bool isPacketValid(const FramStoragePacket &pkt) {
  if (pkt.magic != FRAM_MAGIC_WORD) return false;
  uint32_t calcCrc = calculateCRC32((const uint8_t*)&pkt, sizeof(FramStoragePacket) - sizeof(uint32_t));
  return (calcCrc == pkt.crc32);
}

// Сборка текущего состояния устройства в пакет (атомарно)
static FramStoragePacket buildCurrentPacket() {
  FramStoragePacket pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = FRAM_MAGIC_WORD;
  pkt.seqNumber = currentSequenceNumber;

  // Критическая секция: прерывания датчиков не разорвут 32-битные числа при копировании
  portENTER_CRITICAL(&counterMux);
  pkt.totalizerCommon = deviceDataObject.totalizerCommon;
  pkt.totalizerDirect = deviceDataObject.totalizerDirect;
  pkt.totalizerReverse = deviceDataObject.totalizerReverse;
  portEXIT_CRITICAL(&counterMux);

  pkt.modbusBaudrate = deviceDataObject.modbusBaudrate;
  pkt.modbusSlaveAddress = deviceDataObject.modbusSlaveAddress;
  pkt.counterMode = counterMode;
  pkt.counterManualDirection = counterManualDirection;
  pkt.modbusParity = deviceDataObject.modbusParity;
  pkt.ethDhcp = deviceDataObject.ethDhcp;
  for (int i = 0; i < 4; i++) {
    pkt.ethIp[i] = deviceDataObject.ethIp[i];
  }

  pkt.crc32 = calculateCRC32((const uint8_t*)&pkt, sizeof(FramStoragePacket) - sizeof(uint32_t));
  return pkt;
}

// Применение загруженного пакета к рабочим переменным
static void applyPacketToDevice(const FramStoragePacket &pkt) {
  portENTER_CRITICAL(&counterMux);
  deviceDataObject.totalizerCommon = pkt.totalizerCommon;
  deviceDataObject.totalizerDirect = pkt.totalizerDirect;
  deviceDataObject.totalizerReverse = pkt.totalizerReverse;
  portEXIT_CRITICAL(&counterMux);

  deviceDataObject.modbusBaudrate = pkt.modbusBaudrate;
  deviceDataObject.modbusSlaveAddress = pkt.modbusSlaveAddress;
  counterMode = pkt.counterMode;
  counterManualDirection = pkt.counterManualDirection;
  deviceDataObject.modbusParity = pkt.modbusParity;
  deviceDataObject.ethDhcp = pkt.ethDhcp;
  for (int i = 0; i < 4; i++) {
    deviceDataObject.ethIp[i] = pkt.ethIp[i];
  }
}

// Установка настроек по умолчанию (только при самом первом запуске чистой FRAM)
static void loadDefaultConfiguration() {
  deviceDataObject.totalizerCommon = 0;
  deviceDataObject.totalizerDirect = 0;
  deviceDataObject.totalizerReverse = 0;
  deviceDataObject.modbusBaudrate = 9600;
  deviceDataObject.modbusSlaveAddress = 1;
  counterMode = COUNTER_MODE_AUTO;
  counterManualDirection = COUNTER_DIR_FORWARD;
  deviceDataObject.modbusParity = 1; // Even
  deviceDataObject.ethDhcp = 1;      // DHCP
  deviceDataObject.ethIp[0] = 192;
  deviceDataObject.ethIp[1] = 168;
  deviceDataObject.ethIp[2] = 1;
  deviceDataObject.ethIp[3] = 100;
}

// Сохранение в оба банка с верификацией
static void savePacketToBothBanks(FramStoragePacket &pkt) {
  if (framHardwareError) return; // Защита: не пишем при аппаратном сбое!

  currentSequenceNumber++;
  pkt.seqNumber = currentSequenceNumber;
  pkt.crc32 = calculateCRC32((const uint8_t*)&pkt, sizeof(FramStoragePacket) - sizeof(uint32_t));

  // Пишем сначала в Банк А, затем в Банк Б
  bool okA = framWriteBlock(FRAM_BANK_A_ADDR, (const uint8_t*)&pkt, sizeof(FramStoragePacket));
  bool okB = framWriteBlock(FRAM_BANK_B_ADDR, (const uint8_t*)&pkt, sizeof(FramStoragePacket));

  if (okA || okB) {
    lastSavedPacket = pkt;
    hasLastSavedPacket = true;
  }
}

// Оставляем старые функции для совместимости с IODataSD.h (если где-то вызываются напрямую)
void IODataSDFileWrite(const unsigned long &value, const unsigned int offset) {
  if (framHardwareError) return;
  uint8_t buf[4] = {
    (uint8_t)(value >> 24),
    (uint8_t)(value >> 16),
    (uint8_t)(value >> 8),
    (uint8_t)(value & 0xFF)
  };
  framWriteBlock(offset, buf, 4);
}

void IODataSDFileRead(unsigned long &value, const unsigned int offset) {
  uint8_t buf[4];
  if (framReadBlock(offset, buf, 4)) {
    value = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) | ((uint32_t)buf[2] << 8) | buf[3];
  }
}

void IODataSensorStateWrite(volatile uint8_t &value, const unsigned int offset) {
  if (framHardwareError) return;
  uint8_t val = value;
  framWriteBlock(offset, &val, 1);
}

void IODataSensorStateRead(volatile uint8_t &value, const unsigned int offset) {
  uint8_t val = 0;
  if (framReadBlock(offset, &val, 1)) {
    value = val;
  }
}

char* totalizerCommonReturn() {
  portENTER_CRITICAL(&counterMux);
  unsigned long val = deviceDataObject.totalizerCommon;
  portEXIT_CRITICAL(&counterMux);
  snprintf(deviceDataCharObject.totalizerCommon, sizeof(deviceDataCharObject.totalizerCommon), "%lu", val);
  return deviceDataCharObject.totalizerCommon;
}

char* totalizerDirectReturn() {
  portENTER_CRITICAL(&counterMux);
  unsigned long val = deviceDataObject.totalizerDirect;
  portEXIT_CRITICAL(&counterMux);
  snprintf(deviceDataCharObject.totalizerDirect, sizeof(deviceDataCharObject.totalizerDirect), "%lu", val);
  return deviceDataCharObject.totalizerDirect;
}

char* totalizerReverseReturn() {
  portENTER_CRITICAL(&counterMux);
  unsigned long val = deviceDataObject.totalizerReverse;
  portEXIT_CRITICAL(&counterMux);
  snprintf(deviceDataCharObject.totalizerReverse, sizeof(deviceDataCharObject.totalizerReverse), "%lu", val);
  return deviceDataCharObject.totalizerReverse;
}

void IRAM_ATTR totalizerCommonValueAdd() {
  portENTER_CRITICAL_ISR(&counterMux);
  deviceDataObjectIsBusy = true;
  deviceDataObject.totalizerCommon++;
  watchdogRefreshRequested = true;
  portEXIT_CRITICAL_ISR(&counterMux);
}

void totalizerCommonValueReset() {
  // Сброс общего счетчика (если потребуется)
}

void IRAM_ATTR totalizerDirectValueAdd() {
  portENTER_CRITICAL_ISR(&counterMux);
  deviceDataObjectIsBusy = true;
  deviceDataObject.totalizerDirect++;
  watchdogRefreshRequested = true;
  portEXIT_CRITICAL_ISR(&counterMux);
}

void totalizerDirectValueReset() {
  if (!deviceDataObjectIsBusy) {
    deviceDataShadowObject.resetRequestExternal = false;
    deviceDataShadowObject.totalizerDirect = 0;
  }
}

void IRAM_ATTR totalizerReverseValueAdd() {
  portENTER_CRITICAL_ISR(&counterMux);
  deviceDataObjectIsBusy = true;
  deviceDataObject.totalizerReverse++;
  watchdogRefreshRequested = true;
  portEXIT_CRITICAL_ISR(&counterMux);
}

void totalizerReverseValueReset() {
  if (!deviceDataObjectIsBusy) {
    deviceDataShadowObject.resetRequestExternal = false;
    deviceDataShadowObject.totalizerReverse = 0;
  }
}

void deviceConfigurationModbusBaudrateSet(unsigned long value) {
  deviceDataObject.modbusBaudrate = value;
}

void deviceConfigurationModbusSlaveAddressSet(byte value) {
  deviceDataObject.modbusSlaveAddress = value;
}

void modbusSlaveAddressAdd() {
  deviceDataObject.modbusSlaveAddress = (deviceDataObject.modbusSlaveAddress >= 247) ? 0 : deviceDataObject.modbusSlaveAddress + 1;
}

void modbusSlaveAddressReduce() {
  deviceDataObject.modbusSlaveAddress = (deviceDataObject.modbusSlaveAddress == 0) ? 247 : deviceDataObject.modbusSlaveAddress - 1;
}

char* deviceConfigurationModbusBaudrateGet() {
  snprintf(deviceDataCharObject.modbusBaudrate, sizeof(deviceDataCharObject.modbusBaudrate), "%lu", deviceDataObject.modbusBaudrate);
  return deviceDataCharObject.modbusBaudrate;
}

char* deviceConfigurationModbusSlaveAddressGet() {
  snprintf(deviceDataCharObject.modbusSlaveAddress, sizeof(deviceDataCharObject.modbusSlaveAddress), "%lu", deviceDataObject.modbusSlaveAddress);
  return deviceDataCharObject.modbusSlaveAddress;
}

void IODataSDInitialize() {
  // Даем шине I2C и питанию FRAM стабилизироваться после старта
  delay(20);

  FramStoragePacket pktA, pktB;
  bool readOkA = framReadBlock(FRAM_BANK_A_ADDR, (uint8_t*)&pktA, sizeof(FramStoragePacket));
  bool readOkB = framReadBlock(FRAM_BANK_B_ADDR, (uint8_t*)&pktB, sizeof(FramStoragePacket));

  // Если FRAM вообще не отвечает по I2C — блокируем запись, чтобы не затереть данные!
  if (!readOkA && !readOkB) {
    framHardwareError = true;
    Serial.println("[ERR] FRAM I2C read failed! Write protection enabled.");
    loadDefaultConfiguration();
    deviceDataShadowObject.resetRequestExternal = true;
    return;
  }

  bool validA = readOkA && isPacketValid(pktA);
  bool validB = readOkB && isPacketValid(pktB);

  if (validA && validB) {
    // Оба банка целы — выбираем тот, у которого новее номер версии (seqNumber)
    if (pktA.seqNumber >= pktB.seqNumber) {
      applyPacketToDevice(pktA);
      currentSequenceNumber = pktA.seqNumber;
      lastSavedPacket = pktA;
    } else {
      applyPacketToDevice(pktB);
      currentSequenceNumber = pktB.seqNumber;
      lastSavedPacket = pktB;
    }
    hasLastSavedPacket = true;
  } 
  else if (validA) {
    // Банк Б был поврежден при обрыве питания — восстанавливаемся из Банка А
    applyPacketToDevice(pktA);
    currentSequenceNumber = pktA.seqNumber;
    savePacketToBothBanks(pktA);
  } 
  else if (validB) {
    // Банк А был поврежден при обрыве питания — восстанавливаемся из Банка Б
    applyPacketToDevice(pktB);
    currentSequenceNumber = pktB.seqNumber;
    savePacketToBothBanks(pktB);
  } 
  else {
    // Ни один банк не имеет валидной подписи "DWIN" + CRC32 (первый запуск новой платы/памяти)
    loadDefaultConfiguration();
    FramStoragePacket initPkt = buildCurrentPacket();
    savePacketToBothBanks(initPkt);
  }

  // Проверка границ настроек на всякий случай
  if (deviceDataObject.modbusParity > 2) deviceDataObject.modbusParity = 1;
  if (deviceDataObject.modbusBaudrate == 0 || deviceDataObject.modbusBaudrate > 115200) deviceDataObject.modbusBaudrate = 9600;
  if (deviceDataObject.modbusSlaveAddress == 0 || deviceDataObject.modbusSlaveAddress > 247) deviceDataObject.modbusSlaveAddress = 1;
  if (deviceDataObject.ethDhcp > 1) deviceDataObject.ethDhcp = 1;
  if (deviceDataObject.ethIp[0] == 0 || deviceDataObject.ethIp[0] == 255) {
    deviceDataObject.ethIp[0] = 192;
    deviceDataObject.ethIp[1] = 168;
    deviceDataObject.ethIp[2] = 1;
    deviceDataObject.ethIp[3] = 100;
  }

  deviceDataShadowObject.resetRequestExternal = true;
}

void IODataSDFileWritePeriodically() {
  if (framHardwareError) return;

  unsigned long currentMillisSaved = millis();
  if (currentMillisSaved - autSvdTim >= intervalSD) {
    autSvdTim = currentMillisSaved;

    FramStoragePacket currentPkt = buildCurrentPacket();
    // Приравниваем seqNumber и crc32 для корректного сравнения полезных данных
    currentPkt.seqNumber = lastSavedPacket.seqNumber;
    currentPkt.crc32 = lastSavedPacket.crc32;

    // Пишем в FRAM ТОЛЬКО если изменился хотя бы один счетчик или настройка
    if (!hasLastSavedPacket || memcmp(&currentPkt, &lastSavedPacket, sizeof(FramStoragePacket)) != 0) {
      savePacketToBothBanks(currentPkt);
    }
  }
}

void IODataWatchdogHandler() {
  if (watchdogRefreshRequested) {
    watchdogRefreshRequested = false;
    watchdogTimeSignalRefresh = millis();
  }
  if (millis() - watchdogTimeSignalRefresh >= watchdogTimeout) {
    deviceDataObjectIsBusy = false;
  }
}

const char* deviceConfigurationModbusParityGet() {
  switch (deviceDataObject.modbusParity) {
    case 0: return "None";
    case 1: return "Even";
    case 2: return "Odd";
    default: return "?";
  }
}

static char ethIpBuffer[20];

char* deviceConfigurationEthIpGet() {
  if (!ethIsConnected()) {
    snprintf(ethIpBuffer, sizeof(ethIpBuffer), "No cable");
    return ethIpBuffer;
  }
  IPAddress ip = ethGetCurrentIp();
  snprintf(ethIpBuffer, sizeof(ethIpBuffer), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return ethIpBuffer;
}

const char* deviceConfigurationEthModeGet() {
  return (deviceDataObject.ethDhcp == 1) ? "DHCP" : "Static";
}
