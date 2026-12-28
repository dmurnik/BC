#include "../Libs/ModbusRtu.h"
#include "../Headers/Headers.h"

byte ethMac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x07 };
ModbusEthernet mbTCP;
volatile bool ethSettingsNeedRestart = false;
static volatile bool ethInitialized = false;
static unsigned long ethLastCheck = 0;
static IPAddress cachedIp(0, 0, 0, 0);
static EthernetLinkStatus lastLinkStatus = Unknown;

// Защита от зависания при недоступном DHCP
static bool dhcpFailed = false;
static unsigned long lastDhcpRetry = 0;

portMUX_TYPE modbusMux = portMUX_INITIALIZER_UNLOCKED;
uint16_t au16data[length] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };

int modbusBaudrateListIndex = 3;
const int modbusBaudrateListIndexLimit = 8;
uint32_t modbusBaudrateList[modbusBaudrateListIndexLimit] = { 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200 };
bool modbusBaudrateValueFound = false;
bool modbusSettingsNeedRestart = true;

byte modbusSlaveAddressValueCurrent = 0;
unsigned long modbusBaudrateValueCurrent = 0;

ModbusRTU slave(modbusSlaveAddressValueCurrent, Serial1, modbusPin);

bool ethIsConnected() {
  if (!ethInitialized) return false;
  return (lastLinkStatus == LinkON);
}

IPAddress ethGetCurrentIp() {
  if (!ethIsConnected() || cachedIp == IPAddress(0, 0, 0, 0)) {
    return IPAddress(0, 0, 0, 0);
  }
  return cachedIp;
}

static void ethConfigureNetwork() {
  if (deviceDataObject.ethDhcp == 1) {
    // Таймаут ожидания DHCP 3000 мс вместо 800 мс
    if (Ethernet.begin(ethMac, 3000, 1000) == 0) {
      dhcpFailed = true;
      lastDhcpRetry = millis();
      IPAddress fallbackIp(deviceDataObject.ethIp[0], deviceDataObject.ethIp[1], deviceDataObject.ethIp[2], deviceDataObject.ethIp[3]);
      Ethernet.begin(ethMac, fallbackIp);
    } else {
      dhcpFailed = false;
    }
  } else {
    dhcpFailed = false;
    IPAddress staticIp(deviceDataObject.ethIp[0], deviceDataObject.ethIp[1], deviceDataObject.ethIp[2], deviceDataObject.ethIp[3]);
    Ethernet.begin(ethMac, staticIp);
  }
  cachedIp = Ethernet.localIP();
}

void ethRestart() {
  if (!ethInitialized) {
    pinMode(W5500_RST_PIN, OUTPUT);
    digitalWrite(W5500_RST_PIN, LOW);
    vTaskDelay(pdMS_TO_TICKS(20));
    digitalWrite(W5500_RST_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(150));

    SPI.begin(W5500_SCLK_PIN, W5500_MISO_PIN, W5500_MOSI_PIN, W5500_CS_PIN);
    Ethernet.init(W5500_CS_PIN);
  }

  if (Ethernet.hardwareStatus() != EthernetNoHardware) {
    if (!ethInitialized) {
      unsigned long linkWait = millis();
      while (Ethernet.linkStatus() == LinkOFF && (millis() - linkWait < 1500)) {
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    }

    if (Ethernet.linkStatus() == LinkON) {
      ethConfigureNetwork();
    } else {
      cachedIp = IPAddress(0, 0, 0, 0);
    }
  } else {
    cachedIp = IPAddress(0, 0, 0, 0);
  }

  lastLinkStatus = Ethernet.linkStatus();

  if (!ethInitialized) {
    mbTCP.server(502);
    portENTER_CRITICAL(&modbusMux);
    for (int i = 0; i < length; i++) {
      mbTCP.addHreg(i, au16data[i]);
    }
    portEXIT_CRITICAL(&modbusMux);
    ethInitialized = true;
  }
  ethSettingsNeedRestart = false;
}

// Задача FreeRTOS для Core 0
static void ethTaskLoop(void *pvParameters) {
  ethRestart(); // Инициализируем W5500 прямо на Core 0

  for (;;) {
    if (ethSettingsNeedRestart) {
      ethRestart();
    }

    if (Ethernet.hardwareStatus() != EthernetNoHardware) {
      EthernetLinkStatus currentLink = Ethernet.linkStatus();

      // Реакция на втыкание и выдергивание кабеля
      if (currentLink != lastLinkStatus) {
        static unsigned long linkChangeTimer = 0;
        if (linkChangeTimer == 0) {
          linkChangeTimer = millis();
        } else if (millis() - linkChangeTimer >= 500) {
          linkChangeTimer = 0;
          lastLinkStatus = currentLink;

          if (currentLink == LinkON) {
            ethConfigureNetwork();
          } else {
            cachedIp = IPAddress(0, 0, 0, 0);
          }
        }
      }

      // Продление аренды DHCP и обновление кэша IP раз в 5 секунд
      if (millis() - ethLastCheck > 5000) {
        ethLastCheck = millis();
        if (deviceDataObject.ethDhcp == 1 && currentLink == LinkON) {
          if (!dhcpFailed) {
            Ethernet.maintain();
          } else if (millis() - lastDhcpRetry > 60000) {
            // Если DHCP лежал, пробуем снова не чаще раза в минуту
            ethConfigureNetwork();
          }
        }
        if (currentLink == LinkON) {
          cachedIp = Ethernet.localIP();
        }
      }

      // Обслуживаем Modbus TCP сокеты
      if (currentLink == LinkON && cachedIp != IPAddress(0, 0, 0, 0)) {
        uint16_t localRegs[length];

        portENTER_CRITICAL(&modbusMux);
        memcpy(localRegs, au16data, sizeof(localRegs));
        portEXIT_CRITICAL(&modbusMux);

        for (int i = 0; i < length; i++) {
          mbTCP.Hreg(i, localRegs[i]);
        }

        mbTCP.task();

        portENTER_CRITICAL(&modbusMux);
        for (int i = 0; i < length; i++) {
          uint16_t tcpVal = mbTCP.Hreg(i);
          if (tcpVal != localRegs[i]) {
            au16data[i] = tcpVal;
          }
        }
        portEXIT_CRITICAL(&modbusMux);
      }
    }

    // Обязательная пауза 2 мс, чтобы не сработал Watchdog ядра Core 0
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void ethStartTask() {
  xTaskCreatePinnedToCore(
    ethTaskLoop,   // Функция задачи
    "EthW5500",    // Имя для отладки
    8192,          // Размер стека (8 КБ с запасом для TCP/IP)
    NULL,          // Параметры
    1,             // Приоритет
    NULL,          // Хэндл задачи
    0              // Ядро Core 0
  );
}

void modbusInitialize() {
  deviceDataObjectIsBusy = false;

  for (int i = 0; i < modbusBaudrateListIndexLimit; i++ ) {
    if (deviceDataObject.modbusBaudrate == modbusBaudrateList[i]) {
      modbusBaudrateListIndex = i;
      modbusBaudrateValueFound = true;
      break;
    }
  }

  modbusHandlerReloader();
  modbusHandlerResponse();
  ethStartTask(); // Запускаем W5500 на втором ядре
}

void modbusHandlerReloader() {
  static unsigned long lastSettingsChangeTime = 0;
  static bool waitingToApply = false;

  if (modbusSettingsNeedRestart) {
    modbusSettingsNeedRestart = false;
    lastSettingsChangeTime = millis();
    waitingToApply = true;
    
    // Сразу обновляем регистры, чтобы на экране и в Modbus отображались актуальные цифры
    portENTER_CRITICAL(&modbusMux);
    au16data[0] = deviceDataObject.modbusSlaveAddress;
    au16data[1] = (deviceDataObject.modbusBaudrate >> 16) & 0xFFFF;
    au16data[2] = deviceDataObject.modbusBaudrate & 0xFFFF;
    portEXIT_CRITICAL(&modbusMux);
  }

  // Применяем настройки UART только через 400 мс после последнего нажатия кнопки (без delay!)
  if (waitingToApply && (millis() - lastSettingsChangeTime >= 400)) {
    waitingToApply = false;

    modbusSlaveAddressValueCurrent = deviceDataObject.modbusSlaveAddress;
    modbusBaudrateValueCurrent = deviceDataObject.modbusBaudrate;

    Serial1.end();
    uint32_t parityConfig;
    switch (deviceDataObject.modbusParity) {
      case 0: parityConfig = SERIAL_8N1; break;
      case 1: parityConfig = SERIAL_8E1; break;
      case 2: parityConfig = SERIAL_8O1; break;
      default: parityConfig = SERIAL_8E1; break;
    }
    Serial1.begin(modbusBaudrateValueCurrent, parityConfig, MODBUS_RX_PIN, MODBUS_TX_PIN);

    uint16_t t35;
    if      (modbusBaudrateValueCurrent <= 1200) t35 = 40;
    else if (modbusBaudrateValueCurrent <= 2400) t35 = 20;
    else if (modbusBaudrateValueCurrent <= 4800) t35 = 10;
    else                                          t35 = 5;

    slave = ModbusRTU(modbusSlaveAddressValueCurrent, Serial1, modbusPin);
    slave.setT35(t35);
    slave.start();

    if (UIDisplaySectionListObject == sectionDefault) UIDisplayNeedClear = true;
  }
}



void modbusHandlerListener() {
  uint16_t localRegs[length];
  uint16_t beforePoll[length];

  // Копируем регистры за ~1 микросекунду
  portENTER_CRITICAL(&modbusMux);
  memcpy(localRegs, au16data, sizeof(localRegs));
  portEXIT_CRITICAL(&modbusMux);

  memcpy(beforePoll, localRegs, sizeof(localRegs));

  // Опрос RS-485 идет БЕЗ блокировки прерываний!
  slave.poll(localRegs, length);

  // Записываем обратно ТОЛЬКО те регистры, которые изменил мастер по RS-485
  portENTER_CRITICAL(&modbusMux);
  for (int i = 0; i < length; i++) {
    if (localRegs[i] != beforePoll[i]) {
      au16data[i] = localRegs[i];
    }
  }
  portEXIT_CRITICAL(&modbusMux);
}



void modbusHandlerResponse() {
  portENTER_CRITICAL(&modbusMux);
  au16data[3] = (deviceDataObject.totalizerCommon >> 16) & 0xFFFF;
  au16data[4] = deviceDataObject.totalizerCommon & 0xFFFF;
  au16data[5] = (deviceDataObject.totalizerDirect >> 16) & 0xFFFF;
  au16data[6] = deviceDataObject.totalizerDirect & 0xFFFF;
  au16data[7] = (deviceDataObject.totalizerReverse >> 16) & 0xFFFF;
  au16data[8] = deviceDataObject.totalizerReverse & 0xFFFF;
  portEXIT_CRITICAL(&modbusMux);
}

void modbusUpdater() {
  uint16_t reg0, reg1, reg2, reg5, reg6, reg7, reg8;

  portENTER_CRITICAL(&modbusMux);
  reg0 = au16data[0];
  reg1 = au16data[1];
  reg2 = au16data[2];
  reg5 = au16data[5];
  reg6 = au16data[6];
  reg7 = au16data[7];
  reg8 = au16data[8];
  portEXIT_CRITICAL(&modbusMux);

  if (reg0 != deviceDataObject.modbusSlaveAddress || (((uint32_t)reg1 << 16) | reg2) != deviceDataObject.modbusBaudrate) {
    if (reg0 >= 1 && reg0 <= 247) {
      deviceDataObject.modbusSlaveAddress = reg0;
    }

    unsigned long modbusBaudrateNewBuffer = ((uint32_t)reg1 << 16) | reg2;
    if (modbusBaudrateNewBuffer != deviceDataObject.modbusBaudrate) {
      deviceDataObject.modbusBaudrate = modbusBaudrateNewBuffer;
    }

    modbusSettingsNeedRestart = true;
  }

  modbusHandlerReloader();

  if (deviceDataShadowObject.resetRequestExternal) {
    deviceDataShadowObject.totalizerDirect = ((uint32_t)reg5 << 16) | reg6;
    deviceDataShadowObject.totalizerReverse = ((uint32_t)reg7 << 16) | reg8;
  }

  unsigned long totalizerDirectCurrentBuffer = deviceDataObject.totalizerDirect;
  unsigned long totalizerReverseCurrentBuffer = deviceDataObject.totalizerReverse;

  if (deviceDataShadowObject.totalizerDirect != totalizerDirectCurrentBuffer ||
      deviceDataShadowObject.totalizerReverse != totalizerReverseCurrentBuffer) {

    if (!deviceDataObjectIsBusy) {
      deviceDataObjectIsBusy = true;

      portENTER_CRITICAL(&modbusMux);
      if (deviceDataShadowObject.totalizerDirect == 0) deviceDataObject.totalizerDirect = deviceDataShadowObject.totalizerDirect;
      if (deviceDataShadowObject.totalizerReverse == 0) deviceDataObject.totalizerReverse = deviceDataShadowObject.totalizerReverse;
      portEXIT_CRITICAL(&modbusMux);
      if (UIDisplaySectionListObject == sectionDefault) UIDisplayNeedClear = true;
      deviceDataShadowObject.resetRequestExternal = true;
      }
    }
modbusHandlerResponse();
}