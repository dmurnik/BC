#include <SPI.h>
#include <Ethernet.h>
#include <ModbusEthernet.h>
#ifndef MODBUS_H
#define MODBUS_H

#define length 9
#define modbusPin 18     // Пин управления DE/RE для MAX485
#define MODBUS_RX_PIN 16 // Подключить к RO микросхемы MAX485
#define MODBUS_TX_PIN 17 // Подключить к DI микросхемы MAX485
#define W5500_RST_PIN  38
#define W5500_SCLK_PIN 39
#define W5500_MISO_PIN 40
#define W5500_MOSI_PIN 41
#define W5500_CS_PIN   42

extern volatile bool ethSettingsNeedRestart;

IPAddress ethGetCurrentIp();
bool ethIsConnected();
void ethRestart();
void ethStartTask(); // Запуск сетевой задачи на Core 0

extern uint16_t au16data[length];
extern int modbusBaudrateListIndex;
extern const int modbusBaudrateListIndexLimit;
extern uint32_t modbusBaudrateList[];
extern bool modbusBaudrateValueFound;
extern bool modbusSettingsNeedRestart;

extern byte modbusSlaveAddressValueCurrent;
extern uint32_t modbusBaudrateValueCurrent;

void modbusInitialize();
void modbusHandlerReloader();
void modbusHandlerListener();
void modbusHandlerResponse();
void modbusUpdaterRequest();
void modbusUpdater();

#endif
