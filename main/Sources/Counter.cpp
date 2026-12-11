#include "../Headers/Headers.h"

volatile uint8_t manualState = MANUAL_STATE_IDLE;
volatile uint8_t autoState = AUTO_STATE_IDLE;

volatile uint8_t counterMode = COUNTER_MODE_AUTO;
volatile uint8_t counterManualDirection = COUNTER_DIR_FORWARD;

// Аппаратный таймер для опроса датчиков каждые 1 мс (1000 Гц)
static hw_timer_t *sensorPollTimer = NULL;

// Интеграторы программного триггера Шмитта (0..FILTER_MAX)
// 10 мс интеграции полностью подавляют плавное "мигание" оптики на сверхмедленной скорости
#define FILTER_MAX 3
static volatile uint8_t integratorS1 = 0;
static volatile uint8_t integratorS2 = 0;

// Чистые отфильтрованные состояния датчиков (true = перекрыт, false = свободен)
static volatile bool cleanStateS1 = false;
static volatile bool cleanStateS2 = false;

// Флаги фиксации события перекрытия для текущей бутылки/лепестка
static volatile bool seenS1 = false;
static volatile bool seenS2 = false;
static volatile uint8_t firstSeenSensor = 0; // 0 = никто, 1 = первым был S1, 2 = первым был S2

void IRAM_ATTR counterSensorHandleForward() {
    totalizerDirectValueAdd();
    totalizerCommonValueAdd();
}

void IRAM_ATTR counterSensorHandleBackward() {
    totalizerReverseValueAdd();
    totalizerCommonValueAdd();
}

// Обработка логики по чистым (отфильтрованным) состояниям датчиков
static void IRAM_ATTR processCleanSensors(bool s1Triggered, bool s2Triggered) {
    if (counterMode == COUNTER_MODE_AUTO) {
        // Реакция ТОЛЬКО на чистое перекрытие (вход в датчик). Выход (освобождение) не вызывает ложных срабатываний!
        if (s1Triggered) {
            if (firstSeenSensor == 0) {
                firstSeenSensor = 1;
                seenS1 = true;
            } else if (firstSeenSensor == 2 && !seenS1) {
                // Первым был S2, теперь перекрылся S1 -> полный проход НАЗАД
                seenS1 = true;
                counterSensorHandleBackward();
            }
        }

        if (s2Triggered) {
            if (firstSeenSensor == 0) {
                firstSeenSensor = 2;
                seenS2 = true;
            } else if (firstSeenSensor == 1 && !seenS2) {
                // Первым был S1, теперь перекрылся S2 -> полный проход ВПЕРЕД
                seenS2 = true;
                counterSensorHandleForward();
            }
        }

        // Сброс цикла происходит ТОЛЬКО когда ОБА датчика полностью освободились!
        // Пока объект стоит под датчиками или реверсируется на выходе — повторного счета не будет.
        if (!cleanStateS1 && !cleanStateS2) {
            firstSeenSensor = 0;
            seenS1 = false;
            seenS2 = false;
        }
    } 
    else {
        // Ручной режим (однонаправленный с проверкой последовательности)
        if (counterManualDirection == COUNTER_DIR_FORWARD) {
            if (s1Triggered && manualState == MANUAL_STATE_IDLE) {
                manualState = MANUAL_STATE_WAIT_S2;
            } else if (s2Triggered && manualState == MANUAL_STATE_WAIT_S2) {
                totalizerDirectValueAdd();
                totalizerCommonValueAdd();
                manualState = MANUAL_STATE_IDLE;
            }
        } else {
            if (s2Triggered && manualState == MANUAL_STATE_IDLE) {
                manualState = MANUAL_STATE_WAIT_S1;
            } else if (s1Triggered && manualState == MANUAL_STATE_WAIT_S1) {
                totalizerReverseValueAdd();
                totalizerCommonValueAdd();
                manualState = MANUAL_STATE_IDLE;
            }
        }
        if (!cleanStateS1 && !cleanStateS2 && manualState != MANUAL_STATE_WAIT_S1 && manualState != MANUAL_STATE_WAIT_S2) {
            manualState = MANUAL_STATE_IDLE;
        }
    }
}

// Прерывание таймера каждые 1000 мкс (1 мс)
void IRAM_ATTR onSensorTimer() {
    // 1. Читаем физические уровни (LOW = датчик перекрыт)
    bool rawLow1 = (digitalRead(SENSOR_FIRST_PINOUT) == LOW);
    bool rawLow2 = (digitalRead(SENSOR_SECOND_PINOUT) == LOW);

    // 2. Интегратор для S1
    if (rawLow1) {
        if (integratorS1 < FILTER_MAX) integratorS1++;
    } else {
        if (integratorS1 > 0) integratorS1--;
    }

    // 3. Интегратор для S2
    if (rawLow2) {
        if (integratorS2 < FILTER_MAX) integratorS2++;
    } else {
        if (integratorS2 > 0) integratorS2--;
    }

    // 4. Гистерезис (триггер Шмитта): переключение только на крайних точках 0 и FILTER_MAX
    bool s1RisingEdge = false;
    if (!cleanStateS1 && integratorS1 == FILTER_MAX) {
        cleanStateS1 = true;
        s1RisingEdge = true; // Чистое перекрытие S1
    } else if (cleanStateS1 && integratorS1 == 0) {
        cleanStateS1 = false; // Чистое освобождение S1
    }

    bool s2RisingEdge = false;
    if (!cleanStateS2 && integratorS2 == FILTER_MAX) {
        cleanStateS2 = true;
        s2RisingEdge = true; // Чистое перекрытие S2
    } else if (cleanStateS2 && integratorS2 == 0) {
        cleanStateS2 = false; // Чистое освобождение S2
    }

    processCleanSensors(s1RisingEdge, s2RisingEdge);
}

void sensorsInitialize() {
    pinMode(SENSOR_FIRST_PINOUT,  INPUT_PULLUP);
    pinMode(SENSOR_SECOND_PINOUT, INPUT_PULLUP);

    // Инициализируем начальное состояние интеграторов по факту на пинах
    if (digitalRead(SENSOR_FIRST_PINOUT) == LOW) {
        integratorS1 = FILTER_MAX;
        cleanStateS1 = true;
    }
    if (digitalRead(SENSOR_SECOND_PINOUT) == LOW) {
        integratorS2 = FILTER_MAX;
        cleanStateS2 = true;
    }

    counterModeApply();

    // Настройка аппаратного таймера ESP32 (Arduino core 3.x: частота 1 МГц = 1 тик = 1 мкс)
    sensorPollTimer = timerBegin(1000000);
    timerAttachInterrupt(sensorPollTimer, &onSensorTimer);
    timerAlarm(sensorPollTimer, 500, true, 0); // Каждые 1000 мкс (1 мс)
}

void sensorsAttachAuto() {
    // Прерывания по пинам больше не используются — работает таймер 1 кГц
}

void sensorsDetachAll() {
    // Прерывания по пинам больше не используются
}

void counterModeApply() {
    autoState = AUTO_STATE_IDLE;
    manualState = MANUAL_STATE_IDLE;
    firstSeenSensor = 0;
    seenS1 = false;
    seenS2 = false;
}
