#include "../Headers/Headers.h"

volatile uint8_t manualState = MANUAL_STATE_IDLE;
volatile uint8_t autoState = AUTO_STATE_IDLE;

volatile uint8_t counterMode = COUNTER_MODE_AUTO;
volatile uint8_t counterManualDirection = COUNTER_DIR_FORWARD;

static volatile int64_t lastInterruptTimeS1 = 0;
static volatile int64_t lastInterruptTimeS2 = 0;
static volatile int64_t stateEnterTimeUs = 0;

const int64_t DEBOUNCE_TIME_US = 15000;   // 15 мс антидребезг (отсекает дребезг входа и выхода)
const int64_t STATE_TIMEOUT_US = 1000000; // 1 секунда: если второй датчик не сработал, сброс в IDLE

void IRAM_ATTR counterSensorHandleForward() {
    totalizerDirectValueAdd();
    totalizerCommonValueAdd();
    autoState = AUTO_STATE_IDLE;
}

void IRAM_ATTR counterSensorHandleBackward() {
    totalizerReverseValueAdd();
    totalizerCommonValueAdd();
    autoState = AUTO_STATE_IDLE;
}

void IRAM_ATTR counterSensorHandleManual() {
    if (counterManualDirection == COUNTER_DIR_FORWARD) {
        totalizerDirectValueAdd();
    } else {
        totalizerReverseValueAdd();
    }
    totalizerCommonValueAdd();
    autoState = AUTO_STATE_IDLE;
}

void IRAM_ATTR counterSensorFirst() {
    int64_t now = esp_timer_get_time();
    if (now - lastInterruptTimeS1 < DEBOUNCE_TIME_US) return;
    lastInterruptTimeS1 = now;

    // Если предыдущее незавершенное состояние зависло дольше 1 секунды — сбрасываем его
    if (autoState != AUTO_STATE_IDLE && (now - stateEnterTimeUs > STATE_TIMEOUT_US)) {
        autoState = AUTO_STATE_IDLE;
    }

    if (autoState == AUTO_STATE_IDLE) {
        if (digitalRead(SENSOR_SECOND_PINOUT) == HIGH) {
            autoState = AUTO_STATE_S1_FIRST;
            stateEnterTimeUs = now;
        }
    }
    else if (autoState == AUTO_STATE_S2_FIRST) {
        if (digitalRead(SENSOR_SECOND_PINOUT) == LOW) {
            autoState = AUTO_STATE_COUNTED;
            counterSensorHandleBackward();
        }
    }
}

void IRAM_ATTR counterSensorSecondary() {
    int64_t now = esp_timer_get_time();
    if (now - lastInterruptTimeS2 < DEBOUNCE_TIME_US) return;
    lastInterruptTimeS2 = now;

    // Если предыдущее незавершенное состояние зависло дольше 1 секунды — сбрасываем его
    if (autoState != AUTO_STATE_IDLE && (now - stateEnterTimeUs > STATE_TIMEOUT_US)) {
        autoState = AUTO_STATE_IDLE;
    }

    if (autoState == AUTO_STATE_IDLE) {
        if (digitalRead(SENSOR_FIRST_PINOUT) == HIGH) {
            autoState = AUTO_STATE_S2_FIRST;
            stateEnterTimeUs = now;
        }
    }
    else if (autoState == AUTO_STATE_S1_FIRST) {
        if (digitalRead(SENSOR_FIRST_PINOUT) == LOW) {
            autoState = AUTO_STATE_COUNTED;
            counterSensorHandleForward();
        }
    }
}

void IRAM_ATTR counterSensorFirstManual() {
    int64_t now = esp_timer_get_time();
    if (now - lastInterruptTimeS1 < DEBOUNCE_TIME_US) return;
    lastInterruptTimeS1 = now;

    if (counterManualDirection == COUNTER_DIR_FORWARD) {
        switch (manualState) {
            case MANUAL_STATE_IDLE:    manualState = MANUAL_STATE_WAIT_S2; break;
            case MANUAL_STATE_WAIT_S1: manualState = MANUAL_STATE_IDLE;    break;
            case MANUAL_STATE_WRONG:   manualState = MANUAL_STATE_IDLE;    break;
        }
    } else {
        switch (manualState) {
            case MANUAL_STATE_IDLE:    manualState = MANUAL_STATE_WRONG; break;
            case MANUAL_STATE_WAIT_S1: counterSensorHandleManual(); manualState = MANUAL_STATE_IDLE; break;
            case MANUAL_STATE_WRONG:   manualState = MANUAL_STATE_IDLE;  break;
        }
    }
}

void IRAM_ATTR counterSensorSecondaryManual() {
    int64_t now = esp_timer_get_time();
    if (now - lastInterruptTimeS2 < DEBOUNCE_TIME_US) return;
    lastInterruptTimeS2 = now;

    if (counterManualDirection == COUNTER_DIR_FORWARD) {
        switch (manualState) {
            case MANUAL_STATE_IDLE:    manualState = MANUAL_STATE_WRONG; break;
            case MANUAL_STATE_WAIT_S2: counterSensorHandleManual(); manualState = MANUAL_STATE_IDLE; break;
            case MANUAL_STATE_WRONG:   manualState = MANUAL_STATE_IDLE;  break;
        }
    } else {
        switch (manualState) {
            case MANUAL_STATE_IDLE:    manualState = MANUAL_STATE_WAIT_S1; break;
            case MANUAL_STATE_WAIT_S2: manualState = MANUAL_STATE_IDLE;    break;
            case MANUAL_STATE_WRONG:   manualState = MANUAL_STATE_IDLE;    break;
        }
    }
}

void sensorsInitialize() {
    pinMode(SENSOR_FIRST_PINOUT,  INPUT_PULLUP);
    pinMode(SENSOR_SECOND_PINOUT, INPUT_PULLUP);
    counterModeApply();
}

void sensorsAttachAuto() {
    attachInterrupt(digitalPinToInterrupt(SENSOR_FIRST_PINOUT), counterSensorFirst, FALLING);
    attachInterrupt(digitalPinToInterrupt(SENSOR_SECOND_PINOUT), counterSensorSecondary, FALLING);
}

void sensorsDetachAll() {
    detachInterrupt(digitalPinToInterrupt(SENSOR_FIRST_PINOUT));
    detachInterrupt(digitalPinToInterrupt(SENSOR_SECOND_PINOUT));
}

void counterModeApply() {
    sensorsDetachAll();
    autoState = AUTO_STATE_IDLE;
    manualState = MANUAL_STATE_IDLE;

    if (counterMode == COUNTER_MODE_AUTO) {
        sensorsAttachAuto();
    } else {
        attachInterrupt(digitalPinToInterrupt(SENSOR_FIRST_PINOUT), counterSensorFirstManual, FALLING);
        attachInterrupt(digitalPinToInterrupt(SENSOR_SECOND_PINOUT), counterSensorSecondaryManual, FALLING);
    }
}
