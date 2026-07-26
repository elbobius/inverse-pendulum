#pragma once

#include <Arduino.h>
#include "stm32u3xx_hal.h"

class MotorDriver
{
public:
    bool begin(
        float supplyVoltage,
        uint32_t pwmFrequency = 25000
    );

    void enable();
    void disable();

    void setDutyCycle(
        float dutyA,
        float dutyB,
        float dutyC
    );

    void setPhaseVoltages(
        float voltageA,
        float voltageB,
        float voltageC
    );

private:
    static float constrainValue(
        float value,
        float minimum,
        float maximum
    );

    TIM_HandleTypeDef timerHandle_{};

    float supplyVoltage_ = 0.0f;
    uint32_t timerPeriod_ = 0;
};