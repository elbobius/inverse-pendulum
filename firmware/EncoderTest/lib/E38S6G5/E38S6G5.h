#pragma once

#include <Arduino.h>
#include "stm32u3xx_hal.h"

class E38S6G5
{
public:
   bool begin();

    int32_t getCount() const;

    void reset(int32_t value = 0);

    float getAngle() const;

    void setZero();

    float getPendulumAngle() const;
    float getVelocity();
    

private:
    static constexpr float COUNTS_PER_REVOLUTION = 2400.0f;

    TIM_HandleTypeDef htim2_{};

    int32_t zeroCount_ = 0;
    float previousAngle_ = 0.0f;
    uint32_t previousMicros_ = 0;
    bool firstSample_ = true;
};