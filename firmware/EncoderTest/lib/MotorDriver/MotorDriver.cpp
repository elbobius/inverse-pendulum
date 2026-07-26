#include "MotorDriver.h"

// PWM-Ausgänge:
// PC6 → TIM3_CH1
// PC7 → TIM3_CH2
// PC8 → TIM3_CH3

constexpr uint32_t ENABLE_PIN = PB5;

bool MotorDriver::begin(
    float supplyVoltage,
    uint32_t pwmFrequency
)
{
    if (supplyVoltage <= 0.0f || pwmFrequency == 0)
    {
        return false;
    }

    supplyVoltage_ = supplyVoltage;

    // ------------------------------------------------
    // GPIO-Takte aktivieren
    // ------------------------------------------------

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    // ------------------------------------------------
    // Enable-Pin
    // ------------------------------------------------

    GPIO_InitTypeDef enableConfig{};

    enableConfig.Pin   = GPIO_PIN_5;
    enableConfig.Mode  = GPIO_MODE_OUTPUT_PP;
    enableConfig.Pull  = GPIO_NOPULL;
    enableConfig.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOB, &enableConfig);

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_5,
        GPIO_PIN_RESET
    );

    // ------------------------------------------------
    // PWM-Pins
    // ------------------------------------------------

    GPIO_InitTypeDef pwmConfig{};

    pwmConfig.Pin =
        GPIO_PIN_6 |
        GPIO_PIN_7 |
        GPIO_PIN_8;

    pwmConfig.Mode      = GPIO_MODE_AF_PP;
    pwmConfig.Pull      = GPIO_NOPULL;
    pwmConfig.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    pwmConfig.Alternate = GPIO_AF2_TIM3;

    HAL_GPIO_Init(GPIOC, &pwmConfig);

    // ------------------------------------------------
    // Timerfrequenz bestimmen
    // ------------------------------------------------

   uint32_t timerClock = HAL_RCC_GetPCLK1Freq();

    if ((RCC->CFGR2 & RCC_CFGR2_PPRE1) != 0U)
    {
        timerClock *= 2U;
    }
    /*
     * Center-aligned:
     *
     * PWM-Frequenz =
     * TimerClock / (2 × (ARR + 1))
     */

    timerPeriod_ =
        timerClock / (2UL * pwmFrequency);

    if (timerPeriod_ < 2)
    {
        return false;
    }

    timerPeriod_ -= 1;

    // ------------------------------------------------
    // TIM3 konfigurieren
    // ------------------------------------------------

    timerHandle_.Instance = TIM3;

    timerHandle_.Init.Prescaler         = 0;
    timerHandle_.Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
    timerHandle_.Init.Period            = timerPeriod_;
    timerHandle_.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    timerHandle_.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&timerHandle_) != HAL_OK)
    {
        return false;
    }

    // ------------------------------------------------
    // Drei PWM-Kanäle
    // ------------------------------------------------

    TIM_OC_InitTypeDef channelConfig{};

    channelConfig.OCMode       = TIM_OCMODE_PWM1;
    channelConfig.Pulse        = 0;
    channelConfig.OCPolarity   = TIM_OCPOLARITY_HIGH;
    channelConfig.OCFastMode   = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &timerHandle_,
            &channelConfig,
            TIM_CHANNEL_1
        ) != HAL_OK)
    {
        return false;
    }

    if (HAL_TIM_PWM_ConfigChannel(
            &timerHandle_,
            &channelConfig,
            TIM_CHANNEL_2
        ) != HAL_OK)
    {
        return false;
    }

    if (HAL_TIM_PWM_ConfigChannel(
            &timerHandle_,
            &channelConfig,
            TIM_CHANNEL_3
        ) != HAL_OK)
    {
        return false;
    }

    // ------------------------------------------------
    // PWM starten
    // ------------------------------------------------

    if (HAL_TIM_PWM_Start(
            &timerHandle_,
            TIM_CHANNEL_1
        ) != HAL_OK)
    {
        return false;
    }

    if (HAL_TIM_PWM_Start(
            &timerHandle_,
            TIM_CHANNEL_2
        ) != HAL_OK)
    {
        return false;
    }

    if (HAL_TIM_PWM_Start(
            &timerHandle_,
            TIM_CHANNEL_3
        ) != HAL_OK)
    {
        return false;
    }

    setDutyCycle(0.0f, 0.0f, 0.0f);

    return true;
}

void MotorDriver::enable()
{
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_5,
        GPIO_PIN_SET
    );
}

void MotorDriver::disable()
{
    setDutyCycle(0.0f, 0.0f, 0.0f);

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_5,
        GPIO_PIN_RESET
    );
}

void MotorDriver::setDutyCycle(
    float dutyA,
    float dutyB,
    float dutyC
)
{
    dutyA = constrainValue(dutyA, 0.0f, 1.0f);
    dutyB = constrainValue(dutyB, 0.0f, 1.0f);
    dutyC = constrainValue(dutyC, 0.0f, 1.0f);

    const uint32_t compareA =
        static_cast<uint32_t>(
            dutyA * static_cast<float>(timerPeriod_ + 1)
        );

    const uint32_t compareB =
        static_cast<uint32_t>(
            dutyB * static_cast<float>(timerPeriod_ + 1)
        );

    const uint32_t compareC =
        static_cast<uint32_t>(
            dutyC * static_cast<float>(timerPeriod_ + 1)
        );

    __HAL_TIM_SET_COMPARE(
        &timerHandle_,
        TIM_CHANNEL_1,
        compareA
    );

    __HAL_TIM_SET_COMPARE(
        &timerHandle_,
        TIM_CHANNEL_2,
        compareB
    );

    __HAL_TIM_SET_COMPARE(
        &timerHandle_,
        TIM_CHANNEL_3,
        compareC
    );
}

void MotorDriver::setPhaseVoltages(
    float voltageA,
    float voltageB,
    float voltageC
)
{
    if (supplyVoltage_ <= 0.0f)
    {
        return;
    }

    setDutyCycle(
        voltageA / supplyVoltage_,
        voltageB / supplyVoltage_,
        voltageC / supplyVoltage_
    );
}

float MotorDriver::constrainValue(
    float value,
    float minimum,
    float maximum
)
{
    if (value < minimum)
    {
        return minimum;
    }

    if (value > maximum)
    {
        return maximum;
    }

    return value;
}