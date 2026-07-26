#include "E38S6G5.h"

bool E38S6G5::begin()
{
    // Takt für GPIOA und TIM2 einschalten
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    // PA0 = TIM2_CH1
    // PA1 = TIM2_CH2
    GPIO_InitTypeDef gpioInit = {};

    gpioInit.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpioInit.Mode = GPIO_MODE_AF_PP;
    gpioInit.Pull = GPIO_PULLUP;
    gpioInit.Speed = GPIO_SPEED_FREQ_LOW;
    gpioInit.Alternate = GPIO_AF1_TIM2;

    HAL_GPIO_Init(GPIOA, &gpioInit);

    // TIM2 konfigurieren
    htim2_.Instance = TIM2;
    htim2_.Init.Prescaler = 0;
    htim2_.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2_.Init.Period = 0xFFFFFFFF;
    htim2_.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2_.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    // Encoder-Modus konfigurieren
    TIM_Encoder_InitTypeDef encoderConfig = {};

    encoderConfig.EncoderMode = TIM_ENCODERMODE_TI12;

    encoderConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
    encoderConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    encoderConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    encoderConfig.IC1Filter = 4;

    encoderConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
    encoderConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    encoderConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    encoderConfig.IC2Filter = 4;

    if (HAL_TIM_Encoder_Init(
            &htim2_,
            &encoderConfig) != HAL_OK)
    {
        return false;
    }

    // Zähler auf null setzen
    reset();

    // Beide Encoderkanäle starten
    return HAL_TIM_Encoder_Start(
               &htim2_,
               TIM_CHANNEL_ALL) == HAL_OK;
}

int32_t E38S6G5::getCount() const
{
    return static_cast<int32_t>(
        __HAL_TIM_GET_COUNTER(&htim2_));
}

void E38S6G5::reset(int32_t value)
{
    __HAL_TIM_SET_COUNTER(
        &htim2_,
        static_cast<uint32_t>(value));
}

float E38S6G5::getAngle() const
{
    const int32_t count = getCount();

    return static_cast<float>(count) * TWO_PI / COUNTS_PER_REVOLUTION;
}

void E38S6G5::setZero()
{
    zeroCount_ = getCount();
}

float E38S6G5::getPendulumAngle() const
{
    const int32_t deltaCount =
        getCount() - zeroCount_;

    float angle = static_cast<float>(deltaCount) * TWO_PI / COUNTS_PER_REVOLUTION;

    while (angle > PI)
        angle -= TWO_PI;

    while (angle < -PI)
        angle += TWO_PI;

    return angle;
}

float E38S6G5::getVelocity()
{
    const float angle = getPendulumAngle();
    const uint32_t now = micros();

    if (firstSample_)
    {
        firstSample_ = false;
        previousAngle_ = angle;
        previousMicros_ = now;
        return 0.0f;
    }

    float delta = angle - previousAngle_;

    if (delta > PI)
        delta -= TWO_PI;
    else if (delta < -PI)
        delta += TWO_PI;

    const float dt =
        (now - previousMicros_) * 1e-6f;

    previousAngle_ = angle;
    previousMicros_ = now;

    if (dt <= 0.0f)
        return 0.0f;

    return delta / dt;
}