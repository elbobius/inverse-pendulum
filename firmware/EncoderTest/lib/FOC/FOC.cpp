#include "FOC.h"
#include "FOCMath.h"

FOC::FOC(
    MotorDriver& driver,
    AS5048A& encoder,
    uint8_t polePairs,
    float voltageLimit)
    : driver_(driver),
      encoder_(encoder),
      polePairs_(polePairs),
      electricalOffset_(0.0f),
      voltageLimit_(voltageLimit)
{
}

void FOC::setVoltage(
    float ud,
    float uq,
    float electricalAngle)
{
    ud = limitVoltage(ud);
    uq = limitVoltage(uq);

    Math::DQ dq{ud, uq};

    auto ab = Math::inversePark(dq, electricalAngle);
    auto phase = Math::inverseClarke(ab);

    driver_.setPhaseVoltages(phase.a, phase.b, phase.c);
}

float FOC::getElectricalAngle()
{
    const float mechanicalAngle = encoder_.getMechanicalAngle();

    const float electricalAngle =
        -mechanicalAngle * static_cast<float>(polePairs_)
        - electricalOffset_;

    return Math::normalizeAngle(electricalAngle);
}

void FOC::alignSensor()
{
    constexpr float alignmentVoltage = 5.0f;
    constexpr int steps = 600;
    constexpr float sweepAngle = 2.0f * TWO_PI;

    // Rotor langsam mit dem Feld mitnehmen
    for (int i = 0; i <= steps; i++)
    {
        float angle =
            sweepAngle * static_cast<float>(i) /
            static_cast<float>(steps);

        setVoltage(
            alignmentVoltage,  // ud
            0.0f,              // uq
            -angle);

        delay(3);
    }

    // Langsam wieder auf elektrische 0 fahren
    for (int i = steps; i >= 0; i--)
    {
        float angle =
            sweepAngle * static_cast<float>(i) /
            static_cast<float>(steps);

        setVoltage(
            alignmentVoltage,
            0.0f,
            -angle);

        delay(3);
    }

    // Rotor bei elektrischem Winkel 0 festhalten
    setVoltage(
        alignmentVoltage,
        0.0f,
        0.0f);

    delay(1000);

    // Mehrere Messungen mitteln
    float sinSum = 0.0f;
    float cosSum = 0.0f;

    constexpr int samples = 20;

   for (int i = 0; i < samples; i++)
    {
        const float angle = encoder_.getMechanicalAngle();

        sinSum += sinf(angle);
        cosSum += cosf(angle);

        delay(2);
    }

    float mechanicalAngle = atan2f(sinSum, cosSum);
    mechanicalAngle = Math::normalizeAngle(mechanicalAngle);

    const float rawElectricalAngle =
    -mechanicalAngle * static_cast<float>(polePairs_);

    electricalOffset_ = Math::normalizeAngle(rawElectricalAngle);

    Serial.print("mechanical angle: ");
    Serial.println(mechanicalAngle, 6);

    Serial.print("raw electrical angle: ");
    Serial.println(rawElectricalAngle, 6);

    Serial.print("electrical offset: ");
    Serial.println(electricalOffset_, 6);

    float angle = getElectricalAngle();

    if (angle > PI)
    {
        angle -= TWO_PI;
    }

    Serial.print("electrical angle error: ");
    Serial.println(angle, 6);
    setVoltage(0.0f, 0.0f, 0.0f);
}

float FOC::getElectricalOffset() const
{
    return electricalOffset_;
}

float FOC::limitVoltage(float voltage)
{
    if (voltage > voltageLimit_)
        return voltageLimit_;

    if (voltage < -voltageLimit_)
        return -voltageLimit_;

    return voltage;
}

void FOC::setVoltageLimit(float voltageLimit){
    voltageLimit_ = voltageLimit;
}