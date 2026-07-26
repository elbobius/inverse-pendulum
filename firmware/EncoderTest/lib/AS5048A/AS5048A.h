#pragma once

#include <Arduino.h>
#include <SPI.h>



class AS5048A
{
public:
    struct Diagnostics
    {
        bool magnetTooStrong;
        bool magnetTooWeak;
        bool cordicOverflow;
        bool offsetCompensationFinished;
        uint8_t automaticGainControl;
    };
    explicit AS5048A(uint8_t chipSelectPin);

    void begin();

    uint16_t getMechanicalRawAngle();
    float getMechanicalAngleDegrees();
    float getMechanicalAngle();
    float getVelocity();


    bool hasError() const;
    void clearError();
    uint16_t getLastResponse() const;
    uint16_t getMagnitude();
    Diagnostics getDiagnostics();

private:
    static constexpr uint16_t ANGLE_REGISTER = 0x3FFF;

    uint8_t chipSelectPin_;
    uint16_t lastResponse_ = 0;

    float previousAngle_ = 0.0f;
    uint32_t previousTime_ = 0;
    float velocityFiltered_ = 0;


    uint16_t addEvenParity(uint16_t value) const;
    uint16_t transfer16(uint16_t command);
    uint16_t readRegister(uint16_t address);
};