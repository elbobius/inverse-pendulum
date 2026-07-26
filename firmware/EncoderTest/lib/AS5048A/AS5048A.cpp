#include "AS5048A.h"
#include <math.h>

constexpr uint16_t DIAG_REGISTER      = 0x3FFD;
constexpr uint16_t MAGNITUDE_REGISTER = 0x3FFE;



AS5048A::AS5048A(uint8_t chipSelectPin)
    : chipSelectPin_(chipSelectPin)
{
}

void AS5048A::begin()
{
    pinMode(chipSelectPin_, OUTPUT);
    digitalWrite(chipSelectPin_, HIGH);

    SPI.setSCLK(PA5);
    SPI.setMISO(PA6);
    SPI.setMOSI(PA7);

    SPI.begin();
}

uint16_t AS5048A::getMechanicalRawAngle()
{
    SPI.beginTransaction(
        SPISettings(
            1000000,
            MSBFIRST,
            SPI_MODE1));

    lastResponse_ = readRegister(ANGLE_REGISTER);

    SPI.endTransaction();

    return lastResponse_ & 0x3FFF;
}

float AS5048A::getMechanicalAngleDegrees()
{
    const uint16_t rawAngle = getMechanicalRawAngle();

    return rawAngle * 360.0f / 16384.0f;
}

bool AS5048A::hasError() const
{
    return (lastResponse_ & 0x4000) != 0;
}

uint16_t AS5048A::getLastResponse() const
{
    return lastResponse_;
}

uint16_t AS5048A::addEvenParity(uint16_t value) const
{
    uint16_t valueWithoutParity = value & 0x7FFF;
    uint8_t ones = 0;

    for (uint8_t bit = 0; bit < 15; bit++)
    {
        if (valueWithoutParity & (1U << bit))
        {
            ones++;
        }
    }

    // Gerade Parität erzeugen
    if ((ones % 2) != 0)
    {
        valueWithoutParity |= 0x8000;
    }

    return valueWithoutParity;
}

uint16_t AS5048A::transfer16(uint16_t command)
{
    digitalWrite(chipSelectPin_, LOW);
    delayMicroseconds(1);

    uint16_t response = SPI.transfer16(command);

    digitalWrite(chipSelectPin_, HIGH);
    delayMicroseconds(1);

    return response;
}

uint16_t AS5048A::readRegister(uint16_t address)
{
    // Bit 14 = Read
    uint16_t command = 0x4000 | (address & 0x3FFF);

    // Paritätsbit ergänzen
    command = addEvenParity(command);

    // Erster Transfer sendet den Lesebefehl
    transfer16(command);

    // Zweiter Transfer holt die Antwort
    return transfer16(0x0000);
}

float AS5048A::getMechanicalAngle()
{
    return static_cast<float>(getMechanicalRawAngle()) * (TWO_PI / 16384.0f);
}

float AS5048A::getVelocity(){
    
    
    constexpr float alpha = 0.1f;
    float angle = getMechanicalAngle();
    float delta = angle - previousAngle_;   

    //winkelsprung korrektur
    if (delta > PI)
    {
        delta -= TWO_PI;
    }
    else if (delta < -PI)
    {
        delta += TWO_PI;
    }

    uint32_t now = micros();

    float dt = (now - previousTime_) * 1e-6f;   

    float velocity = delta / dt;

    previousAngle_ = angle;
    previousTime_ = now;
    //erster aufruf stimmt delta t noch nicht
    if (previousTime_ == 0)
    {
        previousAngle_ = angle;
        previousTime_ = now;
        return 0.0f;
    }
    
    velocityFiltered_ += alpha * (velocity - velocityFiltered_);

    return velocityFiltered_;
}


void AS5048A::clearError()
{
    readRegister(0x0001);
}

uint16_t AS5048A::getMagnitude()
{
    SPI.beginTransaction(
        SPISettings(
            1000000,
            MSBFIRST,
            SPI_MODE1));

    uint16_t value = readRegister(MAGNITUDE_REGISTER);

    SPI.endTransaction();

    return value & 0x3FFF;
}

AS5048A::Diagnostics AS5048A::getDiagnostics()
{
    SPI.beginTransaction(
        SPISettings(
            1000000,
            MSBFIRST,
            SPI_MODE1));

    uint16_t value = readRegister(DIAG_REGISTER);

    SPI.endTransaction();

    value &= 0x3FFF;

    Diagnostics diagnostics;

    diagnostics.magnetTooStrong =
        (value & (1U << 10)) != 0;

    diagnostics.magnetTooWeak =
        (value & (1U << 11)) != 0;

    diagnostics.cordicOverflow =
        (value & (1U << 9)) != 0;

    diagnostics.offsetCompensationFinished =
        (value & (1U << 8)) != 0;

    diagnostics.automaticGainControl =
        value & 0xFF;

    return diagnostics;
}
