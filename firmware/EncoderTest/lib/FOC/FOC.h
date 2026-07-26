#pragma once

#include "MotorDriver.h"
#include "AS5048A.h"

class FOC
{
public:
    FOC(
        MotorDriver& driver,
        AS5048A& encoder,
        uint8_t polePairs,
        float voltageLimit);

    void setVoltage(
        float ud,
        float uq,
        float electricalAngle);
    void alignSensor();
    float getElectricalOffset() const;
    float getElectricalAngle();
    void setVoltageLimit(float voltageLimit);
private:
    MotorDriver& driver_;
    AS5048A& encoder_;
        
    uint8_t polePairs_;
    float electricalOffset_;
    float voltageLimit_;
        
    //float getElectricalAngle();
    float limitVoltage(float voltage);
};

