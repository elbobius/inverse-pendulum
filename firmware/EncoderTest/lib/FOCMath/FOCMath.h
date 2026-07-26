#pragma once

#include <Arduino.h>

namespace Math
{

struct AlphaBeta
{
    float alpha;
    float beta;
};

struct DQ
{
    float d;
    float q;
};

struct PhaseVoltage
{
    float a;
    float b;
    float c;
};

// Winkel
float normalizeAngle(float angle);

// Transformationen
AlphaBeta inversePark(
    const DQ& dq,
    float electricalAngle);

DQ park(
    const AlphaBeta& alphaBeta,
    float electricalAngle);

PhaseVoltage inverseClarke(
    const AlphaBeta& alphaBeta);

AlphaBeta clarke(
    const PhaseVoltage& phase);

}