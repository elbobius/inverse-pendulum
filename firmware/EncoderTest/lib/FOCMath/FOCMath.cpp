#include "FOCMath.h"
#include "math.h"

namespace Math
{
float normalizeAngle(float angle)
{
    while(angle >= 2* PI)
        angle = angle - 2*PI;  
    while(angle < 0 )
        angle = angle + 2*PI; 

    return angle;
}


AlphaBeta inversePark(
    const DQ& dq,
    float electricalAngle)
{
    AlphaBeta result;
    electricalAngle = normalizeAngle(electricalAngle);
    float c = cosf(electricalAngle);
    float s = sinf(electricalAngle);

    result.alpha = dq.d * c - dq.q * s;
    result.beta = dq.d * s + dq.q * c;
    return result;
}

DQ park(
    const AlphaBeta& alphaBeta,
    float electricalAngle)
{
    DQ result;
    electricalAngle = normalizeAngle(electricalAngle);
    float c = cosf(electricalAngle);
    float s = sinf(electricalAngle);
    result.d = alphaBeta.alpha * c + alphaBeta.beta * s;
    result.q = -alphaBeta.alpha * s + alphaBeta.beta * c;
    

    return result;
}

PhaseVoltage inverseClarke(const AlphaBeta& alphaBeta)
{
    PhaseVoltage result;
    constexpr float SQRT3_OVER_2 = 0.86602540378f;
    result.a = alphaBeta.alpha;
    result.b = -0.5f * alphaBeta.alpha + SQRT3_OVER_2 * alphaBeta.beta;
    result.c = -0.5f * alphaBeta.alpha - SQRT3_OVER_2 * alphaBeta.beta;

    return result;
}

AlphaBeta clarke(
    const PhaseVoltage& phase)
{
    AlphaBeta result;
    constexpr float INV_SQRT3 = 0.57735026919f; // 1 / sqrt(3)

    result.alpha = phase.a;
    result.beta = (phase.b - phase.c) * INV_SQRT3;
    return result;
}
}