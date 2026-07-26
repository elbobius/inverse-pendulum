#include "PDController.h"

PDController::PDController(float kp, float kd)
    : kp_(kp),
      kd_(kd)
{
}

float PDController::update(
    float angle,
    float velocity)
{
    return kp_ * angle +
           kd_ * velocity;
}

void PDController::setKp(float kp)
{
    kp_ = kp;
}

void PDController::setKd(float kd)
{
    kd_ = kd;
}