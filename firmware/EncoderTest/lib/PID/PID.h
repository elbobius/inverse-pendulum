#pragma once

class PID
{
public:
    PID(float kp, float ki);

    float update(float target, float measurement);

    void reset();

private:
    float kp_;
    float ki_;

    float integral_ = 0.0f;
};