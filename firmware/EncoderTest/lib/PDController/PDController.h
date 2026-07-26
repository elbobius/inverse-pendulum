#pragma once

class PDController
{
public:
    PDController(float kp, float kd);

    float update(float angle, float velocity);

    void setKp(float kp);
    void setKd(float kd);

private:
    float kp_;
    float kd_;
};