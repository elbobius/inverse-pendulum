#include "MotorDriver.h"
#include "FOC.h"
#include "AS5048A.h"
#include "E38S6G5.h"
#include "PDController.h"

constexpr uint PolePairs = 7;
constexpr float voltageLimit = 7;

float fixedAngle = 0.0f;
uint32_t lastPrint = 0;

MotorDriver motorDriver;
AS5048A motorEncoder(PC9);
FOC foc(
    motorDriver,
    motorEncoder,
    PolePairs,
    voltageLimit);
E38S6G5 pendulumEncoder;
PDController controller(
    12.0f,   // Kp
    0.35f    // Kd
);

void setup()
{
    Serial.begin(115200);
    delay(100);

    pendulumEncoder.begin();
    pendulumEncoder.setZero();

    bool success = motorDriver.begin(
        12.0f,   // tatsächliche Versorgungsspannung einsetzen
        25000    // 25 kHz
    );

    if (!success)
    {
        Serial.println("init failed");
        while (true)
        {
            
        }
    }
    Serial.println("init successful");
    motorEncoder.begin();
    delay(10);
    motorEncoder.clearError();
    
    motorDriver.enable();
    foc.alignSensor();

    fixedAngle = foc.getElectricalAngle();

}

float uq = 0.0f;

void loop()
{
    const float angle = pendulumEncoder.getPendulumAngle();
    const float velocity = pendulumEncoder.getVelocity();

    const float uq = -controller.update(angle, velocity);

    foc.setVoltage(
        0.0f,
        uq,
        foc.getElectricalAngle()
    );
    Serial.print("Wheel: ");
    Serial.print(motorEncoder.getVelocity());

    Serial.print("  Pendulum: ");
    Serial.println(pendulumEncoder.getPendulumAngle());
}