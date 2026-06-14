#include "pid.hpp"

float PID::update(float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;
    float proportional = config_.Kp * error;

    integral_ += error * dt;
    float integral_term = config_.Ki * integral_;

    float derivative = (error - prev_error_) / dt;
    float derivative_term = config_.Kd * derivative;

    prev_error_ = error;
    return proportional + integral_term + derivative_term;
}
