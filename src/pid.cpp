#include "pid.hpp"
#include <cmath>

float PID::update(float setpoint, float measurement, float dt) {
    // dt 保护
    if (dt <= 0.0001f) {
        dt = 0.01f;
    }
    
    // 计算误差
    float error = setpoint - measurement;
    
    // 积分分离：误差大时不积分，防止饱和
    if (std::fabs(error) < 10.0f) {
        integral_ += error * dt;
        // 积分限幅
        const float integral_limit = 100.0f;
        if (integral_ > integral_limit) integral_ = integral_limit;
        if (integral_ < -integral_limit) integral_ = -integral_limit;
    }
    
    // 微分项
    float derivative = (error - prev_error_) / dt;
    
    // PID 输出
    float output = config_.Kp * error + config_.Ki * integral_ + config_.Kd * derivative;
    
    // 静摩擦补偿
    if (std::fabs(error) > 0.01f) {
        output += (error > 0 ? 0.4f : -0.4f);
    }
    
    // 输出限幅
    const float output_limit = 12.0f;
    if (output > output_limit) output = output_limit;
    if (output < -output_limit) output = -output_limit;
    
    // 保存当前误差
    prev_error_ = error;
    
    return output;
}