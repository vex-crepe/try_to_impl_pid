#include "pid.hpp"

float PID::update(float setpoint, float measurement, float dt) {
    // 计算当前误差
    float error = setpoint - measurement;

    // 1. 比例项 (P)
    float P_out = config_.Kp * error;

    // 2. 积分项 (I) — 梯形积分 + 抗饱和（积分限幅）
    integral_ += error * dt;

    // 简单的积分限幅，防止 windup
    // 限幅范围基于母线电压 12V 和 Kp 的大致关系
    if (config_.Ki > 1e-9f) {
        float i_max = 12.0f / config_.Ki;
        integral_ = std::clamp(integral_, -i_max, i_max);
    }

    float I_out = config_.Ki * integral_;

    // 3. 微分项 (D) — 用误差微分（对目标跳变敏感，适合阶跃响应仿真）
    float derivative = (error - prev_error_) / dt;
    float D_out = config_.Kd * derivative;

    // 保存误差供下一次微分使用
    prev_error_ = error;

    // 4. 合成输出并限幅到电机母线电压范围
    float output = P_out + I_out + D_out;
    output = std::clamp(output, -12.0f, 12.0f);

    return output;
}
