#include "pid.hpp"
#include <algorithm>

float PID::update(float setpoint, float measurement, float dt) {
    // 计算误差
    float error = setpoint - measurement;

    // 首次调用时初始化 prev_error_，避免微分冲击（derivative kick）
    if (first_call_) {
        prev_error_ = error;
        first_call_ = false;
    }

    // 累计积分项
    integral_ += error * dt;

    // 积分抗饱和：限制积分项的最大贡献，防止过度累积导致超调
    // 允许积分项最多贡献 V_limit 伏（电机电压范围为 ±12V）
    constexpr float v_limit = 8.0f;
    float i_max = (config_.Ki > 0.0f) ? v_limit / config_.Ki : 0.0f;
    integral_ = std::clamp(integral_, -i_max, i_max);

    // 计算微分项 (误差变化率)
    float derivative = (error - prev_error_) / dt;

    // 保存当前误差供下次调用使用
    prev_error_ = error;

    // PID 输出 = Kp*error + Ki*∫error dt + Kd*derror/dt
    return config_.Kp * error + config_.Ki * integral_ + config_.Kd * derivative;
}
