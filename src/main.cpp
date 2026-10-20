#include "pid.hpp"
#include "test.hpp"
#include "../pid_testing_and_visualization/pid_test_utils.hpp"

pid_config cfg{
    // PID 参数 — FAULHABER 1516T012SR 位置控制
    2.0f,   // 比例系数 Kp  (50rad误差 → 100V饱和到12V, 满功率启动)
    0.1f,   // 积分系数 Ki  (消除库仑摩擦带来的稳态误差)
    0.03f   // 微分系数 Kd  (抑制超调, 提供阻尼)
};

int main() {
    testPID(cfg);
    return 0;
}
