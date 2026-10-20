#include "pid.hpp"
#include "test.hpp"

int main()
{
    pid_config cfg = {2.0f, 0.15f, 0.05f};
    // testPID接收pid_config，直接传入cfg，不用传PID对象
    testPID(cfg);
    return 0;
}
