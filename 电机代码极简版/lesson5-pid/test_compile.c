// 简单测试编译
#include "application/CAN_receive.h"

// 测试变量声明
storedate_t test_var;
motor_measure_t test_motor;

int main(void) {
    test_var.targetspeed = 100.0f;
    test_motor.ecd = 1000;
    return 0;
}