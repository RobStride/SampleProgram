#include "fixture.h"
int main() {
    static RobStride_Motor motor(0x7F, true);
    uint8_t uid[8] = {1,2,3,4,5,6,7,8};
    uint8_t other[8] = {8,7,6,5,4,3,2,1};
    motor.RobStride_Motor_Analysis(uid, 0x7F);
    assert(motor.RobStride_Motor_MIT_SetMotorId(5));
    assert(sent.back().id == 0x7F && sent.back().data[6] == 5 && sent.back().data[7] == 0xFA);
    motor.RobStride_Motor_Analysis(other, 5);
    motor.RobStride_Motor_Analysis(uid, 4);
    assert(motor.MotorId() == 0x7F);
    motor.RobStride_Motor_Analysis(uid, 5);
    assert(motor.MotorId() == 5);
    motor.RobStride_Motor_MIT_Disable();
    assert(sent.back().id == 5);
    assert(!motor.RobStride_Motor_MIT_SetMotorId(0xFF));
    assert(motor.RobStride_Motor_MIT_SetMotorId(9));
    HAL_Delay(100);
    motor.RobStride_Motor_Analysis(uid, 9);
    assert(motor.MotorId() == 5);
}
