#include "fixture.h"
int main() {
    static RobStride_Motor motor(0x7F, true);
    uint8_t status[8] = {0x7F, 0x80, 0, 0x80, 8, 0, 1, 4};
    motor.RobStride_Motor_Analysis(status, 0xFD);
    uint8_t fault[8] = {0x7F, 0, 0, 1, 0, 0, 0, 0};
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    motor.RobStride_Motor_Analysis(fault, 0xFD);
    assert(motor.MITFaultWord() == 0x10000 && motor.Pos_Info.Temp == 26.f);
    uint8_t zero[8] = {0x7F};
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.Pos_Info.Temp == 0.f); // Without a query zero-tail data can be telemetry.
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.MITFaultWord() == 0);
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    HAL_Delay(100);
    motor.RobStride_Motor_Analysis(status, 0xFD);
    assert(motor.Pos_Info.Temp == 26.f);
    on_send = [](const Frame&) { return HAL_ERROR; };
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    motor.RobStride_Motor_Analysis(zero, 0xFD);
    assert(motor.Pos_Info.Temp == 0.f);
}
