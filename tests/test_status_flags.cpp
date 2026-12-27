#include "fixture.h"
int main() {
    static RobStride_Motor motor(0x7F, true);
    uint8_t status[8] = {0x7F, 0x80, 0, 0x80, 8, 0, 0x80, 0xFA};
    motor.RobStride_Motor_Analysis(status, 0xFD);
    assert(motor.Pos_Info.pattern == 2 && motor.Pos_Info.Temp == 25.f);
    assert(!motor.Pos_Info.mit_fault && !motor.Pos_Info.mit_warning);
    status[6] = 0xB1;
    status[7] = 0x04;
    motor.RobStride_Motor_Analysis(status, 0xFD);
    assert(motor.Pos_Info.Temp == 26.f && motor.Pos_Info.pattern == 2);
    assert(motor.Pos_Info.mit_fault && motor.Pos_Info.mit_warning);
}
