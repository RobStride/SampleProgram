#include "fixture.h"
int main() {
    static RobStride_Motor motor(0x7F, true);
    uint8_t a[8] = {0x7F, 0x80, 0, 0x80, 8, 0, 1, 4};
    motor.ReceiveFrame(a, 0xFD, CAN_ID_STD, CAN_RTR_DATA, 8);
    assert(motor.Pos_Info.Temp == 26.f);
    a[7] = 104;
    motor.ReceiveFrame(a, 0xFD, CAN_ID_STD, CAN_RTR_REMOTE, 8);
    motor.ReceiveFrame(a, 0xFD, CAN_ID_EXT, CAN_RTR_DATA, 8);
    motor.ReceiveFrame(a, 0xFD, CAN_ID_STD, CAN_RTR_DATA, 7);
    motor.ReceiveFrame(a, 0x1FD, CAN_ID_STD, CAN_RTR_DATA, 8);
    a[0] = 2;
    motor.RobStride_Motor_Analysis(a, 0xFD);
    assert(motor.Pos_Info.Temp == 26.f);
}
