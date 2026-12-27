#include "fixture.h"
int main() {
    RobStride_Motor motor(0x7F, true);
    assert(motor.RobStride_Motor_MIT_Enable());
    assert(motor.RobStride_Motor_MIT_Disable());
    assert(sent.size() == 2);
    for (const auto& f : sent) {
        assert(f.id == 0x7F && f.rtr == CAN_RTR_DATA && f.dlc == 8 && f.timestamp == 0);
    }
    assert(sent[0].data[7] == 0xFC && sent[1].data[7] == 0xFD);
    on_send = [](const Frame&) { return HAL_ERROR; };
    assert(!motor.RobStride_Motor_MIT_Enable());
    assert(!motor.RobStride_Motor_MIT_Disable());
}
