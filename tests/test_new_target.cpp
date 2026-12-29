#include "fixture.h"
int main() {
    static RobStride_Motor motor(0x7F, true);
    assert(!motor.LastMITTargetQueued());
    for (bool ok : {true, false}) {
        on_send = ok ? nullptr : +[](const Frame&) { return HAL_ERROR; };
        motor.RobStride_Motor_MIT_Control(0,0,0,0,0);
        assert(motor.LastMITTargetQueued() == ok);
        motor.RobStride_Motor_MIT_PositionControl(0,0);
        assert(motor.LastMITTargetQueued() == ok);
        motor.RobStride_Motor_MIT_SpeedControl(0,0);
        assert(motor.LastMITTargetQueued() == ok);
    }
}
