#include "fixture.h"
int main() {
    static RobStride_Motor private_motor(0x7F, false), mit(0x7F, true);
    uint8_t a[8] = {255, 255, 0, 0, 0, 0, 0, 0};
    uint8_t b[8] = {0x7F, 255, 255, 0x80, 0, 0, 0, 1};
    private_motor.RobStride_Motor_Analysis(a, 0x02807FFD);
    mit.RobStride_Motor_Analysis(b, 0xFD);
    assert(std::fabs(private_motor.Pos_Info.Angle - 12.5663706f) < 1e-5f);
    assert(std::fabs(mit.Pos_Info.Angle - 12.57f) < 1e-5f);
    a[0] = a[1] = b[1] = b[2] = 0;
    private_motor.RobStride_Motor_Analysis(a, 0x02807FFD);
    mit.RobStride_Motor_Analysis(b, 0xFD);
    assert(std::fabs(private_motor.Pos_Info.Angle + 12.5663706f) < 1e-5f);
    assert(std::fabs(mit.Pos_Info.Angle + 12.57f) < 1e-5f);
    mit.RobStride_Motor_MIT_Control(12.5f, 0, 0, 0, 0);
    assert((sent.back().data[0] << 8 | sent.back().data[1]) == 65352);
    uint8_t mode[8] = {5, 0x70};
    private_motor.RobStride_Motor_Analysis(mode, 0x11007FFD);
    private_motor.RobStride_Motor_move_control(0, 12.5f, 0, 0, 0);
    assert((sent.back().data[0] << 8 | sent.back().data[1]) == 65361);
}
