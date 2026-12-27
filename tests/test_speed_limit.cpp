#include "fixture.h"
int main() {
    static RobStride_Motor m(0x7F, false);
    uint8_t mode[8] = {5, 0x70, 0, 0, 2};
    m.RobStride_Motor_Analysis(mode, 0x11007FFD);
    m.Pos_Info.pattern = 2;
    on_send = [](const Frame& f) {
        replyToStartStop(m, f);
        return HAL_OK;
    };
    for (float limit : {5.f, 1.f}) {
        sent.clear();
        m.RobStride_Motor_Speed_control(4, limit);
        assert(sent.size() == 2);
        assert(sent[0].index() == 0x7018 && sent[0].value() == limit);
        assert(sent[1].index() == 0x700A && sent[1].value() == 4);
    }
}
