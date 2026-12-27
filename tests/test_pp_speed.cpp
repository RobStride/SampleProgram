#include "fixture.h"
static RobStride_Motor m(0x7F, false);
int main() {
    on_send = [](const Frame& f) {
        replyToStartStop(m, f);
        if ((f.id >> 24) == 17) {
            uint8_t mode[8] = {5, 0x70, 0, 0, 1};
            m.RobStride_Motor_Analysis(mode, 0x11007FFD);
        }
        return HAL_OK;
    };
    for (float speed : {2.f, 3.f}) {
        sent.clear();
        m.RobStride_Motor_Pos_control(speed, 1);
        assert(sent.size() >= 2);
        for (const auto& f : sent) assert(f.index() != 0x7025);
        const Frame& limit = sent[sent.size()-2];
        assert(limit.index() == 0x7024 && limit.value() == speed);
        assert(sent.back().index() == 0x7016 && sent.back().value() == 1);
        m.Pos_Info.pattern = 2;
    }
}
