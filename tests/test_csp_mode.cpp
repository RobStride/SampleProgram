#include "fixture.h"
static RobStride_Motor m(0x7F, false);
static void mode(uint8_t value) {
    uint8_t reply[8] = {5, 0x70, 0, 0, value};
    m.RobStride_Motor_Analysis(reply, 0x11007FFD);
}
int main() {
    mode(1);
    on_send = [](const Frame& f) {
        replyToStartStop(m, f);
        if ((f.id >> 24) == 17) mode(5);
        return HAL_OK;
    };
    m.RobStride_Motor_CSP_control(2, 3);
    bool selected = false;
    for (const auto& f : sent) {
        if (f.index() == 0x7005 && f.data[4] == 5) selected = true;
    }
    assert(selected && sent.size() >= 3);
    assert(sent[sent.size() - 2].index() == 0x7017 && sent.back().index() == 0x7016);
    sent.clear();
    m.Pos_Info.pattern = 2;
    m.RobStride_Motor_CSP_control(1, 4);
    assert(sent.size() == 2 && sent[0].index() == 0x7017 && sent[0].value() == 4);
    assert(sent[1].index() == 0x7016 && sent[1].value() == 1);
}
