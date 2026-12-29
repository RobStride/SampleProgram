#include "fixture.h"

static RobStride_Motor motor(0x7F, true);
static uint8_t enabled_state = 0x80;
static HAL_StatusTypeDef reply(const Frame& f) {
    assert(f.id == 0x7F);
    uint8_t status[8] = {0x7F,0,0,0,0,0,0,250};
    if (f.data[6] == 0xFF && f.data[7] == 0xFC) status[6] = enabled_state;
    motor.RobStride_Motor_Analysis(status, 0xFD);
    return HAL_OK;
}

int main() {
    on_send = reply;
    for (MIT_TYPE type : {operationControl, positionControl, speedControl}) {
        sent.clear();
        assert(motor.StartMIT(type));
        assert(sent.size() == 2 && sent[0].data[6] == type && sent[0].data[7] == 0xFC);
        assert(sent[1].data[6] == 0xFF && sent[1].data[7] == 0xFC);
    }
    enabled_state = 0xA0; // Running with a fault
    assert(!motor.StartMIT(operationControl));
    assert(sent.back().data[7] == 0xFD);
    sent.clear();
    assert(!motor.StartMIT(operationControl) && sent.empty()); // Latched fault
    RobStride_Motor silent(0x7F, true);
    on_send = nullptr;
    assert(!silent.StartMIT(operationControl));
    assert(sent.size() == 1 && sent[0].data[6] == 0);
}
