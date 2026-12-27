#include "fixture.h"

static RobStride_Motor motor(0x7F, false);
static int fail_index;
static uint32_t read_id = 0x11007FFD;
static uint8_t read_mode = 2;
static bool silent_enable;
static int reject_index;
static uint32_t rejected_status;
static HAL_StatusTypeDef respond(const Frame& f) {
    assert(f.rtr == CAN_RTR_DATA && f.dlc == 8 && f.timestamp == 0);
    if (f.index() == fail_index) return HAL_ERROR;
    if ((f.id >> 24) == 3 && silent_enable) return HAL_OK;
    if (f.index() == reject_index) {
        uint8_t feedback[8] = {};
        if (rejected_status) motor.RobStride_Motor_Analysis(feedback, rejected_status);
        return HAL_OK;
    }
    replyToStartStop(motor, f);
    if ((f.id >> 24) == 17) {
        uint8_t mode[8] = {5, 0x70, 0, 0, read_mode};
        motor.RobStride_Motor_Analysis(mode, read_id);
    }
    return HAL_OK;
}

int main() {
    static RobStride_Motor mit(0x7F, true);
    on_send = [](const Frame&) { return HAL_ERROR; };
    assert(!mit.RobStride_Motor_CSP_control(1, 2));
    on_send = nullptr;
    sent.clear();
    busy_polls = 25;
    assert(!motor.Enable_Motor() && sent.empty() && ticks == 20);
    busy_polls = 0;
    pending_polls = 25;
    assert(!motor.Enable_Motor() && aborted == 1 && ticks == 40);
    pending_polls = 0;
    registers.TSR = 0;  // Free, but TXOK is absent.
    assert(!motor.Enable_Motor());
    registers.TSR = CAN_TSR_TXOK0;

    on_send = respond;
    for (auto id : {0x11017FFD, 0x11007FFE, 0x11007FFD}) {
        sent.clear();
        read_id = id;
        read_mode = id == 0x11007FFD ? 1 : 2;
        assert(!motor.RobStride_Motor_Speed_control(3, 1));
        for (const auto& f : sent) assert((f.id >> 24) != 3 && f.index() != 0x700A);
    }
    read_mode = 2;
    silent_enable = true;
    assert(!motor.RobStride_Motor_Speed_control(3, 1));
    assert(sent.back().id >> 24 == 4);
    silent_enable = false;
    for (int index : {0x7005, 0x7018, 0x7022}) {
        sent.clear();
        fail_index = index;
        assert(!motor.RobStride_Motor_Speed_control(3, 1));
        for (const auto& f : sent) assert(f.index() != 0x700A);
        if (index != 0x7005) assert(sent.back().id >> 24 == 4);
    }
    fail_index = 0;
    sent.clear();
    busy_polls = 2;
    pending_polls = 3;
    assert(motor.RobStride_Motor_Speed_control(3, 1));
    assert(sent.size() == 7 && sent[1].index() == 0x7005);
    assert(sent[4].index() == 0x7018 && sent[4].value() == 1);
    assert(sent[5].index() == 0x7022 && sent[6].index() == 0x700A);

    // TXOK alone is insufficient. A missing, faulted or reset status must
    // prevent every dependent write, even when the motor was already running.
    for (auto status : {0, 0x02027FFD, 0x02827FFD, 0x02007FFD, 0x02807EFD}) {
        sent.clear();
        reject_index = 0x7018;
        rejected_status = status;
        assert(!motor.RobStride_Motor_Speed_control(3, 1));
        for (const auto& f : sent) assert(f.index() != 0x700A && f.index() != 0x7022);
        assert(sent.back().id >> 24 == 4);
    }
    for (auto mode : {1, 5}) {
        sent.clear();
        read_mode = mode;
        reject_index = mode == 1 ? 0x7024 : 0x7017;
        rejected_status = 0x02027FFD;
        assert(!(mode == 1 ? motor.RobStride_Motor_Pos_control(3, 1)
                           : motor.RobStride_Motor_CSP_control(1, 3)));
        for (const auto& f : sent) assert(f.index() != 0x7016);
        assert(sent.back().id >> 24 == 4);
    }
}
