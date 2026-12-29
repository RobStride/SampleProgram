#include "fixture.h"

static RobStride_Motor *active;
static uint8_t reset[8] = {0x7F};
static uint8_t healthy[8] = {0x7F, 0, 0, 0, 0, 0, 0, 250};
static uint8_t run[8] = {0x7F, 0, 0, 0, 0, 0, 0x80, 250};
static uint8_t bad[8] = {0x7F, 0, 0, 0, 0, 0, 0x20, 250};
static uint8_t overcurrent[8] = {0x7F, 0, 0, 1, 0, 0, 0, 0};
static void receive(uint8_t *data) { active->RobStride_Motor_Analysis(data, 0xFD); }
enum Scenario { Good, FaultBeforeReset, FaultAfterReset, FaultBeforeRun, FaultAfterRun,
                BacklogBeforeEnable, BacklogAfterEnable, NestedQuery };
static Scenario scenario;
static HAL_StatusTypeDef respond(const Frame& f) {
    if (f.data[7] != 0xFC) return HAL_OK;
    assert(test_primask == 1);
    if (f.data[6] != 0xFF) {
        if (scenario == FaultBeforeReset) receive(bad);
        receive(reset);
        if (scenario == FaultAfterReset) receive(bad);
        if (scenario == BacklogBeforeEnable) test_rx_pending = 1;
        if (scenario == NestedQuery) active->RobStride_Motor_MIT_ClearOrCheckError(0);
    } else {
        if (scenario == FaultBeforeRun) receive(bad);
        receive(run);
        if (scenario == FaultAfterRun) receive(bad);
        if (scenario == BacklogAfterEnable) test_rx_pending = 1;
    }
    return HAL_OK;
}

int main() {
    RobStride_Motor motor(0x7F, true);
    active = &motor;
    ticks = 0xFFFFFFF0U;
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    assert(sent.size() == 1 && !motor.StartMIT(operationControl));
    assert(!motor.AcknowledgeMITResync(motor.MITGeneration()));
    HAL_Delay(19);
    assert(motor.MITDiagnosticStatus() == MITAwaitingReply);
    HAL_Delay(1);
    assert(motor.MITDiagnosticStatus() == MITTimedOut && !motor.StartMIT(operationControl));
    HAL_Delay(1);
    auto before = motor.MITGeneration();
    receive(overcurrent); // ST2, after the timeout
    assert(!motor.StartMIT(operationControl) && sent.size() == 1);
    assert(!motor.AcknowledgeMITResync(before));
    assert(motor.RobStride_Motor_MIT_Disable());
    test_rx_pending = 1;
    assert(!motor.AcknowledgeMITResync(motor.MITGeneration()));
    test_rx_pending = 0;
    busy_polls = 1;
    assert(!motor.AcknowledgeMITResync(motor.MITGeneration()));
    assert(motor.AcknowledgeMITResync(motor.MITGeneration()));

    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    receive(healthy);
    receive(overcurrent); // ST3, in-window diagnostic
    receive(healthy);
    assert(motor.MITFaultLatched() && motor.MITFaultWord() == 0x10000);
    sent.clear();
    assert(!motor.StartMIT(operationControl) && sent.empty());
    motor.RobStride_Motor_MIT_ClearOrCheckError(0xFF);
    assert(motor.MITFaultLatched() && !motor.StartMIT(operationControl));
    assert(motor.AcknowledgeMITResync(motor.MITGeneration()));
    assert(!motor.MITFaultLatched() && motor.MITFaultWord() == 0x10000);
    on_send = respond;
    assert(motor.StartMIT(operationControl)); // Historical word is not a new fault.
    motor.RobStride_Motor_MIT_ClearOrCheckError(0);
    receive(reset); // Could be telemetry rather than a clean diagnostic.
    assert(motor.MITDiagnosticStatus() == MITReplyObserved && motor.MITFaultWord() == 0);
    assert(!motor.StartMIT(operationControl));
    before = motor.MITGeneration();
    receive(overcurrent); // A later ambiguous reply invalidates the recovery snapshot.
    assert(!motor.AcknowledgeMITResync(before) && !motor.StartMIT(operationControl));
    RobStride_Motor failed(0x7F, true);
    on_send = [](const Frame&) { return HAL_ERROR; };
    failed.RobStride_Motor_MIT_ClearOrCheckError(0);
    assert(failed.MITDiagnosticStatus() == MITSendFailed && !failed.StartMIT(operationControl));
    on_send = respond;

    for (Scenario s : {Good, FaultBeforeReset, FaultAfterReset, FaultBeforeRun,
                       FaultAfterRun, BacklogBeforeEnable, BacklogAfterEnable, NestedQuery}) {
        RobStride_Motor m(0x7F, true);
        active = &m;
        scenario = s;
        sent.clear();
        test_rx_pending = 0;
        bool ok = m.StartMIT(operationControl);
        assert(test_primask == 0);
        if (s == Good || s == NestedQuery) assert(ok && sent.size() == 2);
        else if (s == FaultBeforeReset || s == FaultAfterReset || s == BacklogBeforeEnable)
            assert(!ok && sent.size() == 1);
        else assert(!ok && sent.size() == 3 && sent.back().data[7] == 0xFD);
    }
}
