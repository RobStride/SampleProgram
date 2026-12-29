#pragma once
#include "RobStride.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <vector>

struct Frame {
    uint32_t id, rtr, dlc, timestamp;
    uint8_t data[8];
    int index() const {
        return id >> 24 == 18 ? data[0] | data[1] << 8 : -1;
    }
    float value() const {
        float v;
        std::memcpy(&v, data + 4, sizeof(v));
        return v;
    }
};

CAN_TypeDef registers = {CAN_TSR_TXOK0};
CAN_HandleTypeDef hcan = {&registers};
unsigned busy_polls, pending_polls, aborted;
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*) {
    if (!busy_polls) return 3;
    --busy_polls;
    return 0;
}
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, uint32_t mailbox) {
    assert(mailbox == CAN_TX_MAILBOX0);
    if (!pending_polls) return 0;
    --pending_polls;
    return 1;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, uint32_t mailbox) {
    assert(mailbox == CAN_TX_MAILBOX0);
    ++aborted;
    return HAL_OK;
}
uint32_t ticks;
uint32_t test_primask, test_rx_pending;
uint32_t HAL_GetTick() { return ticks; }
void HAL_Delay(uint32_t ms) { ticks += ms; }
std::vector<Frame> sent;
HAL_StatusTypeDef (*on_send)(const Frame&);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, CAN_TxHeaderTypeDef* tx, uint8_t* data, uint32_t* mailbox) {
    *mailbox = CAN_TX_MAILBOX0;
    Frame f = {tx->IDE == CAN_ID_STD ? tx->StdId : tx->ExtId,
               tx->RTR, tx->DLC, tx->TransmitGlobalTime, {}};
    std::memcpy(f.data, data, 8);
    sent.push_back(f);
    return on_send ? on_send(f) : HAL_OK;
}

void replyToStartStop(RobStride_Motor& motor, const Frame& f) {
    uint8_t feedback[8] = {};
    if (f.index() >= 0)
        motor.RobStride_Motor_Analysis(feedback, f.index() == 0x7005 ? 0x02007FFD : 0x02807FFD);
    if ((f.id >> 24) == 4) motor.RobStride_Motor_Analysis(feedback, 0x02007FFD);
    if ((f.id >> 24) == 3) motor.RobStride_Motor_Analysis(feedback, 0x02807FFD);
}
