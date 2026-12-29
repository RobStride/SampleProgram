#pragma once
#include "main.h"
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
struct CAN_TxHeaderTypeDef {
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
};
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_TX_MAILBOX2 4U
#define CAN_TSR_TXOK0 2U
#define CAN_TSR_TXOK1 512U
#define CAN_TSR_TXOK2 131072U
struct CAN_TypeDef { uint32_t TSR; };
struct CAN_HandleTypeDef { CAN_TypeDef* Instance; };
extern CAN_HandleTypeDef hcan;
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*);
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, CAN_TxHeaderTypeDef*, uint8_t*, uint32_t*);

// Emulate the single-core ISR exclusion and FIFO0 check used by StartMIT.
#define ROBSTRIDE_MOCK_IRQ
enum { CAN_RX_FIFO0 = 0 };
extern uint32_t test_primask, test_rx_pending;
inline uint32_t __get_PRIMASK() { return test_primask; }
inline void __disable_irq() { test_primask = 1; }
inline void __set_PRIMASK(uint32_t value) { test_primask = value; }
inline uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, uint32_t) {
    return test_rx_pending;
}
