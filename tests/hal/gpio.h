// Host-only declarations for syntax checking the bundled demo as C++.
#pragma once
#include "can.h"
struct CAN_RxHeaderTypeDef {uint32_t IDE, StdId, ExtId, RTR, DLC;};
struct CAN_FilterTypeDef {uint32_t FilterBank, FilterMode, FilterScale, FilterIdHigh, FilterIdLow, FilterActivation, FilterFIFOAssignment;};
enum {CAN_FILTERMODE_IDMASK, CAN_FILTERSCALE_16BIT, ENABLE, CAN_RX_FIFO0, CAN_IT_RX_FIFO0_MSG_PENDING,
 RCC_OSCILLATORTYPE_HSE,RCC_HSE_ON,RCC_HSE_PREDIV_DIV1,RCC_HSI_ON,RCC_PLL_ON,RCC_PLLSOURCE_HSE,
 RCC_PLL_MUL9,RCC_CLOCKTYPE_HCLK,RCC_CLOCKTYPE_SYSCLK,RCC_CLOCKTYPE_PCLK1,RCC_CLOCKTYPE_PCLK2,
 RCC_SYSCLKSOURCE_PLLCLK,RCC_SYSCLK_DIV1,RCC_HCLK_DIV2,RCC_HCLK_DIV1,FLASH_LATENCY_2};
struct RCC_OscInitTypeDef {int OscillatorType,HSEState,HSEPredivValue,HSIState;struct {int PLLState,PLLSource,PLLMUL;}PLL;};
struct RCC_ClkInitTypeDef {int ClockType,SYSCLKSource,AHBCLKDivider,APB1CLKDivider,APB2CLKDivider;};
void HAL_Init(); void MX_GPIO_Init();void MX_CAN_Init();void __disable_irq();void Error_Handler();
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*,CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*,int,CAN_RxHeaderTypeDef*,uint8_t*);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,int);
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef*);HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef*,int);
