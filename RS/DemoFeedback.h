#ifndef ROBSTRIDE_DEMO_FEEDBACK_H
#define ROBSTRIDE_DEMO_FEEDBACK_H

#include "Robstride.h"

// The demo has one driver per wire protocol. A standard frame cannot update
// the private-protocol motor, and an extended frame cannot update MIT state.
inline void RouteDemoFeedback(RobStride_Motor& privateMotor, RobStride_Motor& mitMotor,
	uint8_t* data, uint32_t ide, uint32_t rtr, uint32_t dlc, uint32_t id)
{
	if (!data || rtr != CAN_RTR_DATA || dlc != 8) return;
	if (ide == CAN_ID_STD) mitMotor.RobStride_Motor_Analysis(data, id);
	else if (ide == CAN_ID_EXT) privateMotor.RobStride_Motor_Analysis(data, id);
}

#endif
