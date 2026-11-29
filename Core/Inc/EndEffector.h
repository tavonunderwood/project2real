#ifndef END_EFFECTOR_H_
#define END_EFFECTOR_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

// Initialize PWM and encoder
HAL_StatusTypeDef EndEffector_Init(void);

// Motor control
void EndEffector_MotorRun(bool clockwise, uint8_t dutyPercent);
void EndEffector_MotorStop(void);

// Encoder functions
int32_t EndEffector_GetEncoderCount(void);
void EndEffector_ResetEncoder(void);

#endif /* END_EFFECTOR_H_ */
