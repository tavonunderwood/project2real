#include "EndEffector.h"

// Timer handles defined in generated code
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;


//Initialzes the end effector
HAL_StatusTypeDef EndEffector_Init(void)
{
    // Ensure motor is initially stopped
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

    // Set PWM duty cycle to 0%
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);

    // Start PWM generation
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Start quadrature encoder
    if (HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL) != HAL_OK)
    {
        HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
        return HAL_ERROR;
    }

    // Reset encoder counter
    __HAL_TIM_SET_COUNTER(&htim5, 0);

    return HAL_OK;
}

//Runs the motor
void EndEffector_MotorRun(bool clockwise, uint8_t dutyPercent)
{
    // Limit duty cycle to 100%
    if (dutyPercent > 100)
    {
        dutyPercent = 100;
    }

    if (dutyPercent == 0)
    {
        EndEffector_MotorStop();
        return;
    }

    // Disable PWM before changing direction
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);

    // Set motor direction
    if (clockwise)
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
    }

    // Get timer auto-reload value
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;

    // Calculate compare value from duty cycle
    uint32_t pulse = (period * dutyPercent) / 100U;

    // Update PWM duty cycle
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
}

//Stops the motor
void EndEffector_MotorStop(void)
{
    // Set PWM to 0%
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);

    // Disable both direction inputs
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}

//Read and reset encoder
int32_t EndEffector_GetEncoderCount(void)
{
    return (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
}

void EndEffector_ResetEncoder(void)
{
    __HAL_TIM_SET_COUNTER(&htim5, 0);
}
