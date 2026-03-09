/**
 * @file        time_driver.c
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        11-December-2023
 * @brief       
 */
 
/* Includes ------------------------------------------------------------------*/
#include "time_driver.h"
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim4;
/* Exported functions --------------------------------------------------------*/

void PWM_Init(void)
{
	HAL_TIM_Base_Start(&htim8);
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);
}

void Servo_PwmOut(int16_t pwm)
{
	__HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1, pwm);
}

void Servo_Sleep(void)
{
	HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);
}	

void Servo_Weak(void)
{
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
}

