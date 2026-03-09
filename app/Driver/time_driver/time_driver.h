/**
 * @file        time_driver.h
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        11-December-2023
 * @brief      
 */
#ifndef _TIME_DRIVER_H_
#define _TIME_DRIVER_H_

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "main.h"
/* Exported macro ------------------------------------------------------------*/
extern TIM_HandleTypeDef htim8;


/* Exported types ------------------------------------------------------------*/
/* Exported functions --------------------------------------------------------*/
void PWM_Init(void);
void Servo_PwmOut(int16_t pwm);
void Servo_Sleep(void);
void Servo_Weak(void);
#endif


