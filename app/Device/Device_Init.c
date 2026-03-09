/**
 * @file        Device_Init.c
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        11-December-2023
 * @brief       
 */
 
/* Includes ------------------------------------------------------------------*/
#include "Device_Init.h"

void Driver_Init(void)
{
	PWM_Init();
	USART1_Init();
	RC_USART6_init();
	can_driver_init();
	
}

void Device_Init(void)
{
	//imu_init();
	//rc_init();
	dm43x0_motor_init();
	ctrl_enable();
}

