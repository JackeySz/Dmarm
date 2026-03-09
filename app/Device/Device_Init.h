/**
 * @file        Device_Init.h
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        11-December-2023
 * @brief       UART Driver Package(Based on HAL).
 */
#ifndef _DEVICE_INIT_H_
#define _DEVICE_INIT_H_

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "time_driver.h"
#include "uart_driver.h"
#include "can_driver.h"
#include "dm43x0_ctrl.h"
#include "BMI088driver.h"
#include "imu_sensor.h"
#include "rc.h"

void Driver_Init(void);
void Device_Init(void);

#endif
