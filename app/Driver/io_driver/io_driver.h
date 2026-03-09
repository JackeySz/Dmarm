/**
 * @file        io_driver.h
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        11-December-2023
 * @brief       
 */
/* Includes ------------------------------------------------------------------*/
#include "main.h" 
#ifndef __IO_DRIVER_H
#define __IO_DRIVER_H

/* Exported Define --------------------------------------------------------*/

#define RGB_RED_ON()		(HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_SET))
#define RGB_RED_OFF()		(HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, GPIO_PIN_RESET))

#define RGB_GREEN_ON()		(HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_SET))
#define RGB_GREEN_OFF()		(HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, GPIO_PIN_RESET))

#define RGB_BLUE_ON()		(HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_SET))
#define RGB_BLUE_OFF()		(HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_RESET))

#endif
