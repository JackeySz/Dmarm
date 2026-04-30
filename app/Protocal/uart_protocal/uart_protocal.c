/**
 * @file        uart_protocal.c
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        9-December-2023
 * @brief       UART Driver Package(Based on HAL).
 */
 
 /* Includes ------------------------------------------------------------------*/
#include "uart_protocal.h"
/* External variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;
uint8_t controller_rxbuf[10];
/*
*	@brief	在串口6中解析数据
*/
void USART6_rxDataHandler(uint8_t *rxBuf)
{
	//UART_SendData(rxBuf,huart6);
	rc_update(&rc_data_union, rxBuf);
}

/*
*	@brief	在串口1中解析数据
*/
void USART1_rxDataHandler(uint8_t *rxBuf)
{
	memcpy(&controller_rxbuf,rxBuf,10);
	Controller_Cmd_Update(controller_rxbuf);
	
	//UART_SendData(rxBuf,huart1);
	
}
