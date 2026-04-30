#include "controller_protocal.h"

extern UART_HandleTypeDef huart1;
Dmarm_Info_t Dmarm_Info;

uint8_t haurt_dma_txbuf[12];
haurt_heart_beat_info_t haurt_heart_beat_info;


void Dmarm_Info_Update()
{
	if(huart1.gState != HAL_UART_STATE_READY){
        return; 
			}
	
	Dmarm_Info.Cmd_Mode = cmd_mode;
	
	for(uint8_t i = 0; i < 6; i++)
	{
		Dmarm_Info.Joint[i] = motor_heart_beat_info[i].work_state;
	}
	haurt_dma_txbuf[0] = 0xA5;
	memcpy(&haurt_dma_txbuf[1],&Dmarm_Info,sizeof(Dmarm_Info));
	haurt_dma_txbuf[9] = 0x5A;
	HAL_UART_Transmit_DMA(&huart1, haurt_dma_txbuf, 2+sizeof(Dmarm_Info));
}


void Controller_Cmd_Update(uint8_t *rxBuf)
{
	if(rxBuf[0] == 0xA5 && rxBuf[8] == 0x5A)
	{
		if(rxBuf[1]) cmd_mode = Disable;
		if(rxBuf[2]) cmd_mode = Enable;
		if(rxBuf[3]) cmd_mode = Start;
		if(rxBuf[4]) cmd_mode = Reset_Angle;
		if(rxBuf[5]) Dmarm_Info.Func_Mode = Gravity;
		if(rxBuf[6]) Dmarm_Info.Func_Mode = Moveit;
		if(rxBuf[7]) Dmarm_Info.Func_Mode = Test;
	}
}


/*
* @brief ´®¿ÚÐÄÌø°ü
*/
void Haurt_Heart_Beat()
{
	for(uint8_t i = 0; i < 6; i++)
	{
		haurt_heart_beat_info.offline_max_cnt = 200;
		haurt_heart_beat_info.offline_cnt++;
		if(haurt_heart_beat_info.offline_cnt > haurt_heart_beat_info.offline_max_cnt) 
		{
			haurt_heart_beat_info.offline_cnt = haurt_heart_beat_info.offline_max_cnt;
			haurt_heart_beat_info.work_state = OFFLINE;
		}
		else 
		{
			if(haurt_heart_beat_info.work_state == OFFLINE)
				 haurt_heart_beat_info.work_state =  ONLINE;
		}
	}
}