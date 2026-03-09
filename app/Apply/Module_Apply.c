/**
 * @file        Module_Apply.c
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        12-December-2023
 * @brief       
 */
 /* Includes ------------------------------------------------------------------*/
#include "Module_apply.h"
extern UART_HandleTypeDef huart1;
char Rx_Cmd_id;

extern uint16_t waiting_time;
/**************************以下为按键开锁部分*************************************/

extern uint8_t key_control;
uint8_t key_flag;
void Key_unlock()
{
	key_flag = Key();
	if(key_flag == 0)
	{

		waiting_time = 2000;//2s
	}
	if(key_flag == 1 && waiting_time)
	{
		waiting_time--;
		
	}
}

/**************************以下为舵机部分*************************************/

void Servo_Conrtol(vision_t *vision )
{
	Vision_Rx_Packet_t *Pack = &vision->info->RxPacket;
	
   Key_unlock();
		
	if(Pack->RxData.Lock_Permision_State == 2 || waiting_time)
	{
		Servo_Open();
	}
	else if(Pack->RxData.Lock_Permision_State == 1 && !waiting_time)
	{
		Servo_Close();
	}
	
	
}
/**************************以上为舵机部分*************************************/

/**************************以下为蜂鸣器部分*************************************/
void Beep_Conrtol(vision_t *vision)
{
	Vision_Rx_Packet_t *Pack = &vision->info->RxPacket;
	if(Pack->RxData.Warning == 2 )
	{
		alart_warning();
	}
	else if(Pack->RxData.Warning == 1 )
	{
		buzzer_off();
	}
	
}
/**************************以上为蜂鸣器部分*************************************/



/**************************视觉部分*************************************/
/**
 *	@brief	视觉数据使用
 */
void Vision_Check(vision_t *vision,char *Rx_Cmd)
{
	Vision_Rx_Data_t *Pack = &vision->info->RxPacket.RxData;
	memcpy(&vision->info->RxPacket,vision->info->RxPacket.RxData.data, LEN_VISION_RX_PACKET);
	
//	if(Pack->is_find_Target == NULL) Pack->is_find_Target = 0;
//	if(Pack->Light_State == NULL) Pack->Light_State = 0;
//	if(Pack->Lock_Permision_State == NULL) Pack->Lock_Permision_State = 1;
//	if(Pack->Voice_State == NULL) Pack->Voice_State = 0;
//	if(Pack->Warning == NULL) Pack->Warning = 0;
	
	*Rx_Cmd = vision->info->RxPacket.FrameHeader.cmd_id;
}


#define VISION_TX_BUF_LEN LEN_VISION_TX_PACKET
uint8_t vision_dma_txbuf[VISION_TX_BUF_LEN];
void Get_Vision_Data(vision_t *vision)
{
	//vision->info->TxPacket.TxData.Control_State = _MCU_Control_State;
}
void Tx_Vision_Data(vision_t *vision)
{
	vision->info->TxPacket.FrameHeader.sof    = VISION_SOF;
	//vision->info->TxPacket.TxData.Screen_State = camera_wake;
	vision_dma_txbuf[sof] = vision->info->TxPacket.FrameHeader.sof;
	memcpy(&vision_dma_txbuf[1], &vision->info->TxPacket.TxData, LEN_TX_DATA);
  if(!USART_TEST)
	{
		//HAL_UART_Transmit_DMA(&huart1, vision_dma_txbuf, LEN_VISION_TX_PACKET);		
     HAL_UART_Transmit(&huart1,vision_dma_txbuf,3,5);		
	}
	


}

/**************************以上为视觉部分*************************************/

/*************************以下OLED部分****************************************/


uint8_t cha_uclock[20]={"State:unclock "};
uint8_t cha_lock[20]={"State:Lock "};
uint8_t cha_warning[20]={"Safety:Warning "};
uint8_t cha_normal[20]={"Safety:Normal "};
uint8_t cha_target_on[20] = {"Catch:Target_on"};
uint8_t cha_target_off[20] = {"Catch:Target_off"};
uint8_t cha_mode1[20]={"RGB_Mode1 "};
uint8_t cha_mode2[20]={"RGB_Mode2 "};
uint8_t cha_mode3[20]={"RGB_Mode3 "};
uint8_t cha_mode4[20]={"RGB_Mode4 "};
uint8_t cha_owner[20]={"Made by ZS "};
uint8_t cha_owner_num[20]={"2021280029 "};
uint8_t cha_retry[20]={"Retry "};
uint8_t cha_code[4];
void OLED_Control(vision_t *vision)
{
	Vision_Rx_Packet_t *Pack = &vision->info->RxPacket;
	char Recive_code;
	char Code_size;
	OLED_operate_gram(PEN_CLEAR);
	if(Pack->RxData.is_find_Target==2)
	{
		 OLED_show_string(0, 1, cha_target_on);
		 OLED_show_string(3, 1, cha_mode1);
	}
	else
	{
			OLED_show_string(0, 1, cha_target_off);
	}
	
	if(Pack->RxData.Lock_Permision_State == 2 || waiting_time)
	{
			OLED_show_string(1, 1, cha_uclock);
		  OLED_show_string(3, 1, cha_mode2);
	}
	else if(Pack->RxData.Lock_Permision_State == 1 && !waiting_time)
	{
			OLED_show_string(1, 1, cha_lock);
	}
	
	if(Pack->RxData.Warning == 2)
	{
		  OLED_show_string(2, 1, cha_warning);
		  OLED_show_string(3, 1, cha_mode3);
	}
	else if(Pack->RxData.Warning == 1) 
	{
		  OLED_show_string(2, 1, cha_normal);
	}
	
	Recive_code =  Pack->RxData.Recive_code;
	Code_size  = Pack->RxData.Code_size;
	
	if(Pack->RxData.Retry == 2)
	{
		OLED_show_string(4, 1, cha_retry);
		
	}
	else{
			if(Code_size ==1)
			{
				cha_code[0] = '0' + (Recive_code % 10);            // 个位
				cha_code[1] = '\0';                        // 字符串结尾标记
			}
			else if(Code_size ==2)
			{
				cha_code[0] = '0' + ((Recive_code / 10) % 10);     // 十位
				cha_code[1] = '0' + (Recive_code % 10);            // 个位
				cha_code[2] = '\0';                        // 字符串结尾标记
			}
			else if(Code_size ==3)
			{
				cha_code[0] = '0' + (Recive_code / 100);          // 百位
				cha_code[1] = '0' + ((Recive_code / 10) % 10);     // 十位
				cha_code[2] = '0' + (Recive_code % 10);            // 个位
				cha_code[3] = '\0';                        // 字符串结尾标记
			}
			else
			{
				cha_code[0]='\0';
				cha_code[1]='\0';
				cha_code[2]='\0';
				cha_code[3]='\0';
			}
	
	OLED_show_string(4, 1, cha_code);}
	
//	OLED_show_string(3, 10, cha_owner);
//	OLED_show_string(4, 10, cha_owner_num);
	
	OLED_refresh_gram();
	

}

void WS2812_Control(Can_Send_Order_Info_t *Info,vision_t *vision)
{
	Vision_Rx_Packet_t *Pack = &vision->info->RxPacket;
	if(Pack->RxData.is_find_Target == 2 )
	{
		Info[0].Rgb_off = 0;
		if((Pack->RxData.Lock_Permision_State == 2 && Pack->RxData.Warning == 1)) //解锁成功
		{
			Info[0].Mode = 2;
		}
		else if(Pack->RxData.Lock_Permision_State == 1 && Pack->RxData.Warning == 2 )//未解锁且超过尝试次数
		{
			Info[0].Mode = 3;
		}
		else 
		{
			Info[0].Mode = 1;
		}
		
	}
	
	if(waiting_time>=100)
	{
		Info[0].Rgb_off = 0;
		Info[0].Mode = 2;
	
	}
	else if(waiting_time>10 && waiting_time<100)
	{
		  Info[0].Mode = 0;
			Info[0].Rgb_off = 1;
	}
	
	if(Pack->RxData.is_find_Target == 1 && !waiting_time)
	{
		Info[0].Rgb_off = 1;
		
		Info[0].Mode = 0;

		
	}
	
	
}




		
		
		
		
		
		
		
		
		
		
		
		