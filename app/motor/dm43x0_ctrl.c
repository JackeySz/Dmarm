#include "dm43x0_drv.h"
#include "dm43x0_ctrl.h"
#include "can_driver.h"
#include "string.h"
#include "Motor_Control.h"
#include "controller_protocal.h"
motor_t motor[num];
uint8_t cmd_mode;   // 电机总控标志位 0 使能/失能模式  1 电机控制模式
/*  
motor_id 1(数组0) J1  -2 to 2 rad  （-114°to 114°）（从上往下看顺时针方向角度减小，逆时针变大）
motor_id 2(数组1) J2  0 to 2.5 rad （   0°to 143°） (0在J1线路方向 1在J1线路反方向)
motor_id 3(数组2) J3  -3 to 0 rad  （-171°to   0°） (-3与J2方向同方向)
motor_id 7(数组5) J4  -1.8 到 1.8  （-103°to 103°） (眼看着J6，顺时针方向角度减小，逆时针变大)
motor_id 5(数组3) J5  -1.3到 1.3   （-74°to 74°） (与J2 J3的方向同方向)
motor_id 6(数组4) J6  360
*/

int8_t motor_id = 1;

/**
************************************************************************
* @brief:      	dm43x0_motor_init: DM4310电机初始化函数
* @param:      	void
* @retval:     	void
* @details:    	初始化三个DM43x0型号的电机，设置默认参数和控制模式。
*               分别初始化Joint1和Joint2，设置ID、控制模式和命令模式等信息。
************************************************************************
**/
void dm43x0_motor_init(void)
{
	// 初始化电机结构
	memset(&motor[Joint1], 0, sizeof(motor[Joint1]));
	memset(&motor[Joint2], 0, sizeof(motor[Joint2]));
	memset(&motor[Joint3], 0, sizeof(motor[Joint3]));
	memset(&motor[Joint4], 0, sizeof(motor[Joint4]));
	memset(&motor[Joint5], 0, sizeof(motor[Joint5]));
	memset(&motor[Joint6], 0, sizeof(motor[Joint6]));
	
	// 设置Joint1的电机信息
	motor[Joint1].id = 0x01;
	motor[Joint1].ctrl.mode = 0;		// 0: MIT模式   1: 位置速度模式   2: 速度模式
	motor[Joint1].cmd.mode = 1;
	motor[Joint1].start_flag = 0;

	// 设置Joint2的电机信息
	motor[Joint2].id = 0x21;
	motor[Joint2].ctrl.mode = 0;
	motor[Joint2].cmd.mode = 1;
	motor[Joint2].start_flag = 0;
	// 设置Joint3的电机信息
	motor[Joint3].id = 0x31;
	motor[Joint3].ctrl.mode = 0;
	motor[Joint3].cmd.mode = 1;
	motor[Joint3].start_flag = 0;
	// 设置Joint4的电机信息
	motor[Joint4].id = 0x41;
	motor[Joint4].ctrl.mode = 0;
	motor[Joint4].cmd.mode = 1;
	motor[Joint4].start_flag = 0;
	// 设置Joint5的电机信息
	motor[Joint5].id = 0x51;
	motor[Joint5].ctrl.mode = 0;
	motor[Joint5].cmd.mode = 1;
	motor[Joint5].start_flag = 0;
	// 设置Joint6的电机信息
	motor[Joint6].id = 0x61;
	motor[Joint6].ctrl.mode = 0;
	motor[Joint6].cmd.mode = 1;
	motor[Joint6].start_flag = 0;
}

/**
************************************************************************
* @brief:      	ctrl_enable: 启用/关闭电机控制函数
* @param:      	void
* @retval:     	void
* @details:    	
*               设置指定电机的启动/关闭标志，并调用dm43x0_enable函数启用电机。
************************************************************************
**/
void ctrl_enable(void)
{
		if(motor[Joint1].start_flag == 1)
		{
			dm43x0_enable(&hcan1, &motor[Joint1]);
		}
		else if (motor[Joint1].start_flag == 0)
		{
			dm43x0_disable(&hcan1, &motor[Joint1]);
		}
	
		if(motor[Joint2].start_flag == 1)
		{
			dm43x0_enable(&hcan1, &motor[Joint2]);
		}
		else if (motor[Joint2].start_flag == 0)
		{
			dm43x0_disable(&hcan1, &motor[Joint2]);
		}
		HAL_Delay(1);
		if(motor[Joint3].start_flag == 1)
		{
			dm43x0_enable(&hcan1, &motor[Joint3]);
		}
		else if (motor[Joint3].start_flag == 0)
		{
			dm43x0_disable(&hcan1, &motor[Joint3]);
		}
	
		if(motor[Joint4].start_flag == 1)
		{
			dm43x0_enable(&hcan1, &motor[Joint4]);
		}
		else if (motor[Joint4].start_flag == 0)
		{
			dm43x0_disable(&hcan1, &motor[Joint4]);
		}
		HAL_Delay(1);
		
		if(motor[Joint5].start_flag == 1)
		{
			dm43x0_enable(&hcan1, &motor[Joint5]);
		}
		else if (motor[Joint5].start_flag == 0)
		{
			dm43x0_disable(&hcan1, &motor[Joint5]);
		}
		
		if(motor[Joint6].start_flag == 1)
		{
			dm43x0_enable(&hcan1, &motor[Joint6]);
		}
		else if (motor[Joint6].start_flag == 0)
		{
			dm43x0_disable(&hcan1, &motor[Joint6]);
		}
}

/**
************************************************************************
* @brief:      	ctrl_set: 设置电机参数函数
* @param:      	void
* @retval:     	void
* @details:    	根据当前电机ID（motor_id），设置对应电机的参数。
*               调用dm43x0_set函数设置指定电机的参数，以响应外部命令。
************************************************************************
**/
void ctrl_set(void)
{
	switch(motor_id)
	{
		case 1:
			// 设置Joint1的电机参数
			dm43x0_set(&motor[Joint1]);
			break;
		case 2:
			// 设置Joint2的电机参数
			dm43x0_set(&motor[Joint2]);
			break;
		case 3:
			// 设置Joint3的电机参数
			dm43x0_set(&motor[Joint3]);
		case 0x41:
			// 设置Joint4的电机参数
			dm43x0_set(&motor[Joint4]);
			break;
		case 0x51:
			// 设置Joint5的电机参数
			dm43x0_set(&motor[Joint5]);
			break;
		case 0x61:
			// 设置Joint6的电机参数
			dm43x0_set(&motor[Joint6]);
			break;
	}
}
/**
************************************************************************
* @brief:      	ctrl_clear_para: 清除电机参数函数
* @param:      	void
* @retval:     	void
* @details:    	根据当前电机ID（motor_id），清除对应电机的参数。
*               调用dm43x0_clear函数清除指定电机的参数，以响应外部命令。
************************************************************************
**/
void ctrl_clear_para(void)
{
	switch(motor_id)
	{
		case 1:
			// 清除Joint1的电机参数
			dm43x0_clear_para(&motor[Joint1]);
			break;
		case 2:
			// 清除Joint2的电机参数
			dm43x0_clear_para(&motor[Joint2]);
			break;
		case 3:
			// 清除Joint3的电机参数
			dm43x0_clear_para(&motor[Joint3]);
		case 0x41:
			// 清除Joint4的电机参数
			dm43x0_clear_para(&motor[Joint4]);
			break;
		case 0x51:
			// 清除Joint5的电机参数
			dm43x0_clear_para(&motor[Joint5]);
			break;
		case 0x61:
			// 清除Joint6的电机参数
			dm43x0_clear_para(&motor[Joint6]);
			break;
	}
}
/**
************************************************************************
* @brief:      	ctrl_clear_err: 清除电机错误信息
* @param:      	void
* @retval:     	void
* @details:    	根据当前电机ID（motor_id），清除对应电机的参数。
*               调用dm43x0_clear函数清除指定电机的参数，以响应外部命令。
************************************************************************
**/
void ctrl_clear_err(void)
{
	switch(motor_id)
	{
		case 1:
			// 清除Joint1的电机错误参数
			dm43x0_clear_err(&hcan1, &motor[Joint1]);
			break;
		case 2:
			// 清除Joint2的电机错误参数
			dm43x0_clear_err(&hcan1, &motor[Joint2]);
			break;
		case 3:
			// 清除Joint3的电机错误参数
			dm43x0_clear_err(&hcan1, &motor[Joint3]);
		case 0x41:
			// 清除Joint4的电机错误参数
			dm43x0_clear_err(&hcan1, &motor[Joint4]);
			break;
		case 0x51:
			// 清除Joint5的电机错误参数
			dm43x0_clear_err(&hcan1, &motor[Joint5]);
			break;
		case 0x61:
			// 清除Joint6的电机错误参数
			dm43x0_clear_err(&hcan1, &motor[Joint6]);
			break;
	}
}

/**
************************************************************************
* @brief:      	ctrl_send: 发送电机控制命令函数
* @param:      	void
* @retval:     	void
* @details:    	根据当前电机ID（motor_id），向对应电机发送控制命令。
*               调用dm43x0_ctrl_send函数向指定电机发送控制命令，以响应外部命令。
************************************************************************
**/
void ctrl_send(void)
{
			 // 向Joint1发送控制命令
			dm43x0_ctrl_send(&hcan1, &motor[Joint1]);
			 // 向Joint2发送控制命令
			dm43x0_ctrl_send(&hcan1, &motor[Joint2]);
			HAL_Delay(1);
			 // 向Joint3发送控制命令
			dm43x0_ctrl_send(&hcan1, &motor[Joint3]);
			 // 向Joint4发送控制命令
			dm43x0_ctrl_send(&hcan1, &motor[Joint4]);
			HAL_Delay(1);
			 // 向Joint5发送控制命令
			dm43x0_ctrl_send(&hcan1, &motor[Joint5]);
			 // 向Joint6发送控制命令
			dm43x0_ctrl_send(&hcan1, &motor[Joint6]);
}
/**
************************************************************************
* @brief:      	ctrl_send: 设置电机零点命令函数
* @param:      	void
* @retval:     	void
* @details:    	根据当前电机ID（motor_id），向对应电机发送控制命令。
*               调用dm43x0_ctrl_send函数向指定电机发送控制命令，以响应外部命令。
************************************************************************
**/
void ctrl_pos_zero(void)
{
			 // 向Joint1发送控制命令
			save_pos_zero(&hcan1,motor[Joint1].id, motor[Joint1].ctrl.mode);
			 // 向Joint2发送控制命令
			save_pos_zero(&hcan1, motor[Joint2].id, motor[Joint2].ctrl.mode);
			HAL_Delay(1);
			 // 向Joint3发送控制命令
			save_pos_zero(&hcan1, motor[Joint3].id, motor[Joint3].ctrl.mode);
			 // 向Joint4发送控制命令
			save_pos_zero(&hcan1, motor[Joint4].id, motor[Joint4].ctrl.mode);
			HAL_Delay(1);
			 // 向Joint5发送控制命令
			save_pos_zero(&hcan1, motor[Joint5].id, motor[Joint5].ctrl.mode);
			 // 向Joint6发送控制命令
			save_pos_zero(&hcan1, motor[Joint6].id, motor[Joint6].ctrl.mode);
}


/**
************************************************************************
* @brief:      	Motor_total_control: 电机总控函数
* @param:      	void
* @retval:     	void
* @details:    	向对应电机发送控制命令。
*               调用dm43x0_ctrl_send函数向指定电机发送控制命令，以响应外部命令。
************************************************************************
**/
void Motor_total_control(void)
{
	switch(cmd_mode)
	{
		case 0: //失能
		{
			 for(uint8_t i=0; i<=5;i++)
		  {
				motor[i].start_flag=0;
	   	}
			 ctrl_enable();
		}
			break;
		case 1: //使能
		{
			for(uint8_t i=0; i<=5;i++)
		  {
				motor[i].start_flag=1;
	   	}
			 ctrl_enable();
		}
			break;
		case 2: //电机控制
			 
		   //velocity_limit();
			 angle_limit();
			 ctrl_send();
			break;
		case 3:
			//设置零点
		   ctrl_pos_zero();
		default: break;
	}
	if(haurt_heart_beat_info.work_state == OFFLINE)
	{
		cmd_mode = 0;
	}
}


/**
************************************************************************
* @brief:      	can1_rx_callback: CAN1接收回调函数
* @param:      	void
* @retval:     	void
* @details:    	处理CAN1接收中断回调，根据接收到的ID和数据，执行相应的处理。
*               当接收到ID为0时，调用dm43x0_fbdata函数更新Motor的反馈数据。
************************************************************************
**/
uint16_t rec_id;
	uint8_t rx_data[8] = {0};
void can1_rx_callback(void)
{
	
	canx_receive_data(&hcan1, &rec_id, rx_data);
	switch(rec_id)
	{
 		case 0x0011: 
				 dm43x0_fbdata(&motor[Joint1], rx_data); 
		     motor_heart_beat_info[Joint1].offline_cnt = 0;
		break;
		case 0x0012: 
				 dm43x0_fbdata(&motor[Joint2], rx_data); 
				  motor_heart_beat_info[Joint2].offline_cnt = 0;
		break;
		case 0x0013: 
				 dm43x0_fbdata(&motor[Joint3], rx_data); 
					 motor_heart_beat_info[Joint3].offline_cnt = 0;
		break;
		case 0x0014: 
				dm43x0_fbdata(&motor[Joint4], rx_data); 
				 motor_heart_beat_info[Joint4].offline_cnt = 0;
		break;	
		case 0x0015: 
				dm43x0_fbdata(&motor[Joint5], rx_data);
				 motor_heart_beat_info[Joint5].offline_cnt = 0;
		break;	
		case 0x0016: 
				dm43x0_fbdata(&motor[Joint6], rx_data); 
				 motor_heart_beat_info[Joint6].offline_cnt = 0;
		break;	
		
		default: break;
	}
}
/**
************************************************************************
* @brief:      	can1_rx_callback: CAN2接收回调函数
* @param:      	void
* @retval:     	void
* @details:    	处理CAN1接收中断回调，根据接收到的ID和数据，执行相应的处理。
*               当接收到ID为0时，调用dm43x0_fbdata函数更新Motor的反馈数据。
************************************************************************
**/
uint16_t rec_id;
void can2_rx_callback(void)
{
	
	uint8_t rx_data[8] = {0};
	canx_receive_data(&hcan2, &rec_id, rx_data);
	switch (rec_id)
	{
		
	}
}

