#include "Control_task.h"


void control_task(void const * argument)
{
	  // 初始参数设定
	for(uint8_t i = 0; i <= Joint6; i++)
	{
    motor[i].ctrl.pos_set = 0;    // KP为0，此项无效
    motor[i].ctrl.vel_set = 0;   
    motor[i].ctrl.kp_set = 0.0f;   // 关闭位置环
    motor[i].ctrl.kd_set = 0.01f;   // 极小阻尼防止自激震荡
	}
	for(;;)
	{
		//imu_update();
		//rc_heart_beat(&rc_data_union);
		
		
//		arm_moveing_example();
//			
	  motor_control_task();
		Motor_total_control();
//		
//		usb_data_send();
		
		
		osDelay(2);
	}
}
