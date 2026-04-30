#ifndef _CONTROLLER_PROTOCAL_H__
#define _CONTROLLER_PROTOCAL_H__
#include "main.h"
#include "Motor_Control.h"
#include <string.h>
#include "dm43x0_ctrl.h"

typedef struct Dmarm_Command_struct
{
    uint8_t Cmd_Mode;       
    uint8_t Func_Mode;       
    uint8_t Joint[6];
}Dmarm_Info_t;

typedef enum{
   Gravity=0,
   Moveit,
   Test,
}Func_Mode_t;

typedef enum{
	 Disable=0,
   Enable,
   Start,
   Reset_Angle,
}Cmd_Mode_t;
typedef struct 
{
	char offline_cnt;
	char offline_max_cnt;
	char work_state;
}haurt_heart_beat_info_t;

void Dmarm_Info_Update();
void Controller_Cmd_Update(uint8_t *rxBuf);
void Haurt_Heart_Beat();
extern haurt_heart_beat_info_t haurt_heart_beat_info;
extern Dmarm_Info_t Dmarm_Info;
#endif