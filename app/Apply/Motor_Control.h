/**
 * @file        Motor_Control.h
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        27-March-2024
 * @brief       
 */
 /* Includes ------------------------------------------------------------------*/
 #ifndef _MOTOR_CONTROL_
 #define _MOTOR_CONTROL_
 /* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dm43x0_ctrl.h"
#include <stdlib.h>
#include <math.h>
#include "dm43x0_drv.h"
#include "controller_protocal.h"
#define MOTOR_START_POSITION 4000   //1535
#define MOTOR_END_POSITION   7853   //7853

typedef enum{
	OFFLINE = 0,
	ONLINE = 1,
}Dev_Statu_t;

typedef struct 
{
	  float p;
    float i;
    float d;

    float target;				
    float measure;			
    float err[3];				
	   
    float pout;						
    float iout;							
    float dout;						
	  
    float pos_out;						
    float last_pos_out;				

    float last_delta_out;
    
	  float max_err;
	  float deadband;				
		float MaxOutput;				
    float Integral_Limit;		
}pid_t;
 
typedef struct 
{
	char move_cmd;
	char move_excute_finished;
	char move_eccuting;
	char move_stop;
}move_group_t;

typedef struct 
{
	char offline_cnt;
	char offline_max_cnt;
	char work_state;
}motor_heart_beat_info_t;

void Pid_Struct_Init(pid_t* pid, float Maxoutput[6], float Intergral_limit[6],
    float 	kp[6], 
    float 	ki[6], 
    float 	kd[6]);
	
void Pid_Caculate(pid_t* pid, float measure, float target);
void Cascade_pid_Caculate(pid_t *outpid,pid_t *inpid,float out_measure,float in_measure,float target);
void motor_heart_beat();
void arm_moveing_example(void);
void angle_limit(void);	
void velocity_limit(void);
void motor_control_task(void);
void Arm_Pid_Init(void);
void Arm_Tor_Control();
extern uint8_t cmd_mode;   // 电机总控标志位 0 使能/失能模式  1 电机控制模式
extern motor_heart_beat_info_t motor_heart_beat_info[6];
#endif
