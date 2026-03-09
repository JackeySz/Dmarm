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
#include "dm43x0_drv.h"
#define MOTOR_START_POSITION 4000   //1535
#define MOTOR_END_POSITION   7853   //7853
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
		uint32_t MaxOutput;				
    uint32_t Integral_Limit;		
}pid_t;
 
typedef struct 
{
	char move_cmd;
	char move_excute_finished;
	char move_eccuting;
	char move_stop;
}move_group_t;

void Pid_Struct_Init(
    pid_t* pid,
    uint32_t Maxoutput,
    uint32_t Intergral_limit,
    float 	kp, 
    float 	ki, 
    float 	kd);
	
void Pid_Caculate(pid_t* pid, float measure, float target);
void Cascade_pid_Caculate(pid_t *outpid,pid_t *inpid,float out_measure,float in_measure,float target);
void arm_moveing_example(void);
void angle_limit(void);	
void velocity_limit(void);
void motor_control_task(void);
#endif
