/**
 * @file        Motor_Control.c
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        27-March-2024
 * @brief       
 **/

/* Includes ------------------------------------------------------------------*/
#include "Motor_Control.h"
#include <math.h>
pid_t PID_Position_Circle;
pid_t PID_Speed_Circle;
move_group_t move_group;

float target_angle = 0;
float motor_voltage = 0;
int16_t front_move = 0;
int16_t back_move = 1;

void abs_limit(float *a, float ABS_MAX){
	if(*a > ABS_MAX)
			*a = ABS_MAX;
	if(*a < -ABS_MAX)
			*a = -ABS_MAX;
}

float abs_function(float x)
{
	if(x < 0)  
	{
		x = -x;
	}
	return x;
}
	
/*
* @brief Pid初始化
*/
void Pid_Struct_Init(pid_t* pid, uint32_t Maxoutput, uint32_t Intergral_limit,
    float 	kp, 
    float 	ki, 
    float 	kd)
{
	pid->Integral_Limit = Intergral_limit;
	pid->MaxOutput = Maxoutput;
	pid->p = kp;
	pid->i = ki;
	pid->d = kd;
}

void Pid_Caculate(pid_t* pid, float measure, float target)
{
	pid->measure = measure;
	pid->target = target;
	pid->err[1] = pid->err[0];
  pid->err[0] = pid->target - pid->measure;
	
	pid->pout = pid->p * pid->err[0];
	pid->iout += pid->i * pid->err[0];
	pid->dout = pid->d * (pid->err[1] - pid->err[0]);
	
	abs_limit(&(pid->iout), pid->Integral_Limit);
	pid->pos_out = pid->pout + pid->iout + pid->dout ;
	abs_limit(&(pid->pos_out), pid->MaxOutput);
	pid->last_pos_out = pid->pos_out;
}

void Cascade_pid_Caculate(pid_t *outpid,pid_t *inpid,float out_measure,float in_measure,float target)
{
	/*目标值与测量值需要在外面给出*/
	pid_t *outPid = outpid;
	pid_t *inPid = inpid;

	outPid->target = target;
	outPid->measure = out_measure;
	inPid->measure = in_measure;
 
	// 外环PID	
	Pid_Caculate(outpid,outPid->measure,outPid->target);
	// 内环期望 = 外环输出
	inPid->target = outPid->pos_out;
	// 内环PID
	inPid->err[2] =  inPid->target - inPid->measure;
	
	Pid_Caculate(inpid,inPid->measure,inPid->target);
}



/**
************************************************************************
* @brief:      	angle_limit: 机械臂角度限制函数
* @param:      	void
* @retval:     	void
* @details:    	对各关节电机进行旋转角度限制     
		Joint1(数组0) J1  -2 to 2 rad  （-114°to 114°）（从上往下看顺时针方向角度减小，逆时针变大）
		Joint2(数组1) J2  0 to 2.5 rad （   0°to 143°） (0在J1线路方向 1在J1线路反方向)
		Joint3(数组2) J3  -3 to 0 rad  （-171°to   0°） (-3与J2方向同方向)
		Joint6(数组5) J4  -1.8 到 1.8  （-103°to 103°） (眼看着J6，顺时针方向角度减小，逆时针变大)
		Joint4(数组3) J5  -1.3到 1.3   （-74°to 74°） (与J2 J3的方向同方向)
		Joint5(数组4) J6  360
       
************************************************************************
**/
void angle_limit(void)
{
	if(motor[Joint1].ctrl.pos_set >= 2.0f)
	{
		motor[Joint1].ctrl.pos_set = 2.0f;
	}
	else if(motor[Joint1].ctrl.pos_set <= -2.0f)
	{
		motor[Joint1].ctrl.pos_set = -2.0f;
	}
	
	if(motor[Joint2].ctrl.pos_set >= 2.5f)
	{
		motor[Joint2].ctrl.pos_set = 2.5f;
	}
	else if(motor[Joint2].ctrl.pos_set <= 0.0f)
	{
		motor[Joint2].ctrl.pos_set = 0.0f;
	}
	
	if(motor[Joint3].ctrl.pos_set >= 0.0f)
	{
		motor[Joint3].ctrl.pos_set = 0.0f;
	}
	else if(motor[Joint3].ctrl.pos_set <= -3.0f)
	{
		motor[Joint3].ctrl.pos_set = -3.0f;
	}
	
	if(motor[Joint4].ctrl.pos_set >= 1.3f)
	{
		motor[Joint4].ctrl.pos_set = 1.3f;
	}
	else if(motor[Joint4].ctrl.pos_set <= -1.3f)
	{
		motor[Joint4].ctrl.pos_set = -1.3f;
	}
	
	if(motor[Joint5].ctrl.pos_set >= 3.14f)
	{
		motor[Joint5].ctrl.pos_set = 3.14f;
	}
	else if(motor[Joint5].ctrl.pos_set <= -3.14f)
	{
		motor[Joint5].ctrl.pos_set = -3.14f;
	}
	
	if(motor[Joint6].ctrl.pos_set >= 1.8f)
	{
		motor[Joint6].ctrl.pos_set = 1.8f;
	}
	else if(motor[Joint6].ctrl.pos_set <= -1.8f)
	{
		motor[Joint6].ctrl.pos_set = -1.8f;
	}
	
}


/**
************************************************************************
* @brief:      	velocity_limit: 机械臂角度限制函数
* @param:      	void
* @retval:     	void
* @details:    	对各关节电机进行旋转速度限制     
************************************************************************
**/
void velocity_limit(void)
{
	motor[Joint1].ctrl.vel_set = 0.4;
	motor[Joint2].ctrl.vel_set = 0.4;
	motor[Joint3].ctrl.vel_set = 0.4;
	motor[Joint4].ctrl.vel_set = 0.4;
	motor[Joint5].ctrl.vel_set = 0.4;
	motor[Joint6].ctrl.vel_set = 0.4;
}


void arm_moveing_example(void)
{
	static uint16_t cnt;
	uint8_t joint_finish_cnt;
	static char last_arm_moving_example_mode;
	
	if(!move_group.move_stop)
	{
		switch(move_group.move_cmd)
		{
			case 0:
			{
				motor[Joint1].ctrl.pos_set = 0;		
				motor[Joint2].ctrl.pos_set = 0;
				motor[Joint3].ctrl.pos_set = 0;
				motor[Joint4].ctrl.pos_set = 0;
				motor[Joint5].ctrl.pos_set = 0;
				motor[Joint6].ctrl.pos_set = 0;
			}
			break;
			
			case 1:
			{
				motor[Joint1].ctrl.pos_set = 1;
				motor[Joint2].ctrl.pos_set = 0.5;
				motor[Joint3].ctrl.pos_set = -1;
				motor[Joint4].ctrl.pos_set = 0.5;
				motor[Joint5].ctrl.pos_set = 1;
				motor[Joint6].ctrl.pos_set = 1;			
			}
			break;
			
			default: break;
		}
	}
	//动作命令突变检测
	if(move_group.move_cmd != last_arm_moving_example_mode)
	{
		move_group.move_excute_finished = 0;
		move_group.move_eccuting = 1;
	}
	last_arm_moving_example_mode = move_group.move_cmd;
	
	//判断动作是否完成
	if(move_group.move_eccuting)
	{
		for(int i = 0; i <= 5; i++)
		{  
			if(abs_function(motor[i].para.pos - motor[i].ctrl.pos_set) <= 0.02)
			{
				joint_finish_cnt++;
			}
			if(joint_finish_cnt == 5)
			{
				move_group.move_excute_finished = 1;
				move_group.move_eccuting = 0;			
			}
		}
		
	//与障碍物碰撞处理：1.回到原位置  2.静止不动
	
	for(int i = 0; i <= 5; i++)
	{
		if(motor[i].para.tor >= 1.4f )
		{
			cnt++;		
			if(cnt >= 30)
			{
				//1.回到初始位置
				//move_group.move_cmd = 0;
				//2.停留在原地
				for(int i = 0; i <= 5; i++)
				{
					motor[i].ctrl.pos_set = motor[i].para.pos;
				}
				move_group.move_stop = 1;
								
				cnt = 0;
			}
		}
	}
 }	
}



/**
************************************************************************
* @brief:      	single_joint_gravity_conpensation: 单关节重力补偿
* @param:      	angle_rad
* @details:       
************************************************************************
**/


/*  
motor_id 0x01(数组0) J1  -2 to 2 rad  （-114°to 114°）（从上往下看顺时针方向角度减小，逆时针变大）
motor_id 0x21(数组1) J2  0 to 2.5 rad （   0°to 143°） (0在J1线路方向 1在J1线路反方向)
motor_id 0x31(数组2) J3  -3 to 0 rad  （-171°to   0°） (-3与J2方向同方向)
motor_id 0x41(数组5) J4  -1.8 到 1.8  （-103°to 103°） (眼看着J6，顺时针方向角度减小，逆时针变大)
motor_id 0x51(数组3) J5  -1.3到 1.3   （-74°to 74°） (与J2 J3的方向同方向)
motor_id 0x61(数组4) J6  360
*/

// --- Joint5(测试)物理参数定义 ---
#define MASS            0.30f      // 连杆质量 (kg)
#define L_CENTER        0.06f      // 旋转中心到质心的距离 (m)
#define G               9.80665f  
#define MAX_TORQUE      1.5f      // 最大安全力矩 (Nm)
#define TORQUE_CONSTANT (MASS * G * L_CENTER) // 预计算常数

/**
 * @brief 计算重力补偿力矩
 * @param angle_rad 当前关节弧度 (假设 0rad 为水平位置)
 * @return float 目标前馈力矩
 */
float target_tau;
float cosf_1;
float single_joint_gravity_conpensation(float angle_rad) {
    // 基础公式：Tau = mgl * cos(theta)
	
   target_tau = - TORQUE_CONSTANT * cosf(angle_rad);

    // 安全限幅 (Saturate)
    if (target_tau > MAX_TORQUE) target_tau = MAX_TORQUE;
    if (target_tau < -MAX_TORQUE) target_tau = -MAX_TORQUE;

    return target_tau;
}

/**
************************************************************************
* @brief:      	multiple_joint_gravity_conpensation: 多关节重力补偿
* @param:      	q 弧度数组，索引对应电机ID (q[1], q[2], q[3], q[5], q[6], q[7])
* @details:      6轴重力补偿计算
************************************************************************
**/
// 长度单位转换为米 (L1-L5 原为厘米)
#define L2_M  0.250f
#define L3_M  0.200f
#define L4_M  0.06688f
#define L5_M  0.085f

#define M_BIG   0.362f  // 1, 2, 3号电机重量(kg)
#define M_SMALL 0.30f  // 4, 5, 6号电机重量(kg)
float tau_ff[6]; // 存储 ID 为 1,2,3,4,5,6的前馈力矩
float th2 ; 
float th3 ; 
float th5 ;
float lever_arm2 ;
float L_forearm;
void multiple_joint_gravity_compensation(float* q) {
    const float g = 9.80665f;

    // 1. 计算俯仰轴的绝对姿态角 (Radians)
    // 务必确认 q=0 时是否对应机械臂水平伸直姿态
     th2 = q[Joint2]; 
     th3 = q[Joint2] - q[Joint3] + 3.1415926f ; 
     th5 = q[Joint2] - q[Joint3] - q[Joint5] + 3.1415926f;

    // 2. 负载质量累加 (只算俯仰轴需要“扛”的重量)
    float mass_load_for_5 = M_SMALL;           // 关节5扛着电机6
    float mass_load_for_3 = M_SMALL + M_SMALL + M_SMALL; // 关节3扛着电机4, 5, 6
    float mass_load_for_2 = M_BIG + mass_load_for_3;    // 关节2扛着电机3, 4, 5, 6

    // 3. 逐轴计算力矩 (Nm)

    // --- 手腕/旋转轴 (不参与重力补偿) ---
    tau_ff[Joint1] = 0.0f;
    tau_ff[Joint4] = 0.0f;
    tau_ff[Joint6] = 0.0f;

    // --- 俯仰轴 (核心补偿逻辑) ---

    // 关节 5: 补偿电机 6。假设电机 6 中心到轴 5 距离 6cm (0.06m)
    tau_ff[Joint5] = mass_load_for_5 * g * 0.06f * cosf(th5);

    // 关节 3: 补偿电机 4 (在L3处) + 之后所有电机 (在L4末端)
    // 注意：电机 4 虽是旋转轴，但它的质量对关节 3 产生俯仰力矩
    float torque_m4 = M_SMALL * g * L3_M * cosf(th3);
    float torque_m56 = (M_SMALL + M_SMALL) * g * L4_M * cosf(th3);
    tau_ff[Joint3] = (torque_m4 + torque_m56);

    // 关节 2: 补偿电机 3 + 之后所有电机
    lever_arm2 = L2_M * cosf(th2);
    L_forearm = (L4_M+L3_M) * cosf(th3);
    // 关节 2 的力矩 = 电机 3 在 L2 末端的力矩 + 后续负载在 (L2投影 + L4投影) 处的力矩
    tau_ff[Joint2] = (M_BIG * g * lever_arm2) + (mass_load_for_3 * g * (lever_arm2 + L_forearm));

		// --- 旋转轴清零 ---
    tau_ff[Joint1] = 0; 
		tau_ff[Joint4] = 0; 
		tau_ff[Joint6] = 0;
    // 4. 安全限幅: t_max=1.5
    for(uint8_t i = 1; i <= 6; i++) 
		{
        // 如果电机安装方向导致补偿变阻力，请在此处 tau_ff[i] = -tau_ff[i]
        if (tau_ff[i] > MAX_TORQUE) tau_ff[i] = MAX_TORQUE;
        else if (tau_ff[i] < -MAX_TORQUE) tau_ff[i] = -MAX_TORQUE;
    }
}



float six_axis_angle[6];
void motor_control_task(void) {
   
    
		for(uint8_t i = 0; i <= Joint6; i++)
		{
			six_axis_angle[i] = motor[i].para.pos;
		}
    // 2. 实时计算重力补偿力矩
	
	  multiple_joint_gravity_compensation(six_axis_angle);
		motor[Joint2].ctrl.tor_set = tau_ff[Joint2];
		motor[Joint3].ctrl.tor_set = tau_ff[Joint3];
	  motor[Joint5].ctrl.tor_set = tau_ff[Joint5];
    //motor[Joint5].ctrl.tor_set = single_joint_gravity_conpensation(motor[Joint5].para.pos);

}








