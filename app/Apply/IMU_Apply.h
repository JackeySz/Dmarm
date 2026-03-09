#ifndef _IMU_APPLY_H_
#define _IMU_APPLY_H_

#include "BMI088driver.h"

typedef struct
{
	float gyro[3];    //角速度
	float	accel[3];		//加速度
	float temp;
}imu_info_t;

#endif