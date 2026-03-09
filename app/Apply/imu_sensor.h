#ifndef __IMU_H
#define __IMU_H


#include "BMI088driver.h"
#include "BMI088reg.h"
#include "BMI088Middleware.h"
#include "ave_filter.h"
/* Exported constants --------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
#define IMU_Set_PWM(x) TIM10_Set_PWM(x) 
/* Exported types ------------------------------------------------------------*/
typedef enum{
  IMU_NONE_ERR,
  IMU_TYPE_ERR,
  IMU_ID_ERR,
  IMU_INIT_ERR,
  IMU_DATA_ERR,
  IMU_DATA_CALI,
} imu_err_e;


typedef struct work_state_struct {
	imu_err_e	       err_code;
	
	uint8_t		err_cnt;
	int8_t		init_code;
	uint8_t		cali_end;
} imu_work_state_t;



typedef struct{
	float acc_x;
	float acc_y;
	float acc_z;
	
	float gyro_x;
	float gyro_y;
	float gyro_z;	

}	raw_info_t;

typedef struct{
	float accx;
	float accy;
	float accz;
	
	float yaw;
	float pitch;
	float roll;
	float yaw_total_angle;
	
	float rate_yaw;
	float rate_pitch;
	float rate_roll;	
	
	float ave_rate_yaw;
	float ave_rate_pitch;	
	float ave_rate_roll;

    float temperature;

}	base_info_t;

typedef struct{
	float gx_offset;
	float gy_offset;
	float gz_offset;	
}	offset_info_t;

typedef struct imu_info_struct {

	raw_info_t  	raw_info;
	base_info_t 	base_info;
	offset_info_t	offset_info;
	
	uint8_t		    init_flag;

} imu_info_t;



extern void imu_init();
extern void imu_update();
/* Exported functions --------------------------------------------------------*/

#endif
