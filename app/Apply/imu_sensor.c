/* Includes ------------------------------------------------------------------*/
#include "imu_sensor.h"

#include "bmi_EKF.h"
void imu_init();
void imu_update();

static void InitQuaternion(float *init_q4);
static float Sqrt(float x);

#define abs(x) (x > 0)?x:(-x)

static float Lowpass(float X_n, float X_n_1,float alpha)
{
	X_n = alpha * X_n + (1 - alpha) * X_n_1;
	return X_n;
}

imu_work_state_t imu_work_state;
imu_info_t		imu_info;


float imu_read[3];
uint8_t init_cnt = 200;
/**
 * @brief  imu初始化
 */
void imu_init()
{
	uint32_t tickstart = HAL_GetTick();


	imu_work_state.init_code = BMI088_init();

	while(imu_work_state.init_code)
	{
		if (++imu_work_state.err_cnt == init_cnt)
		{
			__set_FAULTMASK(1); 
			NVIC_SystemReset();
			break;
		}
       imu_work_state.err_code = IMU_INIT_ERR;
       imu_work_state.init_code = BMI088_init();
	}	

	

		/* EKF初始化 */
		transform_init(&EKFgim_trans);
		// float init_quaternion[4] = {0.999019921, -0.0315267481, -0.0310692526};
		float init_quaternion[4] = {0};
		InitQuaternion(init_quaternion);
		IMU_QuaternionEKF_Init(init_quaternion, 5, 0.01, 100000, 0.9996);

		
		imu_work_state.err_code = IMU_NONE_ERR;
	  imu_info.offset_info.gx_offset = 0.f;
		imu_info.offset_info.gy_offset = 0.f;
		imu_info.offset_info.gz_offset = 0.f;
	

	
}




ave_filter_t imu_pitch_dif_speed_ave_filter;
ave_filter_t imu_roll_dif_speed_ave_filter;
ave_filter_t imu_yaw_dif_speed_ave_filter;

/* 临时变量 */
static float pitch, roll, yaw;
static float gyrox, gyroy, gyroz;
static float accx, accy, accz;
static float gyrox_, gyroy_, gyroz_;
static float accx_, accy_, accz_;
static float gyro[3], accel[3], temp;
static int16_t imu_cnt = 0;

// 采样时间
static float imu_dt;
static uint32_t imu_tick_now, imu_tick_last;

void imu_update()
{
	
	/* 获取陀螺仪数据 */
	BMI088_read(gyro, accel, &temp);
	
	imu_info.raw_info.acc_x = accel[0];
	imu_info.raw_info.acc_y = accel[1];
	imu_info.raw_info.acc_z = accel[2];
	imu_info.raw_info.gyro_x = gyro[0];
	imu_info.raw_info.gyro_y = gyro[1];
	imu_info.raw_info.gyro_z = gyro[2];
	
	/* 坐标系变换 */
	Vector_Transform(gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2],\
	                 &gyrox, &gyroy, &gyroz, &accx, &accy, &accz);
	
	
	/* 原始数据低通滤波 */
	gyrox_ = Lowpass(gyrox_, gyrox, 1);
	gyroy_ = Lowpass(gyroy_, gyroy, 0.2);
	gyroz_ = Lowpass(gyroz_, gyroz, 0.2);
	accx_ = Lowpass(accx_, accx, 0.8);
	accy_ = Lowpass(accy_, accy, 0.2);
	accz_ = Lowpass(accz_, accz, 0.2);
	
	/* 解算陀螺仪数据 */


	// TODO: ins 替换为 imu
	// 采样时间
	imu_tick_now = bmi2_micros();
	if(imu_tick_last == 0) // 第一次特殊处理
	{
		imu_tick_last = imu_tick_now - 1000; // 间隔1ms
	}
	imu_dt = (imu_tick_now - imu_tick_last) * 0.000001f; // us to s
	imu_tick_last = imu_tick_now;

    // 核心函数,EKF更新四元数
	IMU_QuaternionEKF_Update(gyrox_, gyroy_, gyroz_, accx_, accy_, accz_, imu_dt);

	imu_info.base_info.yaw = QEKF_INS.Yaw;
	imu_info.base_info.pitch = QEKF_INS.Pitch;
	imu_info.base_info.roll = QEKF_INS.Roll;
	imu_info.base_info.yaw_total_angle = QEKF_INS.YawTotalAngle;

	/* 获取世界坐标系的加速度 */						 
	pitch = imu_info.base_info.pitch, roll = imu_info.base_info.roll, yaw = imu_info.base_info.yaw;
	BMI_Get_Acceleration(pitch, roll, yaw,\
											 accx_, accy_, accz_,\
											 &imu_info.base_info.accx, &imu_info.base_info.accy, &imu_info.base_info.accz);
	
	/* 计算陀螺仪数据 */
	//pitch
	imu_info.base_info.rate_pitch = gyroy_ / (double)0.017453;
	imu_info.base_info.ave_rate_pitch = ave_fil_update(&imu_pitch_dif_speed_ave_filter, imu_info.base_info.rate_pitch, 3);
	
	//roll
	imu_info.base_info.rate_roll = gyrox_ / (double)0.017453;
	imu_info.base_info.ave_rate_roll = ave_fil_update(&imu_roll_dif_speed_ave_filter, imu_info.base_info.rate_roll, 3);
	
	//yaw
	imu_info.base_info.rate_yaw = gyroz_ / (double)0.017453;
	imu_info.base_info.ave_rate_yaw = ave_fil_update(&imu_yaw_dif_speed_ave_filter, imu_info.base_info.rate_yaw, 3);
	
	
	/* imu读取数据判断  */
	if ((accel[0] == 0) && (accel[1] == 0) && (accel[2] == 0) \
		 && (gyro[0] == 0) && (gyro[1] == 0) && (gyro[2]== 0))
	{
		if(++imu_work_state.err_cnt >= 100)
		{
			imu_work_state.err_code = IMU_DATA_ERR;
			imu_work_state.err_cnt = 100;
		}
	}

    /* imu获取温度 */
    imu_info.base_info.temperature = temp;

}

// 使用加速度计的数据初始化Roll和Pitch,而Yaw置0,这样可以避免在初始时候的姿态估计误差
static void InitQuaternion(float *init_q4)
{
    float acc_sum[3] = {0};
	float gyro[3], acc_init[3], temp;

    // 读取100次加速度计数据,取平均值作为初始值
    for (uint8_t i = 0; i < 100; ++i)
    {
        BMI088_read(gyro, acc_init, &temp);
        acc_sum[0] += acc_init[0];
        acc_sum[1] += acc_init[1];
        acc_sum[2] += acc_init[2];
        BMI088_delay_ms(1);
    }
    for (uint8_t i = 0; i < 3; ++i)
        acc_init[i] = acc_sum[i]/100;
		float pitch = atan2(-acc_init[0], Sqrt(acc_init[1] * acc_init[1] + acc_init[2] * acc_init[2]));
		float roll = atan2(acc_init[1], acc_init[2]);
		
		float half_pitch = pitch / 2.0f;
    float half_roll = roll / 2.0f;

    init_q4[0] = cos(half_pitch) * cos(half_roll);
    init_q4[1] = sin(half_pitch) * cos(half_roll);
    init_q4[2] = cos(half_pitch) * sin(half_roll);
    init_q4[3] = sin(half_pitch) * sin(half_roll);
}

// 快速开方
static float Sqrt(float x)
{
    float y;
    float delta;
    float maxError;

    if (x <= 0)
    {
        return 0;
    }

    // initial guess
    y = x / 2;

    // refine
    maxError = x * 0.001f;

    do
    {
        delta = (y * y) - x;
        y -= delta / (2 * y);
    } while (delta > maxError || delta < -maxError);

    return y;
}





