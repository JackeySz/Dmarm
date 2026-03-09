#ifndef _RC_H_
#define _RC_H_
#include "main.h"
#include "crc.h"
#include "stdbool.h"
#include "self_math.h"

typedef enum{
	DEV_OFFLINE=0,
	DEV_ONLINE
	
}dev_work_state_t;

#define     RC_ONLINE             (rc_data_union.data.work_state == DEV_ONLINE)
#define     RC_OFFLINE            (rc_data_union.data.work_state == DEV_OFFLINE)
#define			CH2_VALUE			        (rc_data_union.data.ch2)
#define			CH3_VALUE							(rc_data_union.data.ch3)
#define			CH0_VALUE							(rc_data_union.data.ch0)
#define			CH1_VALUE							(rc_data_union.data.ch1)
#define			TW_VALUE							(rc_data_union.data.wheel)
#define			FN1_VALUE							(rc_data_union.data.fn_1)
#define			FN2_VALUE							(rc_data_union.data.fn_2)
#define			PSUSE_VALUE						(rc_data_union.data.pause)
#define			TRIGGER_VALUE					(rc_data_union.data.trigger)

#define			CH2_VALUE_K						(rc_data_union.data.Ch_simulate[2])
#define			CH3_VALUE_K						(rc_data_union.data.Ch_simulate[3])
#define			CH0_VALUE_K						(rc_data_union.data.Ch_simulate[0])
#define			CH1_VALUE_K						(rc_data_union.data.Ch_simulate[1])


#define     SW_LEFT      			  	(rc_data_union.data.mode_sw == 0)
#define     SW_MID    				    (rc_data_union.data.mode_sw == 1)
#define     SW_RIGHT   				    (rc_data_union.data.mode_sw == 2)

#define 		KEY_W                 rc_data_union.data.key.bit.W		
#define 		KEY_S                 rc_data_union.data.key.bit.S		
#define 		KEY_A                 rc_data_union.data.key.bit.A		
#define 		KEY_D                 rc_data_union.data.key.bit.D	
#define 		KEY_SHIFT             rc_data_union.data.key.bit.SHIFT	
#define 		KEY_CTRL              rc_data_union.data.key.bit.CTRL		
#define 		KEY_Q                 rc_data_union.data.key.bit.Q		
#define 		KEY_E                 rc_data_union.data.key.bit.E		
#define 		KEY_R                 rc_data_union.data.key.bit.R		
#define 		KEY_F                 rc_data_union.data.key.bit.F		
#define 		KEY_G                 rc_data_union.data.key.bit.G		
#define 		KEY_Z                 rc_data_union.data.key.bit.Z		
#define 		KEY_X                 rc_data_union.data.key.bit.X		
#define 		KEY_C                 rc_data_union.data.key.bit.C		
#define 		KEY_V                 rc_data_union.data.key.bit.V		
#define 		KEY_B                 rc_data_union.data.key.bit.B		

#define KEY_ALL_CODE              rc_data_union.data.key.key_code




typedef __packed struct
{
    uint8_t sof_1; 		 		      //0xA9
    uint8_t sof_2; 				      //0x53
		int32_t  ch_0:11;  		      //The horizontal direction of the right joystick  Min:364; Mid:1024; Max:1684
    int32_t  ch_1:11;           //The vertical direction of the right joystick		 Min:364; Mid:1024; Max:1684
    int32_t  ch_2:11;           //The vertical direction of the left joystick		 Min:364; Mid:1024; Max:1684
    int32_t  ch_3:11;           //The horizontal direction of the left joystick   Min:364; Mid:1024; Max:1684
	  uint32_t  mode_sw:2;        // C:0; N:1 S:2
		uint32_t  pause:1;          //Unpress:0   Press:1
		uint32_t  fn_1:1;           //Customization-left Unpress:0   Press:1
    uint32_t  fn_2:1;			      //Customization-right Unpress:0   Press:1
		int32_t  wheel:11;		      //Min:364; Mid:1024; Max:1684
    uint32_t trigger:1;         //Unpress:0   Press:1
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t mouse_left:2;
    uint8_t mouse_right:2;
    uint8_t mouse_middle:2;
	  __packed union{
			 uint16_t key_code;
			__packed struct{
				uint16_t W : 1;
				uint16_t S : 1;
				uint16_t A : 1;
				uint16_t D : 1;
				uint16_t SHIFT : 1;
				uint16_t CTRL : 1;
				uint16_t Q : 1;
				uint16_t E : 1;
				uint16_t R : 1;
				uint16_t F : 1;
				uint16_t G : 1;
				uint16_t Z : 1;
				uint16_t X : 1;
				uint16_t C : 1;
				uint16_t V : 1;
				uint16_t B : 1;
			}bit;
		}key;
    uint16_t crc16;

		float Ch_simulate[4];	           /*Key simulate RC*/
		int16_t		offline_cnt;
		int16_t		offline_max_cnt;
		dev_work_state_t work_state;
		uint8_t rc_unLock;
}rc_data_t;

typedef union {
    rc_data_t data;
    uint8_t raw[21];
} rc_data_union_t;


extern rc_data_union_t rc_data_union;
void rc_update(rc_data_union_t* rc_data_union ,uint8_t *rxBuf);
bool RC_IsChannelReset(void);
void rc_heart_beat(rc_data_union_t* rc_data_union);
void rc_init(void);
#endif