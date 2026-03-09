#include"rc.h"
#include <string.h> 

rc_data_union_t rc_data_union;


/**
 *	@brief	RC init
 */
void rc_init(void)
{
	rc_data_union.data.offline_max_cnt = 80;
	rc_data_union.data.ch_0 = 0;
	rc_data_union.data.ch_1 = 0;
	rc_data_union.data.ch_2 = 0;
	rc_data_union.data.ch_3 = 0;
	rc_data_union.data.fn_1 = 0;
	rc_data_union.data.fn_2 = 0;
	rc_data_union.data.mode_sw = 1;
	rc_data_union.data.pause = 0;
	rc_data_union.data.trigger = 0;
	rc_data_union.data.wheel = 0;
	
	rc_data_union.data.mouse_left = 0;
	rc_data_union.data.mouse_middle = 0;
	rc_data_union.data.mouse_right = 0;
	rc_data_union.data.mouse_x = 0;
	rc_data_union.data.mouse_y = 0;
	rc_data_union.data.mouse_z = 0;
	rc_data_union.data.key.key_code = 0;
	rc_data_union.data.rc_unLock = 0;
		
}

/**
 *	@brief	Detecting if rc is keeping reset state
 */
bool RC_IsChannelReset(void)
{
	if((DeathZoom(rc_data_union.data.ch_0, 0, 1) == 0) && 
		 (DeathZoom(rc_data_union.data.ch_1, 0, 1) == 0) && 
		 (DeathZoom(rc_data_union.data.ch_2, 0, 1) == 0) && 
		 (DeathZoom(rc_data_union.data.ch_3, 0, 1) == 0)   )	
	{
		return true;
	}
	return false;		
}

/**
 *	@brief	Update rc data
 */
void rc_update(rc_data_union_t* rc_data_union ,uint8_t *rxBuf)
{
	
	memcpy(rc_data_union->raw, rxBuf, 2);
	if (rc_data_union->data.sof_1 == 0xA9 && rc_data_union->data.sof_2 == 0x53) 
	{		
			memcpy(rc_data_union->raw, rxBuf, 21);
      rc_data_union->data.ch_0 -=1024;
			rc_data_union->data.ch_1 -=1024;
			rc_data_union->data.ch_2 -=1024;
			rc_data_union->data.ch_3 -=1024;
		  rc_data_union->data.wheel -=1024;	
		
		  rc_data_union->data.offline_cnt = 0;
			if(RC_IsChannelReset())
			{
				rc_data_union->data.rc_unLock = 1;
			}

			if(!rc_data_union->data.rc_unLock)
			{
				rc_init();
			}
  }
}



/**
 *	@brief	rc_heart_beat
 */
void rc_heart_beat(rc_data_union_t* rc_data_union)
{
	
	rc_data_union_t* rc_data_info = rc_data_union;

	rc_data_info->data.offline_cnt++;
	if(rc_data_info->data.offline_cnt > rc_data_info->data.offline_max_cnt)
	{
		rc_data_info->data.offline_cnt =rc_data_info->data.offline_max_cnt;
		rc_data_union->data.work_state = DEV_OFFLINE;
		rc_init(); 
	} 
	else //每次接收成功就清空计数
	{
		/* 离线->在线 */
		if(rc_data_union->data.work_state == DEV_OFFLINE)
		{
			rc_data_union->data.work_state = DEV_ONLINE;
			rc_init(); 
		}
	}
}	