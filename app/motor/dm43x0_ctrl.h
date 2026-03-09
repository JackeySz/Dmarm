#ifndef __DM4310_CTRL_H__
#define __DM4310_CTRL_H__
#include "main.h"
#include "dm43x0_drv.h"

extern int8_t motor_id;

typedef enum
{
	Joint1,
	Joint2,
	Joint3,
	Joint4,
	Joint5,
	Joint6,
	num
} motor_num;

extern motor_t motor[num];
extern int8_t motor_id;
void dm43x0_motor_init(void);
void ctrl_enable(void);
void ctrl_set(void);
void ctrl_clear_para(void);
void ctrl_clear_err(void);
void ctrl_add(void);
void ctrl_minus(void);
void ctrl_send(void);
void ctrl_pos_zero(void);
void Motor_total_control(void);
#endif /* __DM4310_CTRL_H__ */

