#ifndef __IPS_TASK_H
#define __IPS_TASK_H


#include <stdint.h>

//说明 数据显示函数初始化
void vPartTask_show_init(void);
//说明 数据显示函数
void vPartTask_show_imu_all(void);
void vPartTask_show_imu_raw(void);
void vPartTask_show_imu_posture(void);
void vPartTask_show_debug(void);
void vPartTask_show_ecu_pid(void);
void vPartTask_show_remote_channel_data(void);


extern uint8_t remote_mode; //0：自动模式 1：遥控模式
extern uint8_t remote_disconnection_flag; //>0代表断联






#endif