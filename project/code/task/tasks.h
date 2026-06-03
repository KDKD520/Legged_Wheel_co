#ifndef __TASKS_H
#define __TASKS_H



#include "utils/data_process.h"   //简单数据处理


//part_task  include
#include "part_task/ins_task.h"
#include "part_task/ips_task.h"
#include "part_task/mcu_uart_task.h"
#include "part_task/small_driver_uart_control.h"



//init
void vTask_init(void);
















//-------------------------------------------------------------------------------------------------------------------
//无线串口任务

//无线串口初始化任务
void vTask_wireless_uart_init(void);
//无线串口获取imu数据
void vTask_wireless_uart_imu_data(void);



#endif