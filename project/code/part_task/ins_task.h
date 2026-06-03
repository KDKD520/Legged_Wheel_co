#ifndef __INS_TASK_H
#define __INS_TASK_H


#include "module/imu_posture.h"       //获取姿态角
#include "module/imu_posture_kalman_filter.h"
#include "driver/self_driver_exti.h"   //逐飞库外部中断改进



typedef struct{
    float x_posture;
    float y_posture;

    float x_coordinate;     //结合车头方向的调整
    float y_coordinate;
}Coordinate;

//说明 IMU任务初始化函数
//    在上电后获取之前校验的数值
void vPartTask_Imu_Init(void);
//说明 imu姿态解算
void vPartTask_Imu_Posture_Resolve(void);
//校验
void vPartTask_Imu_calibration(void);


extern Coordinate coordinate;

#endif