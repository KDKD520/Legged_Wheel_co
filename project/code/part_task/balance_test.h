#ifndef __BALANCE_TEST_H
#define __BALANCE_TEST_H


#include "module/imu_posture.h"
#include "module/imu_posture_kalman_filter.h"
#include "small_driver_uart_control.h"
#include "ips_task.h"

typedef struct{
    float K_pitch;
    float K_speed;
    float K_turn;
    float K_pitch_gyro;
    float K_posture;

    float zero_pitch;

    float K_pitch_1;
    float K_pitch_d;
    float posture;
    float target_posture;

    
    float K_pitch_gyro_d;
    float pitch_last_error_1;
    float pitch_last_error_2;
    float pitch_gyro_last_error_1;
    float pitch_gyro_last_error_2;

    int16_t zero_duty;

    float target_pitch1;
    float target_pitch2;

    float current_speed1;
    float current_speed2;

    float idle_speed_limit_factor;     //空载速度限幅系数

    PidControl_Handle pitch_pid_struct;   //角度环pid,主要用pd

    float bias_value;   //控制前进后退
    float target_speed;
    float target_gz;
}BalanceControlStruct;
extern BalanceControlStruct debug_struct_pid;
extern int16_t duty_output_1;
extern int16_t duty_output_2;
void vPartTask_balance_control(void);


void balance_stop(void);
void balance_param_first_set(void);
void balance_param_set_and_pitch_zero(void);







#endif
