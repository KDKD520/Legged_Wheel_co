#include "balance_test.h"
#include "task/schedule.h"
#include "part_task/mcu_uart_task.h"
//imu.pitch
//imu.roll
//imu.yaw
int16_t duty_1 = 0;
int16_t duty_2 = 0;
int16_t duty_output_1 = 0;
int16_t duty_output_2 = 0;
BalanceControlStruct debug_struct_pid = {
    0, 0.8, 0, 8.0,
    .idle_speed_limit_factor = 1.0f
};//>初始参数，后续通过串口调试修改
PidControl_Handle pitch_pid_1 =
{
    .initialize_flag = 1,
    .derivative_limit = 100,
    
    .Kd = 0.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .output_limit = 9000,
};
PidControl_Handle pitch_pid_2 =
{
    .initialize_flag = 1,
    .derivative_limit = 100,
    
    .Kd = 0.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .output_limit = 9000,
};
PidControl_Handle pitch_gyro_1 =
{
    .initialize_flag = 1,
    .derivative_limit = 100,
    
    .Kd = 0.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .output_limit = 4500,
};
PidControl_Handle pitch_gyro_2 =
{
    .initialize_flag = 1,
    .derivative_limit = 100,
    
    .Kd = 0.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .output_limit = 4500,
};


float K_pitch = 350;
float K_speed = 0.8;
float K_turn = 100;

float turn = 0;
float target_pitch = 0;
float current_speed = 0;
float output_left = 0;
float output_right = 0;
void vPartTask_balance_control_init(void)//已经在其他地方初始化，后续修改
{
    small_driver_uart_init();
}
//>自稳定1， 最简单 可用于算K_pitch
static void balance_control_hold(void) 
{
    duty_1 = (int16_t)(K_pitch * (0 - imu.pitch));
    duty_1 = constrain_in16_t(duty_1, -5000, 5000);
    small_driver_set_duty(-duty_1, duty_1);
}

//限制4000以内，容易失控
//>自稳定2， 加入减速倾角 可用于算K_speed
static void balance_control_hold2(void)
{
    float current_speed_angle = (motor_value.receive_left_speed_data - motor_value.receive_right_speed_data) / 2.0f;
    current_speed = current_speed_angle * 0.042;//>转速拟合成速度 目前半径0.04m, 2*pi*0.04/60=0.042
    target_pitch = K_speed * (0 - current_speed);

    duty_1 = (int16_t)(K_pitch * (target_pitch - imu.pitch));

    duty_1 = constrain_in16_t(duty_1, -1000, 1000);
    small_driver_set_duty(-duty_1, duty_1);
}







//float zero_pitch = 8.5f; //>电机安装倾斜导致的静态平衡点偏移，后续通过调试修改
//>自稳定2.1， 两个轮分别控制
static void balance_control_hold2_up(void)
{
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;

    //>转速拟合成速度 目前半径0.04m, 2*pi*0.04m/60min = 0.042

    debug_struct_pid.target_pitch1 = debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed1);
    debug_struct_pid.target_pitch2 = debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed2);

    //>倾角限幅10度以内（相对于）zero_pitch
    debug_struct_pid.target_pitch1 = constrain_float(debug_struct_pid.target_pitch1, - 10.0f, 10.0f);
    debug_struct_pid.target_pitch2 = constrain_float(debug_struct_pid.target_pitch2, - 10.0f, 10.0f);
    
    //debug_struct_pid.K_pitch_1 = debug_struct_pid.K_pitch * 2.0 /(1 + 0.10 * fabsf(debug_struct_pid.zero_pitch + /*target_pitch_1*/ 0 - imu.pitch));
    //if(fabsf(debug_struct_pid.zero_pitch + /*target_pitch_1*/ 0 - imu.pitch) >= 10) debug_struct_pid.K_pitch_1 = debug_struct_pid.K_pitch;


    //>后续改用pid
    debug_struct_pid.K_pitch_1 = debug_struct_pid.K_pitch;
    //duty_1 = (int16_t)(debug_struct_pid.K_pitch_1 * (debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch1 - imu.pitch));
    //duty_2 = (int16_t)(debug_struct_pid.K_pitch_1 * (debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch2 - imu.pitch));
    //加入d环
    float pitch_error_1 = debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch1 - imu.pitch;
    float pitch_error_2 = debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch2 - imu.pitch;
    float pitch_gyro_error_1 = (0 - imu.gy);
    float pitch_gyro_error_2 = (0 - imu.gy);

    //角度pd环
    duty_1 = (int16_t)(debug_struct_pid.K_pitch_1 * (debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch1 - imu.pitch) + debug_struct_pid.K_pitch_d * (pitch_error_1 - debug_struct_pid.pitch_last_error_1) / 0.010f - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_pitch_gyro_d * (pitch_gyro_error_1 - debug_struct_pid.pitch_gyro_last_error_1) / 0.010f + debug_struct_pid.bias_value);//10ms一次
    duty_2 = (int16_t)(debug_struct_pid.K_pitch_1 * (debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch2 - imu.pitch) + debug_struct_pid.K_pitch_d * (pitch_error_2 - debug_struct_pid.pitch_last_error_2) / 0.010f - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_pitch_gyro_d * (pitch_gyro_error_2 - debug_struct_pid.pitch_gyro_last_error_2) / 0.010f + debug_struct_pid.bias_value);//10ms一次

    debug_struct_pid.pitch_last_error_1 = pitch_error_1;
    debug_struct_pid.pitch_last_error_2 = pitch_error_2;
    debug_struct_pid.pitch_gyro_last_error_1 = pitch_gyro_error_1;
    debug_struct_pid.pitch_gyro_last_error_2 = pitch_gyro_error_2;
  
    

    if(duty_1 > 0 ) duty_output_1 = duty_1 + debug_struct_pid.zero_duty;
    else duty_output_1 = duty_1 - debug_struct_pid.zero_duty;
    if(duty_2 > 0 ) duty_output_2 = duty_2 + debug_struct_pid.zero_duty;
    else duty_output_2 = duty_2 - debug_struct_pid.zero_duty;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 0.63f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    
    
    //输出限幅
    duty_output_1 = constrain_in16_t(duty_output_1, -8000, 8000);
    duty_output_2 = constrain_in16_t(duty_output_2, -8000, 8000);


    
    if(imu.pitch - debug_struct_pid.zero_pitch >= 25.0f || imu.pitch - debug_struct_pid.zero_pitch <= -25.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}
//*方向说明：右手定则 四指沿电机旋转方向，拇指指向磁编码器



//float zero_pitch = 8.5f; //>电机安装倾斜导致的静态平衡点偏移，后续通过调试修改
//>自稳定2.1， 两个轮分别控制
static void balance_control_hold2_up_2(void)
{
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;

    //>转速拟合成速度 目前半径0.04m, 2*pi*0.04m/60min = 0.042

    debug_struct_pid.target_pitch1 = debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed1);
    debug_struct_pid.target_pitch2 = debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed2);

    //>倾角限幅10度以内（相对于）zero_pitch
    debug_struct_pid.target_pitch1 = constrain_float(debug_struct_pid.target_pitch1, - 20.0f, 20.0f);
    debug_struct_pid.target_pitch2 = constrain_float(debug_struct_pid.target_pitch2, - 20.0f, 20.0f);
    
    //debug_struct_pid.K_pitch_1 = debug_struct_pid.K_pitch * 2.0 /(1 + 0.10 * fabsf(debug_struct_pid.zero_pitch + /*target_pitch_1*/ 0 - imu.pitch));
    //if(fabsf(debug_struct_pid.zero_pitch + /*target_pitch_1*/ 0 - imu.pitch) >= 10) debug_struct_pid.K_pitch_1 = debug_struct_pid.K_pitch;


    //>后续改用pid
    debug_struct_pid.K_pitch_1 = debug_struct_pid.K_pitch;
    //duty_1 = (int16_t)(debug_struct_pid.K_pitch_1 * (debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch1 - imu.pitch));
    //duty_2 = (int16_t)(debug_struct_pid.K_pitch_1 * (debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch2 - imu.pitch));
    //加入d环
    float pitch_error_1 = debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch1 - imu.pitch;
    float pitch_error_2 = debug_struct_pid.zero_pitch + debug_struct_pid.target_pitch2 - imu.pitch;
    float pitch_gyro_error_1 = (0 - imu.gy);
    float pitch_gyro_error_2 = (0 - imu.gy);

    //角度环PD
    pitch_pid_1.Kp = pitch_pid_2.Kp = debug_struct_pid.K_pitch_1;
    pitch_pid_1.Kd = pitch_pid_2.Kd = debug_struct_pid.K_pitch_d;
    pid_control_calculate(0.010f, pitch_error_1, &pitch_pid_1);
    pid_control_calculate(0.010f, pitch_error_2, &pitch_pid_2);
    //角速度环PD
    pitch_gyro_1.Kp = pitch_gyro_2.Kp = debug_struct_pid.K_pitch_gyro;
    pitch_gyro_1.Kd = pitch_gyro_2.Kd = debug_struct_pid.K_pitch_gyro_d;
    pid_control_calculate(0.010f, pitch_gyro_error_1, &pitch_gyro_1);
    pid_control_calculate(0.010f, pitch_gyro_error_2, &pitch_gyro_2);



    //输出
    duty_1 = (int16_t)(pitch_pid_1.output - pitch_gyro_1.output);//10ms一次
    duty_2 = (int16_t)(pitch_pid_2.output - pitch_gyro_2.output);//10ms一次
  
    if(duty_1 > 0 ) duty_output_1 = duty_1 + debug_struct_pid.zero_duty;
    else duty_output_1 = duty_1 - debug_struct_pid.zero_duty;
    if(duty_2 > 0 ) duty_output_2 = duty_2 + debug_struct_pid.zero_duty;
    else duty_output_2 = duty_2 - debug_struct_pid.zero_duty;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 1.05f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    
    
    //输出限幅
    duty_output_1 = constrain_in16_t(duty_output_1, -9000, 9000);
    duty_output_2 = constrain_in16_t(duty_output_2, -9000, 9000);


    
    if(imu.pitch - debug_struct_pid.zero_pitch >= 32.0f || imu.pitch - debug_struct_pid.zero_pitch <= -32.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}
//*方向说明：右手定则 四指沿电机旋转方向，拇指指向磁编码器


static void balance_control_hold2_up_lqr_remote(void)
{
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;

    //输出
    duty_1 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.target_pitch1 + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed1) + debug_struct_pid.K_turn * (debug_struct_pid.target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -1000, 1000) );//+ debug_struct_pid.bias_value);//10ms一次
    duty_2 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.target_pitch1 + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed2) - debug_struct_pid.K_turn * (debug_struct_pid.target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -1000, 1000) );//+ debug_struct_pid.bias_value);//10ms一次
    
    //加入遥控器ch2控制前后
    float ch2 = ((float)uart_receiver.channel[1] - 840.0f) / 1680.0f;   //>遥控器通道归一化-1~1(最大灵敏度时)
    if(fabsf(ch2) > 0.05f) //>死区
    {
        debug_struct_pid.target_posture = debug_struct_pid.posture; //>有输入时锁定姿态，防止姿态被速度环拉偏
        debug_struct_pid.bias_value = (int16_t)(ch2 * 2000);
        debug_struct_pid.target_pitch1 = (int16_t)(ch2 * 5);
    }
    else
    {
        debug_struct_pid.bias_value = 0; //>没有输入时bias清零
    }
    //
    float ch1 = ((float)uart_receiver.channel[0] - 848.0f) / 1680.0f;   //>遥控器通道归一化-1~1(最大灵敏度时)
    if (fabsf(ch1) > 0.02f)
    {
        debug_struct_pid.target_gz = ch1 * 15; 
    }
    else
    {
        debug_struct_pid.target_gz = 0;
    }
    
  
    if(duty_1 > 0 ) duty_output_1 = duty_1 + debug_struct_pid.zero_duty;
    else duty_output_1 = duty_1 - debug_struct_pid.zero_duty;
    if(duty_2 > 0 ) duty_output_2 = duty_2 + debug_struct_pid.zero_duty;
    else duty_output_2 = duty_2 - debug_struct_pid.zero_duty;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    debug_struct_pid.posture += (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2) * 0.001f / 2.0;
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 1.05f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    //输出限幅
    duty_output_1 = constrain_in16_t(duty_output_1, -9990, 9990);
    duty_output_2 = constrain_in16_t(duty_output_2, -9990, 9990);


    if(imu.pitch - debug_struct_pid.zero_pitch >= 32.0f || imu.pitch - debug_struct_pid.zero_pitch <= -32.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}
//*方向说明：右手定则 四指沿电机旋转方向，拇指指向磁编码器

static void balance_control_hold2_up_lqr(void)
{
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;

    //输出
    if(fabsf(debug_struct_pid.bias_value) > 0.05f) debug_struct_pid.target_posture = debug_struct_pid.posture;
    duty_1 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed1) + debug_struct_pid.K_turn * (0 - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -1000, 1000) );//+ debug_struct_pid.bias_value);//10ms一次
    duty_2 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed2) - debug_struct_pid.K_turn * (0 - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -1000, 1000) );//+ debug_struct_pid.bias_value);//10ms一次
    
  
    if(duty_1 > 0 ) duty_output_1 = duty_1 + debug_struct_pid.zero_duty;
    else duty_output_1 = duty_1 - debug_struct_pid.zero_duty;
    if(duty_2 > 0 ) duty_output_2 = duty_2 + debug_struct_pid.zero_duty;
    else duty_output_2 = duty_2 - debug_struct_pid.zero_duty;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    debug_struct_pid.posture += (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2) * 0.001f / 2.0;
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 1.05f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    
    
    //输出限幅
    //PIDWHL,350,0,3000,2100,0,10.5,190,-2500  速度环可以稍微增大，11.5v时
    //PIDWHL,380,0,4760,2100,0,11.2,190,-2300  11.8v/12.2v
    duty_output_1 = constrain_in16_t(duty_output_1, -9990, 9990);
    duty_output_2 = constrain_in16_t(duty_output_2, -9990, 9990);


    
    if(imu.pitch - debug_struct_pid.zero_pitch >= 32.0f || imu.pitch - debug_struct_pid.zero_pitch <= -32.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}
//*方向说明：右手定则 四指沿电机旋转方向，拇指指向磁编码器



//>控制稳定3， 加入串口目标速度控制
static void balance_control_hold3(void)
{
    float current_speed_angle = (-motor_value.receive_left_speed_data + motor_value.receive_right_speed_data) / 2.0f;
    current_speed = current_speed_angle * 0.042;//>转速拟合成速度 目前半径0.04m, 2*pi*0.04/60=0.042

    target_pitch = K_speed * (debug_struct.target_speed - current_speed);

    duty_1 = (int16_t)(K_pitch * (target_pitch - imu.pitch));

    duty_1 = constrain_in16_t(duty_1, -1000, 1000);
    small_driver_set_duty(duty_1, -duty_1);
}


//>控制稳定4， 加入串口目标速度控制
static void balance_control_hold4(void)
{
    float current_speed_angle = (-motor_value.receive_left_speed_data + motor_value.receive_right_speed_data) / 2.0f;
    current_speed = current_speed_angle * 0.042;//>转速拟合成速度 目前半径0.04m, 2*pi*0.04/60=0.042

    target_pitch = K_speed * (debug_struct.target_speed - current_speed);
    turn = K_turn * (debug_struct.target_gyro_z - imu.gz);

    turn = constrain_float(turn, -500, 500);


    duty_1 = (int16_t)(K_pitch * (target_pitch - imu.pitch) + turn);
    duty_2 = (int16_t)(K_pitch * (target_pitch - imu.pitch) - turn);

    duty_1 = constrain_in16_t(duty_1, -1000, 1000);
    duty_2 = constrain_in16_t(duty_2, -1000, 1000);

    small_driver_set_duty(duty_1, -duty_2);
}



uint8_t divid_get_speed = 0;
void vPartTask_balance_control(void)
{
if(balance_pit_flag == 1)
{
    balance_pit_flag = 0;

    if(0 == remote_mode) balance_control_hold2_up_lqr();
    else if(1 == remote_mode) 
    {
        if(1 == remote_disconnection_flag)
        {
        balance_control_hold2_up_lqr_remote();
        }
        else
        {
            balance_stop();
        }
    }



    divid_get_speed ++;
    if(divid_get_speed >= 50)
    {
        divid_get_speed = 0;
        small_driver_get_speed();
    }
}
}

void balance_control(void)
{
    //current_speed = (motor_value.receive_left_speed_data + motor_value.receive_right_speed_data) / 2.0f;
    //output_left = K_pitch * (target_pitch - pitch);
    //target_pitch = K2 *(target_speed – current_speed);
    //motor_output_set(&motor_struct_left, output_torque);

}


//float zero_pitch_static = 8.4f;
void balance_param_first_set(void)
{
    debug_struct_pid.K_pitch = 350;
    debug_struct_pid.K_speed = 6560;
    debug_struct_pid.K_pitch_gyro = 3660;
    debug_struct_pid.K_turn = -2500;

    debug_struct_pid.zero_duty = 180;

    debug_struct_pid.posture = 0;
    debug_struct_pid.K_posture = 15000;
    debug_struct_pid.zero_pitch = 10.0;
}

uint8_t flag = 0;
void balance_stop(void)
{
        memset(&debug_struct_pid, 0, sizeof(debug_struct_pid));
        debug_struct_pid.idle_speed_limit_factor = 1.0f;
        small_driver_set_duty(0, 0);
}

void balance_param_set_and_pitch_zero(void)
{
    debug_struct_pid.K_pitch = 360;//380;
    debug_struct_pid.K_speed = 6660;//5560;
    debug_struct_pid.K_pitch_gyro = 3360;//2560;
    debug_struct_pid.K_turn = -2500;//-3600;

    debug_struct_pid.zero_duty = 180;

    debug_struct_pid.posture = 0;
    debug_struct_pid.K_posture = 15000;
    debug_struct_pid.zero_pitch = imu.pitch;
}

