#include "ips_task.h"
#include "task/schedule.h"


//需要显示数据的相关文件
#include "ins_task.h"
#include "mcu_uart_task.h"
#include "small_driver_uart_control.h"
#include "balance_test.h"



//* 显示任务（ips oled等）
extern uint32_t main_delta_tim;
extern uint32_t last_tim;

//说明 数据显示函数初始化
void vPartTask_show_init(void)
{
    ips200_set_dir(IPS200_PORTAIT_180);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_init(IPS200_TYPE_SPI);
    ips200_clear();
}


//说明 数据显示函数-----------------------------------------------------------------------------------------------------

//说明 状态显示函数
void vPartTask_show_state(void);
//说明 上位机数据显示
void vPartTask_show_debug(void)
{
if(ips_pit_flag)
{ips_pit_flag = 0;//>后续在task中使用

    ips200_show_string(1*8, 6*16, "Debug");
    ips200_show_string(1*8, 7*16, "t_spe:");                                    ips200_show_string(16*8, 7*16, "t_hei:");
    ips200_show_string(1*8, 8*16, "t_g_z:");                                    
        
    ips200_show_float(1*8 + 8*8, 7*16, debug_struct.target_speed, 2, 3);         ips200_show_float(16*8 + 7*8, 7*16, debug_struct.target_height, 2, 3); 
    ips200_show_float(1*8 + 8*8, 8*16, debug_struct.target_gyro_z, 2, 3);         
        
}
}

//说明 电调数据显示
void vPartTask_show_ecu(void)
{
if(ips_pit_flag)
{ips_pit_flag = 0;//>后续在task中使用

    ips200_show_string(1*8, 6*16, "ECU");
    ips200_show_string(1*8, 7*16, "l_spe:");                                    ips200_show_string(16*8, 7*16, "r_spe:");                                  
        
    ips200_show_int(1*8 + 8*8, 7*16, motor_value.receive_left_speed_data, 5);         ips200_show_int(16*8 + 7*8, 7*16, motor_value.receive_right_speed_data, 5); 
}
}

//说明 电调pid参数显示
void vPartTask_show_ecu_pid(void)
{
if(ips_pit_flag)
{ips_pit_flag = 0;//>后续在task中使用

    //pid参数
    ips200_show_string(1*8, 6*16, "ECU_PID");
    ips200_show_string(1*8, 7*16, "K_pitc:");                                       ips200_show_string(16*8, 7*16, "K_sped:");                                  
    ips200_show_string(1*8, 8*16, "K_turn:");                                       ips200_show_string(16*8, 8*16, "K_pitd:"); 

    //占空比
    ips200_show_string(1*8, 9*16, "z_duty:");                                       ips200_show_string(16*8, 9*16, "z_pitc:");
    ips200_show_string(1*8, 10*16, "duty_1:");                                      ips200_show_string(16*8, 10*16, "duty_2:");                                  
    
    //转速
    ips200_show_string(1*8, 11*16, "spd_1m:");                                      ips200_show_string(16*8, 11*16, "spd_2m:");

    ips200_show_string(1*8, 12*16, "K_post:");                                      ips200_show_string(16*8, 12*16, "postur:");

    //姿态角
    ips200_show_string(1*8, 13*16, "pitch:");                                       ips200_show_string(16*8, 13*16, "tpic1:");
    ips200_show_string(1*8, 14*16, "roll:");                                        ips200_show_string(16*8, 14*16, "tpic2:");
    ips200_show_string(1*8, 15*16, "yaw:");

    ips200_show_string(1*8, 17*16, "bias:");
    


    ips200_show_float(1*8 + 7*8, 7*16, debug_struct_pid.K_pitch, 4, 1);                                 ips200_show_float(16*8 + 7*8, 7*16, debug_struct_pid.K_speed, 2, 3); 
    ips200_show_float(1*8 + 7*8, 8*16, debug_struct_pid.K_turn, 2, 3);                                  ips200_show_float(16*8 + 7*8, 8*16, debug_struct_pid.K_pitch_d, 2, 3);


    ips200_show_float(1*8 + 7*8, 9*16, debug_struct_pid.zero_duty, 4, 1);                               ips200_show_float(16*8 + 7*8, 9*16, debug_struct_pid.zero_pitch, 2, 3);
    ips200_show_int(1*8 + 7*8, 10*16, duty_output_1, 5);                                                ips200_show_int(16*8 + 7*8, 10*16, duty_output_2, 5); 
 
    ips200_show_float(1*8 + 7*8, 11*16, debug_struct_pid.current_speed1, 2, 3);                         ips200_show_float(16*8 + 7*8, 11*16, debug_struct_pid.current_speed2, 2, 3);
    ips200_show_float(1*8 + 7*8, 12*16, debug_struct_pid.K_posture, 2, 3);                              ips200_show_float(16*8 + 7*8, 12*16, debug_struct_pid.posture, 2, 3);

    ips200_show_float(1*8 + 7*8, 13*16, imu.pitch, 2, 3);                                               ips200_show_float(16*8 + 7*8, 13*16, debug_struct_pid.target_pitch1, 2, 3);
    ips200_show_float(1*8 + 7*8, 14*16, imu.roll, 2, 3);                                                ips200_show_float(16*8 + 7*8, 14*16, debug_struct_pid.target_pitch2, 2, 3);
    ips200_show_float(1*8 + 7*8, 15*16, imu.yaw, 2, 3);

    ips200_show_float(1*8 + 7*8, 16*16, debug_struct_pid.idle_speed_limit_factor, 2, 3);

    ips200_show_float(1*8 + 7*8, 17*16, debug_struct_pid.bias_value, 5, 5);

    
}
}
















//说明 imu数据全显示
void vPartTask_show_imu_all(void)
{
if(ips_pit_flag)
    {ips_pit_flag = 0;//>后续在task中使用


    //printf("%f, %f, %f, %f, %f, %f, %f, %f, %f\n", imu_data.gyro.x.last_data, imu_data.gyro.y.last_data, imu_data.gyro.z.last_data, imu_data.acc.x.last_data, imu_data.acc.y.last_data, imu_data.acc.z.last_data, euler_angle.gyro_pitch, euler_angle.gyro_roll, euler_angle.gyro_yaw);
        ips200_show_string(1*8, 6*16, "IMU_DATA");

        ips200_show_string(1*8, 7*16, "acc_x:");                                    ips200_show_string(16*8, 7*16, "gyr_x:");
        ips200_show_string(1*8, 8*16, "acc_y:");                                    ips200_show_string(16*8, 8*16, "gyr_y:");
        ips200_show_string(1*8, 9*16, "acc_z:");                                    ips200_show_string(16*8, 9*16, "gyr_z:");
        ips200_show_string(1*8, 10*16, "a_pitch:");                                 ips200_show_string(16*8, 10*16, "g_pitc:");
        ips200_show_string(1*8, 11*16, "a_roll:");                                  ips200_show_string(16*8, 11*16, "g_rol:");
                                                                                    ips200_show_string(16*8, 12*16, "g_ya:");
        ips200_show_string(1*8, 12*16, "pitch:");
        ips200_show_string(1*8, 13*16, "roll:");
        ips200_show_string(1*8, 14*16, "yaw:");
        
        ips200_show_string(1*8, 16*16, "current_tim:");
        ips200_show_string(1*8, 17*16, "main_delta_tim:");
        ips200_show_string(1*8, 18*16, "eule_delta_tim:");


        ips200_show_float(1*8 + 8*8, 7*16, imu_data.acc.x.last_data, 2, 3);         ips200_show_float(16*8 + 7*8, 7*16, imu_data.gyro.x.last_data, 2, 3); 
        ips200_show_float(1*8 + 8*8, 8*16, imu_data.acc.y.last_data, 2, 3);         ips200_show_float(16*8 + 7*8, 8*16, imu_data.gyro.y.last_data, 2, 3); 
        ips200_show_float(1*8 + 8*8, 9*16, imu_data.acc.z.last_data, 2, 3);         ips200_show_float(16*8 + 7*8, 9*16, imu_data.gyro.z.last_data, 2, 3); 
        ips200_show_float(1*8 + 8*8, 10*16, euler_angle_c.acc_pitch, 2, 3);         ips200_show_float(16*8 + 7*8, 10*16, euler_angle_c.gyro_pitch, 2, 3); 
        ips200_show_float(1*8 + 8*8, 11*16, euler_angle_c.acc_roll, 2, 3);          ips200_show_float(16*8 + 7*8, 11*16, euler_angle_c.gyro_roll, 2, 3);                                                                  
                                                                                    ips200_show_float(16*8 + 7*8, 12*16, euler_angle_c.gyro_yaw, 2, 3);
        ips200_show_float(1*8 + 8*8, 13*16, imu.pitch, 2, 3); 
        ips200_show_float(1*8 + 8*8, 14*16, imu.roll, 2, 3);
        ips200_show_float(1*8 + 8*8, 15*16, imu.yaw, 2, 3);

        ips200_show_uint(1*8 + 16*8, 16*16, last_tim, 10);
        ips200_show_uint(1*8 + 16*8, 17*16, main_delta_tim, 10);
        ips200_show_float(1*8 + 16*8, 18*16, euler_angle_c.deltaT, 5, 4);
    }
}

//说明 imu原始数据
void vPartTask_show_imu_raw(void)
{
if(ips_pit_flag)
    {ips_pit_flag = 0;//>后续在task中使用

        ips200_show_string(1*8, 6*16, "IMU_RAW_DATA");

        ips200_show_string(1*8, 7*16, "acc_x:");                                    ips200_show_string(16*8, 7*16, "gyr_x:");
        ips200_show_string(1*8, 8*16, "acc_y:");                                    ips200_show_string(16*8, 8*16, "gyr_y:");
        ips200_show_string(1*8, 9*16, "acc_z:");                                    ips200_show_string(16*8, 9*16, "gyr_z:");
        
        ips200_show_float(1*8 + 8*8, 7*16, imu_data.acc.x.last_data, 2, 3);         ips200_show_float(16*8 + 7*8, 7*16, imu_data.gyro.x.last_data, 2, 3); 
        ips200_show_float(1*8 + 8*8, 8*16, imu_data.acc.y.last_data, 2, 3);         ips200_show_float(16*8 + 7*8, 8*16, imu_data.gyro.y.last_data, 2, 3); 
        ips200_show_float(1*8 + 8*8, 9*16, imu_data.acc.z.last_data, 2, 3);         ips200_show_float(16*8 + 7*8, 9*16, imu_data.gyro.z.last_data, 2, 3); 
        
    }
}

//说明 imu姿态解算数据
void vPartTask_show_imu_posture(void)
{
if(ips_pit_flag)
    {ips_pit_flag = 0;//>后续在task中使用

        ips200_show_string(1*8, 6*16, "IMU_POSTURE_DATA");

        ips200_show_string(1*8, 7*16, "a_pitch:");                                  
        ips200_show_string(1*8, 8*16, "a_roll:");                                   
                                                                                    
        ips200_show_string(1*8, 10*16, "pitch:");
        ips200_show_string(1*8, 11*16, "roll:");
        ips200_show_string(1*8, 12*16, "yaw:");

        ips200_show_string(1*8, 14*16, "x_pos:");
        ips200_show_string(1*8, 15*16, "y_pos:");


        ips200_show_float(1*8 + 8*8, 7*16, euler_angle_c.acc_pitch, 2, 3);          
        ips200_show_float(1*8 + 8*8, 8*16, euler_angle_c.acc_roll, 2, 3);                                                                         
                                                                                    
        ips200_show_float(1*8 + 8*8, 10*16, imu.pitch, 2, 3); 
        ips200_show_float(1*8 + 8*8, 11*16, imu.roll, 2, 3);
        ips200_show_float(1*8 + 8*8, 12*16, imu.yaw, 2, 3);

        ips200_show_float(1*8 + 8*8, 14*16, coordinate.x_coordinate, 2, 3);
        ips200_show_float(1*8 + 8*8, 15*16, coordinate.y_coordinate, 2, 3);



    }
}



uint8_t remote_mode = 0; //0：自动模式 1：遥控模式
uint8_t remote_disconnection_count = 0;
uint8_t remote_disconnection_flag = 0; //>0代表断联
//遥控器数据显示
void vPartTask_show_remote_channel_data(void)
{
if(ips_pit_flag)
{ips_pit_flag = 0;//>后续在task中使用


    if(1 == uart_receiver.finsh_flag)                            // 帧完成标志判断
    {
        uart_receiver.finsh_flag = 0;                            // 帧完成标志复位
    }
    
    //适应断联
        
        
        if(1 == uart_receiver.state)                             // 遥控器失控状态判断
        {
            remote_disconnection_flag = 1; //正常
        ips200_show_string(1*8, 6*16, "REMOTE_DATA");

        ips200_show_string(1*8, 7*16, "ch1  :");                                        ips200_show_string(16*8, 7*16, "ch4  :");
        ips200_show_string(1*8, 8*16, "ch2  :");                                        ips200_show_string(16*8, 8*16, "ch5  :");
        ips200_show_string(1*8, 9*16, "ch3  :");                                        ips200_show_string(16*8, 9*16, "ch6  :");
        ips200_show_string(1*8, 10*16, "dis  :");
        ips200_show_string(1*8, 11*16, "ctl_md:");
        ips200_show_string(1*8, 12*16, "tar_pi:");  
        
        ips200_show_int(1*8 + 8*8, 7*16, uart_receiver.channel[0], 5);                  ips200_show_int(16*8 + 7*8, 7*16, uart_receiver.channel[3], 5); 
        ips200_show_int(1*8 + 8*8, 8*16, uart_receiver.channel[1], 5);                  ips200_show_int(16*8 + 7*8, 8*16, uart_receiver.channel[4], 5);                                                                  
        ips200_show_int(1*8 + 8*8, 9*16, uart_receiver.channel[2], 5);                  ips200_show_int(16*8 + 7*8, 9*16, uart_receiver.channel[5], 5);
        ips200_show_int(1*8 + 8*8, 10*16, uart_receiver.state, 2);
        if(0 == remote_mode)    ips200_show_string(1*8 + 8*8, 11*16, "AUTO");
        else if(1 == remote_mode)   ips200_show_string(1*8 + 8*8, 11*16, "REMOTE");
        ips200_show_float(1*8 + 8*8, 12*16, debug_struct_pid.target_pitch1, 2, 3);
        
        }
        else
        {
            remote_disconnection_count++;
            if(remote_disconnection_count > 100) //>断联计数超过100次，显示断联
            {
                ips200_show_string(1*8, 6*16, "disconnected");
                remote_disconnection_flag = 0; //断联
                remote_disconnection_count = 0; //>计数清零
            }
        }
        


}
}


