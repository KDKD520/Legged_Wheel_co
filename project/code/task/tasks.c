#include "tasks.h"
//-------------------------------------------------------------------------------------------------------------------


//init
void vTask_init(void)
{
    vPartTask_Imu_Init();
    vPartTask_show_init();
    //vPartTask_mcu_debug_uart_init();
    vPartTask_mcu_debug_init();
    small_driver_uart_init_self();
    //vPartTask_mcu_to_escmcu_uart_init();
}




void vTask_ips_show(void)
{
    switch(uart_cmd.cmd_2)
    {
        case CMD_IPS_SHOW:
            switch(uart_cmd.cmd_3)
            {
                case CMD_IMU_SHOW:
                    vPartTask_show_imu_all();
                    break;
                case CMD_ESC_SHOW:

                    break;
            } 
        break;
    }
    

}













void vTask_run(void)
{
    if(uart_cmd.cmd_1 == CMD_AUTO)
    {
        vTask_ips_show();
    }
    else if(uart_cmd.cmd_1 == CMD_REMOTE)
    {

    }
    else if(uart_cmd.cmd_1 == CMD_NULL)
    {


    }
}






















//>
//* GPS定位任务

void vTask_gnss_init()
{
    gnss_init(TAU1201);
}

//-------------------------------------------------------------------------------------------------------------------
//* 
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
//* 无线串口任务

//无线串口初始化任务
void vTask_wireless_uart_init(void)
{
    if(wireless_uart_init())
    {
        wireless_uart_send_string("SEEKFREE wireless uart demo.\r\n");              // 初始化正常 输出测试信息
    }
}

//无线串口获取imu数据
#define WIRELESS_BUF_LEN 64
static char imu_data_wireless_buf[WIRELESS_BUF_LEN];
void vTask_wireless_uart_imu_data(void)
{
    sprintf(imu_data_wireless_buf,"%f, %f, %f, %f, %f, %f, %f, %f, %f\n", imu_data.gyro.x.last_data, imu_data.gyro.y.last_data, imu_data.gyro.z.last_data, imu_data.acc.x.last_data, imu_data.acc.y.last_data, imu_data.acc.z.last_data, euler_angle_c.gyro_pitch, euler_angle_c.gyro_roll, euler_angle_c.gyro_yaw);
    wireless_uart_send_string(imu_data_wireless_buf);
}








//-------------------------------------------------------------------------------------------------------------------

