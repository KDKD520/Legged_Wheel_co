#include "ins_task.h"
#include "task/schedule.h"
#include "part_task/balance_test.h"

//* IMU任务
#define FLASH_SECTION_INDEX                 (0)
#define ACCtoGYRO_factor_FLASH_PAGE_INDEX   (0)
#define IMU_offset_FLASH_PAGE_INDEX         (1)         //校准数据储存区
#define CALIBRATION_KEY                     (p20_1)     //校验按钮
#define CALIBRATION_LED                     (P19_0)     //判断校验进程LED

Coordinate coordinate;

//说明 校验函数
//     计算imu_offset 以及 角速度配合加速度的校准系数
uint8_t Imu_calibration_success_flag = 1;               //1代表检验成功 外部中断置零
uint32_t calculate_offset_success_count = 0;

uint8_t calculate_offset_success_flag = 0;              //置0就校验
uint8_t calculate_ACCtoGYRO_factor_success_flag = 1;        //! 比例的差距通常是堵塞问题，看对应模块的deltaT是否符合预期
static void Imu_calibration(void)
{
    if(calculate_offset_success_flag != 1)
    {
        while(1)
        {
            if(imu_calculate_offset())
            {
                calculate_offset_success_count ++;
                if(calculate_offset_success_count >= 60000)
                {
                    calculate_offset_success_count = 0;
                    flash_union_buffer[0].float_type = imu_data.gyro.x.raw_offset.mean;
                    flash_union_buffer[1].float_type = imu_data.gyro.y.raw_offset.mean;
                    flash_union_buffer[2].float_type = imu_data.gyro.z.raw_offset.mean;
                    flash_write_page_from_buffer(FLASH_SECTION_INDEX,IMU_offset_FLASH_PAGE_INDEX, 3);
                    calculate_offset_success_flag = 1;
                    break;
                }
            }
        }
    }
    if(calculate_offset_success_flag) Imu_calibration_success_flag = 1;
}        











//说明 IMU任务初始化任务
//    在上电后获取之前校验的数值
void vPartTask_Imu_Init(void)
{
    gpio_init(CALIBRATION_LED, GPO, GPIO_HIGH, GPO_PUSH_PULL);              //校验LED初始化
    //self_exti_init_bias(CALIBRATION_KEY, exti_trigger_falling, GPIO_HIGH);  // 校验按钮外部中断初始化//>现在要改到菜单里

    imu_kalman_filter_init(&imu, 1, 1, 0.002f);
    //imu_init();
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, ACCtoGYRO_factor_FLASH_PAGE_INDEX, 1);
    ACCtoGYRO_factor = flash_union_buffer[0].float_type;
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, IMU_offset_FLASH_PAGE_INDEX, 3);
    imu_data.gyro.x.raw_offset.mean = flash_union_buffer[0].float_type;
    imu_data.gyro.y.raw_offset.mean = flash_union_buffer[1].float_type;
    imu_data.gyro.z.raw_offset.mean = flash_union_buffer[2].float_type;
}
//说明 imu姿态解算任务
uint32_t time_last;
void vPartTask_Imu_Posture_Resolve(void)
{
    if(ins_pit_flag)
    {ins_pit_flag = 0;//>后续在task中使用
        
        uint32_t time = timer_get(TC_TIME2_CH0);
        uint32_t delta_time = time - time_last;
        time_last = time;

        imu_kalman_filter_update(&imu);

        float mean_speed = (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2)/2;
        coordinate.x_posture += mean_speed * cosf(imu.yaw * PI / 180.0f) * delta_time * 1e-6;//0.001f;
        coordinate.y_posture += mean_speed * sinf(imu.yaw * PI / 180.0f) * delta_time * 1e-6;//0.001f;
        coordinate.x_coordinate = -coordinate.y_posture;
        coordinate.y_coordinate = coordinate.x_posture;         //车头指向x正方向

    }
    
}
//校验任务
void vPartTask_Imu_calibration(void)
{
    Imu_calibration_success_flag = 0;
    if(Imu_calibration_success_flag ==  0)
    {
        gpio_set_level(CALIBRATION_LED, GPIO_LOW);  //校验未结束——灯亮
        Imu_calibration();
    }
    if(Imu_calibration_success_flag == 1)
    {
        gpio_set_level(CALIBRATION_LED, GPIO_HIGH);  //校验结束——灯暗
    }
}

