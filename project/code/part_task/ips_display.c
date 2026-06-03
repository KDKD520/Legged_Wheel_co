#include "ips_display.h"
#include "shared_memory.h"
#include "zf_common_headfile.h"

// 屏幕类型，根据你的硬件选择
#define IPS200_TYPE  IPS200_TYPE_SPI   // SPI 接口屏幕
// #define IPS200_TYPE  IPS200_TYPE_PARALLEL8  // 8位并口屏幕

// 摄像头图像（外部声明）
extern uint8_t mt9v03x_image[MT9V03X_H][MT9V03X_W];

void ips_display_init(void)
{
    ips200_init(IPS200_TYPE);
    ips200_clear();
}

// 显示当前摄像头图像
extern volatile shared_mem_t shared_data;


void ips_display_show_camera(void)
{
    // 从共享内存读取图像数据，而不是本地的 mt9v03x_image
    // 注意：必须确保数据已被 CM7_1 的 Cache 正确读取
    SCB_InvalidateDCache_by_Addr((uint32_t *)shared_data.image_dwords,
                                 sizeof(shared_data.image_dwords));

    ips200_show_gray_image(
        0, 0,                                // 显示起始坐标 (x, y)
        (const uint8 *)shared_data.image_dwords,
        MT9V03X_W, MT9V03X_H,               // 图像原始尺寸
        MT9V03X_W, MT9V03X_H,               // 显示区域尺寸
        0                                     // 背景色
    );
}

/*
比赛时关闭 IPS 的方法:
只需把 ips200_show_gray_image() 和所有 ips200_show_string 调用注释掉即可，CPU 占用会降到极低。
*/