// main_cm7_1.c
// CM7_1 核心：从共享内存读取图像与结果，显示在 IPS 上，处理 JUMP 指令
#include "zf_common_headfile.h"
#include "part_task/shared_memory.h"
#include "part_task/ips_display.h"
#include "string.h"

#define CMD_NONE     0x00
#define CMD_JUMP     0x02

#pragma location = 0x28001000
__no_init volatile shared_mem_t shared_data;

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    wireless_uart_init();
    system_delay_ms(100);

    ips_display_init();
    ips200_show_string(0, 0, "CM7_1 start...");
    wireless_uart_send_string("CM7_1 start\r\n");

    // 等待 CM7_0 启动
    uint32_t wait_count = 0;
    while (shared_data.cm70_ready == 0 && wait_count < 100)
    {
        system_delay_ms(10);
        wait_count++;
    }
    if (shared_data.cm70_ready == 1)
    {
        ips200_show_string(0, 16, "CM7_0 ready");
        wireless_uart_send_string("CM7_0 ready\r\n");
    }
    else
    {
        ips200_show_string(0, 16, "CM7_0 timeout");
        wireless_uart_send_string("CM7_0 timeout!\r\n");
    }

    ips200_clear();

    uint32_t display_frame_cnt = 0;
    #define DISPLAY_INTERVAL  3   // 图像每 3 帧刷一次，降低 CPU 占用

    while (1)
    {
        // 检查 CM7_0 发送的新图像
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.frame_ready, sizeof(uint32_t));
        if (shared_data.frame_ready == 1)
        {
            shared_data.frame_ready = 0;
            SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.frame_ready, sizeof(uint32_t));

            display_frame_cnt++;

            // 低频刷新图像（直接从共享内存绘制，不依赖 ips_display_show_camera）
            if (display_frame_cnt % DISPLAY_INTERVAL == 0)
            {
                // 1. 强制从物理内存读取最新的图像数据
                SCB_InvalidateDCache_by_Addr((uint32_t *)shared_data.image_dwords,
                                             sizeof(shared_data.image_dwords));

                // 2. 打印几个像素，确认数据非零（调试用，可后续删除）
                uint8_t *test = (uint8_t *)shared_data.image_dwords;
                printf("img[0]=%d, img[100]=%d, img[1000]=%d\r\n", test[0], test[100], test[1000]);

                // 3. 直接调用底层显示函数
                ips200_show_gray_image(
                    0, 0,                                    // 起点坐标
                    (const uint8 *)shared_data.image_dwords,  // 数据来自共享内存
                    MT9V03X_W, MT9V03X_H,                    // 原始图像宽高
                    MT9V03X_W, MT9V03X_H,                    // 显示区域宽高
                    0                                         // 背景色
                );
            }
            // 每帧更新文字调试信息
            SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.debug_image_max_gray, 6 * sizeof(uint32_t));
            uint32_t detected     = shared_data.step_detected;
            uint32_t step_row     = shared_data.step_row;
            uint32_t max_edges    = shared_data.step_max_edges;
            uint32_t density_x100 = shared_data.step_density_x100;

            char buf[64];
            // 台阶状态
            if (detected)
                sprintf(buf, "S:Y R:%lu", step_row);
            else
                sprintf(buf, "S:N R:%lu", step_row);
            ips200_show_string(0, 0, buf);
            // 灰度信息
            sprintf(buf, "Mx:%lu Av:%lu", shared_data.debug_image_max_gray,
                    shared_data.debug_image_avg_gray);
            ips200_show_string(0, 48, buf);

            // 边缘点数与密度
            sprintf(buf, "E:%lu D%%:%lu", max_edges, density_x100);
            ips200_show_string(0, 80, buf);
        }

        // 检查 CM7_0 发来的 JUMP 命令
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.cmd_ready, sizeof(uint32_t));
        if (shared_data.cmd_ready == 1)
        {
            SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.cmd_to_cm71, sizeof(uint32_t));
            if (shared_data.cmd_to_cm71 == CMD_JUMP)
            {
                ips200_show_string(0, 16, "JUMP!         ");
                wireless_uart_send_string("jump\r\n");
            }
            shared_data.cmd_ready = 0;
            SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.cmd_ready, sizeof(uint32_t));
        }
    }
}