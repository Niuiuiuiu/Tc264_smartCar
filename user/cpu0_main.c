/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"

// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************
#include "drv_motor.h"
#include "motor_ctrl.h"
#include "line_follow_task.h"
#if LINE_FOLLOW_ENABLE
#include "IfxStm.h"
#include "IfxStm_reg.h"
#include "zf_device_wireless_uart.h"

volatile uint8 vofa_uart_status = 2U;  // 2: pending, 0: ready, 1: auto-baud failed
volatile uint32_t vofa_tx_frames = 0U;
#endif
#include "zf_common_interrupt.h"
extern motor_ctrl_t motor_left;
extern motor_ctrl_t motor_right;
extern volatile uint32_t sample_index;

uint8_t state = 2;

int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    // 此处编写用户代码 例如外设初始化代码等


    // 此处编写用户代码 例如外设初始化代码等
    cpu_wait_event_ready();         // 等待所有核心初始化完毕
#if LINE_FOLLOW_ENABLE
#if !LINE_FOLLOW_IMAGE_TX_ENABLE
    const uint8 vofa_tail[] = {0x00U, 0x00U, 0x80U, 0x7FU};
    const uint32_t vofa_period_ticks = IfxStm_getFrequency(&MODULE_STM0) / 50U;
    uint32_t last_vofa_tick;
#endif

    line_follow_task_init();
    vofa_uart_status = wireless_uart_init();
    if (vofa_uart_status != 0U)
    {
        // The driver leaves RTS configured as an output on handshake failure.
        gpio_init(WIRELESS_UART_RTS_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    }
    line_follow_task_prepare_control();
    pit_ms_init(CCU60_CH0, LINE_FOLLOW_CONTROL_MS);
    #if !LINE_FOLLOW_IMAGE_TX_ENABLE
    last_vofa_tick = IfxStm_getLower(&MODULE_STM0);
    #endif

    while (TRUE)
    {
        line_follow_task_poll();

#if !LINE_FOLLOW_IMAGE_TX_ENABLE
        uint32_t now = IfxStm_getLower(&MODULE_STM0);
        if (now - last_vofa_tick >= vofa_period_ticks)
        {
            last_vofa_tick = now;

            line_follow_diagnostics_t d;
            line_follow_get_diagnostics(&d);
            const float data[] = {
                d.left_target, d.left_speed, d.right_target, d.right_speed,
                (float)d.status, (float)d.pixel_count, (float)d.ground_count,
                (float)d.exit_mask, (float)d.locked_exit, (float)d.reason,
                (float)d.lost_frames, (float)d.frame_id, d.age_ms,
                (float)d.wide_rejects, (float)d.stop_events,
                d.junction_x_m, (float)d.exit_lost_frames  // I15、I16
            };

            uart_write_buffer(WIRELESS_UART_INDEX, (const uint8 *)data, sizeof(data));
            uart_write_buffer(WIRELESS_UART_INDEX, vofa_tail, sizeof(vofa_tail));
            ++vofa_tx_frames;
        }
#endif
    }
#else
    // uart_init(UART_2, 460800, UART2_TX_P10_5, UART2_RX_P10_6); // 初始化无线调试串口
    const uint8 tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
    memset(mt9v03x_image_1, 0xA5, sizeof(mt9v03x_image_1));
    state = mt9v03x_double_init(mt9v03x_1); // 初始化摄像头1
    wireless_uart_init();
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIRELESS_UART); //先用interface中的初始化
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, mt9v03x_image_1,MT9V03X_1_W, MT9V03X_1_H); // 配置摄像头信息
    motor_ctrl_init();
    //drv_motor_set_duty(&motor_right.info, 1000U);
    pit_ms_init(CCU60_CH0, 10);
    while (TRUE)
    {
        //seekfree_assistant_oscilloscope_data.channel_num = 6;
        //seekfree_assistant_oscilloscope_data.data[0] = (float)motor_left.info.speed;
        //seekfree_assistant_oscilloscope_data.data[1] = (float)motor_right.info.speed;
        //seekfree_assistant_oscilloscope_data.data[2] = (float)motor_left.info.pwm_output;
        //seekfree_assistant_oscilloscope_data.data[3] = (float)motor_right.info.pwm_output;
        //seekfree_assistant_oscilloscope_data.data[4] = (float)(motor_left.pid.integral * motor_left.pid.ki);
        //seekfree_assistant_oscilloscope_data.data[5] = (float)(motor_right.pid.integral * motor_right.pid.ki);
        //seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data); //再用assistent中的发送函数

        uint32_t interrupt_state = interrupt_global_disable();
        const float data[] = {
            (float)motor_left.info.speed,
            (float)motor_right.info.speed,
            (float)motor_left.info.pwm_output,
            (float)motor_right.info.pwm_output,
            motor_left.pid.ki * motor_left.pid.integral,
            motor_right.pid.ki * motor_right.pid.integral,
            (float)sample_index,
            motor_left.target_speed,
            motor_right.target_speed,
            motor_left.feedforward,   // I9
            motor_left.integral_alpha // I10
        };
        interrupt_global_enable(interrupt_state);

        uart_write_buffer(UART_2, (const uint8 *)data, sizeof(data));
        uart_write_buffer(UART_2, tail, sizeof(tail));

    //     if(mt9v03x_finish_flag_1){
    //        mt9v03x_finish_flag_1 = 0;
    //        seekfree_assistant_camera_send(); //发送摄像头数据
    //    }
        system_delay_ms(10); // 延时10ms
        // 此处编写需要循环执行的代码




        // 此处编写需要循环执行的代码
    }
#endif
}

#pragma section all restore
// **************************** 代码区域 ****************************
