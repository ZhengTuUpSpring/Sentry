#include "Send2down_Board_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"
#include "DT_remote.h"
#include "rc_unified.h"

osThreadId_t send2down_board_task_handle;

/* 遥控器 → 下板底盘转发周期：100Hz，丢一帧下一帧自动补上 */
#define RC_SEND_PERIOD_MS   10U

/* ==================== 遥控器仲裁 + 下板 0x300 唯一出口 ====================
   本任务每 10ms 做两件事：
     1) RC_Unified_Arbitrate()：从 DT7 / VTM03 里选唯一生效源，结果写回 remoter
     2) 把 remoter 打包经 0x300 发下板底盘

   通道映射（与下板 RC_CAN_parse_to_RC_struct 的 12 位打包顺序一一对应）：
     RC_ch0  = remoter.rc.ch[0]
     RC_ch1  = remoter.rc.ch[1]
     RC_roll = remoter.rc.ch[3]   // roll 轴
     RC_ch2  = remoter.rc.ch[2]   // 左摇杆上下
     RC_s1   = remoter.rc.s1
     RC_s2   = remoter.rc.s2

   ※ 若下板实际解析顺序与上面不一致，改这一处传参即可，不用动打包函数。 */
void send2down_board_task(void *argument)
{
    (void)argument;

    for (;;)
    {
        /* 先仲裁选源，再发送，保证本拍 remoter 是裁决后的值 */
        RC_Unified_Arbitrate();

        RC_CAN_send_to_baseboard_chassis(
            remoter.rc.ch[0],
            remoter.rc.ch[1],
            remoter.rc.ch[4],
            remoter.rc.ch[2],
            (int16_t)remoter.rc.s1,
            (int16_t)remoter.rc.s2);

        osDelay(RC_SEND_PERIOD_MS);
    }
}

void send2down_board_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "send2down_board",
        .stack_size = 256 * 4,
        .priority   = osPriorityNormal,   /* 纯 IO 动作，别抢 gimbal/receive 的时间片 */
    };
    send2down_board_task_handle = osThreadNew(send2down_board_task, NULL, &attr);
}
