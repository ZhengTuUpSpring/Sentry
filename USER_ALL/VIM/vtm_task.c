#include "vtm_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "VTM03_Handler.h"
#include "rc_unified.h"
#include "usart.h"

osThreadId_t vtm_task_handle;

/* VTM03 接收缓冲区（DMA 循环往里写） */
static uint8_t vtm_buffer[VTM_BUFFER_SIZE];

/* 按键子状态：1 = 左键 / 2 = 右键 / 3 = 暂停键，初值 1 保证首帧合法 */
static uint8_t s_vtm_s2 = 1U;

/* 按键决定 s2（电平优先：按住哪个就是哪个，都不按保持上一次） */
static void VTM_UpdateS2(uint8_t key_left, uint8_t key_right, uint8_t key_stop)
{
    if (key_left != 0U)       s_vtm_s2 = 1U;
    else if (key_right != 0U) s_vtm_s2 = 2U;
    else if (key_stop != 0U)  s_vtm_s2 = 3U;
    /* else：都不按 → 保持上一次 */
}

void vtm_task(void *argument)
{
    (void)argument;

    VTM_Handle_Init(&VTM_Handle, &huart1, vtm_task_handle,
                    vtm_buffer, VTM_BUFFER_SIZE);

    for (;;)
    {
        /* 等 USART1 IDLE 事件（带超时，兼顾看门狗周期） */
        uint32_t flags = osThreadFlagsWait(VTM_NOTIFY_RX_FLAG,
                                           osFlagsWaitAny,
                                           RC_UNIFIED_TIMEOUT_MS);

        if ((flags & VTM_NOTIFY_RX_FLAG) != 0U)
        {
            /* 解一帧（可能缓冲区里有多帧，但单次 IDLE 一般就一帧） */
            while (VTM_Recv_Process(&VTM_Handle) == VTM_OK)
            {
                VTM_UpdateS2(VTM_Handle.data.rc_left_key,
                             VTM_Handle.data.rc_right_key,
                             VTM_Handle.data.rc_stop);

                uint8_t sw1 = 0, sw2 = 0;

                if (RC_VtmSwMap(VTM_Handle.data.rc_s1, s_vtm_s2, &sw1, &sw2) != 0U)
                {
                    rc_raw_t raw;
                    raw.ch0    = VTM_Handle.data.rc_ch0;
                    raw.ch1    = VTM_Handle.data.rc_ch1;
                    raw.ch2    = VTM_Handle.data.rc_ch2;
                    raw.ch3    = VTM_Handle.data.rc_ch3;
                    raw.roller = (int16_t)(-VTM_Handle.data.rc_pause_button);
                    raw.s1     = sw1;
                    raw.s2     = sw2;
                    raw.mouse_x   = VTM_Handle.data.mouse_x;
                    raw.mouse_y   = VTM_Handle.data.mouse_y;
                    raw.mouse_z   = VTM_Handle.data.mouse_z;
                    raw.mouse_l   = (uint8_t)(VTM_Handle.data.mouse_left  != 0U);
                    raw.mouse_r   = (uint8_t)(VTM_Handle.data.mouse_right != 0U);

                    RC_Unified_FeedVtm(&raw);
                }
            }

            /* 处理完重开 DMA 接收 */
            HAL_UARTEx_ReceiveToIdle_DMA(&huart1, vtm_buffer, VTM_BUFFER_SIZE);
        }
    }
}

void vtm_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "vtm_task",
        .stack_size = 512 * 4,
        .priority   = osPriorityHigh,   /* 遥控器输入，优先处理 */
    };
    vtm_task_handle = osThreadNew(vtm_task, NULL, &attr);
}

/* UART7 的 RxEvent 转发（在 stm32h7xx_it.c 的 HAL_UARTEx_RxEventCallback 调用） */
void VTM_UartRxEvent(uint16_t Size)
{
    VTM_Event_Callback(&VTM_Handle, Size);
}
