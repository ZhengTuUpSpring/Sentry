#include "DT_remote.h"
#include "string.h"
#include "usart.h"
#include "can_config.h"
#include "fdcan.h"
#include "rc_unified.h"
#include "vtm_task.h"
#include "hipnuc_imu_task.h"

uint8_t rx_buff[BUFF_SIZE];
volatile remoter_t remoter;

volatile uint32_t dbus_rx_count = 0;
volatile uint32_t dbus_error_count = 0;
volatile uint16_t dbus_last_size = 0;
volatile uint32_t dbus_last_uart_error = 0;
volatile uint32_t dbus_last_update_tick = 0;

static void DBUS_ClearData(void)
{
    remoter_t empty = {0};
    remoter = empty;
}

static void DBUS_StartReceive(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, sizeof(rx_buff)) == HAL_OK)
    {
        /* һ֡�̶�18�ֽڣ�����ҪDMA�봫���жϡ� */
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    }
    else
    {
        dbus_error_count++;
    }
}

uint8_t DBUS_Parse(remoter_t *remote, const uint8_t *buf)
{
    remoter_t data = {0};

    if ((remote == 0) || (buf == 0))
    {
        return 0U;
    }

    data.rc.ch[0] = (int16_t)(((uint16_t)buf[0] | ((uint16_t)buf[1] << 8)) & 0x07FFU) - DBUS_CHANNEL_OFFSET;
    data.rc.ch[1] = (int16_t)((((uint16_t)buf[1] >> 3) | ((uint16_t)buf[2] << 5)) & 0x07FFU) - DBUS_CHANNEL_OFFSET;
    data.rc.ch[2] = (int16_t)((((uint16_t)buf[2] >> 6) | ((uint16_t)buf[3] << 2) |
                              ((uint16_t)buf[4] << 10)) & 0x07FFU) - DBUS_CHANNEL_OFFSET;
    data.rc.ch[3] = (int16_t)((((uint16_t)buf[4] >> 1) | ((uint16_t)buf[5] << 7)) & 0x07FFU) - DBUS_CHANNEL_OFFSET;

    data.rc.s1 = (uint8_t)(((buf[5] >> 4) & 0x0CU) >> 2);
    data.rc.s2 = (uint8_t)((buf[5] >> 4) & 0x03U);

    data.mouse.x = (int16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8));
    data.mouse.y = (int16_t)((uint16_t)buf[8] | ((uint16_t)buf[9] << 8));
    data.mouse.z = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));
    data.mouse.press_l = buf[12];
    data.mouse.press_r = buf[13];
    data.key = (uint16_t)buf[14] | ((uint16_t)buf[15] << 8);
    data.rc.ch[4] = (int16_t)(((uint16_t)buf[16] | ((uint16_t)buf[17] << 8)) & 0x07FFU) - DBUS_CHANNEL_OFFSET;

    if ((data.rc.ch[0] < -DBUS_CHANNEL_LIMIT) || (data.rc.ch[0] > DBUS_CHANNEL_LIMIT) ||
        (data.rc.ch[1] < -DBUS_CHANNEL_LIMIT) || (data.rc.ch[1] > DBUS_CHANNEL_LIMIT) ||
        (data.rc.ch[2] < -DBUS_CHANNEL_LIMIT) || (data.rc.ch[2] > DBUS_CHANNEL_LIMIT) ||
        (data.rc.ch[3] < -DBUS_CHANNEL_LIMIT) || (data.rc.ch[3] > DBUS_CHANNEL_LIMIT) ||
        (data.rc.ch[4] < -DBUS_CHANNEL_LIMIT) || (data.rc.ch[4] > DBUS_CHANNEL_LIMIT) ||
        (data.rc.s1 < 1U) || (data.rc.s1 > 3U) ||
        (data.rc.s2 < 1U) || (data.rc.s2 > 3U))
    {
        return 0U;
    }

    data.online = 1U;
    *remote = data;
    return 1U;
}

void DBUS_Init(void)
{
    DBUS_ClearData();
    memset(rx_buff, 0, sizeof(rx_buff));

    dbus_rx_count = 0;
    dbus_error_count = 0;
    dbus_last_size = 0;
    dbus_last_uart_error = 0;
    dbus_last_update_tick = HAL_GetTick();

    DBUS_StartReceive();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{
	if(huart->Instance == UART5)
	{
		remoter_t new_data;

		dbus_last_size = Size;

		if ((Size == BUFF_SIZE) && DBUS_Parse(&new_data, rx_buff))
		{
			/* DT7 帧喂给仲裁层，由仲裁层统一写回 remoter，
			   避免与 VTM03 同时直接写 remoter 互相覆盖。 */
			rc_raw_t raw;
			raw.ch0    = new_data.rc.ch[0];
			raw.ch1    = new_data.rc.ch[1];
			raw.ch2    = new_data.rc.ch[2];
			raw.ch3    = new_data.rc.ch[3];
			raw.roller = new_data.rc.ch[4];          /* DT7 拨轮 */
			raw.s1     = new_data.rc.s1;
			raw.s2     = new_data.rc.s2;
			raw.mouse_x   = new_data.mouse.x;
			raw.mouse_y   = new_data.mouse.y;
			raw.mouse_z   = new_data.mouse.z;
			raw.mouse_l   = new_data.mouse.press_l;
			raw.mouse_r   = new_data.mouse.press_r;
			RC_Unified_FeedDt7(&raw);

			dbus_last_update_tick = HAL_GetTick();
			dbus_rx_count++;
		}
		else
		{
			DBUS_ClearData();
			dbus_error_count++;
		}

		DBUS_StartReceive();
	}
	else if (huart->Instance == USART1)
	{
		/* VTM03 遥控器：转发到 VTM 任务 */
		VTM_UartRxEvent(Size);
	}

}

void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
	if(huart->Instance == UART5)
	{
		dbus_last_uart_error = HAL_UART_GetError(huart);
		dbus_error_count++;
		DBUS_ClearData();
		memset(rx_buff, 0, sizeof(rx_buff));
		DBUS_StartReceive();
	}
	else if(huart->Instance == USART10)
	{
		/* HiPNUC IMU：HAL 在 DMA 模式下把任何错误(FE/NE/ORE/PE)当阻塞错误处理，
		   会把 DMA 接收拆掉（CR3.DMAR=0、RxState=READY）。这里清标志并重新装 DMA，
		   否则一次帧错误之后接收永久死亡。 */
		HiPNUC_UartError_Handler(huart);
	}

}

uint8_t DBUS_IsOnline(void)
{
    if ((HAL_GetTick() - dbus_last_update_tick) > DBUS_OFFLINE_TIMEOUT)
    {
        if (remoter.online != 0U)
        {
            DBUS_ClearData();
        }
        return 0U;
    }

    return remoter.online;
}

/**
 * @brief  将上板遥控器16位数据以12位长度发给下板底盘（FDCAN 版，0x300）
 * @note   字节布局与下板 RC_CAN_parse_to_RC_struct 对称，勿单独改动：
 *         data[0] = ch0 高8位, data[1]高4位 = ch0 低4位
 *         data[1]低4位 = ch1 高4位, data[2] = ch1 低8位
 *         data[3] = roll 高8位, data[4]高4位 = roll 低4位
 *         data[4]低4位 = ch2 高4位, data[5] = ch2 低8位
 *         data[6]高4位 = s1, data[6]低4位 = s2, data[7] = 0
 * @param[in] RC_ch0 / RC_ch1 / RC_roll / RC_ch2  摇杆通道，±660 限幅后按 12 位补码打包
 * @param[in] RC_s1 / RC_s2  拨杆，只取低 2 位
 * @retval none
 */
void RC_CAN_send_to_baseboard_chassis(int16_t RC_ch0, int16_t RC_ch1, int16_t RC_roll, int16_t RC_ch2, int16_t RC_s1, int16_t RC_s2)
{
    uint8_t chassis_can_send_data[8] = {0};

    /* ch0：高8位→data[0]，低4位→data[1]高4位 */
    int16_t temp_ch0 = RC_ch0;
    temp_ch0 = (temp_ch0 > 660) ? 660 : (temp_ch0 < -660 ? -660 : temp_ch0);
    uint16_t ch0_12bit = (uint16_t)(temp_ch0 & 0x0FFF);
    chassis_can_send_data[0] = (uint8_t)(ch0_12bit >> 4);
    chassis_can_send_data[1] = (uint8_t)((ch0_12bit & 0x000F) << 4);

    /* ch1：高4位→data[1]低4位，低8位→data[2] */
    int16_t temp_ch1 = RC_ch1;
    temp_ch1 = (temp_ch1 > 660) ? 660 : (temp_ch1 < -660 ? -660 : temp_ch1);
    uint16_t ch1_12bit = (uint16_t)(temp_ch1 & 0x0FFF);
    chassis_can_send_data[1] |= (uint8_t)(ch1_12bit >> 8);
    chassis_can_send_data[2] = (uint8_t)(ch1_12bit & 0x00FF);

    /* roll：高8位→data[3]，低4位→data[4]高4位 */
    int16_t temp_roll = RC_roll;
    temp_roll = (temp_roll > 660) ? 660 : (temp_roll < -660 ? -660 : temp_roll);
    uint16_t roll_12bit = (uint16_t)(temp_roll & 0x0FFF);
    chassis_can_send_data[3] = (uint8_t)(roll_12bit >> 4);
    chassis_can_send_data[4] = (uint8_t)((roll_12bit & 0x000F) << 4);

    /* ch2：高4位→data[4]低4位，低8位→data[5] */
    int16_t temp_ch2 = RC_ch2;
    temp_ch2 = (temp_ch2 > 660) ? 660 : (temp_ch2 < -660 ? -660 : temp_ch2);
    uint16_t ch2_12bit = (uint16_t)(temp_ch2 & 0x0FFF);
    chassis_can_send_data[4] |= (uint8_t)(ch2_12bit >> 8);
    chassis_can_send_data[5] = (uint8_t)(ch2_12bit & 0x00FF);

    /* s1/s2：data[6] 高4位 = s1，低4位 = s2 */
    chassis_can_send_data[6] = (uint8_t)((((RC_s1 & 0x03) << 4) & 0xF0) | (RC_s2 & 0x03));
    chassis_can_send_data[7] = 0;

    fdcanx_send_data(&SEND_DOWN_Board_can, Send_TO_BASEBOARD_RC_ID, chassis_can_send_data, 8);
}

/**
 * @brief  通用摇杆死区：|value| < deadzone 归零，否则原样返回
 * @param  value    摇杆通道值（原始刻度）
 * @param  deadzone 死区阈值（绝对值，>0）
 * @retval 死区内返回 0，死区外原样返回 value（不做减偏置，保持满量程线性）
 */
int16_t apply_deadzone(int16_t value, int16_t deadzone)
{
    if (value > deadzone)       return value;
    if (value < -deadzone)      return value;
    return 0;
}

/**
 * @brief  周期累加：把摇杆通道值换算成角速度，乘 dt 后积分成目标角
 * @param  it  积分器实例（静态变量，跨调用保持状态）
 * @param  ch  摇杆通道值（-660 ~ +660，中位 0）
 * @param  dt  本次累加的控制周期（秒），例如 0.005f（5ms）
 * @retval 累加后的目标角度（deg）
 */
float RC_AngleIntegrate(rc_angle_integrator_t *it, int16_t ch, float dt)
{
    float speed;

    /* 死区：回中时摇杆抖动/漂移不应产生角度 */
    if (ch > it->deadband)
    {
        ch -= it->deadband;
    }
    else if (ch < -it->deadband)
    {
        ch += it->deadband;
    }
    else
    {
        ch = 0;
    }

    /* 摇杆刻度 -> 角速度（deg/s）：打满 = max_speed */
    speed = (float)ch / RC_ANGLE_CH_RANGE * it->max_speed;

    /* 角速度积分成角度：必须乘 dt */
    it->angle += speed * dt;

    /* 限幅（可选；max >= min 时生效） */
    if (it->max_angle > it->min_angle)
    {
        if (it->angle > it->max_angle) it->angle = it->max_angle;
        if (it->angle < it->min_angle) it->angle = it->min_angle;
    }

    return it->angle;
}
