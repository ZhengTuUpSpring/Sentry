#include "rc_dbus.h"
#include "string.h"
#include "stdlib.h"

/* 接收缓冲：DBUS 一帧固定 18 字节 */
uint8_t   dbus_buf[DBUS_FRAME_LEN];
rc_info_t rc_dbus;

/* 当前帧已写入的字节数 */
static volatile uint16_t dbus_rx_len = 0;

dbus_diag_t dbus_diag;

/**
 * @brief  按 DR16 的 DBUS 帧格式解析 18 字节
 * @note   ch0~ch3 / roll 是 11bit，中值 1024，解完范围 -660 ~ +660
 */
static void dbus_parse(rc_info_t *rc, const uint8_t *buff)
{
    rc->ch0  = (int16_t)((buff[0] | ((uint16_t)buff[1] << 8)) & 0x07FF) - 1024;
    rc->ch1  = (int16_t)(((buff[1] >> 3) | ((uint16_t)buff[2] << 5)) & 0x07FF) - 1024;
    rc->ch2  = (int16_t)(((buff[2] >> 6) | ((uint16_t)buff[3] << 2) | ((uint16_t)buff[4] << 10)) & 0x07FF) - 1024;
    rc->ch3  = (int16_t)(((buff[4] >> 1) | ((uint16_t)buff[5] << 7)) & 0x07FF) - 1024;
    rc->roll = (int16_t)((buff[16] | ((uint16_t)buff[17] << 8)) & 0x07FF) - 1024;

    rc->sw1 = (uint8_t)(((buff[5] >> 4) & 0x0C) >> 2);
    rc->sw2 = (uint8_t)((buff[5] >> 4) & 0x03);

    /* 超范围说明这帧是错的（丢字节 / 帧错位），整帧清零，别让脏值进控制环 */
    if (abs(rc->ch0) > 660 || abs(rc->ch1) > 660 ||
        abs(rc->ch2) > 660 || abs(rc->ch3) > 660 ||
        abs(rc->roll) > 660)
    {
        memset(rc, 0, sizeof(*rc));
    }
}

/**
 * @brief  DBUS 初始化：打开 USART3 接收中断
 * @note   必须在 MX_USART3_UART_Init() 之后调用。
 *         先关掉 CR3 的 DMAR 位，避免 DMA 把 DR 抢先读走。
 */
void dbus_init(void)
{
    memset(&rc_dbus, 0, sizeof(rc_dbus));
    memset(dbus_buf, 0, sizeof(dbus_buf));
    memset(&dbus_diag, 0, sizeof(dbus_diag));
    dbus_rx_len = 0;

    CLEAR_BIT(DBUS_HUART.Instance->CR3, USART_CR3_DMAR);

    __HAL_UART_CLEAR_IDLEFLAG(&DBUS_HUART);

    __HAL_UART_ENABLE_IT(&DBUS_HUART, UART_IT_RXNE);   /* 每收到一个字节进中断 */
    __HAL_UART_ENABLE_IT(&DBUS_HUART, UART_IT_IDLE);   /* 帧结束 / 重同步      */
}

/**
 * @brief  USART3 中断里调用
 * @note   不调用 HAL_UART_IRQHandler：HAL 一旦检测到 ORE 会执行 UART_EndRxTransfer()，
 *         把 RXNEIE 关掉并清 DMAR，等于一次溢出就把接收通道彻底关死。
 *         这里自己清所有标志（都是读 SR + 读 DR）。
 */
void dbus_uart_irq_handler(UART_HandleTypeDef *huart)
{
    uint32_t sr;

    if (huart != &DBUS_HUART) return;

    sr = huart->Instance->SR;

    /* ---- 1. 每收到一个字节 ---- */
    if (sr & USART_SR_RXNE)
    {
        uint8_t b = (uint8_t)(huart->Instance->DR & 0xFFU);   /* 读 DR 同时清 RXNE */

        if (dbus_rx_len < DBUS_FRAME_LEN)
        {
            dbus_buf[dbus_rx_len++] = b;

            if (dbus_rx_len == DBUS_FRAME_LEN)                /* 定长帧收满，立刻解析 */
            {
                dbus_parse(&rc_dbus, dbus_buf);
                dbus_diag.frame_ok++;
                dbus_rx_len = 0;
            }
        }
        else
        {
            dbus_rx_len = 0;                                  /* 兜底重来 */
            dbus_diag.frame_err++;
        }
    }
    else if (sr & USART_SR_ORE)
    {
        /* 溢出：读 SR + 读 DR 才能清，不清会永久卡死接收 */
        (void)huart->Instance->SR;
        (void)huart->Instance->DR;
    }

    if (sr & (USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        (void)huart->Instance->SR;
        (void)huart->Instance->DR;                            /* 读 SR + 读 DR 清 FE/NE/PE */
    }

    /* ---- 2. 帧结束：只做重同步 ---- */
    if ((sr & USART_SR_IDLE) && (huart->Instance->CR1 & USART_CR1_IDLEIE))
    {
        if (dbus_rx_len != 0)                                 /* 帧尾有残字 = 这帧不齐 */
        {
            dbus_diag.frame_err++;
            dbus_rx_len = 0;
        }

        __HAL_UART_CLEAR_IDLEFLAG(huart);
    }
}
