/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
 #include <stdio.h>
 #include <stdarg.h>
/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart6_rx;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}
/* USART3 init function */

void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 100000;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}
/* USART6 init function */

void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PB7     ------> USART1_RX
    PA9     ------> USART1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 DMA Init */
    /* USART1_TX Init */
    hdma_usart1_tx.Instance = DMA2_Stream7;
    hdma_usart1_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_tx.Init.Mode = DMA_NORMAL;
    hdma_usart1_tx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_usart1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart1_tx);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspInit 0 */

  /* USER CODE END USART3_MspInit 0 */
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**USART3 GPIO Configuration
    PC11     ------> USART3_RX
    PC10     ------> USART3_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* USART3 DMA Init */
    /* USART3_RX Init */
    hdma_usart3_rx.Instance = DMA1_Stream1;
    hdma_usart3_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart3_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart3_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart3_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart3_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart3_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart3_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart3_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart3_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart3_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart3_rx);

    /* USART3 interrupt Init */
    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
  /* USER CODE BEGIN USART6_MspInit 0 */

  /* USER CODE END USART6_MspInit 0 */
    /* USART6 clock enable */
    __HAL_RCC_USART6_CLK_ENABLE();

    __HAL_RCC_GPIOG_CLK_ENABLE();
    /**USART6 GPIO Configuration
    PG14     ------> USART6_TX
    PG9     ------> USART6_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

    /* USART6 DMA Init */
    /* USART6_RX Init */
    hdma_usart6_rx.Instance = DMA2_Stream1;
    hdma_usart6_rx.Init.Channel = DMA_CHANNEL_5;
    hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart6_rx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart6_rx);

    /* USART6 interrupt Init */
    HAL_NVIC_SetPriority(USART6_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
  /* USER CODE BEGIN USART6_MspInit 1 */

  /* USER CODE END USART6_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PB7     ------> USART1_RX
    PA9     ------> USART1_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7);

    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9);

    /* USART1 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmatx);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE();

    /**USART3 GPIO Configuration
    PC11     ------> USART3_RX
    PC10     ------> USART3_TX
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_11|GPIO_PIN_10);

    /* USART3 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx);

    /* USART3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
  /* USER CODE BEGIN USART6_MspDeInit 0 */

  /* USER CODE END USART6_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART6_CLK_DISABLE();

    /**USART6 GPIO Configuration
    PG14     ------> USART6_TX
    PG9     ------> USART6_RX
    */
    HAL_GPIO_DeInit(GPIOG, GPIO_PIN_14|GPIO_PIN_9);

    /* USART6 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx);

    /* USART6 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART6_IRQn);
  /* USER CODE BEGIN USART6_MspDeInit 1 */

  /* USER CODE END USART6_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* ===========================================================================
 * USART1 printf —— DMA 非阻塞输出（行原子，绝不发半行）
 *
 * 为什么不是「一字节一次 DMA」：
 *   printf 是逐字节调 fputc 的，每个字节单独启一次 DMA 开销比轮询还大。
 *   所以先攒进行缓冲，遇 '\n' 才把整行一次性推进发送环形缓冲。
 *
 * 三条硬规则（对应"粘包就不要"）：
 *   1. 一行要么完整进环，要么整行丢弃 —— 不会出现「前半行 + 后半行」拼在一起。
 *   2. 一行超过 PRINTF_LINE_SIZE 没换行 → 该行标记作废，到 '\n' 时整行丢。
 *   3. 环里放不下整行就整行丢，绝不做截断（截断同样等于残句）。
 *   丢弃次数/字符数记在 g_printf_drop_lines / g_printf_drop_bytes，调试可看。
 *
 * 数据流：
 *   printf → fputc → 行缓冲 → [整行] → 环形缓冲 → DMA2_Stream7 → USART1
 *                                              ↑
 *                          发送完成中断 TxCplt ─┘ 续传下一段（支持跨环尾）
 * =========================================================================== */

#define PRINTF_RING_SIZE   1024u                  /* 发送环大小，必须是 2 的幂 */
#define PRINTF_RING_MASK   (PRINTF_RING_SIZE - 1u)
#define PRINTF_LINE_SIZE   256u                   /* 单行最大长度，超长整行作废 */

static uint8_t           s_tx_ring[PRINTF_RING_SIZE];
static volatile uint16_t s_tx_head;               /* 生产者：下一个写入位置 */
static volatile uint16_t s_tx_tail;               /* 消费者：已被 DMA 发完的位置 */

static char              s_line[PRINTF_LINE_SIZE];
static volatile uint16_t s_line_len;
static volatile uint8_t  s_line_overflow;         /* 本行超长，等 '\n' 整行丢弃 */

static volatile uint16_t s_dma_len;               /* 在途 DMA 长度，0 = 空闲 */

volatile uint32_t g_printf_drop_lines = 0u;       /* 整行被丢弃的次数 */
volatile uint32_t g_printf_drop_bytes = 0u;       /* 整行被丢弃的字符数 */

/* 环内已占用字节数（含正在 DMA 发送的那一段，tail 只在发送完成后前移） */
static uint16_t printf_ring_used(void)
{
    return (uint16_t)((uint16_t)(s_tx_head - s_tx_tail) & PRINTF_RING_MASK);
}

/**
 * @brief 尝试启动一次 DMA 发送
 * @note  只发「tail 到环尾」这一段连续内存；回绕的剩余部分由 TxCplt 回调续传。
 *        tail 不在这里前移，必须等 DMA 真正发完（否则生产者会覆盖在途数据）。
 */
static void printf_tx_kick(void)
{
    uint32_t primask;
    uint16_t used;
    uint16_t chunk;

    /* 互斥：任务上下文和 DMA 完成中断都会调本函数 */
    primask = __get_PRIMASK();
    __disable_irq();

    if ((s_dma_len != 0u) || (huart1.gState != HAL_UART_STATE_READY))
    {
        __set_PRIMASK(primask);                   /* 上一段还在发，等回调续传 */
        return;
    }

    used = printf_ring_used();
    if (used == 0u)
    {
        __set_PRIMASK(primask);
        return;
    }

    chunk = (uint16_t)(PRINTF_RING_SIZE - s_tx_tail);
    if (chunk > used)
    {
        chunk = used;
    }

    if (HAL_UART_Transmit_DMA(&huart1, &s_tx_ring[s_tx_tail], chunk) == HAL_OK)
    {
        s_dma_len = chunk;
    }

    __set_PRIMASK(primask);
}

/**
 * @brief 把一整块数据原子地推入发送环（不跨任务交错、不半截）
 * @note  空间不足时整块丢弃，宁可少打一行也不让串口出现粘包。
 */
static void printf_push_block(const char *buf, uint16_t len)
{
    uint32_t primask;
    uint16_t i;
    uint16_t free_cnt;

    if ((len == 0u) || (len >= PRINTF_RING_SIZE))
    {
        g_printf_drop_lines++;
        g_printf_drop_bytes += len;
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    free_cnt = (uint16_t)((PRINTF_RING_SIZE - 1u) - printf_ring_used());
    if (free_cnt < len)
    {
        __set_PRIMASK(primask);
        g_printf_drop_lines++;                    /* 放不下整行 → 整行丢，不粘包 */
        g_printf_drop_bytes += len;
        return;
    }

    for (i = 0u; i < len; i++)
    {
        s_tx_ring[s_tx_head] = (uint8_t)buf[i];
        s_tx_head = (uint16_t)((s_tx_head + 1u) & PRINTF_RING_MASK);
    }

    __set_PRIMASK(primask);

    printf_tx_kick();
}

/**
 * @brief printf 的重定向入口（MicroLIB / ARM 标准库都会调它）
 * @note  逐字符攒行，'\n' 时整行提交。返回 ch，避免标准库判定写失败。
 *        「换行 → 整行进环」这一小段全程关中断（printf_push_block 内部
 *        再关一次是嵌套的，安全），保证另一个任务不会在提交途中把该行覆盖掉。
 */
int fputc(int ch, FILE *f)
{
    uint32_t primask;
    uint16_t line_len;
    uint8_t  overflow;

    (void)f;

    primask = __get_PRIMASK();
    __disable_irq();

    if ((uint8_t)ch == (uint8_t)'\n')
    {
        line_len = s_line_len;
        overflow = s_line_overflow;
        s_line_len      = 0u;
        s_line_overflow = 0u;

        if ((overflow == 0u) && (line_len < PRINTF_LINE_SIZE))
        {
            s_line[line_len++] = '\n';
            printf_push_block(s_line, line_len);     /* 整行原子进入发送环 */
        }
        else
        {
            g_printf_drop_lines++;                   /* 本行超长，整行作废 */
        }

        __set_PRIMASK(primask);
        return ch;
    }

    if (s_line_len >= (uint16_t)(PRINTF_LINE_SIZE - 1u))
    {
        s_line_overflow = 1u;   /* 标记超长，后续字符继续吃掉，到 '\n' 整行丢 */
        s_line_len      = 0u;
        __set_PRIMASK(primask);
        return ch;
    }

    s_line[s_line_len++] = (char)ch;
    __set_PRIMASK(primask);

    return ch;
}

/**
 * @brief DMA 发送完成：前移 tail，再把环里剩下的数据续传出去
 * @note  在 USART1 的 TC 中断里被 HAL 调用（gState 此时已回到 READY）。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
    {
        return;
    }

    if (s_dma_len != 0u)
    {
        s_tx_tail = (uint16_t)((s_tx_tail + s_dma_len) & PRINTF_RING_MASK);
        s_dma_len = 0u;
    }

    printf_tx_kick();
}

/**
 * @brief DMA 出错兜底：丢掉卡住的那一段，避免整个打印通道永久堵死
 * @note  gState 由 HAL 的 UART_DMAError 自己恢复，这里不要越权改写，
 *        否则会误伤 USART1 将来可能启用的 RX 状态机。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart->Instance != USART1) || (huart->hdmatx == NULL))
    {
        return;
    }

    if ((s_dma_len != 0u) && (huart->hdmatx->ErrorCode != HAL_DMA_ERROR_NONE))
    {
        s_tx_tail = (uint16_t)((s_tx_tail + s_dma_len) & PRINTF_RING_MASK);
        s_dma_len = 0u;
        g_printf_drop_lines++;
        printf_tx_kick();
    }
}

/**
 * @brief 立即整条发送（不依赖 '\n'，天然原子），推荐在实时任务里用这个
 * @retval 同 vsnprintf：成功返回字符数；整条被丢弃时同样返回字符数，仅计数增加
 * @note   临时缓冲在栈上（PRINTF_LINE_SIZE 字节），注意调用任务栈余量。
 */
int uart1_printf(const char *fmt, ...)
{
    char    tmp[PRINTF_LINE_SIZE];
    va_list ap;
    int     n;

    if (fmt == NULL)
    {
        return -1;
    }

    va_start(ap, fmt);
    n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);

    if (n < 0)
    {
        g_printf_drop_lines++;
        return n;
    }

    if (n >= (int)sizeof(tmp))
    {
        g_printf_drop_lines++;              /* 超长：整条丢弃，不截断 */
        g_printf_drop_bytes += (uint32_t)n;
        return n;
    }

    printf_push_block(tmp, (uint16_t)n);

    return n;
}

/* USER CODE END 1 */

