/*
 * Copyright (c) 2006-2024, HiPNUC
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * HiPNUC Decoder Library
 * 
 * This file contains the declarations for the HiPNUC decoder functions and data structures.
 * It provides an interface for decoding HiPNUC protocol messages, including IMU and INS data.
 */

#ifndef __HIPNUC_DEC_H__
#define __HIPNUC_DEC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "usart.h"

#ifdef QT_CORE_LIB
#pragma pack(push)
#pragma pack(1)
#endif

/* HiPNUC protocol constants */
#define HIPNUC_MAX_RAW_SIZE     (256)   /* Maximum size of raw message buffer */

/* 0x91 整帧长度 = 6 字节协议头 + 76 字节 sizeof(hi91_t) = 82 */
#define HIPNUC_FRAME_LEN        (82)

/* DMA 实际接收长度 = 帧长 + 8 字节余量。
   实测 DMA 起点不一定正好落在帧边界（会偏 1~几个字节），多收几个字节才能在缓冲内搜到帧头。
   余量必须 >= 最大可能的偏移量（实测偏移 1，取 8 足够） */
#define HIPNUC_RX_LEN           (HIPNUC_FRAME_LEN + 8)

/* 方案B：CIRCULAR DMA 环形缓冲长度（DMA 永不停止，任务按写指针增量消费） */
#define HIPNUC_RING_SIZE        (512)

/**
 * Packet 0x91: IMU data (floating point)
 */
typedef struct __attribute__((__packed__))
{
    uint8_t         tag;            /* Data packet tag, if tag = 0x00, means that this packet is null */
    uint16_t        pps_sync_stamp; /* PPS synchronization time in milliseconds */
    int8_t          temp;           /* Temperature */
    float           air_pressure;   /* Pressure */
    uint32_t        system_time;    /* Timestamp */
    float           acc[3];         /* Accelerometer data (x, y, z) */
    float           gyr[3];         /* Gyroscope data (x, y, z) */
    float           mag[3];         /* Magnetometer data (x, y, z) */
    float           roll;           /* Roll angle */
    float           pitch;          /* Pitch angle */
    float           yaw;            /* Yaw angle */
    float           quat[4];        /* Quaternion (w, x, y, z) */
} hi91_t;

/**
 * Packet 0x92: IMU data (integer type)
 */
typedef struct __attribute__((__packed__))
{
    uint8_t         tag;            /* Data packet tag */
    uint16_t        status;         /* Status information */
    int8_t          temperature;    /* Temperature */
    uint16_t        pps_sync_stamp; /* Synchronization time */
    int16_t         air_pressure;   /* Air pressure */
    int16_t         reserved;       /* Reserved field */
    int16_t         gyr_b[3];       /* Gyroscope data (raw) */
    int16_t         acc_b[3];       /* Accelerometer data (raw) */
    int16_t         mag_b[3];       /* Magnetometer data (raw) */
    int32_t         roll;           /* Roll angle (raw) */
    int32_t         pitch;          /* Pitch angle (raw) */
    int32_t         yaw;            /* Yaw angle (raw) */
    int16_t         quat[4];        /* Quaternion (raw) */
} hi92_t;

/**
 * Packet 0x81: INS data, including lat, lon, eul, quat, raw IMU data 
 */
typedef struct __attribute__((__packed__))
{
    uint8_t         tag;            /* Data packet tag */
    uint16_t        status;         /* Status information */
    uint8_t         ins_status;     /* INS status */
    uint16_t        gpst_wn;        /* GPS time: week number */
    uint32_t        gpst_tow;       /* GPS time: time of week */
    uint16_t        pps_sync_stamp; /* Synchronization time */
    int16_t         gyr_b[3];       /* Gyroscope data (raw) */
    int16_t         acc_b[3];       /* Accelerometer data (raw) */
    int16_t         mag_b[3];       /* Magnetometer data (raw) */
    int16_t         air_pressure;   /* Air pressure */
    int16_t         reserved1;      /* Reserved field */
    int8_t          temperature;    /* Temperature */
    uint8_t         utc_year;       /* UTC year */
    uint8_t         utc_month;      /* UTC month */
    uint8_t         utc_day;        /* UTC day */
    uint8_t         utc_hour;       /* UTC hour */
    uint8_t         utc_min;        /* UTC minute */
    uint16_t        utc_msec;       /* UTC milliseconds */
    int16_t         roll;           /* Roll angle */
    int16_t         pitch;          /* Pitch angle */
    uint16_t        yaw;            /* Yaw angle */
    int16_t         quat[4];        /* Quaternion */
    int32_t         ins_lon;        /* INS longitude */
    int32_t         ins_lat;        /* INS latitude */
    int32_t         ins_msl;        /* INS mean sea level altitude */
    uint8_t         pdop;           /* Position dilution of precision */
    uint8_t         hdop;           /* Horizontal dilution of precision */
    uint8_t         solq_pos;       /* Solution quality for position */
    uint8_t         nv_pos;         /* Number of satellites used for position */
    uint8_t         solq_heading;   /* Solution quality for heading */
    uint8_t         nv_heading;     /* Number of satellites used for heading */
    uint8_t         diff_age;       /* Differential age */
    int16_t         undulation;     /* Undulation */
    uint8_t         ant_status;     /* Reserved field */
    int16_t         vel_enu[3];     /* Velocity in ENU frame */
    int16_t         acc_enu[3];     /* Acceleration in ENU frame */
    int32_t         gnss_lon;       /* GNSS longitude */
    int32_t         gnss_lat;       /* GNSS latitude */
    int32_t         gnss_msl;       /* GNSS mean sea level altitude */
    uint8_t         reserved2[2];   /* Reserved field */
} hi81_t;

/**
 * HiPNUC raw data structure
 */
typedef struct
{
    int nbyte;                          /* Number of bytes in message buffer */ 
    int len;                            /* Message length (bytes) */
    uint8_t buf[HIPNUC_MAX_RAW_SIZE];   /* Message raw buffer */
    hi91_t hi91;                        /* Decoded 0x91 packet data */
    hi92_t hi92;                        /* Decoded 0x92 packet data */
    hi81_t hi81;                        /* Decoded 0x81 packet data */
} hipnuc_raw_t;

#ifdef QT_CORE_LIB
#pragma pack(pop)
#endif

/**
 * @brief Process one byte of input data for HiPNUC decoder
 *
 * @param raw Pointer to hipnuc_raw_t structure
 * @param data Input byte to process
 * @return int 1 if a complete packet was successfully decoded, 0 if more data is needed, -1 on error
 */
//int hipnuc_input(hipnuc_raw_t *raw, uint8_t data);

/**
 * @brief Dump decoded HiPNUC packet data to a string buffer
 *
 * @param raw Pointer to hipnuc_raw_t structure containing decoded data
 * @param buf Output buffer to store the formatted string
 * @param buf_size Size of the output buffer
 * @return int Number of characters written to the buffer
 */
 int hipnuc_input(hipnuc_raw_t *raw, uint8_t data);
int hipnuc_dump_packet(hipnuc_raw_t *raw, char *buf, size_t buf_size);

void HiPNUC_DMA_Init(UART_HandleTypeDef* huart,hipnuc_raw_t *hipnuc_raw);
void HiPNUC_DMA_ReArm(UART_HandleTypeDef *huart);                           /* 错误恢复：重新装载 CIRCULAR DMA */
void HiPNUC_Ring_Poll(UART_HandleTypeDef *huart, hipnuc_raw_t *hipnuc_raw); /* 任务轮询：消费环形缓冲增量 */
void HiPNUC_IDLE_Handle(UART_HandleTypeDef* huart, DMA_HandleTypeDef* hdma,hipnuc_raw_t *hipnuc_raw);
void HiPNUC_Process(hipnuc_raw_t *hipnuc_raw);

/**
 * @brief IMU 接收诊断（Keil Watch 展开 hipnuc_diag 即可看到四个计数）
 *        irq_cnt/idle_cnt : 判断"中断有没有进、是不是 IDLE"
 *        crc_fail/ok_cnt  : 判断"有数据但解不开"还是"解开了但格式不对"
 */
typedef struct
{
    volatile uint32_t irq_cnt;    /* USART10 中断进入次数（含 IDLE 与错误） */
    volatile uint32_t idle_cnt;   /* IDLE 命中次数 */
    volatile uint32_t rx_cplt;    /* 方案B 残留（IDLE 方案下恒 0，正常现象） */
    volatile uint32_t crc_fail;   /* 帧头找不到 / CRC 校验失败次数 */
    volatile uint32_t ok_cnt;     /* 帧头+CRC 都通过、进入 parse_data 的次数 */
    volatile uint32_t hdr_shift;  /* 最近一次帧头在缓冲区内的偏移量（0 = 正好对齐） */
    volatile uint32_t err_cnt;    /* USART10 错误中断次数（FE/NE/ORE/PE，HAL 会中止 DMA） */
    volatile uint32_t err_code;   /* 最近一次 HAL_UART_GetError() 的值（FE=4, NE=2, ORE=8, PE=1） */
    volatile uint32_t rx_len;     /* 最近一次 IDLE 时 DMA 实际收到的字节数（正常应为 82） */
} hipnuc_diag_t;

extern hipnuc_diag_t hipnuc_diag;   /* 实体定义在 hipnuc_imu_task.c */

#ifdef __cplusplus
}
#endif

#endif /* __HIPNUC_DEC_H__ */
