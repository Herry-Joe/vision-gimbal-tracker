#ifndef __UART_RECEIVER_H
#define __UART_RECEIVER_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/*========================================
 * 串口接收模块 - 接收 K230(庐山派) 人脸误差帧
 *
 * 使用 USART2 (PA2=TX, PA3=RX), 仅用 RX(PA3)
 * 波特率: 115200-8-N-1
 *
 * 【K230 -> STM32 误差帧协议】(多字节大端序/高字节在前, 共 10 字节)
 *   byte0  0x3C           帧头 H
 *   byte1  0x3B           帧头 L
 *   byte2  TYPE           0x01=有人脸, 0x00=无人脸
 *   byte3  EX_H           误差X int16 高字节 (人脸cx - 图像中心x, 正=偏右)
 *   byte4  EX_L           误差X int16 低字节
 *   byte5  EY_H           误差Y int16 高字节 (人脸cy - 图像中心y, 正=偏下)
 *   byte6  EY_L           误差Y int16 低字节
 *   byte7  SZ_H           人脸框尺寸 uint16 高字节 (max(w,h))
 *   byte8  SZ_L           人脸框尺寸 uint16 低字节
 *   byte9  CRC8           对 byte2..byte8 计算 (多项式 0x07, 初值 0x00, 无反射)
 *
 * 说明: K230 已把"绝对坐标"换算成"相对图像中心的像素误差"再发送,
 *       因此本端无需知道图像分辨率, 直接对 ex/ey 做 PD 视觉伺服即可。
 *========================================*/

/* 帧结构常量 */
#define FRAME_HEADER_H   0x3C
#define FRAME_HEADER_L   0x3B
#define FRAME_PAYLOAD_LEN 7      /* TYPE + EX(2) + EY(2) + SZ(2) */
#define FRAME_TOTAL_LEN  10      /* 头(2) + 负载(7) + CRC(1) */

/* 误差结果结构体 (供追踪算法使用) */
typedef struct {
    uint8_t valid;       /* 1=检测到人脸, 0=无人脸 */
    int16_t ex;          /* 误差X (像素, 有符号) */
    int16_t ey;          /* 误差Y (像素, 有符号) */
    uint16_t size;       /* 人脸框尺寸 (max(w,h)) */
    uint32_t timestamp;  /* 接收时间戳 */
} Gimbal_Error_t;

/* 初始化 USART2 接收 */
void UART_Receiver_Init(void);

/* 获取最新误差结果 (拷贝) */
Gimbal_Error_t UART_Receiver_GetResult(void);

/* 是否有新帧 */
uint8_t UART_Receiver_HasNewData(void);

/* 清除新帧标志 */
void UART_Receiver_ClearNewData(void);

/* 连接超时 (1.5 秒无数据视为掉线) */
uint8_t UART_Receiver_IsTimeout(void);

#endif /* __UART_RECEIVER_H */
