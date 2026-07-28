#ifndef __F32C_GIMBAL_H
#define __F32C_GIMBAL_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ============================================================
 * 轮趣 WHEELTEC F32C 双轴无刷云台 串口驱动 (STM32 -> F32C)
 *
 * ✅ 协议已对照 WHEELTEC 官方例程核对 (2026-07-25)，不再是占位值。
 *    参考工程: 无刷云台_K230色块跟随_F32C_STM32F103C8T6 (motor.h / motor.c)
 *
 * 物理连接:
 *   STM32 PB10 (USART3_TX)  -->  F32C RX
 *   STM32 PB11 (USART3_RX)  -->  F32C TX (反馈用, 可选)
 *   STM32 GND               -->  F32C GND  (必须共地!)
 *   波特率 115200-8-N-1
 *
 * 【F32C 指令帧格式】 (0x7A 帧, 无长度字节):
 *   byte0       0x7A           帧头
 *   byte1       ADDR           轴地址 (1=Yaw/水平, 2=Pitch/俯仰)
 *   byte2       CMD            命令字
 *   byte3..N    DATA           数据 (长度由命令决定, 如速度=2字节)
 *   byte(N+1)   BCC            校验 = 0x7A ^ ADDR ^ CMD ^ DATA... (逐字节异或)
 *   byte(N+2)   0x7B           帧尾
 *   即: 0x7A | ADDR | CMD | [DATA...] | BCC | 0x7B
 *
 * 【F32C 反馈帧格式】 (电机 -> STM32, 固定 9 字节):
 *   0x7A | ADDR | TYPE | D0 D1 D2 D3 | BCC | 0x7B
 *   TYPE: 0x00=速度 0x01=多圈角度 0x02=单圈角度 0x03=加速度 0x04=母线电压
 *   DATA: int32 大端 (速度/角度/电压取低 16 位); BCC = 0x7A^ADDR^TYPE^D0..D3
 *
 * 速度单位: int16 RPM, 大端 (高字节在前), 有符号。
 *   度/秒 与 RPM 换算: 1 RPM = 6 °/s;  RPM = °/s / 6。
 * ============================================================ */

/* 轴地址 (Yaw=1, Pitch=2, 与例程一致) */
#define F32C_ADDR_YAW    0x01   /* 水平轴 (Pan)  */
#define F32C_ADDR_PITCH  0x02   /* 俯仰轴 (Tilt) */

/* 命令字 (已核对, 摘自 motor.h) */
#define F32C_CMD_DISABLE    0x05  /* 失能电机 */
#define F32C_CMD_ENABLE     0x06  /* 使能电机 */
#define F32C_CMD_MODE       0x00  /* 设置工作模式 */
#define F32C_CMD_SPEED      0x01  /* 设置目标速度 (int16 RPM, 大端) */
#define F32C_CMD_MULTI_POS  0x02  /* 设置多圈位置 (int32, 度*10) */
#define F32C_CMD_SINGLE_POS 0x03  /* 设置单圈位置 (uint16, 度*10) */
#define F32C_CMD_ACC        0x07  /* 设置加速度 (uint16, 单位 转/s^2) */
#define F32C_CMD_FEEDBACK   0x0E  /* 请求反馈 */
#define F32C_CMD_SAVE       0x08  /* 保存参数到闪存 */
#define F32C_CMD_CLEAR_MULTI 0x09 /* 多圈角度清零 */
#define F32C_CMD_SET_ZERO   0x0A  /* 单圈绝对角度置零 */
#define F32C_CMD_FACTORY_RST 0x0B /* 恢复出厂设置 */
#define F32C_CMD_SET_ADDR   0x0D  /* 设置电机地址 */

/* 工作模式代码 (已核对) */
#define F32C_MODE_SPEED      0x0000
#define F32C_MODE_MULTI_POS  0x0001
#define F32C_MODE_SINGLE_POS 0x0002

/* 反馈类型 */
#define F32C_FB_SPEED       0x00
#define F32C_FB_MULTI_ANGLE 0x01
#define F32C_FB_SINGLE_ANGLE 0x02
#define F32C_FB_ACC         0x03
#define F32C_FB_VOLTAGE     0x04

/* 帧常量 */
#define F32C_HEADER   0x7A
#define F32C_TAIL     0x7B
#define F32C_MAX_DATA 8

/* 上电初始化默认加速度 (例程 ACC=75) */
#define F32C_DEFAULT_ACC 75

/* 度/秒 -> RPM 换算 (1 RPM = 6 °/s) */
#define F32C_DEG_PER_SEC_TO_RPM(d)  ((float)(d) / 6.0f)

/*========================================
 * 初始化 F32C 驱动 (USART3 + 上电初始化序列)
 *========================================*/
void F32C_Init(void);

/*========================================
 * 发送通用帧: 0x7A | ADDR | CMD | DATA | BCC | 0x7B
 *   BCC = 0x7A ^ ADDR ^ CMD ^ DATA... (逐字节异或)
 *========================================*/
void F32C_SendFrame(uint8_t addr, uint8_t cmd, const uint8_t* data, uint8_t len);

/*========================================
 * 设置某轴目标速度 (int16 RPM, 大端, 有符号)
 *========================================*/
void F32C_SetSpeed(uint8_t addr, int16_t rpm);

/*========================================
 * 设置工作模式 (0x0000=速度, 见 F32C_MODE_*)
 *========================================*/
void F32C_SetMode(uint8_t addr, uint16_t mode);

/*========================================
 * 设置加速度 (单位: 转/s^2, 例程用 75)
 *========================================*/
void F32C_SetAcc(uint8_t addr, uint16_t acc);

/*========================================
 * 使能 / 失能 某轴电机 (无数据)
 *========================================*/
void F32C_Enable(uint8_t addr);
void F32C_Disable(uint8_t addr);

/*========================================
 * 设零位: 当前机械角设为零点(0x0A) + 多圈角清零(0x09), 使上电初始位置=0
 *========================================*/
void F32C_SetZero(void);

/*========================================
 * 心跳保活 + 周期反馈请求 (主循环 ~33ms 调用一次)
 *   - 每 5s 重发 使能+速度模式, 防 F32C 偶发掉状态后失联
 *   - 交替请求两轴角度反馈(0x0E), 维持反馈链路活跃
 *========================================*/
void F32C_Heartbeat(void);

/*========================================
 * 请求 F32C 反馈 (type 见 F32C_FB_*)
 *========================================*/
void F32C_ReqFeedback(uint8_t addr, uint8_t type);

/*========================================
 * 反馈解析: 在 USART3 RX 回调里逐字节喂入,
 * 返回 1 表示收到一帧完整且 BCC 正确的反馈。
 * (需在 F32C_Init 中已开启 RX 中断)
 *========================================*/
uint8_t F32C_ParseRxByte(uint8_t rx_byte);

/* 最近一次解析出的电机数据 (可选, 闭环用) */
typedef struct {
    int16_t  speed;        /* 转速 (RPM) */
    int32_t  multi_angle;  /* 多圈角度 (度*10) */
    uint16_t single_angle; /* 单圈角度 (度*10) */
    int16_t  acc;          /* 加速度 (转/s^2) */
    uint16_t voltage;      /* 母线电压 (0.01V) */
    uint8_t  data_ready;   /* 数据更新标志 */
} F32C_MotorData_t;

extern volatile F32C_MotorData_t F32C_Motor1; /* 地址 0x01 */
extern volatile F32C_MotorData_t F32C_Motor2; /* 地址 0x02 */

/*========================================
 * 度/秒 -> F32C 速度指令 (int16 RPM)
 *   F32C 速度单位是 RPM, 1 RPM = 6 °/s。
 *========================================*/
static inline int16_t F32C_DegPerSecToCmd(float deg_per_s)
{
    return (int16_t)(F32C_DEG_PER_SEC_TO_RPM(deg_per_s));
}

#endif /* __F32C_GIMBAL_H */
