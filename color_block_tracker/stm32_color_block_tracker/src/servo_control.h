#ifndef __SERVO_CONTROL_H
#define __SERVO_CONTROL_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/*========================================
 * SG90 舵机控制模块 (TIM2 PWM双通道)
 *
 * 引脚分配:
 *   PA0 = TIM2_CH1 -> Pan  舵机 (水平旋转)
 *   PA1 = TIM2_CH2 -> Tilt 舵机 (俯仰旋转)
 *
 * PWM参数:
 *   频率 50Hz (周期20ms)
 *   脉宽 500~2500us 对应 0~180度
 *========================================*/

/* 舵机角度范围 */
#define SERVO_ANGLE_MIN     0
#define SERVO_ANGLE_MAX     180
#define SERVO_ANGLE_CENTER  90

/* 通道索引 */
typedef enum {
    SERVO_PAN = 0,    /* 水平舵机 (TIM2_CH1) */
    SERVO_TILT = 1    /* 俯仰舵机 (TIM2_CH2) */
} Servo_Channel_t;

/* 初始化舵机PWM */
void Servo_Init(void);

/* 设置舵机角度 (0~180度, 自动限幅) */
void Servo_SetAngle(Servo_Channel_t ch, float angle);

/* 获取当前舵机角度 */
float Servo_GetAngle(Servo_Channel_t ch);

/* 设置舵机到中心位置 */
void Servo_Center(void);

#endif /* __SERVO_CONTROL_H */
