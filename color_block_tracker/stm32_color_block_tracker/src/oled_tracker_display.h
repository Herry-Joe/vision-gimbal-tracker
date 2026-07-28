#ifndef __OLED_TRACKER_DISPLAY_H
#define __OLED_TRACKER_DISPLAY_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include "uart_receiver.h"
#include "face_tracker.h"

/*========================================
 * 128x64 SSD1306 OLED 色块追踪显示模块
 * 引脚: PB8=SCL, PB9=SDA, PB6=VCC, PB7=GND
 *========================================*/

/* 初始化OLED */
void OLED_Init(void);

/* 刷新屏幕 (把帧缓冲写入OLED) */
void OLED_Refresh(void);

/* 清空帧缓冲 */
void OLED_Clear(void);

/* 基础绘图 */
void OLED_Pixel(uint8_t x, uint8_t y);
void OLED_String(uint8_t x, uint8_t y, const char* s);

/* 显示界面 */
void OLED_ShowWelcome(void);
void OLED_ShowTrackerStatus(const Gimbal_Error_t* err,
                            const Tracker_State_t* tracker_state,
                            uint8_t uart_connected);

#endif /* __OLED_TRACKER_DISPLAY_H */
