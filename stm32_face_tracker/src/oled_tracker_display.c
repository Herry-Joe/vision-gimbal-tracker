#include "oled_tracker_display.h"
#include <string.h>
#include <stdio.h>

extern const uint8_t OLED_F8x16[][16];

/*========================================
 * 硬件引脚
 *========================================*/
#define SCL_PORT GPIOB
#define SCL_PIN  GPIO_PIN_8
#define SDA_PORT GPIOB
#define SDA_PIN  GPIO_PIN_9

#define W_SCL(x) HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define W_SDA(x) HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

#define ADDR 0x78
#define SCR_W 128
#define SCR_H 64
#define FONT_W 8
#define FONT_H 16

static uint8_t fb[1024];

/*========================================
 * 软件I2C延时
 * 72MHz 下若不加延时, SCL 翻转太快(~1~2MHz)超出 SSD1306 采样能力,
 * 导致数据位丢失 -> 显示乱码/缺笔画/方块。
 * 这里把 I2C 降到约 100~200kHz (每半周期数 µs)。
 * 若烧录后仍乱码 -> 加大 OLED_I2C_DELAY; 若 OLED 刷新明显变慢 -> 减小。
 *========================================*/
#define OLED_I2C_DELAY  60
static void i2c_delay(void)
{
    volatile uint32_t i;
    for (i = 0; i < OLED_I2C_DELAY; i++);
}

/*========================================
 * 软件I2C
 *========================================*/
static void i2c_start(void)
{
    W_SDA(1); W_SCL(1); i2c_delay();
    W_SDA(0); i2c_delay();
    W_SCL(0); i2c_delay();
}

static void i2c_stop(void)
{
    W_SDA(0); i2c_delay();
    W_SCL(1); i2c_delay();
    W_SDA(1); i2c_delay();
}

static void i2c_write(uint8_t d)
{
    uint8_t i;
    for (i = 0; i < 8; i++) {
        W_SDA(!!(d & (0x80 >> i)));
        i2c_delay();
        W_SCL(1); i2c_delay(); W_SCL(0); i2c_delay();
    }
    W_SDA(0);
    i2c_delay();
    W_SCL(1); i2c_delay(); W_SCL(0); i2c_delay();
}

static void wr_cmd(uint8_t cmd)
{
    i2c_start(); i2c_write(ADDR); i2c_write(0x00); i2c_write(cmd); i2c_stop();
}

/*========================================
 * 初始化OLED
 *========================================*/
void OLED_Init(void)
{
    GPIO_InitTypeDef g;
    uint32_t i, j;

    for (i = 0; i < 1000; i++)
        for (j = 0; j < 1000; j++);

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB6=OLED_VCC (推挽高), PB7=OLED_GND (推挽低) */
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);

    g.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);

    /* PB8=SCL, PB9=SDA (开漏) */
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pin = SCL_PIN; HAL_GPIO_Init(SCL_PORT, &g);
    g.Pin = SDA_PIN; HAL_GPIO_Init(SDA_PORT, &g);
    W_SCL(1); W_SDA(1);

    wr_cmd(0xAE);
    wr_cmd(0xD5); wr_cmd(0x80);
    wr_cmd(0xA8); wr_cmd(0x3F);
    wr_cmd(0xD3); wr_cmd(0x00);
    wr_cmd(0x40);
    wr_cmd(0xA1);
    wr_cmd(0xC8);
    wr_cmd(0xDA); wr_cmd(0x12);
    wr_cmd(0x81); wr_cmd(0xCF);
    wr_cmd(0xD9); wr_cmd(0xF1);
    wr_cmd(0xDB); wr_cmd(0x30);
    wr_cmd(0xA4);
    wr_cmd(0xA6);
    wr_cmd(0x8D); wr_cmd(0x14);
    wr_cmd(0xAF);

    OLED_Clear();
    OLED_Refresh();
}

static void set_cursor(uint8_t page, uint8_t col)
{
    wr_cmd(0xB0 | page);
    wr_cmd(0x10 | ((col & 0xF0) >> 4));
    wr_cmd(0x00 | (col & 0x0F));
}

void OLED_Refresh(void)
{
    uint8_t page, col;
    for (page = 0; page < 8; page++) {
        set_cursor(page, 0);
        i2c_start();
        i2c_write(ADDR);
        i2c_write(0x40);
        for (col = 0; col < 128; col++) {
            i2c_write(fb[page * 128 + col]);
        }
        i2c_stop();
    }
}

void OLED_Clear(void)
{
    uint16_t i;
    for (i = 0; i < 1024; i++) fb[i] = 0;
}

void OLED_Pixel(uint8_t x, uint8_t y)
{
    if (x > 127 || y > 63) return;
    fb[x + (y >> 3) * 128] |= (1 << (y & 7));
}

static void OLED_Char(uint8_t x, uint8_t y, char c)
{
    uint8_t col, row;
    if (c < ' ' || c > '~') return;
    for (col = 0; col < 8; col++) {
        uint8_t d = OLED_F8x16[c - ' '][col];
        for (row = 0; row < 8; row++) {
            if (d & (1 << row)) OLED_Pixel(x + col, y + row);
        }
        d = OLED_F8x16[c - ' '][col + 8];
        for (row = 0; row < 8; row++) {
            if (d & (1 << row)) OLED_Pixel(x + col, y + 8 + row);
        }
    }
}

void OLED_String(uint8_t x, uint8_t y, const char* s)
{
    while (*s) {
        OLED_Char(x, y, *s);
        x += 8;
        s++;
    }
}

/*========================================
 * 反色字符串 (用于状态栏)
 *========================================*/
static void OLED_String_Inv(uint8_t x, uint8_t y, const char* s)
{
    /* 先填白底 */
    const char* p = s;
    uint8_t col_x = x;
    while (*p) {
        uint8_t col, row;
        for (col = 0; col < 8; col++) {
            for (row = 0; row < 16; row++) {
                uint8_t px = col_x + col;
                uint8_t py = y + row;
                if (px <= 127 && py <= 63) {
                    fb[px + (py >> 3) * 128] |= (1 << (py & 7));
                }
            }
        }
        col_x += 8;
        p++;
    }
    /* 再写字 (黑色 = 清除像素) */
    p = s;
    col_x = x;
    while (*p) {
        char c = *p;
        if (c >= ' ' && c <= '~') {
            uint8_t col, row;
            for (col = 0; col < 8; col++) {
                uint8_t d = OLED_F8x16[c - ' '][col];
                for (row = 0; row < 8; row++) {
                    if (!(d & (1 << row))) {
                        uint8_t px = col_x + col;
                        uint8_t py = y + row;
                        if (px <= 127 && py <= 63) {
                            fb[px + (py >> 3) * 128] &= ~(1 << (py & 7));
                        }
                    }
                }
                d = OLED_F8x16[c - ' '][col + 8];
                for (row = 0; row < 8; row++) {
                    if (!(d & (1 << row))) {
                        uint8_t px = col_x + col;
                        uint8_t py = y + 8 + row;
                        if (px <= 127 && py <= 63) {
                            fb[px + (py >> 3) * 128] &= ~(1 << (py & 7));
                        }
                    }
                }
            }
        }
        col_x += 8;
        p++;
    }
}

/*========================================
 * 欢迎界面
 *========================================*/
void OLED_ShowWelcome(void)
{
    OLED_Clear();
    OLED_String((SCR_W - FONT_W * 8) / 2, SCR_H / 2 - FONT_H,    "Face    ");
    OLED_String((SCR_W - FONT_W * 8) / 2, SCR_H / 2 + 2,         "Tracker ");
    OLED_Refresh();
}

/*========================================
 * 显示追踪状态界面
 *
 * 布局:
 *  ┌────────────────────────┐
 *  │ F32C GIMBAL       CONN │  状态栏 (反色)
 *  │ ─────────────────────  │
 *  │ ERR:  +20  +5          │  像素误差 (K230)
 *  │ SIZE:  120             │  人脸框尺寸 (距离估计)
 *  │ VP:   +12  VT:  -8     │  目标角速度 (度/秒)
 *  │ TRK                  L │  状态 / 丢失
 *  └────────────────────────┘
 *========================================*/
void OLED_ShowTrackerStatus(const Gimbal_Error_t* err,
                            const Tracker_State_t* tracker_state,
                            uint8_t uart_connected)
{
    char buf[24];

    OLED_Clear();

    /* 状态栏 (反色背景) */
    {
        uint8_t x;
        for (x = 0; x < 128; x++) {
            fb[x] = 0xFF;
            fb[x + 128] = 0xFF;
        }
        OLED_String_Inv(0, 0, "F32C GIMBAL");
        if (uart_connected) {
            OLED_String_Inv(128 - 8 * 4, 0, "CONN");
        } else {
            OLED_String_Inv(128 - 8 * 4, 0, "DISC");
        }
    }

    /* 分隔线 (虚线) */
    {
        uint8_t x;
        for (x = 0; x < 128; x += 4) OLED_Pixel(x, 16);
    }

    /* 像素误差 */
    OLED_String(0, 18, "ERR:");
    if (err->valid) {
        snprintf(buf, sizeof(buf), "%+d,%+d", err->ex, err->ey);
        OLED_String(32, 18, buf);
    } else {
        OLED_String(32, 18, "+0,+0");
    }

    /* 人脸框尺寸 */
    OLED_String(0, 34, "SIZE:");
    if (err->valid) {
        snprintf(buf, sizeof(buf), "%d", err->size);
        OLED_String(40, 34, buf);
    } else {
        OLED_String(40, 34, "----");
    }

    /* 目标角速度 */
    OLED_String(0, 50, "VP:");
    snprintf(buf, sizeof(buf), "%+4d", (int)(tracker_state->pan_vel));
    OLED_String(16, 50, buf);

    OLED_String(64, 50, "VT:");
    snprintf(buf, sizeof(buf), "%+4d", (int)(tracker_state->tilt_vel));
    OLED_String(80, 50, buf);

    /* 状态指示 (右下角) */
    if (tracker_state->is_tracking) {
        OLED_String(104, 50, "TRK");
    } else {
        OLED_String(104, 50, "L  ");
    }
}
