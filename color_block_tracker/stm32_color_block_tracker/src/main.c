#include "stm32f1xx_hal.h"
#include "uart_receiver.h"
#include "face_tracker.h"
#include "f32c_gimbal.h"
#include "oled_tracker_display.h"
#include <stdio.h>

/*========================================
 * 硬件配置
 *========================================*/
#define LED_PIN   GPIO_PIN_13
#define LED_PORT  GPIOC

/* USART1 调试串口 (PA9=TX) -> PC 用 USB-TTL 看日志 */
UART_HandleTypeDef huart1;

/* 追踪更新周期 (ms). 30Hz, 与 K230 发送频率匹配 */
#define TRACK_UPDATE_INTERVAL_MS   33
/* OLED刷新周期 (ms) */
#define OLED_REFRESH_INTERVAL_MS   200

static void SystemClock_Config(void);
static void LED_Init(void);
static void Debug_UART_Init(void);

/* printf 重定向到 USART1 */
#ifdef __GNUC__
int _write(int fd, char* ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)ptr, (uint16_t)len, 0xFFFF);
    return len;
}
#endif

int main(void)
{
    static Gimbal_Error_t err;
    static Tracker_State_t st_copy;
    static uint32_t last_track_tick = 0;
    static uint32_t last_oled_tick = 0;
    static uint8_t uart_connected = 0;

    /* 【关键】立即喂独立看门狗: 若选项字节开了 IWDG 硬件模式, 上电即计数, 不喂约 1s 复位 */
    IWDG->KR = 0xAAAA;

    HAL_Init();
    SystemClock_Config();
    IWDG->KR = 0xAAAA;    /* 时钟配置期间喂狗 */

    LED_Init();
    Debug_UART_Init();
    IWDG->KR = 0xAAAA;    /* 外设初始化后喂狗 */

    OLED_Init();
    OLED_ShowWelcome();
    /* 800ms 欢迎界面, 期间持续喂独立看门狗 (防硬件看门狗复位) */
    for (int i = 0; i < 80; i++) { HAL_Delay(10); IWDG->KR = 0xAAAA; }

    /* 初始化 F32C 无刷云台 (USART3 + 上电序列) */
    OLED_Clear();
    OLED_String(0, 0, "Init F32C...");
    OLED_Refresh();
    F32C_Init();          /* 内部已全程喂狗 */
    HAL_Delay(200); IWDG->KR = 0xAAAA;

    /* 初始化 K230 误差帧接收 (USART2) */
    OLED_Clear();
    OLED_String(0, 0, "Init UART2...");
    OLED_Refresh();
    UART_Receiver_Init();
    FaceTracker_Init();
    HAL_Delay(200); IWDG->KR = 0xAAAA;

    /* 就绪 */
    OLED_Clear();
    OLED_String(0, 0, "System Ready!");
    OLED_String(0, 16, "Waiting K230..");
    OLED_Refresh();
    HAL_Delay(500); IWDG->KR = 0xAAAA;

    printf("STM32 F32C gimbal tracker started.\r\n");

    /* 主循环 */
    while (1) {
        IWDG->KR = 0xAAAA;   /* 每轮喂独立看门狗, 防复位 */
        uint32_t now = HAL_GetTick();

        /* 1. 取最新误差帧 (中断中已解析) */
        if (UART_Receiver_HasNewData()) {
            err = UART_Receiver_GetResult();
            UART_Receiver_ClearNewData();
        }
        uart_connected = !UART_Receiver_IsTimeout();

        /* 2. 追踪更新 (周期 33ms) */
        if ((now - last_track_tick) >= TRACK_UPDATE_INTERVAL_MS) {
            last_track_tick = now;

            FaceTracker_Update(err.valid, err.ex, err.ey);
            const Tracker_State_t* st = FaceTracker_GetState();

            /* PD 输出 -> F32C 速度指令 (度/秒 -> F32C 单位) */
            int16_t yaw_cmd   = F32C_DegPerSecToCmd(st->pan_vel);
            int16_t pitch_cmd = F32C_DegPerSecToCmd(st->tilt_vel);
            F32C_SetSpeed(F32C_ADDR_YAW,   yaw_cmd);
            F32C_SetSpeed(F32C_ADDR_PITCH, pitch_cmd);
            F32C_Heartbeat();   /* 心跳保活 + 周期反馈请求 */

            /* 调试日志 */
            printf("ERR:%d,%d VEL:%d,%d %s\r\n",
                   err.ex, err.ey,
                   (int)(st->pan_vel), (int)(st->tilt_vel),
                   err.valid ? "TRK" : "LOST");

            /* LED: 追踪中亮, 丢失灭 */
            if (st->is_tracking) {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
            } else {
                HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
            }
        }

        /* 3. OLED 刷新 (周期 200ms) */
        if ((now - last_oled_tick) >= OLED_REFRESH_INTERVAL_MS) {
            last_oled_tick = now;
            const Tracker_State_t* st = FaceTracker_GetState();
            st_copy = *st;
            OLED_ShowTrackerStatus(&err, &st_copy, uart_connected);
            OLED_Refresh();
        }
    }
}

/*========================================
 * 系统时钟 72MHz (HSE 8MHz * PLL9)
 *========================================*/
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                       | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_SYSCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);
}

/*========================================
 * LED 初始化 (PC13 板载 LED, 低电平亮)
 *========================================*/
static void LED_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin   = LED_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);  /* 默认灭 */
}

/*========================================
 * USART1 调试串口 (PA9=TX, 115200)
 * 仅 TX, 用于 printf 日志
 *========================================*/
static void Debug_UART_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        while (1);
    }
}

/*========================================
 * 中断
 *   - SysTick: HAL 时基
 *   - USART2: 在 uart_receiver.c 中定义 (K230 误差帧接收)
 *   - USART3: 在 f32c_gimbal.c 中定义 (F32C 反馈解析, 预留)
 *========================================*/
void SysTick_Handler(void)
{
    HAL_IncTick();
}
