#include "uart_receiver.h"
#include <string.h>

/*========================================
 * 私有变量
 *========================================*/
static UART_HandleTypeDef huart2;
static Gimbal_Error_t current_result;
static volatile uint8_t has_new_data = 0;

/* 连接超时检测 */
static volatile uint32_t last_recv_tick = 0;
static volatile uint8_t ever_received = 0;

/* 单字节中断接收缓冲 */
static volatile uint8_t rx_byte;

/* 帧解析状态机 */
typedef enum {
    RX_S_HEADER_H = 0,   /* 等 0x3C */
    RX_S_HEADER_L,       /* 等 0x3B */
    RX_S_PAYLOAD,        /* 收 7 字节负载 */
    RX_S_CRC             /* 收 1 字节 CRC */
} RX_State_t;

static volatile RX_State_t rx_state = RX_S_HEADER_H;
static uint8_t payload[FRAME_PAYLOAD_LEN];
static volatile uint8_t payload_idx = 0;

/*========================================
 * 私有函数声明
 *========================================*/
static void USART2_Init(void);
static void GPIO_Init(void);
static void NVIC_Init(void);
static uint8_t crc8(const uint8_t* data, uint8_t len);
static void parse_payload(void);

/*========================================
 * CRC8 (多项式 0x07, 初值 0x00, 无反射)
 * 与 K230 端 Python crc8() 完全一致
 *========================================*/
static uint8_t crc8(const uint8_t* data, uint8_t len)
{
    uint8_t crc = 0x00;
    uint8_t i, j;
    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x80)
                crc = (uint8_t)((crc << 1) ^ 0x07);
            else
                crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/*========================================
 * 解析 7 字节负载 -> 填充 current_result
 * 负载布局: [0]TYPE [1]EX_H [2]EX_L [3]EY_H [4]EY_L [5]SZ_H [6]SZ_L
 *========================================*/
static void parse_payload(void)
{
    Gimbal_Error_t tmp;
    tmp.valid = (payload[0] == 0x01) ? 1 : 0;

    /* int16 符号扩展 */
    int16_t ex = (int16_t)(((uint16_t)payload[1] << 8) | payload[2]);
    int16_t ey = (int16_t)(((uint16_t)payload[3] << 8) | payload[4]);
    uint16_t sz = (uint16_t)(((uint16_t)payload[5] << 8) | payload[6]);

    tmp.ex = ex;
    tmp.ey = ey;
    tmp.size = sz;
    tmp.timestamp = HAL_GetTick();

    current_result = tmp;
    has_new_data = 1;
    last_recv_tick = HAL_GetTick();
    ever_received = 1;
}

/*========================================
 * 初始化
 *========================================*/
void UART_Receiver_Init(void)
{
    memset(&current_result, 0, sizeof(Gimbal_Error_t));
    memset(payload, 0, sizeof(payload));

    GPIO_Init();
    USART2_Init();
    NVIC_Init();

    rx_state = RX_S_HEADER_H;
    payload_idx = 0;

    HAL_UART_Receive_IT(&huart2, (uint8_t*)&rx_byte, 1);
}

/*========================================
 * GPIO 初始化 (PA2=TX, PA3=RX)
 *========================================*/
static void GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA2 = USART2_TX (复用推挽) */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA3 = USART2_RX (浮空输入) */
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/*========================================
 * USART2 初始化 (115200-8-N-1)
 *========================================*/
static void USART2_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK) {
        while (1);
    }
}

/*========================================
 * NVIC 初始化
 *========================================*/
static void NVIC_Init(void)
{
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/*========================================
 * USART2 中断服务函数
 *========================================*/
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/*========================================
 * 接收完成回调 (逐字节状态机)
 *========================================*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        uint8_t byte = rx_byte;

        switch (rx_state) {
            case RX_S_HEADER_H:
                if (byte == FRAME_HEADER_H) {
                    rx_state = RX_S_HEADER_L;
                }
                break;

            case RX_S_HEADER_L:
                if (byte == FRAME_HEADER_L) {
                    payload_idx = 0;
                    rx_state = RX_S_PAYLOAD;
                } else {
                    /* 不是 0x3B, 可能 0x3C 后跟错误字节, 重新等 0x3C */
                    rx_state = (byte == FRAME_HEADER_H) ? RX_S_HEADER_L : RX_S_HEADER_H;
                }
                break;

            case RX_S_PAYLOAD:
                payload[payload_idx++] = byte;
                if (payload_idx >= FRAME_PAYLOAD_LEN) {
                    rx_state = RX_S_CRC;
                }
                break;

            case RX_S_CRC: {
                uint8_t calc = crc8(payload, FRAME_PAYLOAD_LEN);
                if (calc == byte) {
                    parse_payload();   /* CRC 通过 -> 提交结果 */
                }
                /* 无论成功与否, 回到等待下一帧头 */
                rx_state = RX_S_HEADER_H;
                payload_idx = 0;
                break;
            }

            default:
                rx_state = RX_S_HEADER_H;
                payload_idx = 0;
                break;
        }

        HAL_UART_Receive_IT(&huart2, (uint8_t*)&rx_byte, 1);
    }
}

/*========================================
 * 获取最新结果
 *========================================*/
Gimbal_Error_t UART_Receiver_GetResult(void)
{
    return current_result;
}

uint8_t UART_Receiver_HasNewData(void)
{
    return has_new_data;
}

void UART_Receiver_ClearNewData(void)
{
    has_new_data = 0;
}

uint8_t UART_Receiver_IsTimeout(void)
{
    if (!ever_received) return 1;
    return (HAL_GetTick() - last_recv_tick) > 1500 ? 1 : 0;
}
