#include "f32c_gimbal.h"

/* ============================================================
 * 轮趣 WHEELTEC F32C 双轴无刷云台驱动
 * 协议已对照官方例程核对 (motor.c / motor.h)。
 * 帧格式: 0x7A | ADDR | CMD | [DATA...] | BCC | 0x7B
 *   BCC = 0x7A ^ ADDR ^ CMD ^ DATA... (逐字节异或, 含帧头)
 * ============================================================ */

/*========================================
 * 私有变量
 *========================================*/
static UART_HandleTypeDef huart3;

/* 反馈接收状态机 / 数据 */
volatile F32C_MotorData_t F32C_Motor1 = {0};  /* 地址 0x01 */
volatile F32C_MotorData_t F32C_Motor2 = {0};

static uint8_t  f32c_rx_buf[9];
static uint8_t  f32c_rx_index = 0;
static uint8_t  f32c_rx_state = 0;   /* 0:帧头 1:地址 2:类型 3:数据(4B) 4:校验 5:帧尾 */

/* [参考 laser-target bldc_gimbal] 指令最小间隔: F32C 内部 DMA 空闲中断逐字节拼帧,
 * 多条指令连发(<1ms)会被丢 -> 使能/速度失效。统一在此保证 >=2ms 间隔。 */
#define F32C_CMD_INTERVAL_MS  2
/* 心跳间隔: 周期性重发 使能+速度模式, 防 F32C 偶发掉状态后失联 */
#define F32C_HEARTBEAT_MS     5000

/* 0x00 唤醒字节: 官方 MiniBalance.c 不发, 但部分硬件需在电机就绪(1.5s)前先发 0x00 激活
 * F32C 串口接收, 否则整机无响应。若你的硬件不需要, 把本值改为 0 重新编译即可。 */
#define F32C_WAKEUP_ENABLE    1

static uint32_t g_last_send_tick = 0;
static uint32_t g_last_heartbeat_tick = 0;

/* 喂独立看门狗: 寄存器直写, 不依赖 HAL; IWDG 无论是否使能均安全。
 * 若 BluePill 选项字节开了 IWDG 硬件模式, 上电即计数, 不喂约 1s 后复位。 */
static void F32C_FeedIWDG(void) { IWDG->KR = 0xAAAA; }

/*========================================
 * 私有函数声明
 *========================================*/
static void GPIO_Init(void);
static void USART3_Init(void);
static void NVIC_Init(void);
static uint8_t F32C_CalcBCC(const uint8_t* data, uint8_t len);

/*========================================
 * GPIO 初始化 (PB10=TX, PB11=RX)
 *========================================*/
static void GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB10 = USART3_TX (复用推挽输出) */
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PB11 = USART3_RX (上拉输入, 与例程一致更稳) */
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/*========================================
 * USART3 初始化 (115200-8-N-1)
 *========================================*/
static void USART3_Init(void)
{
    __HAL_RCC_USART3_CLK_ENABLE();

    huart3.Instance = USART3;
    huart3.Init.BaudRate = 115200;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart3) != HAL_OK) {
        while (1);
    }
}

static void NVIC_Init(void)
{
    /* USART3 中断: 用于接收 F32C 反馈帧 */
    HAL_NVIC_SetPriority(USART3_IRQn, 2, 2);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    /* 手动使能 RXNE 中断 (不依赖 HAL 的 Receive_IT, 避免与 uart_receiver.c
       里的全局 HAL_UART_RxCpltCallback 冲突) */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
}

/* USART3 中断: 手动处理接收 (与 USART2 的 RxCpltCallback 解耦)
 *   - RXNE: 读 DR, 喂给反馈解析器
 *   - ORE : 读 DR 清除溢出, 否则 RX 会卡死 (与参考 usart.c 处理一致)
 * 本文件不用 HAL 异步收/发 (TX 用阻塞 HAL_UART_Transmit), 故无需 HAL_UART_IRQHandler。
 */
void USART3_IRQHandler(void)
{
    uint32_t sr = huart3.Instance->SR;
    if (sr & UART_FLAG_RXNE) {
        uint8_t b = (uint8_t)(huart3.Instance->DR);
        F32C_ParseRxByte(b);
    } else if (sr & UART_FLAG_ORE) {
        (void)huart3.Instance->DR;   /* 清溢出 */
    }
}

/*========================================
 * BCC 校验 (异或)
 *========================================*/
static uint8_t F32C_CalcBCC(const uint8_t* data, uint8_t len)
{
    uint8_t bcc = 0;
    for (uint8_t i = 0; i < len; i++) bcc ^= data[i];
    return bcc;
}

/*========================================
 * 发送通用帧: 0x7A | ADDR | CMD | DATA | BCC | 0x7B
 *   BCC = 0x7A ^ ADDR ^ CMD ^ DATA...
 *   无长度字节 (与例程 BLDC_SendCmd 完全一致)
 *========================================*/
void F32C_SendFrame(uint8_t addr, uint8_t cmd, const uint8_t* data, uint8_t len)
{
    uint8_t frame[F32C_MAX_DATA + 4];   /* header+addr+cmd+data+bcc+tail */
    uint8_t idx = 0;

    if (len > F32C_MAX_DATA) len = F32C_MAX_DATA;

    frame[idx++] = F32C_HEADER;     /* 0x7A */
    frame[idx++] = addr;            /* 轴地址 */
    frame[idx++] = cmd;             /* 命令字 */

    for (uint8_t i = 0; i < len; i++) {
        frame[idx++] = data[i];
    }

    uint8_t bcc = F32C_CalcBCC(frame, idx);  /* 校验 (含 0x7A), 此时 idx 指向校验位 */
    frame[idx++] = bcc;
    frame[idx++] = F32C_TAIL;                 /* 0x7B */

    /* [参考 laser-target bldc_gimbal v6.6] F32C 手册要求指令间 >=1ms(内部 DMA 空闲中断拼帧),
     * 连续发送会被丢帧 -> 使能/速度失效。统一在此保证 >=2ms 间隔。 */
    uint32_t now = HAL_GetTick();
    int32_t delta = (int32_t)(now - g_last_send_tick);
    if (delta < (int32_t)F32C_CMD_INTERVAL_MS) {
        HAL_Delay((uint32_t)(F32C_CMD_INTERVAL_MS - delta));
    }

    /* 喂独立看门狗: 若选项字节开了硬件看门狗, 不喂约 1s 复位(无论 IWDG 是否使能均安全) */
    F32C_FeedIWDG();

    /* 阻塞发送(自带超时, 必然结束并复位 gState)。失败则清 ORE/NE/FE/PE 错误标志并强制
     * 解锁 gState, 下次重试自愈, 永不死锁(弃用旧版 IT 发送避免 gState 永久 BUSY)。 */
    HAL_StatusTypeDef st = HAL_UART_Transmit(&huart3, frame, idx, 10);
    g_last_send_tick = HAL_GetTick();
    if (st != HAL_OK) {
        __HAL_UART_CLEAR_FLAG(&huart3, UART_FLAG_ORE | UART_FLAG_NE |
                                          UART_FLAG_FE  | UART_FLAG_PE);
        if (huart3.gState != HAL_UART_STATE_READY) {
            huart3.gState = HAL_UART_STATE_READY;
        }
    }
}

/*========================================
 * 设置某轴速度 (int16 RPM, 大端: 高字节在前)
 *========================================*/
void F32C_SetSpeed(uint8_t addr, int16_t rpm)
{
    uint8_t data[2];
    data[0] = (uint8_t)((rpm >> 8) & 0xFF);   /* 高字节 */
    data[1] = (uint8_t)( rpm        & 0xFF);   /* 低字节 */
    F32C_SendFrame(addr, F32C_CMD_SPEED, data, 2);
}

/*========================================
 * 设置工作模式 (uint16 大端)
 *========================================*/
void F32C_SetMode(uint8_t addr, uint16_t mode)
{
    uint8_t data[2];
    data[0] = (uint8_t)((mode >> 8) & 0xFF);
    data[1] = (uint8_t)( mode        & 0xFF);
    F32C_SendFrame(addr, F32C_CMD_MODE, data, 2);
}

/*========================================
 * 设置加速度 (uint16 大端, 单位 转/s^2)
 *========================================*/
void F32C_SetAcc(uint8_t addr, uint16_t acc)
{
    uint8_t data[2];
    data[0] = (uint8_t)((acc >> 8) & 0xFF);
    data[1] = (uint8_t)( acc        & 0xFF);
    F32C_SendFrame(addr, F32C_CMD_ACC, data, 2);
}

/*========================================
 * 使能 / 失能 (无数据)
 *========================================*/
void F32C_Enable(uint8_t addr)
{
    F32C_SendFrame(addr, F32C_CMD_ENABLE, NULL, 0);
}
void F32C_Disable(uint8_t addr)
{
    F32C_SendFrame(addr, F32C_CMD_DISABLE, NULL, 0);
}

/*========================================
 * 设零位: 当前机械角设为零点 (0x0A) + 多圈角清零 (0x09)
 *   使上电初始位置 = 0 (用户要求"上电设基准零点")。
 *========================================*/
void F32C_SetZero(void)
{
    /* 帧: 0x7A + addr + cmd + BCC + 0x7B (无数据, 与 ENABLE 同构) */
    for (uint8_t addr = F32C_ADDR_YAW; addr <= F32C_ADDR_PITCH; addr++) {
        F32C_SendFrame(addr, F32C_CMD_SET_ZERO,   NULL, 0);
        F32C_SendFrame(addr, F32C_CMD_CLEAR_MULTI, NULL, 0);
    }
}

/*========================================
 * 请求反馈 (1 字节类型)
 *========================================*/
void F32C_ReqFeedback(uint8_t addr, uint8_t type)
{
    uint8_t data[1] = { type };
    F32C_SendFrame(addr, F32C_CMD_FEEDBACK, data, 1);
}

/*========================================
 * 反馈帧解析 (9 字节): 0x7A|ADDR|TYPE|D0..D3|BCC|0x7B
 * 返回 1 表示收到一帧完整且 BCC 正确的反馈。
 *========================================*/
uint8_t F32C_ParseRxByte(uint8_t rx_byte)
{
    switch (f32c_rx_state) {
        case 0: /* 帧头 */
            if (rx_byte == F32C_HEADER) {
                f32c_rx_buf[0] = rx_byte;
                f32c_rx_index = 1;
                f32c_rx_state = 1;
            }
            break;

        case 1: /* 地址 */
            if (rx_byte == F32C_ADDR_YAW || rx_byte == F32C_ADDR_PITCH) {
                f32c_rx_buf[f32c_rx_index++] = rx_byte;
                f32c_rx_state = 2;
            } else {
                f32c_rx_state = 0;   /* 地址错, 重新同步 */
            }
            break;

        case 2: /* 反馈类型 (00-04) */
            if (rx_byte <= 0x04) {
                f32c_rx_buf[f32c_rx_index++] = rx_byte;
                f32c_rx_state = 3;
            } else {
                f32c_rx_state = 0;
            }
            break;

        case 3: /* 4 字节数据 (高16位 + 低16位) */
            f32c_rx_buf[f32c_rx_index++] = rx_byte;
            if (f32c_rx_index >= 7) {   /* 帧头+地址+类型+4数据 = 7 */
                f32c_rx_state = 4;
            }
            break;

        case 4: /* 校验 */
            f32c_rx_buf[f32c_rx_index++] = rx_byte;
            f32c_rx_state = 5;
            break;

        case 5: /* 帧尾并校验 */
            if (rx_byte == F32C_TAIL) {
                f32c_rx_buf[f32c_rx_index++] = rx_byte;
                /* BCC = 前 7 字节异或 (含 0x7A) */
                if (F32C_CalcBCC(f32c_rx_buf, 7) == f32c_rx_buf[7]) {
                    uint8_t  addr = f32c_rx_buf[1];
                    uint8_t  type = f32c_rx_buf[2];
                    int32_t  value = ((int32_t)f32c_rx_buf[3] << 24) |
                                     ((int32_t)f32c_rx_buf[4] << 16) |
                                     ((int32_t)f32c_rx_buf[5] << 8)  |
                                     (int32_t)f32c_rx_buf[6];
                    volatile F32C_MotorData_t *m =
                        (addr == F32C_ADDR_YAW) ? &F32C_Motor1 : &F32C_Motor2;

                    switch (type) {
                        case F32C_FB_SPEED:       m->speed = (int16_t)(value & 0xFFFF); break;
                        case F32C_FB_MULTI_ANGLE: m->multi_angle = value; break;
                        case F32C_FB_SINGLE_ANGLE:m->single_angle = (uint16_t)(value & 0xFFFF); break;
                        case F32C_FB_ACC:         m->acc = (int16_t)(value & 0xFFFF); break;
                        case F32C_FB_VOLTAGE:     m->voltage = (uint16_t)(value & 0xFFFF); break;
                        default: break;
                    }
                    m->data_ready = 1;
                    f32c_rx_state = 0;
                    f32c_rx_index = 0;
                    return 1;
                }
            }
            f32c_rx_state = 0;
            f32c_rx_index = 0;
            break;

        default:
            f32c_rx_state = 0;
            f32c_rx_index = 0;
            break;
    }
    return 0;
}

/*========================================
 * 初始化: 串口 + 上电序列
 *
 * 严格对照 WHEELTEC 例程 main.c 的启动顺序:
 *   Disable -> SetAcc(75) -> Enable -> SetMode(SPEED) -> SetSpeed(0)
 *   每步之间 ~200ms 延时 (电机指令处理需要时间)。
 *========================================*/
void F32C_Init(void)
{
    GPIO_Init();
    USART3_Init();
    NVIC_Init();

    /* [参考 laser-target bldc_gimbal v6.12] 0x00 唤醒字节: 激活 F32C 串口接收,
     * 必须在电机就绪(1.5s)前发出。若硬件不需要, 把 F32C_WAKEUP_ENABLE 改 0。 */
#if F32C_WAKEUP_ENABLE
    uint8_t wake = 0x00;
    HAL_UART_Transmit(&huart3, &wake, 1, 100);
    HAL_Delay(50);
    F32C_FeedIWDG();
#endif

    /* 等待 1.5s 让 F32C 上电初始化完毕 (每 10ms 喂一次独立看门狗, 防复位) */
    for (int i = 0; i < 150; i++) {
        HAL_Delay(10);
        F32C_FeedIWDG();
    }

    /* --- 水平轴 (Yaw, 地址0x01) --- */
    F32C_Disable(F32C_ADDR_YAW);    HAL_Delay(200); F32C_FeedIWDG();
    F32C_SetAcc(F32C_ADDR_YAW, F32C_DEFAULT_ACC); HAL_Delay(200); F32C_FeedIWDG();
    F32C_Enable(F32C_ADDR_YAW);     HAL_Delay(200); F32C_FeedIWDG();
    F32C_SetMode(F32C_ADDR_YAW, F32C_MODE_SPEED); HAL_Delay(200); F32C_FeedIWDG();
    F32C_SetSpeed(F32C_ADDR_YAW, 0); HAL_Delay(200); F32C_FeedIWDG();

    /* --- 俯仰轴 (Tilt, 地址0x02) --- */
    F32C_Disable(F32C_ADDR_PITCH);  HAL_Delay(200); F32C_FeedIWDG();
    F32C_SetAcc(F32C_ADDR_PITCH, F32C_DEFAULT_ACC); HAL_Delay(200); F32C_FeedIWDG();
    F32C_Enable(F32C_ADDR_PITCH);   HAL_Delay(200); F32C_FeedIWDG();
    F32C_SetMode(F32C_ADDR_PITCH, F32C_MODE_SPEED); HAL_Delay(200); F32C_FeedIWDG();
    F32C_SetSpeed(F32C_ADDR_PITCH, 0); HAL_Delay(200); F32C_FeedIWDG();

    /* 两轴设零: 当前机械位置 -> 坐标原点 0 */
    F32C_SetZero();
    HAL_Delay(100); F32C_FeedIWDG();
}

/*========================================
 * 心跳保活 + 周期反馈请求 (主循环 ~33ms 调用一次)
 *
 * [参考 laser-target v6.5] 心跳: 周期重发 使能+速度模式, 防 F32C 偶发掉状态后整机失联。
 *   电机若因干扰丢失使能/模式配置, 会停止响应速度指令 -> 表现为"断联"但串口没断。
 *   每 5s 重发一次, 在超时窗口内自愈。
 * 另: 交替请求两轴角度反馈(0x0E), 维持反馈链路活跃(供诊断/闭环)。
 *========================================*/
void F32C_Heartbeat(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - g_last_heartbeat_tick) >= F32C_HEARTBEAT_MS) {
        g_last_heartbeat_tick = now;
        F32C_Enable(F32C_ADDR_YAW);
        F32C_Enable(F32C_ADDR_PITCH);
        F32C_SetMode(F32C_ADDR_YAW,   F32C_MODE_SPEED);
        F32C_SetMode(F32C_ADDR_PITCH, F32C_MODE_SPEED);
    }

    /* 交替请求两轴多圈角度反馈 (每调用一次一轴) */
    static uint8_t fb_toggle = 0;
    if (fb_toggle == 0) F32C_ReqFeedback(F32C_ADDR_YAW,   F32C_FB_MULTI_ANGLE);
    else                F32C_ReqFeedback(F32C_ADDR_PITCH, F32C_FB_MULTI_ANGLE);
    fb_toggle ^= 1;
}
