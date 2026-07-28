#include "servo_control.h"

/*========================================
 * 私有变量
 *========================================*/
static TIM_HandleTypeDef htim2;
static float current_angle[2] = {SERVO_ANGLE_CENTER, SERVO_ANGLE_CENTER};

/* PWM参数
 * TIM2 时钟 = 72MHz
 * 预分频 71 -> 计数频率 1MHz (1us/tick)
 * 自动重装载 20000 -> 周期 20ms = 50Hz
 * 脉宽 500~2500 = 0.5~2.5ms = 0~180度
 */
#define TIM_PRESCALER       71
#define TIM_PERIOD          20000
#define PULSE_MIN           500    /* 0度 -> 0.5ms */
#define PULSE_MAX           2500   /* 180度 -> 2.5ms */

/*========================================
 * GPIO + TIM2 初始化
 *========================================*/
void Servo_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 使能时钟 */
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA0 = TIM2_CH1, PA1 = TIM2_CH2 (复用推挽输出) */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* TIM2 基础配置 */
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = TIM_PRESCALER;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = TIM_PERIOD;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim2);

    /* PWM 通道配置 */
    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = (PULSE_MIN + PULSE_MAX) / 2;  /* 初始90度 */
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2);

    /* 启动PWM输出 */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    /* 复位角度到中心 */
    current_angle[0] = SERVO_ANGLE_CENTER;
    current_angle[1] = SERVO_ANGLE_CENTER;
}

/*========================================
 * 角度 -> PWM脉宽
 *========================================*/
static uint16_t angle_to_pulse(float angle)
{
    if (angle < SERVO_ANGLE_MIN) angle = SERVO_ANGLE_MIN;
    if (angle > SERVO_ANGLE_MAX) angle = SERVO_ANGLE_MAX;
    /* 线性映射: 0->500, 180->2500 */
    return (uint16_t)(PULSE_MIN + (PULSE_MAX - PULSE_MIN) * angle / 180.0f);
}

/*========================================
 * 设置舵机角度
 *========================================*/
void Servo_SetAngle(Servo_Channel_t ch, float angle)
{
    /* 限幅 */
    if (angle < SERVO_ANGLE_MIN) angle = SERVO_ANGLE_MIN;
    if (angle > SERVO_ANGLE_MAX) angle = SERVO_ANGLE_MAX;

    current_angle[ch] = angle;
    uint16_t pulse = angle_to_pulse(angle);

    switch (ch) {
        case SERVO_PAN:
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
            break;
        case SERVO_TILT:
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
            break;
    }
}

/*========================================
 * 获取当前舵机角度
 *========================================*/
float Servo_GetAngle(Servo_Channel_t ch)
{
    return current_angle[ch];
}

/*========================================
 * 复位到中心位置
 *========================================*/
void Servo_Center(void)
{
    Servo_SetAngle(SERVO_PAN, SERVO_ANGLE_CENTER);
    Servo_SetAngle(SERVO_TILT, SERVO_ANGLE_CENTER);
}
