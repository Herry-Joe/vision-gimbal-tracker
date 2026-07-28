#ifndef __FACE_TRACKER_H
#define __FACE_TRACKER_H

#include <stdint.h>

/*========================================
 * 色块追踪 PD 视觉伺服算法 (速度环, 精确对准版)
 *
 * 输入: K230 送来的像素误差 ex/ey (色块中心相对图像中心, 正=偏右/偏下)
 * 输出: 目标角速度 (度/秒), 直接作为 F32C 无刷云台的速度指令
 *
 *   out = Kp * err + Kd * d(err)/dt        (PD)
 *   死区内误差 -> 角速度归零 (精确对准死区仅 ±3px)
 *   角速度限幅到 [-Vmax, +Vmax]
 *   方向符号 dir_pan/dir_tilt = ±1 (云台装反了就翻转)
 *
 * 采用"速度模式"而非"位置模式":
 *   - 误差为 0 时输出速度为 0, 云台靠内部速度环保持不动
 *   - 无需维护绝对角度, 闭环更简洁
 *========================================*/

/* 控制参数 - 可调 */
typedef struct {
    float kp;            /* 比例增益 (度/秒 每像素) */
    float kd;            /* 微分增益 (度/秒 每 (像素/秒)) */
    int16_t deadband;    /* 死区 (像素), 误差小于此值不动作 */
    float vmax;          /* 最大角速度 (度/秒) */
    float accel_limit;   /* 加速变化率上限 (度/秒²): 柔和启动, 防突甩大幅旋转 */
    float decel_limit;   /* 减速变化率上限 (度/秒²): 通常 > accel_limit, 让电机"及时减速停稳" */
    int16_t brake_zone;  /* 接近中心制动窗 (像素): 窗内限速随剩余误差线性收敛到0, 物理上不冲过中心 */
    int8_t dir_pan;      /* Pan(水平)方向: +1 / -1 */
    int8_t dir_tilt;     /* Tilt(俯仰)方向: +1 / -1 */
} Tracker_Params_t;

/* 追踪状态 */
typedef struct {
    float pan_vel;       /* 当前 Pan 目标角速度 (度/秒) */
    float tilt_vel;      /* 当前 Tilt 目标角速度 (度/秒) */
    uint8_t is_tracking; /* 是否正在追踪 (上一帧有色块) */
    int16_t last_err_x;  /* 上次 X 误差 (微分用) */
    int16_t last_err_y;  /* 上次 Y 误差 */
    uint32_t last_update;/* 上次更新时间戳 (ms) */
} Tracker_State_t;

/* 初始化追踪器 (使用默认参数) */
void FaceTracker_Init(void);

/* 设置追踪参数 */
void FaceTracker_SetParams(const Tracker_Params_t* params);

/* 获取当前追踪参数 */
const Tracker_Params_t* FaceTracker_GetParams(void);

/* 更新追踪状态
 * valid: 是否检测到色块
 * ex, ey: 像素误差 (有符号)
 * 返回: 1=已更新速度, 0=无效
 */
uint8_t FaceTracker_Update(uint8_t valid, int16_t ex, int16_t ey);

/* 获取当前状态 */
const Tracker_State_t* FaceTracker_GetState(void);

#endif /* __FACE_TRACKER_H */
