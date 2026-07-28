#include "face_tracker.h"
#include "stm32f1xx_hal.h"

/*========================================
 * 默认控制参数 (温和速度控制 + 软停制动版)
 *
 * ⚠️ 单位约定: 输出为"度/秒", 经 F32C_DegPerSecToCmd() 转 RPM (/6) 发给 F32C。
 *    F32C 速度单位是 RPM, 1 RPM = 6 °/s。
 *
 * 设计目标 (用户要求): 禁止电机大幅旋转 + 做好速度控制 + 把人脸稳定在画面"中央一定范围"
 *   (不要求死死钉在正中, 允许一个宽松中央框, 避免为追正中而过冲到角落)。
 *
 * 三层保护:
 *   1) vmax 温和: 180 -> 35 °/s (≈6 RPM), 单轴最大转速很低, 转得慢、幅度小、过冲小。
 *   2) 接近中心制动窗 brake_zone: 限速随剩余误差线性收敛到 0
 *        (deadband 处 = 0, brake_zone 处 = vmax), 电机离中心越近指令速度越低。
 *   3) 独立加/减速斜坡 + 大死区: 加速柔和(防突甩), 减速果断; 死区=可接受的中央范围,
 *        过冲只要落在这个框里就停, 不会冲到角落。
 *
 * kp = 1.2 度/秒/像素: 大误差时给满速(再被制动窗限速), 小误差时线性柔和
 * kd = 0.15 度/秒/(px/s): 阻尼, 抑制超调/抖动
 * deadband = 100 像素: 中央可容忍框 (±100px), 框内不动作 -> 脸停在"中间一定范围"即可
 * vmax = 35 度/秒: 单轴最大角速度 (≈6 RPM), 很温和, 过冲小
 * accel_limit = 200 度/秒²: 加速斜坡, 柔和启动
 * decel_limit = 500 度/秒²: 减速斜坡 (=2.5×accel), 果断刹停
 * brake_zone  = 250 像素: 接近中心制动窗, 很早就开减速, 防过冲
 * dir_pan / dir_tilt: 若云台转向相反, 改成 -1
 *
 * 调参: 还嫌转得多/过冲 -> 降 vmax 或 扩 deadband (deadband 即"中央框"半宽);
 *       框太大想收一点 -> 降 deadband (如 60); 停得不够快 -> 升 decel_limit;
 *       跟不动快速移动的人 -> 升 vmax (如 50)。
 *========================================*/
static Tracker_Params_t params = {
    .kp          = 1.2f,
    .kd          = 0.15f,
    .deadband    = 100,      /* 中央可容忍框 (±100px): 框内不动作, 脸停在"中间一定范围"即可 */
    .vmax        = 35.0f,    /* 单轴最大角速度 ≈6 RPM, 很温和, 过冲小 */
    .accel_limit = 200.0f,   /* 加速斜坡: 柔和启动, 防突甩 */
    .decel_limit = 500.0f,   /* 减速斜坡: 比加速更果断, 及时减速停稳 */
    .brake_zone  = 250,      /* 接近中心制动窗 (像素), 很早就开减速防过冲 */
    .dir_pan     = 1,
    .dir_tilt    = -1,   /* Tilt 轴已反向校正 (实测云台转向与误差方向相反) */
};

static Tracker_State_t state = {
    .pan_vel = 0.0f,
    .tilt_vel = 0.0f,
    .is_tracking = 0,
    .last_err_x = 0,
    .last_err_y = 0,
    .last_update = 0,
};

/*========================================
 * 限幅
 *========================================*/
static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/*========================================
 * 速度变化率限制 (斜坡/加减速限幅)
 *   把 current 朝 target 移动, 每帧最多变化 max_delta。
 *   acc: 加速时允许的最大变化量 (柔和)
 *   dec: 减速时允许的最大变化量 (更果断 -> 及时刹停)
 *   避免指令速度突变导致电机大幅甩动/超调。
 *========================================*/
static float approach(float target, float current, float acc, float dec)
{
    float diff = target - current;
    float md = (diff < 0.0f) ? dec : acc;   /* 减速(目标<当前)用 dec, 加速用 acc */
    if (diff >  md) diff =  md;
    if (diff < -md) diff = -md;
    return current + diff;
}

/*========================================
 * 单轴 PD -> 角速度 (含接近中心制动窗)
 *========================================*/
static float axis_pd(float err, float derr_dt, int8_t dir)
{
    float ae = (err < 0.0f) ? -err : err;
    if (ae <= (float)params.deadband) {
        return 0.0f;   /* 死区内 -> 不转 */
    }

    /* PD 目标角速度 */
    float rate = params.kp * err + params.kd * derr_dt;

    /* 接近中心制动窗: 限速随剩余误差线性收敛到 0
     *   brake_cap = vmax * (|err| - deadband) / (brake_zone - deadband)
     *   |err| = deadband      -> 0
     *   |err| = brake_zone    -> vmax
     *   |err| > brake_zone    -> 仍受 vmax 限制
     * 保证电机在抵达中心前已减速到可停, 不会冲过中心。
     */
    float span = (float)(params.brake_zone - params.deadband);
    float brake_cap = params.vmax * (ae - (float)params.deadband) / span;
    if (brake_cap < 0.0f)      brake_cap = 0.0f;
    if (brake_cap > params.vmax) brake_cap = params.vmax;

    rate = clampf(rate, -brake_cap, brake_cap);
    return rate * dir;
}

/*========================================
 * 初始化
 *========================================*/
void FaceTracker_Init(void)
{
    state.pan_vel = 0.0f;
    state.tilt_vel = 0.0f;
    state.is_tracking = 0;
    state.last_err_x = 0;
    state.last_err_y = 0;
    state.last_update = HAL_GetTick();
}

void FaceTracker_SetParams(const Tracker_Params_t* p)
{
    if (p) params = *p;
}

const Tracker_Params_t* FaceTracker_GetParams(void)
{
    return &params;
}

/*========================================
 * 更新追踪 (PD -> 角速度, 含软停制动)
 *========================================*/
uint8_t FaceTracker_Update(uint8_t valid, int16_t ex, int16_t ey)
{
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - state.last_update) / 1000.0f;
    if (dt <= 0.0f) dt = 0.033f;   /* 防止除零 */

    /* 本帧加速/减速允许的最大速度变化量 */
    float acc = params.accel_limit * dt;
    float dec = params.decel_limit * dt;

    /* 无人脸: 目标速度归零, 按减速斜坡平滑停住 (不 abrupt) */
    if (!valid) {
        state.pan_vel  = approach(0.0f, state.pan_vel,  dec, dec);
        state.tilt_vel = approach(0.0f, state.tilt_vel, dec, dec);
        state.is_tracking = 0;
        state.last_err_x = ex;
        state.last_err_y = ey;
        state.last_update = now;
        return 0;
    }

    float derr_x = (float)(ex - state.last_err_x) / dt;   /* 像素/秒 */
    float derr_y = (float)(ey - state.last_err_y) / dt;

    /* PD 算出目标角速度 (已含接近中心制动窗限速), 再用加/减速斜坡平滑逼近 */
    float tgt_pan  = axis_pd((float)ex, derr_x, params.dir_pan);
    float tgt_tilt = axis_pd((float)ey, derr_y, params.dir_tilt);
    state.pan_vel  = approach(tgt_pan,  state.pan_vel,  acc, dec);
    state.tilt_vel = approach(tgt_tilt, state.tilt_vel, acc, dec);

    state.last_err_x = ex;
    state.last_err_y = ey;
    state.last_update = now;
    state.is_tracking = 1;
    return 1;
}

const Tracker_State_t* FaceTracker_GetState(void)
{
    return &state;
}
