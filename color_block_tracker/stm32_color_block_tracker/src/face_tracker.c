#include "face_tracker.h"
#include "stm32f1xx_hal.h"

/*========================================
 * 默认控制参数 (精确对准版)
 *
 * ⚠️ 单位约定: 输出为"度/秒", 经 F32C_DegPerSecToCmd() 转 RPM (/6) 发给 F32C。
 *    F32C 速度单位是 RPM, 1 RPM = 6 °/s。
 *
 * 设计目标: 把色块中心"精确钉在画面正中央" (稳态残差 <= deadband 像素)。
 *   与之前人脸版 (deadband=100 的宽松中央框) 不同, 这里把死区收到极小,
 *   保留制动窗 + 加减速斜坡, 既精确收敛到中心, 又不过冲抖动。
 *
 * 收敛行为 (以 pan 轴为例):
 *   误差 > brake_zone(100px): 给满速 vmax, 快速逼近;
 *   误差在 deadband(3px)..brake_zone(100px): 限速随剩余误差线性收敛到 0,
 *        越接近中心指令速度越低 -> 平滑刹停, 不冲过中心;
 *   误差 <= deadband(3px): 指令速度 = 0 -> 钉死在中心。
 *   因此稳态残差 <= ±3px (视觉上即"精确对准")。
 *
 * kp = 1.5 度/秒/像素: 大误差给足速度, 小误差仍线性驱动 (保证能爬到中心)
 * kd = 0.25 度/秒/(px/s): 阻尼, 抑制小死区下的超调/抖动
 * deadband = 3 像素: 精确对准死区 (±3px 即视为已对准, 残差极小)
 * vmax = 35 度/秒: 单轴最大角速度 (≈6 RPM), 仍温和, 过冲小
 * accel_limit = 180 度/秒²: 加速斜坡, 柔和启动防突甩
 * decel_limit = 600 度/秒²: 减速斜坡 (>3×accel), 中心附近快速刹停
 * brake_zone  = 100 像素: 接近中心制动窗, 提前减速以精确停住
 * dir_pan / dir_tilt: 若云台转向相反, 改成 -1
 *
 * 调参:
 *   还嫌不够准 -> 把 deadband 降到 1~2 (再小受电机最低转速/机械回差限制, 意义不大)
 *   过冲/抖动   -> 升 kd (如 0.35) 或 降 vmax (如 25)
 *   跟不动移动目标 -> 升 vmax (如 50) 或 扩 brake_zone (如 150)
 *========================================*/
static Tracker_Params_t params = {
    .kp          = 1.5f,
    .kd          = 0.25f,
    .deadband    = 3,        /* 精确对准死区 (±3px), 残差极小, 色块钉在画面中心 */
    .vmax        = 35.0f,    /* 单轴最大角速度 ≈6 RPM, 温和, 过冲小 */
    .accel_limit = 180.0f,   /* 加速斜坡: 柔和启动, 防突甩 */
    .decel_limit = 600.0f,   /* 减速斜坡: 比加速更果断, 中心附近快速刹停 */
    .brake_zone  = 100,      /* 接近中心制动窗 (像素): 提前减速以精确停住 */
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

    /* 无色块: 目标速度归零, 按减速斜坡平滑停住 (不 abrupt) */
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
