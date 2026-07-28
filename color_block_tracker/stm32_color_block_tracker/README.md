# K230(庐山派) + STM32 + 轮趣 F32C 目标色块追踪无刷云台（精确对准版）

本项目是「人脸追踪无刷云台」的**色块追踪变体**，把检测目标从「人脸」换成「特定颜色块」，
并把闭环目标从「停在画面中间一定范围」升级为**「精确把色块中心钉在画面正中央」**（残差 ≤ ±3px）。

```
K230(庐山派) 检测色块 → 算"色块中心相对画面中心的像素误差" → 串口发给 STM32
                                                          ↓ (0x3C 0x3B + CRC8 误差帧)
STM32 做 PD 视觉伺服 → 算两轴目标角速度 → 串口发给 F32C
                                                          ↓ (0x7A 控制帧)
F32C 双轴无刷云台 (Pan 水平 / Tilt 俯仰) 按速度转动，把色块精确拉回画面中心
```

闭环：摄像头装在云台上 → 色块偏离中心 → K230 算出误差 → STM32 驱动云台反向转动 → 色块回中。

> 与人脸版的区别：人脸版用 AI 推理框架（YuNet + kmodel），色块版改用 `media.sensor` + `find_blobs`
> （无需 AI 模型、更轻更快）；STM32 的 PID 把死区从 100px 收到 3px，实现精确对准。

---

## 一、硬件连接

### 1) K230(庐山派) → STM32（误差帧）
> ⚠️ 庐山派 的 UART2 是 **GPIO5(TX) / GPIO6(RX)**（对应 40PIN 引脚 11 / 13，板载 GH1.25 带锁座，两个侧边按键中间），
> 不是 GPIO11/12。接线前务必以你发来的这张图为准。

| 庐山派 K230 |  →  | STM32F103C8T6 | 说明 |
|------|------|------|------|
| GPIO5 (UART2_TX) | → | PA3 (USART2_RX) | 误差帧 |
| GND | 共地 | GND | **必须共地** |

### 2) STM32 → F32C 无刷云台（控制帧）
| STM32 | → | F32C | 说明 |
|------|------|------|------|
| PB10 (USART3_TX) | → | F32C RX | 速度指令 |
| GND | 共地 | GND | **必须共地** |

### 3) STM32 本机
| STM32 引脚 | 功能 |
|------|------|
| PA9 (USART1_TX) | 调试日志 → PC（USB-TTL，可选） |
| PB6 / PB7 / PB8 / PB9 | OLED（VCC/GND/SCL/SDA） |
| PC13 | 板载 LED（追踪中亮） |

> 三端（K230 / STM32 / F32C）的 GND 必须全部连在一起，否则串口电平基准不一致会乱码。

---

## 二、通信协议

### 协议 A：K230 → STM32 误差帧（已完全确定，无需核对）

10 字节定长帧，多字节**大端序（高字节在前）**：

```
byte0  0x3C           帧头 H
byte1  0x3B           帧头 L
byte2  TYPE           0x01=检测到色块  0x00=无色块
byte3  EX_H           误差X int16 高字节  (色块cx - 图像中心x, 正=偏右)
byte4  EX_L           误差X int16 低字节
byte5  EY_H           误差Y int16 高字节  (色块cy - 图像中心y, 正=偏下)
byte6  EY_L           误差Y int16 低字节
byte7  SZ_H           色块尺寸 uint16 高字节 (w*h)
byte8  SZ_L           色块尺寸 uint16 低字节
byte9  CRC8           对 byte2..byte8 计算
```

- **CRC8**：多项式 `0x07`，初值 `0x00`，无反射（K230 Python 与 STM32 C 两端算法一致，已对拍）。
- K230 发的是“**像素误差**”而非绝对坐标，所以 STM32 不需要知道图像分辨率，直接对 `ex/ey` 做 PD 即可。
- K230 端对色块质心做了 **EMA 平滑**（默认 α=0.5），抑制边缘抖动带来的误差噪声，再按 30Hz 发送。

### 协议 B：STM32 → F32C 控制帧（✅ 已对照官方例程核对）

轮趣 F32C 标准 `0x7A` 帧（**无长度字节**，校验为**异或 BCC**）：

```
byte0       0x7A           帧头
byte1       ADDR           轴地址 (1=Yaw/水平, 2=Pitch/俯仰)
byte2       CMD            命令字
byte3..N    DATA           数据 (长度由命令决定)
byte(N+1)   BCC            校验 = 0x7A ^ ADDR ^ CMD ^ DATA... (逐字节异或, 含帧头)
byte(N+2)   0x7B           帧尾
即: 0x7A | ADDR | CMD | [DATA...] | BCC | 0x7B
```

**常用命令字**（已核对, 摘自官方例程 `motor.h`）：

| 命令字 | 值 | 说明 | DATA |
|------|------|------|------|
| `CMD_ENABLE`  | 0x06 | 使能电机 | 无 |
| `CMD_DISABLE` | 0x05 | 失能电机 | 无 |
| `CMD_MODE`    | 0x00 | 设置工作模式 | uint16 大端 (0x0000=速度) |
| `CMD_SPEED`   | 0x01 | 设置目标速度 | int16 大端 **RPM** (有符号) |
| `CMD_ACC`     | 0x07 | 设置加速度 | uint16 大端 (转/s², 例程用 75) |
| `CMD_FEEDBACK`| 0x0E | 请求反馈 | 1 字节类型 (0x00=速度…0x04=电压) |

**速度单位 = RPM, int16 大端有符号**。度/秒换算：`RPM = °/s ÷ 6`（1 RPM = 6 °/s）。

**上电初始化序列**（已核对, 摘自官方例程 `main.c`，每步间隔 ~200ms）：
`Disable → SetAcc(75) → Enable → SetMode(速度) → SetSpeed(0)`，两轴各做一遍。

**反馈帧**（电机→STM32, 固定 9 字节, 已解析）：
`0x7A | ADDR | TYPE | D0 D1 D2 D3 | BCC | 0x7B`，DATA 为 int32 大端（速度/角度取低16位），
BCC = `0x7A^ADDR^TYPE^D0..D3`。`f32c_gimbal.c` 已内置 `F32C_ParseRxByte()` 状态机解析，
无需额外代码即可读出 `F32C_Motor1/2.speed` 等。

**驱动健壮性要点（参考 `激光打靶/无刷电机云台/stm32_servo_gimbal` 工程移植，已全部落实）**：
- **独立看门狗（IWDG）喂狗**：`IWDG->KR = 0xAAAA` 在启动各阶段、初始化每步、主循环每轮均喂狗。
  若 BluePill 选项字节开了 IWDG 硬件模式，上电即计数、不喂约 1s 复位 → 不喂狗会让云台永远卡在初始化。
- **指令最小间隔 ≥2ms**：F32C 内部用 DMA 空闲中断逐字节拼帧，多条指令背靠背连发（<1ms）会被**丢帧**
  → 使能/速度失效。`F32C_SendFrame` 统一保证 ≥2ms 间隔。
- **上电等待 1.5s**：F32C 上电需约 1.5s 完成自检/初始化，期间持续喂狗；过早发指令会被忽略。
- **(可选) 0x00 唤醒字节**：`F32C_WAKEUP_ENABLE` 默认 1，在 1.5s 等待前先发 0x00 激活 F32C 串口接收；
  若你的硬件不需要（官方 MiniBalance.c 不发），把该宏置 0 重新编译即可。
- **心跳保活（5s）**：`F32C_Heartbeat()` 每 5s 重发 使能 + 速度模式，防 F32C 偶发掉状态后“断联”；
  同时交替请求两轴角度反馈（0x0E）维持反馈链路活跃。
- **上电设零位**：`F32C_SetZero()` 在初始化末尾对两轴执行 设零(0x0A) + 多圈角清零(0x09)，使初始位置=0。
- **发送失败自愈**：`HAL_UART_Transmit` 超时/错误时清 ORE/NE/FE/PE 并强制解锁 `gState`，永不死锁
  （弃用旧版 IT 发送，避免 gState 永久 BUSY 导致整机失联）。

---

## 三、控制算法（PD 视觉伺服 · 精确对准版）

```
out = Kp · err + Kd · d(err)/dt                          (PD)
接近中心制动窗 (|err| < brake_zone) → 限速随误差线性收敛到 0   (不冲过头)
死区内 (|err| < deadband)        → 角速度 = 0             (已收到 ±3px, 即精确对准)
角速度限幅到 [-Vmax, +Vmax]
加速用 accel_limit(柔和) / 减速用 decel_limit(更果断) → 及时减速停稳
out 即为 F32C 的目标角速度 (度/秒)
```

采用**速度模式**而非位置模式：误差为 0 时输出速度 0，云台靠内部速度环保持不动；无需维护绝对角度，闭环更简洁。

**软停制动**：在 `brake_zone`（默认 100px）窗口内，指令速度按
`v_cap = Vmax · (|err| − deadband) / (brake_zone − deadband)` 随剩余误差线性收敛到 0，
即离中心越近指令速度越低，**物理上不可能冲过中心**；减速时单独用更大的 `decel_limit`
（默认 600 > accel_limit 180），中心附近能快速刹停。

默认参数（在 `face_tracker.c`，**精确对准版** —— 把色块中心钉在画面正中央）：

| 参数 | 默认值 | 含义 |
|------|------|------|
| `kp` | 1.5 | 比例增益（度/秒/像素），大误差给足速度，小误差仍线性驱动（保证爬到中心） |
| `kd` | 0.25 | 微分增益（阻尼，抑制小死区下的超调/抖动） |
| `deadband` | 3 | **精确对准死区（像素）**：±3px 内视为已对准，残差极小 |
| `vmax` | 35 | 单轴最大角速度（度/秒）≈ 6 RPM，仍温和、过冲小 |
| `accel_limit` | 180 | **加速**变化率上限（度/秒²）：柔和启动，防突变甩动 |
| `decel_limit` | 600 | **减速**变化率上限（度/秒²，>3×accel）：比加速更果断，中心附近快速刹停 |
| `brake_zone` | 100 | 接近中心制动窗（像素）：提前减速以精确停住 |
| `dir_pan` / `dir_tilt` | 1 / -1 | 方向符号；Tilt 实测转向相反，已设为 `-1`（若某轴仍装反，把对应值改成 `-1`） |

> 调参：
> - 还嫌不够准 → 把 `deadband` 降到 1~2（再小受电机最低转速/机械回差限制，意义不大）；
> - 过冲/抖动 → 升 `kd`（如 0.35）或 降 `vmax`（如 25）；
> - 跟不动移动目标 → 升 `vmax`（如 50）或 扩 `brake_zone`（如 150）。

---

## 四、编译与烧录

### K230(庐山派) 端
```bash
# 把 ../color_block_tracker.py 上传到 K230 的 SD 卡, 重命名为 main.py, 重启
```
- **无需 AI 模型 / kmodel**：直接用 `media.sensor` + `find_blobs` 做色块检测。
- 改追踪颜色：编辑脚本顶部的 `COLOR_THRESHOLDS`（LAB 阈值，已内置红/绿/蓝/黄预设），
  用 CanMV IDE 的「工具 → 机器视觉 → 阈值编辑器」对着你的色块取最准。
- 前 8 帧会在 IDE 串口终端打印 `block=(x,y) ex= ey= -> ema=, sz=`，用于确认检测与发送正常。

### STM32 端
```bash
cd stm32_color_block_tracker
pio run -e color_block_tracker -t upload     # 编译并烧录
pio device monitor                          # 可选: 看 USART1 调试日志 (115200)
```
> 编译产物 `firmware.hex` / `firmware.bin` 已随本工程提供，可直接用烧录器/Web Flasher 烧写。

### 上电顺序
1. 接好硬件、共地。
2. 给 STM32 上电 → OLED 显示 `Color Tracker` 欢迎界面，随后 `Init F32C...` / `Init UART2...`。
3. 给 K230 上电 → 开始色块检测，OLED 右上角变 `CONN`。
4. 把目标色块放到摄像头前，云台自动把色块中心精确拉回画面正中央。

---

## 五、调试与调参

- **云台转向反了？** 在 `face_tracker.c` 把 `dir_pan` 或 `dir_tilt` 改成 `-1`。
- **对准不够准 / 残差大？** 降 `deadband`（→1~2）；若电机抖动，先升 `kd` 再降 `deadband`。
- **色块检测不到 / 误检？** 重新取 `COLOR_THRESHOLDS` 的 LAB 阈值；必要时调 `AREA_MIN`（最小面积过滤）。
- **速度单位不对（云台转得太快/太慢）？** 改 `f32c_gimbal.h` 的 `F32C_SPEED_SCALE`。
- **串口乱码 / 连不上？** 检查 TX/RX 交叉、共地、两端波特率都是 115200。
- **F32C 完全不动？** 先确认协议 B 命令字/数据格式（见第二节 `[核对]`），再查驱动健壮性要点：
  是否开了硬件看门狗却没喂狗、1.5s 上电等待是否足够、是否需要 0x00 唤醒字节（`F32C_WAKEUP_ENABLE`）。

---

## 六、文件说明

| 文件 | 作用 |
|------|------|
| `../color_block_tracker.py` | K230 端：find_blobs 色块检测 + EMA 平滑 + 误差帧串口发送（**本变体核心脚本**） |
| `src/uart_receiver.c/.h` | USART2 接收误差帧（0x3C 0x3B + CRC8 状态机） |
| `src/face_tracker.c/.h` | PD 控制器（精确对准版），输出两轴目标角速度 |
| `src/f32c_gimbal.c/.h` | USART3 → F32C 的 0x7A 帧驱动（**协议已核对**，含反馈解析、**心跳保活/设零/IWDG 喂狗/2ms 间隔**） |
| `src/main.c` | 主循环：收误差 → PD → 发速度 → OLED/LED |
| `src/oled_tracker_display.c/.h` | SSD1306 OLED 显示 |
| `firmware.hex` / `firmware.bin` | 已编译固件，可直接烧录 |

> `servo_control.c/.h` 是上一代 SG90 舵机方案，本无刷云台版本不再调用，保留仅作参考。

---

## 七、已知待办 / 备注

1. ✅ F32C 协议已全部对照 WHEELTEC 官方例程核对：命令字、速度单位(RPM/大端)、校验(XOR BCC)、上电序列、反馈帧均已落实。
2. ✅ 精确对准：PID 死区 `deadband=3`，制动窗 `brake_zone=100`，稳态残差 ≤ ±3px。
3. 反馈解析（`F32C_ParseRxByte`）已内置并默认开启 RX 中断；如需在 OLED 上显示 F32C 实时转速，
   可在 `oled_tracker_display.c` 里读取 `F32C_Motor1.speed` / `F32C_Motor2.speed`。
4. 若实际电机地址不是 1/2（被改过），改 `f32c_gimbal.h` 的 `F32C_ADDR_YAW/PITCH`。
