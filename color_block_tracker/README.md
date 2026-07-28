# 目标色块追踪无刷云台（精确对准版）

把「人脸追踪无刷云台」的检测目标换成**特定颜色块**，并把闭环目标升级为
**精确把色块中心钉在画面正中央**（稳态残差 ≤ ±3px）。

- K230(庐山派) 端：`media.sensor` + `find_blobs` 色块检测（**无需 AI 模型**），对质心做 EMA 平滑，
  通过 UART2 发送 10 字节误差帧。
- STM32(蓝pill) 端：PD 视觉伺服（死区仅 ±3px）+ 轮趣 F32C 双轴无刷云台，精确回中。

> 这是 `人脸追踪云台` 项目的色块变体。人脸版见仓库根目录 `face_detect_yunet.py` + `stm32_face_tracker/`。

---

## 目录结构

```
color_block_tracker/
├── color_block_tracker.py          # K230 端：色块检测 + EMA 平滑 + 误差帧发送
├── README.md                       # 本文件（系统总览）
└── stm32_color_block_tracker/      # STM32 端完整 PlatformIO 工程（已编译, 可直接烧录）
    ├── platformio.ini
    ├── firmware.hex / firmware.bin # 已编译固件
    ├── README.md                   # STM32 端详细文档（协议 / PID / 调参）
    └── src/
        ├── main.c
        ├── uart_receiver.c/.h       # USART2 收误差帧 (0x3C 0x3B + CRC8)
        ├── face_tracker.c/.h        # PD 控制器 (精确对准版, deadband=3)
        ├── f32c_gimbal.c/.h         # USART3 → F32C 0x7A 帧驱动
        ├── oled_tracker_display.c/.h
        ├── servo_control.c/.h       # 旧 SG90 舵机方案(参考, 不用)
        └── ...
```

---

## 快速开始

### 1. K230 端
把 `color_block_tracker.py` 上传到 K230 的 SD 卡，重命名为 `main.py`，重启。
- 改追踪颜色：编辑脚本顶部 `COLOR_THRESHOLDS`（LAB 阈值，已内置红/绿/蓝/黄预设）。
- 用 CanMV IDE 的「阈值编辑器」对着你的色块取最准的 LAB 区间。

### 2. STM32 端
直接烧录 `stm32_color_block_tracker/firmware.hex`（或 `firmware.bin`）；
或自行编译：`cd stm32_color_block_tracker && pio run -e color_block_tracker -t upload`。

### 3. 上电
共地接好 → STM32 上电（OLED 显示 `Color Tracker`）→ K230 上电（OLED 右上角 `CONN`）→
把目标色块放到镜头前，云台自动把色块中心精确拉回画面正中央。

---

## 调参入口

| 想改什么 | 改哪里 |
|------|------|
| 追踪的颜色 | `color_block_tracker.py` 的 `COLOR_THRESHOLDS` |
| 质心平滑强度 | `color_block_tracker.py` 的 `EMA_ALPHA`（越大越跟手） |
| 对准精度 / 速度 | `stm32_color_block_tracker/src/face_tracker.c` 的 `params`（见下表） |

**STM32 PID 默认参数（精确对准版）：**

| 参数 | 默认值 | 含义 |
|------|------|------|
| `kp` | 1.5 | 比例增益（度/秒/像素） |
| `kd` | 0.25 | 微分增益（阻尼，抑制超调） |
| `deadband` | 3 | 精确对准死区（±3px 即视为已对准） |
| `vmax` | 35 | 单轴最大角速度（度/秒）≈ 6 RPM |
| `accel_limit` | 180 | 加速变化率（度/秒²） |
| `decel_limit` | 600 | 减速变化率（度/秒²，更果断） |
| `brake_zone` | 100 | 接近中心制动窗（像素） |

详细协议、硬件接线、F32C 驱动要点见 `stm32_color_block_tracker/README.md`。

---

## 协议摘要

- **K230 → STM32**（10 字节）：`0x3C 0x3B [TYPE][EX_H][EX_L][EY_H][EY_L][SZ_H][SZ_L][CRC8]`
  - TYPE: 0x01=检测到色块, 0x00=无色块
  - EX/EY: 色块中心相对画面中心的像素误差（有符号，正=偏右/偏下）
  - CRC8: 多项式 0x07, 初值 0x00
- **STM32 → F32C**（轮趣标准帧）：`0x7A | ADDR | CMD | [DATA] | BCC | 0x7B`（XOR BCC 校验）
