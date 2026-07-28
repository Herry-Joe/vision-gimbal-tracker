# 视觉云台（K230 + STM32 + 轮趣 F32C 无刷云台）

基于 K230(庐山派) 视觉检测 + STM32(蓝pill) 视觉伺服 + 轮趣 F32C 双轴无刷云台 的
「目标追踪」系列工程。摄像头装在云台上，目标偏离画面中心时，闭环驱动云台反向转动把目标拉回中心。

## 两个子系统

### 1. 人脸追踪（v1，参考用）
- K230：`face_detect_yunet.py`（YuNet AI 人脸检测 + 误差帧串口发送，需 `yunet_640.kmodel`）
- STM32：`stm32_face_tracker/`（PD 控制器，deadband=100px 的宽松中央框）
- 详见各自目录内 README。

### 2. 目标色块追踪 · 精确对准版（v2，当前主推）
- 把检测目标换成**特定颜色块**，无需 AI 模型（`media.sensor` + `find_blobs`），更轻更快；
- 闭环升级为**精确把色块中心钉在画面正中央**（残差 ≤ ±3px）。
- 完整代码与文档在 **`color_block_tracker/`**（含已编译固件，可直接烧录）。

## 共用约定

- **硬件连接**（两版通用）：
  - K230 GPIO5(TX)/GPIO6(RX)（40PIN 11/13）= UART2 → STM32 PA3（USART2_RX），115200
  - STM32 PB10/PB11（USART3）→ F32C RX/TX，115200
  - 三端（K230 / STM32 / F32C）**必须共地**
- **协议 A（K230→STM32）**：`0x3C 0x3B [TYPE][EX][EY][SZ][CRC8]`（10 字节，CRC8 poly 0x07）
- **协议 B（STM32→F32C）**：轮趣 `0x7A | ADDR | CMD | DATA | BCC | 0x7B`（XOR BCC）

> 协议 B 的 F32C 驱动要点（IWDG 喂狗 / 2ms 指令间隔 / 1.5s 上电等待 / 心跳保活 / 设零位）
> 在两版 STM32 工程内均已落实，详见 `color_block_tracker/stm32_color_block_tracker/README.md`。

## 目录一览

```
人脸追踪云台/
├── face_detect_yunet.py          # v1 K230 人脸检测
├── stm32_face_tracker/           # v1 STM32 工程
├── color_block_tracker/          # v2 色块精确对准（K230 脚本 + STM32 工程 + 文档）★ 当前主推
├── tools/                        # 协议验证等小工具
└── README.md                     # 本文件
```
