"""
color_block_tracker.py — K230 目标色块追踪 (替代人脸, 直接用 find_blobs)
=========================================================================
本脚本用 media.sensor 框架 (与 face_detect_yunet.py 的 AI 推理框架不同!),
直接对摄像头原始帧做 find_blobs 色块检测, 计算色块中心相对画面中心的像素误差,
通过 UART2 发送与 STM32 uart_receiver 完全兼容的 10 字节误差帧。

STM32 端 (stm32_face_tracker) 无需任何改动 —— 协议字节级一致:
    byte0  0x3C           帧头 H
    byte1  0x3B           帧头 L
    byte2  TYPE           0x01=检测到色块, 0x00=无
    byte3  EX_H           误差X int16 高字节 (色块cx - 画面中心x, 正=偏右)
    byte4  EX_L           误差X int16 低字节
    byte5  EY_H           误差Y int16 高字节 (色块cy - 画面中心y, 正=偏下)
    byte6  EY_L           误差Y int16 低字节
    byte7  SZ_H           色块尺寸 uint16 高字节 (w*h)
    byte8  SZ_L           色块尺寸 uint16 低字节
    byte9  CRC8           对 byte2..byte8 (多项式 0x07, 初值 0x00)

⚠️ 与人脸脚本的区别 (这就是为什么直接改 face_detect_yunet.py 会失败):
    人脸脚本用 AI PipeLine 框架, 框坐标在 display 空间, 中心用 display_size 算;
    本脚本用 media.sensor 框架, 检测直接在传感器帧上做, 中心用帧自身分辨率算,
    两套坐标系不同, 混用会算出错误误差导致云台乱转。
"""

import time, os
from media.sensor import *
from media.display import *
from media.media import *
from machine import FPIOA, UART

# ============================================================
#  UART — 40PIN 排针 11(TX) 13(RX) = GPIO5/GPIO6
#  (与 face_detect_yunet.py 引脚一致, 接 STM32 PA3)
# ============================================================
fpioa = FPIOA()
fpioa.set_function(5, FPIOA.UART2_TXD)   # 40PIN-11 = GPIO5 (TX -> STM32 PA3)
fpioa.set_function(6, FPIOA.UART2_RXD)   # 40PIN-13 = GPIO6 (RX -> STM32 PA2)
uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

# ============================================================
#  目标色块 LAB 阈值 —— 改这里就能换追踪颜色
# ------------------------------------------------------------
#  LAB 阈值格式: (Lmin, Lmax, Amin, Amax, Bmin, Bmax)
#  用 CanMV IDE 的 "工具 -> 机器视觉 -> 阈值编辑器" 对着你的色块取最准。
#  下面给了几个常用预设, 取消注释你要的那个即可。
# ============================================================
# 红色块 (默认, 与靶心示例同款)
COLOR_THRESHOLDS = (9, 100, 15, 98, -13, 77)
# 绿色块
# COLOR_THRESHOLDS = (0, 80, -90, -10, -30, 50)
# 蓝色块
# COLOR_THRESHOLDS = (0, 80, -40, 30, -100, -10)
# 黄色块
# COLOR_THRESHOLDS = (40, 100, -20, 30, 20, 90)

# ============================================================
#  可选过滤: 太小/太大的色块忽略 (像素面积, 单位 px^2)
#  防止远处噪点或误检大色块; 0 表示不限
# ============================================================
AREA_MIN = 400      # 小于此面积忽略 (约 20x20 像素)
AREA_MAX = 0        # 大于此面积忽略 (0=不限)

# ============================================================
#  CRC8 + 发送 (10字节, 与 uart_receiver.h 一致)
# ============================================================
def crc8(data):
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc

def send_frame(valid, ex, ey, sz):
    buf = bytearray(10)
    buf[0] = 0x3C; buf[1] = 0x3B
    buf[2] = 0x01 if valid else 0x00
    # int16 误差 (Python 负数 & 0xFF 自动补码, 与 STM32 int16 解析对应)
    buf[3] = (ex >> 8) & 0xFF; buf[4] = ex & 0xFF
    buf[5] = (ey >> 8) & 0xFF; buf[6] = ey & 0xFF
    buf[7] = (sz >> 8) & 0xFF; buf[8] = sz & 0xFF
    buf[9] = crc8(buf[2:9])
    uart.write(buf)

# ============================================================
#  摄像头 + LCD (ST7701 800x480)
#  检测直接在传感器帧上做, 误差中心用帧分辨率算 (关键!)
# ============================================================
LCD_W, LCD_H = 800, 480

sensor = Sensor(id=2)
sensor.reset()
sensor.set_framesize(width=LCD_W, height=LCD_H)
sensor.set_pixformat(Sensor.RGB565)

Display.init(Display.ST7701, width=LCD_W, height=LCD_H, to_ide=True)
MediaManager.init()
sensor.run()

clock = time.clock()
CX, CY = LCD_W // 2, LCD_H // 2
uart_debug = 8   # 前8帧打印, 确认发送正常

# ---- 质心平滑 (EMA): 抑制色块边缘抖动带来的误差噪声, 让云台"精确对准"不追噪声 ----
EMA_ALPHA = 0.5    # 越大越跟手, 越小越平滑; 0.5 兼顾稳定与响应
ema_ex, ema_ey = 0, 0
ema_init = False

print("[TRACKER] K230 color-block tracker started")
print("[TRACKER] Camera %dx%d RGB565 | LCD ST7701" % (LCD_W, LCD_H))
print("[TRACKER] UART2: GPIO5(TX)=40PIN-11  GPIO6(RX)=40PIN-13  115200 baud")
print("[TRACKER] Protocol: 0x3C 0x3B [TYPE][EX_H][EX_L][EY_H][EY_L][SZ_H][SZ_L][CRC8]")
print("[TRACKER] COLOR_THRESHOLDS LAB =", COLOR_THRESHOLDS)

# ============================================================
#  主循环
# ============================================================
try:
    while True:
        os.exitpoint()
        clock.tick()

        img = sensor.snapshot()

        # ---- find_blobs 色块检测 (坐标在帧空间, 与 CX/CY 一致) ----
        blobs = img.find_blobs([COLOR_THRESHOLDS], False,
                               x_stride=2, y_stride=2,
                               pixels_threshold=1, merge=True, margin=True)

        target = None
        if blobs:
            # 过滤面积
            cands = [b for b in blobs
                     if b.area() >= AREA_MIN and (AREA_MAX == 0 or b.area() <= AREA_MAX)]
            if cands:
                # 选面积最大的色块作为目标
                max_blob = max(cands, key=lambda b: b.area())
                target = (max_blob.cx(), max_blob.cy(), max_blob)

        # ---- 计算误差 + EMA 平滑 + 发送 ----
        if target:
            tx, ty, mb = target
            ex = tx - CX
            ey = ty - CY
            sz = mb.w() * mb.h()

            # EMA 平滑质心误差 (首次检测直接初始化, 避免从 0 跳变)
            if not ema_init:
                ema_ex, ema_ey = ex, ey
                ema_init = True
            else:
                ema_ex = int(EMA_ALPHA * ex + (1 - EMA_ALPHA) * ema_ex)
                ema_ey = int(EMA_ALPHA * ey + (1 - EMA_ALPHA) * ema_ey)

            send_frame(1, ema_ex, ema_ey, sz)

            if uart_debug > 0:
                print("[UART] block=(%d,%d) ex=%+d ey=%+d -> ema=%+d,%+d sz=%d"
                      % (tx, ty, ex, ey, ema_ex, ema_ey, sz))
                uart_debug -= 1

            img.draw_rectangle(mb.x(), mb.y(), mb.w(), mb.h(), (0, 255, 0), thickness=3)
            img.draw_cross(tx, ty, (0, 255, 0), size=20, thickness=3)
            img.draw_string_advanced(10, 10, 28, "TRACK ex=%+d ey=%+d" % (ema_ex, ema_ey),
                                     color=(0, 255, 0))
        else:
            send_frame(0, 0, 0, 0)
            if uart_debug > 0:
                print("[UART] no block  sent empty frame")
                uart_debug -= 1
            img.draw_string_advanced(10, 10, 28, "NO TARGET", color=(255, 0, 0))

        # 画面中心十字 (黄色)
        img.draw_cross(CX, CY, (255, 255, 0), size=15, thickness=2)
        img.draw_string_advanced(10, LCD_H - 30, 20, "FPS:%.1f" % clock.fps(),
                                 color=(255, 255, 255))

        Display.show_image(img)

except Exception as e:
    print("Error:", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
