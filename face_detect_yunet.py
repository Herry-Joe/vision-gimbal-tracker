#####################################################################################################
# @file         face_detect_yunet.py
# @brief        K230(庐山派) 人脸检测 + 串口误差帧发送 (无刷云台追踪版)
# @note         检测人脸位置 -> 计算人脸中心相对图像中心的像素误差
#               -> 通过 UART2 周期性发送二进制误差帧给 STM32
#               STM32 做 PD 视觉伺服 -> 通过 0x7A 帧控制轮趣 F32C 双轴无刷云台
#
#  【庐山派 K230 串口引脚】 (依据你发来的 40PIN 扩展接口图：UART2_TXD=GPIO05 引脚11, UART2_RXD=GPIO06 引脚13)
#     UART2: TX = GPIO5, RX = GPIO6  (板载 GH1.25 带锁座, 两个侧边按键中间)
#     连接: K230 GPIO5(TX)  --> STM32 PA3 (USART2_RX)
#           K230 GND         --> STM32 GND  (务必共地!)
#
#  【误差帧协议 K230 -> STM32】 (多字节大端序/高字节在前, 共 10 字节)
#     byte0  0x3C           帧头 H
#     byte1  0x3B           帧头 L
#     byte2  TYPE           0x01=检测到人脸, 0x00=无人脸
#     byte3  EX_H           误差X int16 高字节 (人脸cx - 图像中心x, 正=偏右)
#     byte4  EX_L           误差X int16 低字节
#     byte5  EY_H           误差Y int16 高字节 (人脸cy - 图像中心y, 正=偏下)
#     byte6  EY_L           误差Y int16 低字节
#     byte7  SZ_H           人脸框尺寸 uint16 高字节 (max(w,h), 用于距离估计)
#     byte8  SZ_L           人脸框尺寸 uint16 低字节
#     byte9  CRC8           对 byte2..byte8 计算 (多项式 0x07, 初值 0x00, 无反射)
#
#  注: STM32 端使用完全相同的 CRC8 算法; 双方均发送"像素误差"而非绝对坐标,
#      因此 STM32 无需知道图像分辨率, 直接对误差做 PD 即可。
#####################################################################################################

from libs.PipeLine import PipeLine, ScopedTiming
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
from libs.Utils import *
import os, sys, gc
import ujson
from media.media import *
import nncase_runtime as nn
import ulab.numpy as np
import image
import aidemo
import time
import utime
from machine import UART, FPIOA

# 安全打印异常: 兼容没有 sys.print_exception 的 MicroPython 构建 (部分 CanMV K230 固件会缺这个属性)
try:
    sys.print_exception
    _HAVE_PE = True
except AttributeError:
    _HAVE_PE = False

def _dump_exc(e):
    if _HAVE_PE:
        sys.print_exception(e)
    else:
        print("EXC:", repr(e))

# ================================================================
# 可配置参数
# ================================================================
# 是否开启本地显示屏 (庐山派接了 LCD/HDMI 设为 True; 纯云台无屏设为 False)
ENABLE_DISPLAY   = True
DISPLAY_MODE     = "lcd"        # lcd / hdmi / virt ... 无屏时改 "virt" 或设 ENABLE_DISPLAY=False
DISPLAY_SIZE     = None         # None=自动; 无屏用 "virt" 时可手动设 [640,480]

# AI 图像分辨率 (检测在此分辨率上做; 误差在 display 空间算, 见下方 img_cx/cy)
RGB888P_SIZE     = [640, 640]
KERNEL_INPUT     = [640, 640]
KMMODEL_PATH     = "/sdcard/examples/kmodel/yunet_640.kmodel"

CONF_THRESHOLD   = 0.6
NMS_THRESHOLD    = 0.3
TOP_K            = 50

# 串口 (庐山派 UART2: GPIO5=TX, GPIO6=RX, 对应 40PIN 引脚 11/13)
UART_ID          = UART.UART2
UART_TX_PIN      = 5           # GPIO5
UART_RX_PIN      = 6           # GPIO6
UART_BAUDRATE    = 115200

# 发送频率 (ms). 30Hz 对视觉伺服足够, 且远小于 F32C 2ms 指令间隔下限
SEND_INTERVAL_MS = 33


# ================================================================
# CRC8 (多项式 0x07, 初值 0x00, 无反射) —— 与 STM32 端完全一致
# ================================================================
def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


# 组装一帧误差帧 (返回 10 字节 bytes)
def build_error_frame(valid, ex, ey, size):
    f = bytearray(10)
    f[0] = 0x3C
    f[1] = 0x3B
    f[2] = 0x01 if valid else 0x00
    # int16 像素误差 (Python 负数 & 0xFF 自动得到补码低字节, 与 C 端 int16 解析对应)
    f[3] = (ex >> 8) & 0xFF
    f[4] = ex & 0xFF
    f[5] = (ey >> 8) & 0xFF
    f[6] = ey & 0xFF
    # uint16 人脸框尺寸
    f[7] = (size >> 8) & 0xFF
    f[8] = size & 0xFF
    f[9] = crc8(f[2:9])
    return bytes(f)


# ================================================================
# YuNet 人脸检测 (基于官方 face_detect_yunet 例程)
# ================================================================
class FaceDetectionApp(AIBase):
    def __init__(self, kmodel_path, model_input_size, confidence_threshold=0.5,
                 nms_threshold=0.2, top_k=50, rgb888p_size=[224, 224],
                 display_size=[1920, 1080], debug_mode=0):
        super().__init__(kmodel_path, model_input_size, rgb888p_size, debug_mode)
        self.kmodel_path = kmodel_path
        self.model_input_size = model_input_size
        self.confidence_threshold = confidence_threshold
        self.nms_threshold = nms_threshold
        self.top_k = top_k
        self.rgb888p_size = [ALIGN_UP(rgb888p_size[0], 16), rgb888p_size[1]]
        self.display_size = [ALIGN_UP(display_size[0], 16), display_size[1]]
        self.scale = 1.0
        self.debug_mode = debug_mode
        self.ai2d = Ai2d(debug_mode)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)

    def config_preprocess(self, input_image_size=None):
        with ScopedTiming("set preprocess config", self.debug_mode > 0):
            ai2d_input_size = input_image_size if input_image_size else self.rgb888p_size
            top, bottom, left, right, self.scale = letterbox_pad_param(
                self.rgb888p_size, self.model_input_size)
            self.ai2d.pad([0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
            self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
            self.ai2d.build([1, 3, ai2d_input_size[1], ai2d_input_size[0]],
                            [1, 3, self.model_input_size[1], self.model_input_size[0]])

    def postprocess(self, results):
        with ScopedTiming("postprocess", self.debug_mode > 0):
            strides = [8, 16, 32]
            dets_out = aidemo.yunet_postprocess(
                results,
                [self.rgb888p_size[1], self.rgb888p_size[0]],
                [self.model_input_size[1], self.model_input_size[0]],
                [self.display_size[1], self.display_size[0]],
                strides, self.confidence_threshold, self.nms_threshold, self.top_k)
            return dets_out

    def draw_result(self, pl, dets):
        with ScopedTiming("display_draw", self.debug_mode > 0):
            pl.osd_img.clear()
            if dets and len(dets[0]) > 0:
                for i in range(len(dets[0])):
                    x, y, w, h = map(lambda v: int(round(v, 0)), dets[0][i])
                    pl.osd_img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=4)
                # 图像中心十字 (灰色)
                cx_img = self.rgb888p_size[0] // 2
                cy_img = self.rgb888p_size[1] // 2
                pl.osd_img.draw_line(cx_img - 20, cy_img, cx_img + 20, cy_img,
                                     color=(180, 180, 180), thickness=2)
                pl.osd_img.draw_line(cx_img, cy_img - 20, cx_img, cy_img + 20,
                                     color=(180, 180, 180), thickness=2)


# ================================================================
# 从检测结果中挑选"最大人脸"作为追踪目标
#   dets 结构: (boxes, scores)  boxes[i] = [x, y, w, h]
#   返回: (cx, cy, w, h, score)  (中心坐标为 rgb888p 坐标系)
# ================================================================
def select_target_face(dets):
    if not dets or len(dets[0]) == 0:
        return None
    boxes = dets[0]
    scores = dets[1] if len(dets) > 1 else None

    best = None
    max_area = 0
    for i in range(len(boxes)):
        x, y, w, h = map(lambda v: int(round(v, 0)), boxes[i])
        area = w * h
        if area > max_area:
            max_area = area
            cx = x + w // 2
            cy = y + h // 2
            score = scores[i] if scores is not None else 0.0
            best = (cx, cy, w, h, score)
    return best


if __name__ == "__main__":
    print("=== K230 Face Tracking -> F32C Gimbal (error-frame UART sender) ===")

    # ---- 串口初始化 (庐山派 UART2: GPIO5/GPIO6) ----
    fpioa = FPIOA()
    fpioa.set_function(UART_TX_PIN, fpioa.UART2_TXD)
    fpioa.set_function(UART_RX_PIN, fpioa.UART2_RXD)
    uart = UART(UART_ID, baudrate=UART_BAUDRATE, bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)
    print("UART2 init: GPIO5(TX)->STM32 PA3, GPIO6(RX)->STM32 PA2, 115200bps, 庐山派")

    # ---- 显示 / AI ----
    display_size = DISPLAY_SIZE
    pl = PipeLine(rgb888p_size=RGB888P_SIZE, display_mode=DISPLAY_MODE,
                  display_size=display_size)
    pl.create()
    display_size = pl.get_display_size()

    face_det = FaceDetectionApp(
        KMMODEL_PATH, model_input_size=KERNEL_INPUT,
        confidence_threshold=CONF_THRESHOLD, nms_threshold=NMS_THRESHOLD,
        top_k=TOP_K, rgb888p_size=RGB888P_SIZE,
        display_size=display_size, debug_mode=0)
    face_det.config_preprocess()

    # YuNet(yunet_postprocess) 返回的框坐标在 display 空间,
    # 因此误差与画面中心都要用 display_size 计算 (不要混用 rgb888p_size)
    img_cx = display_size[0] // 2
    img_cy = display_size[1] // 2

    uart.write(b"K230 Face->Gimbal Started\n")
    print("Face detection ready. Image {}x{}, center=({},{}), send @{}ms".format(
        RGB888P_SIZE[0], RGB888P_SIZE[1], img_cx, img_cy, SEND_INTERVAL_MS))

    last_send_tick = 0
    try:
        while True:
            os.exitpoint()
            with ScopedTiming("total", 1):
                img = pl.get_frame()
                res = face_det.run(img)

                target = select_target_face(res)
                face_det.draw_result(pl, res)
                if ENABLE_DISPLAY:
                    pl.show_image()
                gc.collect()

                # ---- 计算误差并组帧发送 ----
                now = time.ticks_ms()
                if (now - last_send_tick) >= SEND_INTERVAL_MS:
                    last_send_tick = now
                    if target is not None:
                        cx, cy, w, h, score = target
                        ex = cx - img_cx
                        ey = cy - img_cy
                        size = max(w, h)
                        frame = build_error_frame(True, ex, ey, size)
                        try:
                            uart.write(frame)
                        except Exception:
                            pass
                        if ENABLE_DISPLAY:
                            print("Face cx={} cy={} ex={} ey={} sz={} conf={:.2f}".format(
                                cx, cy, ex, ey, size, score))
                    else:
                        try:
                            uart.write(build_error_frame(False, 0, 0, 0))
                        except Exception:
                            pass

    except Exception as e:
        _dump_exc(e)
        try:
            uart.write(b"ERROR: face tracker exception\r\n")
        except Exception:
            pass
        # 本固件缺 sys.print_exception 时, repr() 看不到出错行号 -> 重新抛出,
        # 让 MicroPython 打印完整 traceback (含真实出错的行号)
        if not _HAVE_PE:
            raise
    finally:
        try:
            face_det.deinit()
        except Exception:
            pass
        try:
            pl.destroy()
        except Exception:
            pass
        try:
            uart.write(b"K230 Face->Gimbal Stopped\r\n")
        except Exception:
            pass
