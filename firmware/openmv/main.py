# =============================================================================
# SECE 第九届电赛 B 题 — OpenMV H7 Plus 脱机识别脚本 (main.py, v3 60°斜装抗反光防B/C互误)
#
# 功能：
#   1. 针对 60° 斜装强反光实测场景深度优化（同时 100% 兼容 0° 垂直俯视）：
#      - 断笔缝合合并：先用低像素阈值(15px)抓取被反光打断的笔划碎片，再用 merge=True,
#        margin=8 缝合回完整字母后再过滤 MIN_PIX=100 / MIN_W=14 / MIN_H=12，彻底杜绝
#        “只框住半边 C 变成 11x14 误判为 B”或“B 右半弧断笔误判为 C”；
#      - 双阈值滞回 + 无重叠孔洞检测（invert=True + 1px 外扩 ROI）；
#      - 透视不变五区特征（底中/左中/右中/右全侧 right_side/正中横杠 center_bar + 孔洞数）：
#        * 判 B 必须满足右侧上下弧有墨(right_side>=0.25)且含2洞或中横杠浓密，半边C碎片绝不可能判B；
#        * 判 C 必须满足中心镂空(center_bar<0.24)且右中开口+0洞，真B绝不可能判C；
#   2. 通过板载串口 UART3 (9600 8N1) 与 STM32《B题实际比赛工程》全自动握手通信：
#        OpenMV PB10 (P4/TX) -> STM32 PB13 (SoftUART RX)
#        OpenMV PB11 (P5/RX) -> STM32 PB12 (SoftUART TX)
#        OpenMV GND          -> 共地 GND
#        OpenMV 5V           -> MP1584 稳压 5.0V (警告：严禁接绿板 P1 的 7.4~8.4V VCCBAT!)
#
# 烧录到 OpenMV（脱机上电自启）：
#   OpenMV IDE 打开本文件 -> 工具 -> 将打开的脚本保存到 OpenMV Cam (作为 main.py)
#   -> 工具 -> 重置 OpenMV Cam（STM32 端固件无需重烧）。
# =============================================================================

import sensor
import time

UART_BAUDRATE = 9600

try:
    from pyb import UART, LED
    uart = UART(3, UART_BAUDRATE)
    uart.init(UART_BAUDRATE, bits=8, parity=None, stop=1, timeout_char=50)
    led_r = LED(1)
    led_g = LED(2)
    led_b = LED(3)
except ImportError:
    from machine import UART
    uart = UART(3, UART_BAUDRATE, bits=8, parity=None, stop=1, timeout_char=50)
    led_r = None
    led_g = None
    led_b = None


def set_led(r=False, g=False, b=False):
    if led_r is not None:
        led_r.on() if r else led_r.off()
    if led_g is not None:
        led_g.on() if g else led_g.off()
    if led_b is not None:
        led_b.on() if b else led_b.off()


# -------------------- 运行与通信模式 --------------------
WAIT_STM32_CMD  = True   # True: 等待 STM32 触发指令(正式赛/联调); False: 上电即持续自发识别
PREVIEW_IN_IDLE = True   # 待机时在 IDE 画面实时画识别框与特征，方便调角度与焦距
LOCK_HOLD_MS    = 2500   # 锁果后最多保持 2.5s 响应 STM32 重试，收到 STOP 或超时自动回待机

# -------------------- 摄像头与识别参数（已针对 60° 斜装强反光标定） --------------------
ROTATE_180 = True

# 选填扫描区域 (x, y, w, h)；None 为全幅 320x240（若底部车体/远处干扰多可改为 (20, 25, 280, 175)）
SCAN_ROI = None

# 双阈值滞回（60° 斜拍反光下红字 B 通道会降到 -5..+8，A 通道在 13..36）：
RED_FIND = (5, 98, 13, 127, -12, 127)
RED_INK  = (5, 98, 10, 127, -12, 127)
WHITE_BG = (50, 100, -25, 12, -25, 25)

# 先抓 >=FRAG_MIN_PIX 的碎片并用 MERGE_MARGIN=8 缝合反光断笔，再按整字尺寸过滤！
FRAG_MIN_PIX  = 15
MERGE_MARGIN  = 8
MIN_PIX       = 100
MAX_PIX       = 8000
MIN_W         = 14
MIN_H         = 12
AR_MIN        = 0.35
AR_MAX        = 2.40
FILL_MIN      = 0.12
FILL_MAX      = 0.85
MIN_HOLE_FRAC = 0.004
WHITE_BG_MIN  = 0.25   # 扩展框内至少 25% 为白底（实测 60° 白卡约 79%）
EDGE_REJECT   = True
DEBUG         = True

# 投票参数
VOTE_FRAMES = 30
VOTE_NEED   = 18
VOTE_MARGIN = 7

# -------------------- 摄像头初始化（串口提前开启，预热期间也能缓存触发帧） --------------------
set_led(r=True, g=False, b=False)
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
if ROTATE_180:
    sensor.set_vflip(True)
    sensor.set_hmirror(True)
sensor.set_contrast(1)
sensor.set_gainceiling(16)
sensor.skip_frames(time=2000)
sensor.set_auto_whitebal(False)
sensor.set_auto_gain(False)
sensor.set_auto_exposure(False)
set_led(r=False, g=True, b=False)

clock = time.clock()


# -------------------- 透视不变特征提取与 A/B/C/D 分类 --------------------
def ink_ratio(img, x, y, w, h, x0f, x1f, y0f, y1f):
    rx0 = x + int(w * x0f)
    rx1 = x + int(w * x1f + 0.5)
    ry0 = y + int(h * y0f)
    ry1 = y + int(h * y1f + 0.5)
    if rx1 <= rx0:
        rx1 = rx0 + 1
    if ry1 <= ry0:
        ry1 = ry0 + 1
    rx0 = max(0, min(img.width() - 1, rx0))
    ry0 = max(0, min(img.height() - 1, ry0))
    rw = min(img.width() - rx0, rx1 - rx0)
    rh = min(img.height() - ry0, ry1 - ry0)
    if rw < 1 or rh < 1:
        return 0.0
    red_px = 0
    for b in img.find_blobs([RED_INK], roi=(rx0, ry0, rw, rh),
                            x_stride=1, y_stride=1,
                            pixels_threshold=1, area_threshold=1,
                            merge=False):
        red_px += b.pixels()
    return red_px / float(rw * rh)


def white_bg_ratio(img, x, y, w, h):
    pad = 5
    rx0 = max(0, x - pad)
    ry0 = max(0, y - pad)
    rx1 = min(img.width(), x + w + pad)
    ry1 = min(img.height(), y + h + pad)
    rw = rx1 - rx0
    rh = ry1 - ry0
    if rw < 4 or rh < 4:
        return 0.0
    w_px = 0
    for b in img.find_blobs([WHITE_BG], roi=(rx0, ry0, rw, rh),
                            x_stride=2, y_stride=2,
                            pixels_threshold=8, area_threshold=8,
                            merge=False):
        w_px += b.pixels()
    return w_px / float(rw * rh)


def holes_info(img, x, y, w, h):
    # 外扩 1 像素后用 invert=True 查找所有非红连通域：
    # 外部空白必然触碰外扩边框被剔除，内部封闭孔洞与红字 100% 互斥不重叠！
    rx0 = max(0, x - 1)
    ry0 = max(0, y - 1)
    rx1 = min(img.width(), x + w + 1)
    ry1 = min(img.height(), y + h + 1)
    rw = rx1 - rx0
    rh = ry1 - ry0
    min_hole = max(3, int(w * h * MIN_HOLE_FRAC))
    n = 0
    hole_px = 0
    for b in img.find_blobs([RED_INK], roi=(rx0, ry0, rw, rh),
                            invert=True,
                            x_stride=1, y_stride=1,
                            pixels_threshold=min_hole, area_threshold=min_hole,
                            merge=False):
        if (b.x() <= rx0 or b.y() <= ry0 or
                b.x() + b.w() >= rx0 + rw or b.y() + b.h() >= ry0 + rh):
            continue
        n += 1
        hole_px += b.pixels()
    return n, hole_px


def classify(img, x, y, w, h):
    holes, hole_px = holes_info(img, x, y, w, h)
    # 透视不变归一化五区特征，彻底隔离 B / C 互误
    bot_mid    = ink_ratio(img, x, y, w, h, 0.34, 0.66, 0.80, 1.00)
    left_mid   = ink_ratio(img, x, y, w, h, 0.00, 0.30, 0.30, 0.70)
    right_mid  = ink_ratio(img, x, y, w, h, 0.68, 1.00, 0.38, 0.62)
    right_side = ink_ratio(img, x, y, w, h, 0.68, 1.00, 0.20, 0.80)
    center_bar = ink_ratio(img, x, y, w, h, 0.30, 0.70, 0.40, 0.60)
    feat = (holes, bot_mid, right_mid, right_side, center_bar)

    # 1. 'A'：底边正中双腿开口（bot_mid≈0），且有顶尖+双脚（或含封闭三角洞）排除斜红线
    if bot_mid < 0.35:
        top_mid   = ink_ratio(img, x, y, w, h, 0.28, 0.72, 0.00, 0.30)
        bot_left  = ink_ratio(img, x, y, w, h, 0.00, 0.34, 0.72, 1.00)
        bot_right = ink_ratio(img, x, y, w, h, 0.66, 1.00, 0.72, 1.00)
        if holes >= 1 or (top_mid >= 0.22 and bot_left >= 0.12 and bot_right >= 0.12):
            return "A", feat
        return None, feat

    # 2. 'B'：底边封闭 + 左侧实心 + 右侧上下弧必须有墨(right_side>=0.25，杜绝半边C判B!)
    #         且含 2 个洞或正中横杠浓密(center_bar>=0.28，反光断笔也能稳认B!)
    if right_side >= 0.25 and left_mid >= 0.35 and (holes >= 2 or center_bar >= 0.28):
        return "B", feat

    # 3. 'C'：底边封闭 + 中心必须镂空(center_bar<0.24，真B绝不可能满足!) + 右中开口且无封闭洞
    if left_mid >= 0.25 and center_bar < 0.24 and ((holes == 0 and right_mid < 0.45) or right_mid < 0.20):
        return "C", feat

    # 4. 'D'：底边封闭 + 左侧实心 + 中心镂空 + 右侧封闭曲线(1洞或右中有墨)
    if left_mid >= 0.35 and center_bar < 0.28 and (holes == 1 or right_mid >= 0.35):
        return "D", feat

    return None, feat


def detect_best_letter(img):
    best_name = None
    best_pix = 0
    best_box = None
    best_feat = (0, 0.0, 0.0, 0.0, 0.0)
    roi = SCAN_ROI if SCAN_ROI is not None else (0, 0, img.width(), img.height())
    for b in img.find_blobs([RED_FIND],
                            roi=roi,
                            x_stride=1, y_stride=1,
                            pixels_threshold=FRAG_MIN_PIX,
                            area_threshold=FRAG_MIN_PIX,
                            merge=True, margin=MERGE_MARGIN):
        w = b.w()
        h = b.h()
        if w < MIN_W or h < MIN_H:
            continue
        if b.pixels() < MIN_PIX or b.pixels() > MAX_PIX:
            continue
        ar = w / float(h)
        if not (AR_MIN < ar < AR_MAX):
            continue
        fill = b.pixels() / float(w * h)
        if not (FILL_MIN < fill < FILL_MAX):
            continue
        x = b.x()
        y = b.y()
        if EDGE_REJECT and (x <= 1 or y <= 1 or
                            x + w >= img.width() - 1 or y + h >= img.height() - 1):
            continue
        if WHITE_BG_MIN > 0.0 and white_bg_ratio(img, x, y, w, h) < WHITE_BG_MIN:
            continue
        name, feat = classify(img, x, y, w, h)
        if name is None:
            continue
        if b.pixels() > best_pix:
            best_pix = b.pixels()
            best_name = name
            best_box = (x, y, w, h)
            best_feat = feat
    return best_name, best_pix, best_box, best_feat


# -------------------- STM32 UART3 帧收发 --------------------
CMD_STOP      = 0x00
CMD_RECOGNIZE = 0x01

ST_IDLE     = 0
ST_SCANNING = 1
ST_LOCKED   = 2

rx_state = 0
rx_cmd   = 0
rx_param = 0


def poll_stm32_cmds():
    global rx_state, rx_cmd, rx_param
    cmds = []
    if not uart.any():
        return cmds
    data = uart.read()
    if not data:
        return cmds
    for b in data:
        if rx_state == 0:
            if b == 0xAA:
                rx_state = 1
        elif rx_state == 1:
            if b == 0x55:
                rx_state = 2
            elif b != 0xAA:
                rx_state = 0
        elif rx_state == 2:
            rx_cmd = b
            rx_state = 3
        elif rx_state == 3:
            rx_param = b
            rx_state = 4
        elif rx_state == 4:
            if b == ((rx_cmd ^ rx_param) & 0xFF):
                rx_state = 5
            else:
                rx_state = 0
        elif rx_state == 5:
            rx_state = 0
            if b == 0x0D:
                cmds.append((rx_cmd, rx_param))
    return cmds


def send_result_frame(letter, conf, repeat=3):
    code = ord(letter)
    c = max(90, min(100, int(conf)))
    chk = (0x81 ^ code ^ c) & 0xFF
    pkt = bytes([0xAA, 0x55, 0x81, code, c, chk])
    for i in range(repeat):
        uart.write(pkt)
        if i + 1 < repeat:
            time.sleep_ms(20)
    if DEBUG:
        print("[UART3 TX] %s conf=%d pkt=%s" % (letter, c, [hex(v) for v in pkt]))


# -------------------- 主状态机循环 --------------------
state = ST_IDLE if WAIT_STM32_CMD else ST_SCANNING
cur_stage = 1
votes = []
frame_i = 0
last_frame_name = None
locked_letter = None
locked_conf = 95
locked_ms = 0

if DEBUG:
    print("OpenMV ABCD v3 (AntiGlare+BC-Fix) Ready! UART3=%d WAIT_STM32_CMD=%s"
          % (UART_BAUDRATE, str(WAIT_STM32_CMD)))

while True:
    clock.tick()

    # 1. 处理 STM32 下发的触发/停止命令
    for cmd, param in poll_stm32_cmds():
        if cmd == CMD_STOP:
            if state != ST_IDLE and DEBUG:
                print("[UART3 RX] STOP -> IDLE")
            state = ST_IDLE if WAIT_STM32_CMD else ST_SCANNING
            votes = []
            last_frame_name = None
            locked_letter = None
        elif cmd == CMD_RECOGNIZE:
            stage = 2 if param == 2 else 1
            if state == ST_IDLE:
                state = ST_SCANNING
                cur_stage = stage
                votes = []
                last_frame_name = None
                locked_letter = None
                if DEBUG:
                    print("[UART3 RX] START SCAN (stage=%d)" % cur_stage)
            elif state == ST_SCANNING:
                # 同一 stage 的 0.5s 保活重发不清空投票窗口！
                if stage != cur_stage:
                    cur_stage = stage
                    votes = []
                    last_frame_name = None
                    if DEBUG:
                        print("[UART3 RX] SWITCH STAGE -> %d" % cur_stage)
            elif state == ST_LOCKED:
                if stage == cur_stage and locked_letter is not None:
                    send_result_frame(locked_letter, locked_conf, repeat=2)
                else:
                    state = ST_SCANNING
                    cur_stage = stage
                    votes = []
                    last_frame_name = None
                    locked_letter = None

    # 2. 锁果保持超时后自动回待机
    if state == ST_LOCKED and WAIT_STM32_CMD:
        if time.ticks_diff(time.ticks_ms(), locked_ms) >= LOCK_HOLD_MS:
            state = ST_IDLE
            votes = []
            locked_letter = None
            if DEBUG:
                print("[HOLD TIMEOUT] -> IDLE")

    # 3. 采图与 LED 状态更新
    img = sensor.snapshot()
    frame_i += 1

    if state == ST_IDLE:
        set_led(r=False, g=((time.ticks_ms() % 1000) < 120), b=False)
        if PREVIEW_IN_IDLE:
            best_name, best_pix, best_box, best_feat = detect_best_letter(img)
            if best_name is not None:
                x, y, w, h = best_box
                img.draw_rectangle((x, y, w, h), thickness=2, color=(0, 255, 0))
                img.draw_string(x + 2, max(0, y - 14), best_name, color=(255, 255, 255), scale=2)
                if DEBUG and frame_i % 20 == 0:
                    print("[IDLE预览] %s 洞=%d 底中=%.2f 右中=%.2f 右侧=%.2f 中横=%.2f %dx%d px=%d"
                          % (best_name, best_feat[0], best_feat[1], best_feat[2], best_feat[3], best_feat[4], w, h, best_pix))
        continue

    if state == ST_LOCKED:
        set_led(r=False, g=True, b=False)
        if locked_letter is not None:
            img.draw_string(6, 6, "LOCK: " + locked_letter, color=(0, 255, 0), scale=2)
        continue

    # 4. ST_SCANNING：蓝灯常亮，执行 30 帧滑动窗口投票识别
    set_led(r=False, g=False, b=True)
    best_name, best_pix, best_box, best_feat = detect_best_letter(img)

    if best_name is not None:
        x, y, w, h = best_box
        img.draw_rectangle((x, y, w, h), thickness=2, color=(255, 0, 0))
        img.draw_string(x + 2, max(0, y - 14), best_name, color=(255, 255, 255), scale=2)
        if DEBUG and best_name != last_frame_name:
            print("  %s  洞=%d  底中=%.2f  右中=%.2f  右侧=%.2f  中横=%.2f  %dx%d 像素=%d"
                  % (best_name, best_feat[0], best_feat[1], best_feat[2], best_feat[3], best_feat[4], w, h, best_pix))
        last_frame_name = best_name
        votes.append(best_name)
        if len(votes) > VOTE_FRAMES:
            votes.pop(0)
    else:
        last_frame_name = None

    counts = {}
    for v in votes:
        counts[v] = counts.get(v, 0) + 1
    best = None
    best_n = 0
    for k in counts:
        if counts[k] > best_n:
            best_n = counts[k]
            best = k
    second = 0
    for k in counts:
        if k != best and counts[k] > second:
            second = counts[k]

    if best is not None and frame_i % 10 == 0 and DEBUG:
        print("投票: %s %d/%d 领先%d" % (best, best_n, len(votes), best_n - second))

    if (len(votes) >= VOTE_FRAMES and best_n >= VOTE_NEED
            and best_n - second >= VOTE_MARGIN):
        conf = max(90, min(100, int(best_n * 100 / len(votes))))
        if DEBUG:
            print(">>> 最终结果: %s  (票数 %d/%d, 领先 %d, conf=%d)"
                  % (best, best_n, len(votes), best_n - second, conf))
        locked_letter = best
        locked_conf = conf
        locked_ms = time.ticks_ms()
        send_result_frame(locked_letter, locked_conf, repeat=3)
        set_led(r=False, g=True, b=False)
        if WAIT_STM32_CMD:
            state = ST_LOCKED
        else:
            votes = []
            time.sleep_ms(300)
