import seekfree, pyb
import sensor, image, time, tf, gc
from machine import UART
from pyb import LED

# 初始化UART和传感器 - 与yolo_bolbs.py保持一致
uart = UART(2, baudrate=9600)
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=2000)
clock = time.clock()
white = LED(4)  # 照明灯控制

# 设置YOLO模型路径并加载
face_detect = '/sd/yolo3_iou_smartcar_final_with_post_processing.tflite'
net = tf.load(face_detect)

# 参数初始化
K = 5000  # 距离计算参数
find_flag = 0  # 工作模式标志
flag = 0
count = 0
stop = 0

# 校准参数 - 用于调整YOLO检测结果以匹配色块检测
SCALE_X = 1.0  # X坐标缩放系数
OFFSET_X = 0   # X坐标偏移量
K_FACTOR = 1.0 # 距离计算系数
DIST_THRESH = 70  # 距离阈值 - 减小为小车可以更近距离停车

# 全局变量保存上次的检测结果，用于稳定显示
last_detection = None
detection_frames = 0  # 连续检测到目标的帧数

# 统一的YOLO检测函数 - 避免代码重复，提高效率
def detect_red_box(img):
    global last_detection, detection_frames
    
    # 获取图像尺寸以计算中间1/2区域
    h = img.height()
    w = img.width()
    center_x = int(w * 0.25)  # 从左边1/4处开始
    center_w = int(w * 0.5)   # 宽度为总宽度的1/2
    
    # 在原图上绘制中间区域的绿色框（下面3/4，中间1/2）
    img.draw_rectangle((center_x, int(h*0.25), center_w, int(h*0.75)), color=(0, 255, 0), thickness=2)
    
    # 截取图像下半部分 - 与yolo_bolbs.py保持一致
    img1 = img.copy(0.75, 1)
    
    # 初始化检测变量
    closest_x, closest_y, closest_w, closest_h = None, None, None, None
    max_area = 0
    
    # 使用YOLO进行识别
    for obj in tf.detect(net, img1):
        x1, y1, x2, y2, label, scores = obj
        
        if scores > 0.70:  # 使用相同的置信度阈值
            w = x2 - x1
            h = y2 - y1
            x1_actual = int(x1 * img.width())
            y1_actual = int(y1 * img.height())
            w_actual = int(w * img.width())
            h_actual = int(h * img.height())
            
            # 计算中心点，检查是否在中间1/2区域内
            center_x_actual = x1_actual + w_actual // 2
            if center_x <= center_x_actual <= center_x + center_w:  # 只处理中间区域的目标
                current_area = w_actual * h_actual
                if current_area > max_area:
                    max_area = current_area
                    closest_x, closest_y = x1_actual, y1_actual
                    closest_w, closest_h = w_actual, h_actual
    
    # 处理检测结果
    if max_area > 0:
        # 检测到目标，增加帧计数
        detection_frames += 1
        
        # 更新last_detection
        last_detection = (closest_x, closest_y, closest_w, closest_h)
        return closest_x, closest_y, closest_w, closest_h, True
    else:
        # 如果最近检测到过目标，短时间内保持显示
        if detection_frames > 0 and detection_frames < 5 and last_detection is not None:
            detection_frames += 1
            return last_detection[0], last_detection[1], last_detection[2], last_detection[3], True
        else:
            # 连续多帧未检测到，重置
            detection_frames = 0
            last_detection = None
            return None, None, None, None, False

# 距离测量函数 - 从YOLO检测结果计算距离
def distance_measurement(width, height):
    Lm = (width + height) / 2
    length = (K / Lm) * K_FACTOR
    return length

# 普通检测模式 - 对应find_blobs.py的pictuer_jiaozheng
def pictuer_jiaozheng():
    global find_flag
    
    # 使用统一的检测函数
    closest_x, closest_y, closest_w, closest_h, detected = detect_red_box(img)
    
    if detected:
        # 在目标上绘制标记 - 使用与yolo_bolbs.py相同的参数
        img.draw_rectangle((closest_x, closest_y, closest_w, closest_h), thickness=2)
        
        # 原始值
        center_x_orig = closest_x + closest_w // 2
        center_y = closest_y + closest_h // 2
        
        # 校准后的值
        center_x = int(center_x_orig * SCALE_X + OFFSET_X)
        
        img.draw_cross(center_x, center_y, color=(255, 0, 0), size=5, thickness=1)
        
        # 计算距离
        y_orig = distance_measurement(closest_w, closest_h)
        y = y_orig
        
        # 调试输出 - 比较参数
        print("YOLO检测: x=%d, y=%d, w=%d, h=%d, 距离=%d" % 
              (center_x, center_y, closest_w, closest_h, int(y)))
        print("校准参数: SCALE_X=%.2f, OFFSET_X=%d, K_FACTOR=%.2f, 距离阈值=%d" % 
              (SCALE_X, OFFSET_X, K_FACTOR, DIST_THRESH))
        
        if y < DIST_THRESH:  # 使用可调整的距离阈值
            uart.write("#")
            uart.write("STOP")
            uart.write("\r")
            uart.write("\n")
            print("发送: STOP")
        else:
            # 发送坐标和距离信息
            box = "%d.%d" % (center_x, int(y))
            uart.write("#")
            uart.write(box)
            uart.write("\r")
            uart.write("\n")
            print("发送: %s" % box)
    else:
        print("未检测到目标")

# 对准模式 - 对应find_blobs.py的pictuer_jiaozheng_duizhun
def pictuer_jiaozheng_duizhun():
    global find_flag
    
    # 使用统一的检测函数
    closest_x, closest_y, closest_w, closest_h, detected = detect_red_box(img)
    
    if detected:
        # 在目标上绘制标记 - 使用与yolo_bolbs.py相同的参数
        img.draw_rectangle((closest_x, closest_y, closest_w, closest_h), thickness=2)
        
        center_x_orig = closest_x + closest_w // 2
        center_y = closest_y + closest_h // 2
        center_x = int(center_x_orig * SCALE_X + OFFSET_X)
        
        img.draw_cross(center_x, center_y, color=(255, 0, 0), size=5, thickness=1)
        
        y = distance_measurement(closest_w, closest_h)
        
        # 发送坐标和距离信息
        box = "%d.%d" % (center_x, int(y))
        uart.write("#")
        uart.write(box)
        uart.write("\r")
        uart.write("\n")
        print("duizhun发送: %s" % box)

# Find_box模式 - 对应find_blobs.py中的Find_box函数
def Find_box():
    global find_flag, flag, count
    
    # 使用统一的检测函数
    closest_x, closest_y, closest_w, closest_h, detected = detect_red_box(img)
    
    y = 300
    if detected:
        y = int(distance_measurement(closest_w, closest_h))
        img.draw_rectangle((closest_x, closest_y, closest_w, closest_h), thickness=2)
    
    # 发送距离信息 - 特殊格式
    box = "s%de" % (y)
    uart.write("#")
    uart.write(box)
    uart.write("\r")
    uart.write("\n")

# 左右检测模式 - 对应find_blobs.py的pictuer_jiaozheng_2_l和pictuer_jiaozheng_2_r
def pictuer_jiaozheng_2_l():
    global find_flag
    
    stop = 0
    # 使用统一的检测函数
    closest_x, closest_y, closest_w, closest_h, detected = detect_red_box(img)
    
    if detected:
        img.draw_rectangle((closest_x, closest_y, closest_w, closest_h), thickness=2)
        
        center_x_orig = closest_x + closest_w // 2
        center_x = int(center_x_orig * SCALE_X + OFFSET_X)
        
        y = distance_measurement(closest_w, closest_h)
        if y is None:
            y = 90
        
        # 发送无分隔符格式
        box = "%d%d" % (center_x, int(y))
        uart.write("#")
        uart.write(box)
        uart.write("\r")
        uart.write("\n")
        stop = 1
    
    if stop == 0:
        uart.write("#")
        uart.write("STOP")
        uart.write("\r")
        uart.write("\n")

def pictuer_jiaozheng_2_r():
    global find_flag
    
    stop = 0
    # 使用统一的检测函数
    closest_x, closest_y, closest_w, closest_h, detected = detect_red_box(img)
    
    if detected:
        img.draw_rectangle((closest_x, closest_y, closest_w, closest_h), thickness=2)
        
        center_x_orig = closest_x + closest_w // 2
        center_x = int(center_x_orig * SCALE_X + OFFSET_X)
        
        y = distance_measurement(closest_w, closest_h)
        if y is None:
            y = 90
        
        # 发送无分隔符格式
        box = "%d%d" % (center_x, int(y))
        uart.write("#")
        uart.write(box)
        uart.write("\r")
        uart.write("\n")
        stop = 1
    
    if stop == 0:
        uart.write("#")
        uart.write("STOP")
        uart.write("\r")
        uart.write("\n")

# 主循环
while True:
    clock.tick()
    img = sensor.snapshot()
    #white.on()  # 照明灯已关闭
    
    # 处理串口接收数据
    uart_num = uart.any()
    if uart_num:
        flag = uart.read(uart_num)
        if flag[0] == 0:
            find_flag = 1
        if flag[0] == 1:
            find_flag = 0
        if flag[0] == 2:  # 添加对应find_blobs.py中的case 2
            find_flag = 2
        if flag[0] == 3:  # 添加对应find_blobs.py中的case 3
            find_flag = 3
            
        flag = 0
        uart_num = 0
    
    # 根据工作模式执行相应功能
    if find_flag == 0:
        pictuer_jiaozheng()
    elif find_flag == 1:
        pictuer_jiaozheng_duizhun()
    elif find_flag == 2:
        pictuer_jiaozheng_2_l()
    elif find_flag == 3:
        pictuer_jiaozheng_2_r()
    
    # 打印当前状态
    print("当前模式: %d" % find_flag)
