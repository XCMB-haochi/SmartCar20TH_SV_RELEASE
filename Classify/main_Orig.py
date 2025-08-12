import seekfree, pyb
import sensor, image, time, math
import os, tf
from machine import UART

#help(seekfree)
#seekfree.LCD180().help()
# IO接线方法
# 屏         openart
# GND       ---> GND
# VCC       ---> 3.3V
# SCL       ---> B0(SCLK)
# SDA/MISO  ---> B1(MISO)
# RESET     ---> B12
# DC        ---> B13
# CS        ---> B3

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA) # we run out of memory if the resolution is much bigger...
sensor.skip_frames(10)
sensor.set_brightness(1000)
sensor.set_auto_gain(False)  # must turn this off to prevent image washout...
sensor.set_auto_whitebal(False)  # must turn this off to prevent image washout...
sensor.set_windowing((310, 230))
sensor.set_brightness(400)

lcd = seekfree.IPS200(2)
lcd.full()  # 将背景颜色显示到整个屏幕

clock = time.clock()

uart = UART(2, 9600)

elc_peripherals = ('9_printer', '10_keyboard', '11_mobile_phone', '12_mouse', '13_headphones', '14_monitor', '15_speaker')
common_tools = ('1_wrench', '2_soldering_iron', '3_electrodrill', '4_tape_measure', '5_screwdriver', '6_pliers', '7_oscillograph', '8_multimeter')
rect = [(0, 45, -128, 127, -128, 127)]
roi = (48, 37, 216, 180)

net_path = "model_int8.tflite"                                  # 定义115分类模型的路径
labels = [line.rstrip() for line in open("/sd/labels.txt")]   # 加载115分类标签
net = tf.load(net_path, load_to_fb=True) # 加载115分类模型

face_detect = '/sd/yolo3_iou_smartcar_final_with_post_processing.tflite'
net_face_detect = tf.load(face_detect)

high_confidence_labels = []
find_flag = 0
flag = 0
i=0
def adaptive_binary(img):
    hist = img.get_histogram()
    threshold = hist.get_threshold()
#    print(threshold.value())
    threshold_need = threshold.value()
    if threshold_need > 43:
        threshold_need = 43
    img.binary([(threshold_need, 0)])
#    img.invert()
    return img

def find_picture():
    for obj in tf.detect(net_face_detect,img):
        x1,y1,x2,y2,label,scores = obj

        if(scores>0.70):
#            print(obj)
            w = x2- x1
            h = y2 - y1
            x1 = int((x1-0.1)*img.width())
            y1 = int(y1*img.height())
            w = int(w*img.width())
            h = int(h*img.height())
            img.draw_rectangle((x1,y1,w,h),thickness=2)
            roi = (x1, y1, w, h)
            return roi

def recognition_115_classes(roi):
    img1 = img.copy(roi)
    for obj in tf.classify(net , img1, min_scale=1.0, scale_mul=0.5, x_overlap=0.0, y_overlap=0.0):
        sorted_list = sorted(zip(labels, obj.output()), key = lambda x: x[1], reverse = True)

        # 调试用：打印最高置信度结果
        for i in range(min(1, len(sorted_list))):
            print("%s : %.2f%%" % (sorted_list[i][0], sorted_list[i][1] * 100))

        # 处理高置信度结果
        for i in range(1):
            if sorted_list[i][1] > 0.9:
                final_result = sorted_list[i][0]
                lcd.show_str(final_result, 0, 130, lcd.RED)

                # 添加到历史列表
                if final_result not in high_confidence_labels:
                    high_confidence_labels.append(final_result)

                # 115分类推送逻辑：
                # 1. 对于15种工具，按照原来的电子外设/工具分类
                # 2. 对于0-99数字，奇数往左推，偶数往右推

                # 检查是否为原有的15种工具
                is_tool_found = False
                for a in elc_peripherals:
                    if a == final_result:
                        print('推送: 左 (电子外设)')
                        uart.write("@")
                        uart.write("l")
                        uart.write("\r")
                        uart.write("\n")
                        is_tool_found = True
                        break

                if not is_tool_found:
                    for b in common_tools:
                        if b == final_result:
                            print('推送: 右 (工具)')
                            uart.write("@")
                            uart.write("r")
                            uart.write("\r")
                            uart.write("\n")
                            is_tool_found = True
                            break

                # 如果不是15种工具，检查是否为数字(0-99)
                if not is_tool_found:
                    try:
                        # 尝试将识别结果转换为数字
                        number = int(final_result)
                        if 0 <= number <= 99:
                            if number % 2 == 1:  # 奇数往左推
                                print(f'推送: 左 (数字{number}为奇数)')
                                uart.write("@")
                                uart.write("l")
                                uart.write("\r")
                                uart.write("\n")
                            else:  # 偶数往右推
                                print(f'推送: 右 (数字{number}为偶数)')
                                uart.write("@")
                                uart.write("r")
                                uart.write("\r")
                                uart.write("\n")
                    except ValueError:
                        # 如果不是数字格式，跳过
                        print(f"未知识别结果: {final_result}")

                return high_confidence_labels
def show_str(high_confidence_labels):
     if high_confidence_labels:
        #lcd.show_str("---------------------------", 0, 130)
        for i, label in enumerate(high_confidence_labels):
            lcd.show_str(label, 160, 5 + i * 15,lcd.RED)

while(True):
    img = sensor.snapshot()
    img1 = img.copy(roi)
    roi = find_picture()
    recognition_115_classes(roi)







        #for i in range(len(high_confidence_labels)):
            #print("High confidence labels:", high_confidence_labels[i])

    uart_num = uart.any()       # 获取当前串口数据数量
    if(uart_num):
        flag = uart.read(uart_num) # 读取串口数据
        print(flag)
        if flag[0] == 1:

            find_flag = 0
        if flag[0] == 2:
            find_flag = 2
        flag = 0
        uart_num = 0

    if find_flag == 0:
        pass

    if find_flag == 2:
        roi = find_picture()

        if roi is not None:
            recognition_115_classes(roi)
            show_str(high_confidence_labels)

    lcd.show_image(img, 312, 230, 0, 0, zoom=2)
    print(find_flag)
