#ifndef __ENCODER_H
#define __ENCODER_H
#include "zf_common_headfile.h"


void encoder_init();
int16 Distance_Measure(void);
void pit_handler(void);  								// 使用时记得开启周期（PIT）中断
void encoder_distance(int x);							// 计算行走的距离（路程）


extern float encoder_data_1 ;
extern float encoder_data_2 ;
extern float encoder_data_3 ;

extern float Motor1Speed;
extern float Motor2Speed;
extern float Motor3Speed;

#endif
