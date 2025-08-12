#include "zf_common_headfile.h"
#include "encoder.h"
#include "math.h"

/* 
编码器的数值：
齿轮数：30，模数：0.6，外径：19.2mm
轮子的数值：
齿轮数：52，模数：0.6，直径：56mm,宽度：24mm  减速比：1：4.4
计算得到编码器旋转一周的距离为2.3055944055929.....cm,约为2.31cm
*/




float encoder_data_1 ;
float encoder_data_2 ;
float encoder_data_3 ;

float Motor1Speed;
float Motor2Speed;
float Motor3Speed;

float distance;
float Encorder_Avg_all;



void encoder_init(void)
{
	encoder_dir_init(QTIMER1_ENCODER2, QTIMER1_ENCODER2_CH1_C2, QTIMER1_ENCODER2_CH2_C24);    	// 编码器1
	encoder_dir_init(QTIMER1_ENCODER1, QTIMER1_ENCODER1_CH1_C0, QTIMER1_ENCODER1_CH2_C1);   	// 编码器2
	encoder_dir_init(QTIMER2_ENCODER1, QTIMER2_ENCODER1_CH1_C3, QTIMER2_ENCODER1_CH2_C4);    	// 编码器3
}

void pit_handler(void)  // 使用时记得开启周期（PIT）中断
{
	encoder_data_1 = -encoder_get_count(QTIMER1_ENCODER2);
	encoder_clear_count(QTIMER1_ENCODER2);
	encoder_data_2 = encoder_get_count(QTIMER1_ENCODER1);
	encoder_clear_count(QTIMER1_ENCODER1);
	encoder_data_3 = encoder_get_count(QTIMER2_ENCODER1);   // 左转为正，右转为负
	encoder_clear_count(QTIMER2_ENCODER1);
	encoder_distance(1);
}



/************************************************
函数名：Distance_Measure
功  能：将小车的虚拟速度积分进行测距
参  数：void
返回值：int16
 ************************************************/

int16 Distance_Measure(void)
{
    int16 distance;

    distance = (encoder_data_1+encoder_data_2)/2;

    return distance;
}


// 计算行走的距离（路程）
void encoder_distance(int x)
{
    // 速度（m/s)
    Motor1Speed = encoder_data_1/1024*2.31*2;
    Motor2Speed = encoder_data_2/1024*2.31*2;
    Motor3Speed = encoder_data_3/1024*2.31*2;
    
    Encorder_Avg_all += (fabs(encoder_data_1) + fabs(encoder_data_2))/2;
    if (x == 0)  // 路程清零
    {
        Encorder_Avg_all=0;
    }
    distance = Encorder_Avg_all/1024*2.31*1.73;   // 需要调节系数来达成与实际距离相符（cm）
}



