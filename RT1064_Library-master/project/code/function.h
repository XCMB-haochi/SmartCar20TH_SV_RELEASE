#ifndef __FUNCTION_H
#define __FUNCTION_H
#include "zf_common_headfile.h"

//功 能：打开蜂鸣器
#define BUZZER_ON       gpio_set_level(B11, 1);
//功 能：关闭蜂鸣器
#define BUZZER_OFF      gpio_set_level(B11, 0);


//标志位结构体
struct FLAG
{
        int8 init_ok;            //初始化成功标志位
        int8 start;              //发车成功标志位
        int8 strategy1;          //速度策略1标志位
        int8 strategy2;          //速度策略2标志位
        int8 strategy3;          //速度策略3标志位
        int8 strategy4;          //速度策略4标志位
        int8 adjust_ok;          //调参完成标志位
        int8 t_ms;               //中断基准时间标志位
        int8 msg_collect;        //信息采集标志位
        int8 speed;              //速度环标志位
        int8 direction;          //方向环标志位
        int8 open_check_ku;      //检测库标志位
        int8 stop;               //停车标志位
        int8 image_show;         //图像显示标志位
        int8 eeprom_check_ok;
};
extern struct FLAG flag;


#endif
