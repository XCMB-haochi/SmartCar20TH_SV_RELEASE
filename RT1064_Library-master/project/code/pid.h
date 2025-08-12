#ifndef __PID_H_
#define __PID_H_
#include "zf_common_headfile.h"
#include "cJSON.h"
#define MAX_Limt  (240)   //240 限幅速度

extern cJSON *cJsonData ,*cJsonVlaue;
extern uint8_t Usart1_ReadBuf[256]; //串口1 缓冲数组
extern uint8_t Usart1_ReadCount; //串口1 接收字节计数
extern float p,i,d,a;

//声明一个结构体类型

typedef struct
{
    float target_val;   //目标值
    float actual_val;   //实际值
    float err;          //当前偏差 
    float err_last;     //上次偏差
    float err_sum;      //误差累计值
    float Kp,Ki,Kd;     //比例，积分，微分系数
} pos_Pid;

//增量式PID参数
typedef struct
{
    float target_val;       //目标值
    float actual_val;       //实际值
    float err;              //当前偏差
    float err_last;         //上次偏差
    float err_lastest;      //上上次偏差
    float Kp,Ki,Kd;         //比例，积分，微分系数
    float out_pwm;          //输出值
} Incr_Pid;

// pid参数调试
void cjson(void);  // 上位机调参函数
uint8_t Usart_WaitReasFinish(void);

//定义结构体变量
extern Incr_Pid pidMotor1Speed;
extern Incr_Pid pidMotor2Speed;
extern Incr_Pid pidMotor3Speed;
extern Incr_Pid pidMotor4Speed;

extern pos_Pid PidAngleSpeed;
extern pos_Pid backAngleSpeed;
extern pos_Pid carAdjustPID;
extern pos_Pid carMovePID;

void PID_init();    // PID初始化
float posion_PID(pos_Pid * pid,float actual_val);          // 位置式PID
float Incremental_PID(Incr_Pid * pid,float actual_val);    // 增量式PID




#endif
