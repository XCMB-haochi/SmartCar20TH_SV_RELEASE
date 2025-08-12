#include "zf_common_headfile.h"
#include "pid.h"
#include "cJSON.h"
#include "shanwai.h"
cJSON *cJsonData ,*cJsonVlaue;
float p,i,d,a;
uint8_t Usart1_ReadBuf[256]; //串口1 缓冲数组
uint8_t Usart1_ReadCount; //串口1 接收字节计数

// 定义结构体变量
/********** 增量式 *********/
//电机
Incr_Pid pidMotor1Speed;
Incr_Pid pidMotor2Speed;
Incr_Pid pidMotor3Speed;


/********** 位置式 *********/
// 角度
pos_Pid PidAngleSpeed;
// 后轮
pos_Pid backAngleSpeed;
// 微调
pos_Pid carAdjustPID;
// 车体移动
pos_Pid carMovePID;

void PID_init()
{
    /********** 增量式pid初始化 *********/ 
    // 电机1
    pidMotor1Speed.actual_val=0.0;
    pidMotor1Speed.target_val=0.0;  // pidMotorspeed_tag
    pidMotor1Speed.err=0.0;
    pidMotor1Speed.err_last=0.0;
    pidMotor1Speed.err_lastest=0.0;
		pidMotor1Speed.Kp = 100;   // 120*1.15
		pidMotor1Speed.Ki = 45;    // 45*1.15
		pidMotor1Speed.Kd = 25;    // 25*1.15
    pidMotor1Speed.out_pwm = 0.0;
    
    // 电机2
    pidMotor2Speed.actual_val=0.0;
    pidMotor2Speed.target_val=0.0;
    pidMotor2Speed.err=0.0;
    pidMotor2Speed.err_last=0.0;
    pidMotor2Speed.err_lastest=0.0;
    pidMotor2Speed.Kp=100;   //80/70
    pidMotor2Speed.Ki=45;   //15/30
    pidMotor2Speed.Kd=25;//20
    pidMotor2Speed.out_pwm = 0.0;
    
    // 电机3
    pidMotor3Speed.actual_val=0.0;
    pidMotor3Speed.target_val=0.0;
    pidMotor3Speed.err=0.0;
    pidMotor3Speed.err_last=0.0;
    pidMotor3Speed.err_lastest=0.0;
    pidMotor3Speed.Kp=125;   
    pidMotor3Speed.Ki=56;
    pidMotor3Speed.Kd=31;  
    pidMotor3Speed.out_pwm = 0.0;
    
    /********** 位置式pid初始化 *********/
    // 角度PID
    PidAngleSpeed.actual_val=0.0;
    PidAngleSpeed.target_val=0.00;
    PidAngleSpeed.err=0.0;
    PidAngleSpeed.err_last=0.0;
    PidAngleSpeed.err_sum=0.0;
    PidAngleSpeed.Kp= 0.14;//0.14;  
    PidAngleSpeed.Ki=0;
    PidAngleSpeed.Kd=0.8; //0.8 
		
		    // 后轮PID
    backAngleSpeed.actual_val=0.0;
    backAngleSpeed.target_val=0.00;
    backAngleSpeed.err=0.0;
    backAngleSpeed.err_last=0.0;
    backAngleSpeed.err_sum=0.0;
    backAngleSpeed.Kp= 0.14;//0.14;  
    backAngleSpeed.Ki=0;
    backAngleSpeed.Kd=0.8; //0.8 
    
    // 微调PID
    carAdjustPID.actual_val=0.0;  // 当前值
    carAdjustPID.target_val=0;    // 目标值
    carAdjustPID.err=0.0;
    carAdjustPID.err_last=0.0;
    carAdjustPID.err_sum=0.0;
    carAdjustPID.Kp=0.010; // 0.00005 // 0.0002
    carAdjustPID.Ki=0.00015;
    carAdjustPID.Kd=0.015;  //0.001   // 0.0003

    // 车体移动PID
    carMovePID.actual_val=0.0;
    carMovePID.target_val=0.0;
    carMovePID.err=0.0;
    carMovePID.err_last=0.0;
    carMovePID.err_sum=0.0;
    carMovePID.Kp=-0.45;
    carMovePID.Ki=0;
    carMovePID.Kd=-0.02;
}

// 增量式PID控制函数
float Incremental_PID(Incr_Pid * pid,float actual_val)
{
    pid->actual_val = actual_val;//传递真实值
    pid->err = pid->target_val - pid->actual_val;////当前误差=目标值-真实值
    //使用PID控制 输出 = Kp*(当前误差-上次误差) + Ki*当前误差 + Kd*(当前误差-2*上次误差+上上次误差)
    float incrementSpeed = pid->Kp*(pid->err-pid->err_last) + pid->Ki*pid->err + pid->Kd*(pid->err - 2*pid->err_last + pid->err_lastest);
    pid->out_pwm += incrementSpeed;     // 计算得到的控制增量加到out_pwm上
    //误差迭代
    pid->err_last = pid->err;               // 当前误差赋值给上一次误差
    pid->err_lastest = pid->err_last;       // 上一次误差赋值给上上次误差
    
    // 限幅
    if(pid->out_pwm>MAX_Limt) pid->out_pwm = MAX_Limt;
    if(pid->out_pwm<-MAX_Limt) pid->out_pwm = -MAX_Limt;
    
    return pid->out_pwm;                    // 返回调整后的PWM值
}

// 位置式PID控制函数
float posion_PID(pos_Pid * pid,float actual_val)    // 电机2
{
    pid->actual_val = actual_val;       //传递真实值
    pid->err = pid->target_val - pid->actual_val;   //当前误差=目标值-真实值
	
	if(pid->err > 180) pid->err -= 360;
	else if(pid->err < -180) pid->err += 360;
	
    pid->err_sum += pid->err;       //误差累计值 = 当前误差累计和
    // 使用PID控制 输出 = Kp*当前误差 + Ki*误差累计值 + Kd*(当前误差-上次误差)
    pid->actual_val = pid->Kp*pid->err + pid->Ki*pid->err_sum + pid->Kd*(pid->err - pid->err_last);
    // 保存上次误差: 这次误差赋值给上次误差
    pid->err_last = pid->err;
    
    if(pid->actual_val>MAX_Limt) pid->actual_val = MAX_Limt;
    if(pid->actual_val<-MAX_Limt) pid->actual_val = -MAX_Limt;

    return pid->actual_val;
}



/*
    可进行上位机调参格式为”{"p":15,"i":3,"d":0,"a":5}“
    要增加或改变调节参数只需增加if判断条件语句即可
    该函数可在上位机中实时改变参数
*/
void cjson(void)  
{
    if(Usart_WaitReasFinish() == 0)//是否接收完毕
    {
        cJsonData = cJSON_Parse((const char *)Usart1_ReadBuf);
        if(cJSON_GetObjectItem(cJsonData,"p") !=NULL)
    {
        cJsonVlaue = cJSON_GetObjectItem(cJsonData,"p");
        p = cJsonVlaue->valuedouble;
        pidMotor1Speed.Kp = p;     //调那个电机对应修改哪个
    }
    if(cJSON_GetObjectItem(cJsonData,"i") !=NULL)
    {
        cJsonVlaue = cJSON_GetObjectItem(cJsonData,"i");
        i = cJsonVlaue->valuedouble;
        pidMotor1Speed.Ki = i;     //调那个电机对应修改哪个
    }
    if(cJSON_GetObjectItem(cJsonData,"d") !=NULL)
    {
        cJsonVlaue = cJSON_GetObjectItem(cJsonData,"d");
        d = cJsonVlaue->valuedouble;
        pidMotor1Speed.Kd = d;      //调那个电机对应修改哪个
    }
		    if(cJSON_GetObjectItem(cJsonData,"a") !=NULL)
    {
        cJsonVlaue = cJSON_GetObjectItem(cJsonData,"a");
        a = cJsonVlaue->valuedouble;
        pidMotor1Speed.target_val = a;  //调那个电机对应修改哪个
    }
    if(cJsonData != NULL){
        cJSON_Delete(cJsonData);//释放空间、但是不能删除cJsonVlaue不然会 出现异常错误
    }
    memset(Usart1_ReadBuf,0,255);//清空接收buf，注意这里不能使用strlen
     }
}

// pid调节的数据接收函数
uint8_t Usart_WaitReasFinish(void)
{
    static uint16_t Usart_LastReadCount = 0;//记录上次的计数值
    if(Usart1_ReadCount == 0)
    {
        Usart_LastReadCount = 0;
        return 1;//表示没有在接收数据
    }
    if(Usart1_ReadCount == Usart_LastReadCount)//如果这次计数值等于上次计数值 
    {
        Usart1_ReadCount = 0;
        Usart_LastReadCount = 0;
        return 0;//已经接收完成了
    }
    Usart_LastReadCount = Usart1_ReadCount;
    return 2;//表示正在接受中
}


