#include "zf_common_headfile.h"
#include "motor.h"
#include "pid.h"
#include "encoder.h"
#include "math.h"
#include "imu660ra.h"
#include "isr.h"
float motor1_SpeedPWM=0.0,motor2_SpeedPWM=0.0,motor3_SpeedPWM=0.0;
float pidMotorspeed_tag = 0.0;
float angleSpeed;
float backangleSpeed;
float all_correctionFactor = 0.0020;
int angle_tag = 0;          // 整车的方向（上下左右不同的方向）保证车体前进
float speed_x=0.0, speed_y=0.0;
int32 motor1, motor2, motor3;//motor1(左上电机); motor2(右上电机); motor3(后轮电机)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机初始化
// 参数说明     无
// 返回参数     void
// 使用示例     motorN = 2000; motor_ctr();
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
void motor_init(void)
{
	gpio_init(C9, GPO, 1, GPO_PUSH_PULL);          //motor1(左上)
	pwm_init(PWM2_MODULE1_CHA_C8, 17000, 0);
	
	gpio_init(C7, GPO, 1, GPO_PUSH_PULL);           //motor2(右上)
	pwm_init(PWM2_MODULE0_CHA_C6, 17000, 0);
	
	gpio_init(D2, GPO, 1, GPO_PUSH_PULL);           //motor3(后轮)
	pwm_init(PWM2_MODULE3_CHB_D3, 17000, 0);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     直接改变占空比控制电机转速
// 参数说明     motor1          电机1数值
// 参数说明     motor2          电机2数值
// 参数说明     motor3          电机3数值
// 返回参数     void
// 使用示例     motorN = 2000; motor_ctr();
// 备注信息     (最大值为10000) 占空比：motor/10000
//-------------------------------------------------------------------------------------------------------------------
void motor_ctr(void)
{
	if(motor1 >= 0)
	{
		gpio_set_level(C9, 1);
		pwm_set_duty(PWM2_MODULE1_CHA_C8, motor1);
	}
	else
	{
		gpio_set_level(C9, 0);
		pwm_set_duty(PWM2_MODULE1_CHA_C8, -motor1);
	}
		
	if(motor2 >= 0)
	{
		gpio_set_level(C7, 0);
		pwm_set_duty(PWM2_MODULE0_CHA_C6, motor2);
	}
	else
	{
		gpio_set_level(C7, 1);
		pwm_set_duty(PWM2_MODULE0_CHA_C6, -motor2);
	}
	
	if(motor3 >= 0)
	{
		gpio_set_level(D2, 0);
		pwm_set_duty(PWM2_MODULE3_CHB_D3, motor3);
	}
	else
	{
		gpio_set_level(D2, 1);
		pwm_set_duty(PWM2_MODULE3_CHB_D3, -motor3);
	}
}




void motor_control(int MotorPWM1,int MotorPWM2,int MotorPWM3)
{

    if(MotorPWM1>=0)
    {
        gpio_set_level(C9,1);
        pwm_set_duty(PWM2_MODULE1_CHA_C8, MotorPWM1 * (PWM_DUTY_MAX / 1000));
    } 
    else 
    {
        gpio_set_level(C9,0);
        pwm_set_duty(PWM2_MODULE1_CHA_C8, (-MotorPWM1) * (PWM_DUTY_MAX / 1000));
    }

    if(MotorPWM2>=0)
    {
        gpio_set_level(C7,0);
        pwm_set_duty(PWM2_MODULE0_CHA_C6, MotorPWM2 * (PWM_DUTY_MAX / 1000));
    } 
    else 
    {
        gpio_set_level(C7,1);
        pwm_set_duty(PWM2_MODULE0_CHA_C6, (-MotorPWM2) * (PWM_DUTY_MAX / 1000));
    }

    if(MotorPWM3>=0)
    {
        gpio_set_level(D2,0);
        pwm_set_duty(PWM2_MODULE3_CHB_D3, MotorPWM3 * (PWM_DUTY_MAX / 1000));
    } 
    else 
    {
        gpio_set_level(D2,1);
        pwm_set_duty(PWM2_MODULE3_CHB_D3, (-MotorPWM3) * (PWM_DUTY_MAX / 1000));
    }
}


void CarMovePid(float m1, float m2, float m3)     // 直接控制电机
{
    // 调pid需要注释速度
    
    pidMotor1Speed.target_val= m1;  // 期望速度
    pidMotor2Speed.target_val= m2;  // 期望速度
    pidMotor3Speed.target_val= m3;  // 期望速度
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed);
    motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed);
    motor_control(motor1_SpeedPWM,motor2_SpeedPWM,motor3_SpeedPWM);
}


void CarMovePid1(float m1, float m2, float m3, int offset)  // 偏移量加速度环
{
    // 设置期望速度
    pidMotor1Speed.target_val = m1;
    pidMotor2Speed.target_val = m2;
    pidMotor3Speed.target_val = m3;
    
    // 根据偏移量调整电机速度 0.0055
    float correctionSpeed = offset * all_correctionFactor;//0.20
    float correctionFactor1 = 0.001; // 校正因子，用于调整校正强度（后轮）0.0015
    float correctionSpeed1 = offset * correctionFactor1;
    // 对于偏移量为正的情况，左侧电机速度减小，右侧电机速度增加
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed - correctionSpeed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed + correctionSpeed);
    motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed + correctionSpeed1);  
    // 控制电机
    motor_control(motor1_SpeedPWM, motor2_SpeedPWM, motor3_SpeedPWM);
}


/*int8_t z_p = 20;
void move_zhufei(float move_speed, int move_angle, int turn_angle)//千万不要使用
{
	float z_speed;
	float motor_ul_speed,motor_ur_speed,motor_md_speed;
	z_speed =(turn_angle - angle);
	if(z_speed>180)z_speed -= 360;
	if(z_speed<-180)z_speed += 360;
	motor_ul_speed=(cosf((30-move_angle)*3.1415926/180))*move_speed *2/3+z_speed *z_p+(imu660ra_gyro_z/40);
	motor_ur_speed=(cosf((150-move_angle)*3.1415926/180))*move_speed *2/3+z_speed *z_p+(imu660ra_gyro_z/40);
	motor_md_speed=(cosf((270-move_angle)*3.1415926/180))*move_speed *2/3+z_speed *z_p+(imu660ra_gyro_z/40);
	CarMovePid(motor_ul_speed*0.01,motor_ur_speed*0.01,motor_md_speed*0.01);
}
*/


/*******************
*  @brief 角度全向移动PID控制电机PWM （提前算出角度（arctan求取），然后给定相应的速度进行移动）
*  @param 目标速度 （0~100）
*  @param 目标角度（0~180）（注意区分角度（一个是车身的角度，一个是移动的角度）这里是移动的角度）
*  @return  无
*
*******************/
void MotorControlPid_omni_Angle(float speed, float ag)
{
    pidMotorspeed_tag = speed;
    angle_tag = ag;      // 车体移动的角度
    // 角度pid计算
    MotorAnglePID();
    // 速度分解
    car_omni(vx, vy, angleSpeed);
    // 速度pid计算
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed);
    motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed);
    // 电机控制
    motor_control(motor1_SpeedPWM,motor2_SpeedPWM,motor3_SpeedPWM);
}



/*******************
*  @brief 角度环PID控制
*  @param 无
*  @return  无
*
*******************/

void MotorAnglePID(void)
{

    angleSpeed = posion_PID(&PidAngleSpeed, (int)angle);
    // 角速度限幅
    if (angleSpeed > 0.5) angleSpeed = 0.5;
    if (angleSpeed < -0.5) angleSpeed = -0.5;
}


void BackAnglePID(void)//控制后轮转到箱子侧面//后轮旋转pid
{

    backangleSpeed = posion_PID(&PidAngleSpeed, (int)angle);
    // 角速度限幅
    if (backangleSpeed > 0.5) backangleSpeed = 0.5;
    if (backangleSpeed < -0.5) backangleSpeed = -0.5;
}

/*******************
*  @brief 分解速度进行全向移动
*  @param x轴方向速度
*  @param y轴方向速度
*  @param z轴角速度
*  @return  无
*
*******************/
void car_omni(float x, float y, float z)			// 全向移动
{
    pidMotor1Speed.target_val= (sqrt(3)*y + x - z);	//y + 0.5*x - z;sqrt(3)
    pidMotor2Speed.target_val= (sqrt(3)*y - x + z);	//y - 0.5*x + z;
    pidMotor3Speed.target_val=           (2*x + z);	//	      x + z;
}

void car_omni_A(float z)//控制小车旋转到红箱子侧面
{
    pidMotor1Speed.target_val= 0;
    pidMotor2Speed.target_val= 0;
    pidMotor3Speed.target_val= 6*z;
}




/*******************
*  @brief 速度全向移动PID控制电机PWM （由x,y的速度不同，产生目标角度进行移动）
*  @param 目标x轴速度 （0~100）
*  @param 目标y轴速度 （0~100）
*  @return  无
*
*	MotorControlPid_omni_Speed(1,0); 向右90度
*	MotorControlPid_omni_Speed(-1,0); 向左90度
*	MotorControlPid_omni_Speed(0,1); 向前
*	MotorControlPid_omni_Speed(0,-1); 向后     
*******************/
void MotorControlPid_omni_Speed(float sp_x, float sp_y)
{
    MotorAnglePID();
//    speed_x = sp_x;
//   speed_y = sp_y;
//    car_omni(speed_x, speed_y, 0);  
    car_omni(0, 0, angleSpeed);  // 角度环调试
//    car_omni(vx, vy, 0);    // 速度环调试
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed);
	motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed);
    motor_control(motor1_SpeedPWM,motor2_SpeedPWM,motor3_SpeedPWM);
}



float x_Speed,y_Speed;
void MotorControlPid_omni_Angle_A(float x_difference, float y_difference)//控制小车对齐方块
{
    // 角度pid计算
    MotorAnglePID();
	
    x_Speed = posion_PID(&carAdjustPID, x_difference);
//	  if(x_Speed > 0 && x_Speed < 0.07) x_Speed = 0.07;      // 最小正向输出
//    if(x_Speed < 0 && x_Speed > -0.07) x_Speed = -0.07;    // 最小反向输出
	
    if(x_Speed>0.05) x_Speed=0.05;
    if(x_Speed<-0.05) x_Speed=-0.05;

    y_Speed = posion_PID(&carAdjustPID, y_difference);
//	  if(y_Speed > 0 && y_Speed < 0.07) y_Speed = 0.07;      // 最小正向输出
//    if(y_Speed < 0 && y_Speed > -0.07) y_Speed = -0.07;    // 最小反向输出
    if(y_Speed>0.05) y_Speed=0.05;
    if(y_Speed<-0.05) y_Speed=-0.05;

    // 速度分解0
    car_omni(x_Speed, y_Speed, angleSpeed);
    // 速度pid计算
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed);
    motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed);
    // 电机控制
    motor_control(motor1_SpeedPWM,motor2_SpeedPWM,motor3_SpeedPWM);
}

void Block_rotate(float Block_rotate_angle)//小车方块转向(用于对准后转向推方块)
{
    // 后轮旋转pid计算
    BackAnglePID();
    // 速度分解
    car_omni_A(backangleSpeed);
    // 速度pid计算
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed);
    motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed);
    // 电机控制
    motor_control(motor1_SpeedPWM,motor2_SpeedPWM,motor3_SpeedPWM);
}


void Place_rotate(void)//原地转向
{
    MotorAnglePID();
    // 速度分解
    car_omni(0,0,angleSpeed);
    // 速度pid计算
    motor1_SpeedPWM = Incremental_PID(&pidMotor1Speed, Motor1Speed);
    motor2_SpeedPWM = Incremental_PID(&pidMotor2Speed, Motor2Speed);
    motor3_SpeedPWM = Incremental_PID(&pidMotor3Speed, Motor3Speed);
    // 电机控制
    motor_control(motor1_SpeedPWM,motor2_SpeedPWM,motor3_SpeedPWM);
}



