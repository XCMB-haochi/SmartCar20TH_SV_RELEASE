#ifndef __MOTOR_H_
#define __MOTOR_H_

// 移动接口（所有直接给定的角度都是弧度制）
#define vy  (pidMotorspeed_tag * cos(angle_tag*3.1415926/180))
#define vx  (pidMotorspeed_tag * sin(angle_tag*3.1415926/180))

extern float pidMotorspeed_tag;
extern int angle_tag;
extern int motor1, motor2, motor3;
extern float all_correctionFactor;
void BackAnglePID(void);
void motor_init(void);             //电机初始化
void motor_ctr(void);              //开环占空比直接控制电机转速
void motor_control(int MotorPWM1,int MotorPWM2,int MotorPWM3);  //改变电机占空比
void CarMovePid(float m1, float m2, float m3);     // 直接控制电机
void CarMovePid1(float m1, float m2, float m3, int offset);  // 偏移量加速度环
void move_zhufei(float move_speed, int move_angle, int turn_angle);
void MotorControlPid_omni_Angle(float speed, float ag);
void MotorAnglePID(void);
void car_omni(float x, float y, float z);			// 全向移动
void MotorControlPid_omni_Speed(float sp_x, float sp_y);
void MotorControlPid_omni_Angle_A(float x_difference, float y_difference);
void car_omni_A(float z);
void Block_rotate(float Block_rotate_angle);//小车方块转向(用于对准后转向推方块)
void Place_rotate(void);


#endif

