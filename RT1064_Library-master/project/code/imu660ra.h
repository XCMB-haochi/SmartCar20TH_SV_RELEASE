#ifndef __IPU660RA_H_
#define __IPU660RA_H_


#define M_PI 3.1415926f
#define alpha 0.3f
#define sampleFreq	50.0f			// 采样频率(Hz)sample frequency in Hz
#define twoKpDef	(2.0f * 6.5f)	// 2 *比例增益2 * proportional gain
#define twoKiDef	(2.0f * 0.3f)	// 2 *积分增益2 * integral gain



typedef struct 
{
    float pitch;     //俯仰角
    float roll;      //偏航角
    float yaw;       //翻滚角
} arhs_euler_param_t;



typedef struct
{
    float Xdata;
    float Ydata;
    float Zdata;
} gyro_zero_param_t;


typedef struct 
{
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float acc_x;
    float acc_y;
    float acc_z;
} arhs_source_param_t;

typedef struct
{
    float LastP;    //上次估算协方差 初始化值为0.02
    float Now_P;    //当前估算协方差 初始化值为0
    float out;      //卡尔曼滤波器输出 初始化值为0
    float Kg;       //卡尔曼增益 初始化值为0
    float Q;        //过程噪声协方差 初始化值为0.001
    float R;        //观测噪声协方差 初始化值为0.543
}KFP;



void Mahony_computeAngles(void); // 最终的角度解算结果
void ARHS_getValues(void);
float kalmanFilter(KFP *kfp,float input);//卡尔曼滤波处理
void MahonyAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az);
void imu_offset_init(void); //IMU零飘初始化


extern arhs_euler_param_t arhs_data;
extern float angle;             // 解算出来的角度
#endif
