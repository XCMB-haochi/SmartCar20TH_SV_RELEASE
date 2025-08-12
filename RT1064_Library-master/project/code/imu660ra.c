#include "zf_common_headfile.h"
#include "imu660ra.h"
#include "math.h"



arhs_source_param_t source_data;//原始数据
gyro_zero_param_t Gyro_Offset;//陀螺仪数据(校准使用)
arhs_euler_param_t arhs_data;//解算结果

volatile float twoKp = twoKpDef;											// 2 *比例增益(Kp)2 * proportional gain (Kp)
volatile float twoKi = twoKiDef;											// 2 *积分增益(Ki)2 * integral gain (Ki)
volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;					// 传感器帧相对于辅助帧的四元数quaternion of sensor frame relative to auxiliary frame
volatile float integralFBx = 0.0f,  integralFBy = 0.0f, integralFBz = 0.0f;	// 用Ki缩放的积分误差项integral error terms scaled by Ki

float angle;								// 角度PID计算出来的pwm值



	KFP groz_kfp = {1,             //lastp协方差
                                0,              //nowp协方差
                                0,              //out
                                1,              //增益
                                100,            //Q过程噪声
                                500            //观测噪声,测量精确的话，就会小，所以它的值大的话，输出更依靠推测};
};


float invSqrt(float x) 
	{
	float halfx = 0.5f * x;
	float y = x;
	long i = *(long*)&y;
	i = 0x5f3759df - (i>>1);
	y = *(float*)&i;
	y = y * (1.5f - (halfx * y * y));
	return y;
}

void imu_offset_init(void) /////////IMU零飘初始化
{
    Gyro_Offset.Xdata = 0;
    Gyro_Offset.Ydata = 0;
    Gyro_Offset.Zdata = 0;
    
    for (uint16_t i = 0; i < 200; ++i)
    {
        imu660ra_get_gyro();
        
        Gyro_Offset.Xdata += imu660ra_gyro_x;
        Gyro_Offset.Ydata += imu660ra_gyro_y;
        Gyro_Offset.Zdata += imu660ra_gyro_z;
      
        system_delay_ms(10);
    }

    Gyro_Offset.Xdata /= 200;
    Gyro_Offset.Ydata /= 200;
    Gyro_Offset.Zdata /= 200;
}



void Mahony_computeAngles(void) // 最终的角度解算结果
{
    //采集陀螺仪数据
    imu660ra_get_acc();
    imu660ra_get_gyro();

    ARHS_getValues();

    //六轴解算
    MahonyAHRSupdateIMU(source_data.gyro_x, source_data.gyro_y, source_data.gyro_z, source_data.acc_x, source_data.acc_y, source_data.acc_z);

    //四元数计算欧拉角
    arhs_data.pitch = asinf(-2 * q1 * q3 + 2 * q0 * q2) * 180 / M_PI;                                // 	俯仰角
    arhs_data.roll = atan2f(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2 * q2 + 1) * 180 / M_PI; //		翻滚角
    arhs_data.yaw = atan2f(2 * q1 * q2 + 2 * q0 * q3, -2 * q2 * q2 - 2 * q3 * q3 + 1) * 180 / M_PI;  //		偏航角
	

    /*   姿态限制*/
    if((arhs_data.yaw>=179)&&(arhs_data.yaw<=181))
    {
    arhs_data.yaw=180;	
    }

    if((arhs_data.yaw<=-179)&&(arhs_data.yaw>=-181))
    {
    arhs_data.yaw=-180;	
    }

    // 角度赋值
    angle = arhs_data.yaw;

}

void ARHS_getValues(void)
{  
    //一阶低通滤波，单位g/s
	source_data.acc_z = (float)kalmanFilter(&groz_kfp,imu660ra_acc_z);//卡尔曼滤波处理
    source_data.acc_x = (((float)imu660ra_acc_x) * alpha) * 8 / 4096 + source_data.acc_x * (1 - alpha);
    source_data.acc_y = (((float)imu660ra_acc_y) * alpha) * 8 / 4096 + source_data.acc_y * (1 - alpha);
    source_data.acc_z = (((float)imu660ra_acc_z) * alpha) * 8 / 4096 + source_data.acc_z * (1 - alpha);
	
    //陀螺仪角度转弧度
    source_data.gyro_x = ((float)imu660ra_gyro_x - Gyro_Offset.Xdata) * M_PI / 180 / 16.4f;
    source_data.gyro_y = ((float)imu660ra_gyro_y - Gyro_Offset.Ydata) * M_PI / 180 / 16.4f;
    source_data.gyro_z = ((float)imu660ra_gyro_z - Gyro_Offset.Zdata) * M_PI / 180 / 16.4f;
}


float kalmanFilter(KFP *kfp,float input)
 {
     //预测协方差方程：k时刻系统估算协方差 = k-1时刻的系统协方差 + 过程噪声协方差
     kfp->Now_P = kfp->LastP + kfp->Q;
     //卡尔曼增益方程：卡尔曼增益 = k时刻系统估算协方差 / （k时刻系统估算协方差 + 观测噪声协方差）
     kfp->Kg = kfp->Now_P / (kfp->Now_P + kfp->R);
     //更新最优值方程：k时刻状态变量的最优值 = 状态变量的预测值 + 卡尔曼增益 * （测量值 - 状态变量的预测值）
     kfp->out = kfp->out + kfp->Kg * (input -kfp->out);//因为这一次的预测值就是上一次的输出值
     //更新协方差方程: 本次的系统协方差付给 kfp->LastP 威下一次运算准备。
     kfp->LastP = (1-kfp->Kg) * kfp->Now_P;
     return kfp->out;
 }



void MahonyAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az) 
{
	float recipNorm;
	float halfvx, halfvy, halfvz;
	float halfex, halfey, halfez;
	float qa, qb, qc;

	// Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
	if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

		// Normalise accelerometer measurement
		recipNorm = invSqrt(ax * ax + ay * ay + az * az);
		ax *= recipNorm;
		ay *= recipNorm;
		az *= recipNorm;

		// Estimated direction of gravity and vector perpendicular to magnetic flux
		halfvx = q1 * q3 - q0 * q2;
		halfvy = q0 * q1 + q2 * q3;
		halfvz = q0 * q0 - 0.5f + q3 * q3;
	
		// Error is sum of cross product between estimated and measured direction of gravity
		halfex = (ay * halfvz - az * halfvy);
		halfey = (az * halfvx - ax * halfvz);
		halfez = (ax * halfvy - ay * halfvx);

		// Compute and apply integral feedback if enabled
		if(twoKi > 0.0f) {
			integralFBx += twoKi * halfex * (1.0f / sampleFreq);	// integral error scaled by Ki
			integralFBy += twoKi * halfey * (1.0f / sampleFreq);
			integralFBz += twoKi * halfez * (1.0f / sampleFreq);
			gx += integralFBx;	// apply integral feedback
			gy += integralFBy;
			gz += integralFBz;
		}
		else {
			integralFBx = 0.0f;	// prevent integral windup
			integralFBy = 0.0f;
			integralFBz = 0.0f;
		}

		// Apply proportional feedback
		gx += twoKp * halfex;
		gy += twoKp * halfey;
		gz += twoKp * halfez;
	}
	
	// Integrate rate of change of quaternion
	gx *= (0.5f * (1.0f / sampleFreq));		// pre-multiply common factors
	gy *= (0.5f * (1.0f / sampleFreq));
	gz *= (0.5f * (1.0f / sampleFreq));
	qa = q0;
	qb = q1;
	qc = q2;
	q0 += (-qb * gx - qc * gy - q3 * gz);
	q1 += (qa * gx + qc * gz - q3 * gy);
	q2 += (qa * gy - qb * gz + q3 * gx);
	q3 += (qa * gz + qb * gy - qc * gx); 
	
	// Normalise quaternion
	recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
	q0 *= recipNorm;
	q1 *= recipNorm;
	q2 *= recipNorm;
	q3 *= recipNorm;
}

 
 
 
 
 

