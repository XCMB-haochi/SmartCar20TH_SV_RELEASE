#include "zf_common_headfile.h"
#include "motor.h"
#include "encoder.h"

void various_init(void)//各种初始化
{
	motor_init();                              //电机初始化
	encoder_init();                            //编码器初始化
	imu660ra_init();                           //陀螺仪初始化
	
	
	
	ips200_init(IPS200_TYPE_SPI);        		//2寸并口屏初始化
	mt9v03x_init();                           	//总转风摄像头初始化
	
}
