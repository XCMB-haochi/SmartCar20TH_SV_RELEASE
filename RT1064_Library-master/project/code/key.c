#include "zf_common_headfile.h"
#include "key.h"
#include "motor.h"
#include "camera.h"
#include "isr.h"

int key_4 = 0;


void keysanf(void)
{
    gpio_init(B11, GPO, GPIO_LOW, GPO_PUSH_PULL);
    key_scanner();  // 按键状态扫描
    if(key_get_state(KEY_4)==1)
    {
        key_4 = 1;
		zhuangtai = 1;
    }
    key_clear_all_state();
}


void move(void)   //车辆寻迹
{
	if(key_4)
	{
		CarMovePid1(0.5, 0.5, 0, offset);  // 偏移量加速度环
		//MotorControlPid_omni_Angle(0.5,-45);
		//MotorControlPid_omni_Speed(0,0);
	}
}





