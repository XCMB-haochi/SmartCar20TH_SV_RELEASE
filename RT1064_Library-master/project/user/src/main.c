/*********************************************************************************************************************
* RT1064DVL6A Opensourec Library 即（RT1064DVL6A 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
* 
* 本文件是 RT1064DVL6A 开源库的一部分
* 
* RT1064DVL6A 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
* 
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
* 
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
* 
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
* 
* 文件名称          main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 8.32.4 or MDK 5.33
* 适用平台          RT1064DVL6A
* 店铺链接          https://seekfree.taobao.com/
* 
* 修改记录
* 日期              作者                备注
* 2022-09-21        SeekFree            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "init.h"
#include "motor.h"
#include "camera.h"
#include "shanwai.h"
#include "pid.h"
#include "key.h"
#include "imu660ra.h"
#include "isr.h"
// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完
uint8_t open[3]={0,1,2};
// 本例程是开源库移植用空工程
int shu = 1;
float speed1, speed2, speed3;
//int16 speed1, speed2, speed3;
int main(void)
{
    clock_init(SYSTEM_CLOCK_600M);  // 不可删除
    debug_init();                   // 调试端口初始化
    system_delay_ms(300);           //等待外设上电
	
    // 此处编写用户代码 例如外设初始化代码等
	various_init();                 //各种初始化
	imu_offset_init();              // IMU零飘初始化
    pit_ms_init(PIT_CH0,5);          // 开启周期中断（编码器）

	pit_ms_init(PIT_CH2,20);

	PID_init();
    key_init(5);			        // 按键初始化
	uart_init(UART_1,9600, UART1_TX_B12,UART1_RX_B13);
	uart_init(UART_4,9600, UART4_TX_C16,UART4_RX_C17);
    uart_rx_interrupt(UART_1,1);    // 串口中断
    uart_rx_interrupt(UART_4,1);
    interrupt_global_enable(0);     // 全局中断
	//编码器初始化
	
	//ips200_init(IPS200_TYPE_SPI);
	//ips200_show_string(0, 0, "this is test");
	system_delay_ms(1000);
	pit_ms_init(PIT_CH3,20);
	gpio_init(D1, GPI, 1, GPI_PULL_UP);
	gpio_init(D0, GPI, 1, GPI_PULL_UP);
	
    pit_ms_init(PIT_CH1,20);        // 周期中断（角度）
	//CarMovePid(5,0,0);
    // 此处编写用户代码 例如外设初始化代码等
    while(1)
    {		
		keysanf();
        
        // 显示分类结果（从上到下，如果一列显示不下就分两列）
        if(classification_count > 0)
        {
            // 根据IPS200的屏幕分辨率和字体大小计算显示参数
            uint8_t line_height = 16;  // 8x16字体的行高
            uint8_t max_lines_per_column = 18;  // 每列最多显示行数（320/16约等于20，留2行边距）
            uint8_t column1_x = 5;     // 第一列x坐标
            uint8_t column2_x = 125;   // 第二列x坐标（240/2约等于120，留点间距）
            uint8_t start_y = 5;       // 起始y坐标
            char display_buffer[60];   // 用于存储带序号的显示字符串
            
            for(uint8_t i = 0; i < classification_count; i++)
            {
                uint8_t display_x, display_y;
                
                if(i < max_lines_per_column)
                {
                    // 第一列
                    display_x = column1_x;
                    display_y = start_y + i * line_height;
                }
                else if(i < max_lines_per_column * 2)
                {
                    // 第二列
                    display_x = column2_x;
                    display_y = start_y + (i - max_lines_per_column) * line_height;
                }
                else
                {
                    // 超过两列的显示范围，跳出循环
                    break;
                }
                
                // 确保不越界
                if(display_y + line_height <= 320)  // ips200_y_max应该是320或240
                {
                    // 格式化字符串，添加序号和冒号
                    sprintf(display_buffer, "%d:%s", i + 1, classification_results[i]);
                    ips200_show_string(display_x, display_y, display_buffer);
                }
            }
        }
		//getdata();
		//uint8 status = gpio_get_level(D1);
//		ips200_show_int(50,140,X,10);
//		ips200_show_int(50,170,Di,10);
//		ips200_show_int(70,220,zhuangtai,5);
//		ips200_show_int(70,250,wenti,5);
		//ips200_show_int(70,280,PidAngleSpeed.target_val,5);
		//ips200_show_int(70,250,status,5);
		while(key_4)
		{
			//getdata();
//			ips200_show_int(50,140,X,10);
//			ips200_show_int(50,170,Di,10);
//			ips200_show_int(70,220,zhuangtai,5);
//			ips200_show_int(70,250,wenti,5);
			//ips200_show_int(70,280,PidAngleSpeed.target_val,5);
			// 摄像头
			if(mt9v03x_finish_flag)
			{
				mt9v03x_finish_flag = 0;
//				ips200_displayimage03x(mt9v03x_image[0],MT9V03X_W,MT9V03X_H);
				Camera_Display();      // 图像处理函数
                
                // ========================= 变量监控面板 开始 =========================
                // 在摄像头图像下方显示变量值
//                ips200_show_string(10, MT9V03X_H + 30, "budiuxian_hang:");
//                ips200_show_uint(120, MT9V03X_H + 30, budiuxian_hang, 3);
//                
//                // 显示diuxian_hang变量值
//                ips200_show_string(10, MT9V03X_H + 50, "diuxian_hang:");
//                ips200_show_uint(120, MT9V03X_H + 50, diuxian_hang, 3);
//                
//                // 显示当前圆环阶段
//                ips200_show_string(10, MT9V03X_H + 70, "huandao_stage:");
//                ips200_show_uint(120, MT9V03X_H + 70, huandao_stage, 1);
//                
//                // offset变量已在camera.c中显示
//                
//                // 显示原本的zhuangtai变量
//                ips200_show_string(10, MT9V03X_H + 90, "zhuangtai:");
//                ips200_show_int(120, MT9V03X_H + 90, zhuangtai, 5);
//								// 显示原本的r_guaidain_x变量
//                ips200_show_string(10, MT9V03X_H + 130, "r_guaidain_x:");
//                ips200_show_int(120, MT9V03X_H + 130, r_guaidain_x, 3);
//								// 显示原本的r_guaidain_y变量
//                ips200_show_string(10, MT9V03X_H +150, "r_guaidain_y:");
//                ips200_show_int(120, MT9V03X_H + 150, r_guaidain_y, 3);
                // ========================= 变量监控面板 结束 =========================
			}
			if(stop_1 >= 2)
			{
				//zhuangtai = 0;
				CarMovePid(0,0,0);
				while(1)
				{
					// 移除这里的显示，因为已经在上面的面板中显示了
					key_4 = 0;
					
				}
			}
			//ips200_show_string(0,180,"acc=xyz");
			//ips200_show_int(70,180,imu660ra_gyro_z,5);
			//ips200_show_int(70,200,imu660ra_gyro_z,5);
			//ips200_show_int(70,220,angle,5);
			//编码器计数
			
//			speed1 = encoder_get_count(QTIMER1_ENCODER1);
//			encoder_clear_count(QTIMER1_ENCODER1);
//			speed2 = -encoder_get_count(QTIMER2_ENCODER2);
//			encoder_clear_count(QTIMER2_ENCODER2);
//			speed3 = -encoder_get_count(QTIMER2_ENCODER1);
//			encoder_clear_count(QTIMER2_ENCODER1);
//		
//			ips200_show_int(0, 1, speed1, sizeof(speed1));
//			ips200_show_int(0, 20, speed2, sizeof(speed2));
//			ips200_show_int(0, 40, speed3, sizeof(speed3));
//			system_delay_ms(100);
			
			
			//imu660ra_get_acc();
			//imu660ra_get_gyro();
		
			//ips200_show_int(0, 0, imu660ra_gyro_x, sizeof(imu660ra_gyro_x));
			//ips200_show_int(0, 20, imu660ra_gyro_y, sizeof(imu660ra_gyro_y));
			//ips200_show_int(0, 40, imu660ra_gyro_z, sizeof(imu660ra_gyro_z));
		
			//ips200_show_int(0, 60, imu660ra_acc_x, sizeof(imu660ra_acc_x));
			//ips200_show_int(0, 80, imu660ra_acc_y, sizeof(imu660ra_acc_y));
			//ips200_show_int(0, 100, imu660ra_acc_z, sizeof(imu660ra_acc_z));
			
			//CarMovePid(0,0,2);
			//SW_CJSON_AdjustPID();
			// 此处编写需要循环执行的代码
			//}
		}
		//ips200_show_int(50,140,X,10);
		//ips200_show_int(50,170,Di,10);
		//ips200_show_uint(50,200,Serial_RxFlag,10);
		//ips200_show_string(50,230,Serial_RxPacket);
		//ips200_show_string(50,260,&Serial_RxPacket[1]);
		//ips200_show_string(50,290,&Serial_RxPacket[2]);
		//ips200_show_string(0, 0, (char *)Serial_RxPacket[2]);



	}		
}



