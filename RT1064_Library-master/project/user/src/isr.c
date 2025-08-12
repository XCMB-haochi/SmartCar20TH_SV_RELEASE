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
* 文件名称          isr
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
#include "zf_common_debug.h"
#include "isr.h"
#include "encoder.h"
#include "pid.h"
#include "motor.h"
#include "key.h"
#include "imu660ra.h"
#include "shanwai.h"

//char uart1_Buffer[BUFFER_SIZE];
uint8_t around=0;
//先调左右再调前后
uint8_t left_tight=1;//左右
uint8_t front_back=0;//前后
//volatile uint16_t rx1Index = 0;
//volatile uint16_t tx1Index = 0;
//uint8_t uart1_flag = 0;
float x_difference=0;
float y_difference=0;
//static uint32_t debug_counter = 0;

int zhuangtai = 0;
int zhuanxiang = 0;

int shuju = 0;
int moxing = 1;

float Go_back_angle;

//色块识别摄像头串口数据接收数组
 char Serial_RxPacket[100];					//定义接收数据包数组，数据包格式"#MSG\r\n"
uint8_t Serial_RxFlag = 0;						//定义接收数据包标志位
//图像分类摄像头串口数据接收数组
char Serial_RxPacket_1[100];				//定义接收数据包数组，数据包格式"@MSG\r\n"
uint8_t Serial_RxFlag_1 = 0;					//定义接收数据包标志位

void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler();     // 调用SDK自带的中断函数 这个函数最后会调用我们设置的回调函数
    __DSB();                    // 数据同步隔离
}

//==============================================================================
// 函数: PIT_IRQHandler
// 描述: 周期中断处理函数 - 处理定时器中断
// 功能: 处理编码器数据获取、IMU姿态计算和状态机控制
//==============================================================================
void PIT_IRQHandler(void)
{
    if(pit_flag_get(PIT_CH0))
    {
        pit_handler();        // 获取编码器的计数值，更新当前电机速度
        pit_flag_clear(PIT_CH0);
    }
    
    if(pit_flag_get(PIT_CH1))
    {
		getdata();            // 获取IMU原始数据(陀螺仪和加速度)
		getdata_A();          // 处理IMU数据，计算角度变化
		//PidAngleSpeed.target_val=90;
		//Block_rotate(0);
        pit_flag_clear(PIT_CH1);
    }
    
    if(pit_flag_get(PIT_CH2))
    {
		Mahony_computeAngles();  // 使用Mahony算法融合IMU数据，计算姿态角
        pit_flag_clear(PIT_CH2);
    }
    
    if(pit_flag_get(PIT_CH3))
    {
		// 状态机控制，不同状态执行不同任务
		// 1: 寻迹行驶
		// 2: 停止等待数据(X,Di)
		// 3: 调整小车对齐方块
		// 4: 旋转角度(推方块准备)
		// 5-9: 方块处理阶段
		// 10: 过渡状态
		switch(zhuangtai)
		{
			case 1:
				move();             // 正常循迹行驶，沿赛道前进
				break;
				
			case 2:
				CarMovePid(0,0,0);  // 停止小车所有电机
				//停止(用于等待传数据X,Di)
				shuju++;            // 等待计数器自增
				if(shuju >= 100)    // 达到等待时间
				{
					key_4 = 0;      // 停止处理图像
					zhuangtai = 3;  // 进入对齐方块状态
					shuju = 0;      // 计数器清零
					PidAngleSpeed.target_val = angle;  // 记录当前角度作为目标角度
					//调整前的角度(用于转向回赛道)
					Go_back_angle = angle;  // 保存当前角度，用于任务完成后回到赛道
				}
				break;
				
			case 3:  // 调整小车对齐方块
           // 每隔一定次数才打印，避免输出过多
            //static uint32_t debug_counter = 0;定义在上面，函数外
//            debug_counter++;
//            
//            if(debug_counter % 50 == 0)  // 每50次打印一次
//            {
//                printf("State3: X=%d, abs(150-X)=%d, count=%d\n", 
//                       X, abs(150-X), debug_counter/50);
//            }				
						// 在isr.c中修改对准条件
						if(abs(160-X) <= 20 && abs(33-Di) <= 5)  // 从150改为160（320/2）
						{
								zhuangtai = 10;  // 进入过渡状态
						}
						else
						{
								// X方向调整（左右偏移控制）
								if(abs(160-X) <= 20)  // 从150改为160
								{
										x_difference = 0;  // 不需要调整X方向
								}
								else if(X > 180)      // 从170改为180
								{
										x_difference = 170-X;  // 目标值改为170
								}
								else if(X < 140)      // 从130改为140
								{
										x_difference = 150-X;  // 目标值改为150
								}
								
//								// 或者直接用160作为目标
//								x_difference = 160 - X;  // 直接对准图像中心
								
//								// 限制调整量
//								if(x_difference > 20) x_difference = 20;
//								if(x_difference < -20) x_difference = -20;
		
								// Y方向调整（前后偏移控制）
								if(abs(33-Di) <= 5)  // Di值在目标范围内
								{
									y_difference = 0;  // 不需要调整Y方向
								}
								else if(Di > 38)      // Di值过大，需要后退
								{
									y_difference = 30-Di;  // 计算后退的目标差值 38-8
									//y_difference = 33-Di;
								}
								else if(Di < 28)      // Di值过小，需要前进
								{
									y_difference = 36-Di;  // 计算前进的目标差值 28+8
								}
								
								// 使用全向移动控制小车，同时保持角度，对齐方块
								MotorControlPid_omni_Angle_A(x_difference,y_difference);
				}
				break;
				
			case 4:  // 对齐后转向准备推方块
				if(moxing)  // 发送模型识别指令
				{
					uart_write_byte(UART_4,0x02);  // 向图像分类摄像头发送0x02指令
					moxing--;  // 标志位减一，确保只发送一次
				}
				switch(zhuanxiang)  // 根据识别结果选择转向方向
				{
					case 1:  // 向左推方块
						PidAngleSpeed.target_val = PidAngleSpeed.target_val + 90;  // 目标角度增加90度(左转)
						// 角度规范化，确保在-180~180度范围内
						if(PidAngleSpeed.target_val > 180)
						{
							PidAngleSpeed.target_val = PidAngleSpeed.target_val - 360;
						}
						else if(PidAngleSpeed.target_val < -180)
						{
							PidAngleSpeed.target_val = PidAngleSpeed.target_val + 360;
						}
						zhuanxiang = 0;  // 清除转向标志
						zhuangtai = 5;   // 进入旋转执行状态
						moxing = 1;      // 重置模型识别标志
						break;
						
					case 2:  // 向右推方块
						PidAngleSpeed.target_val = PidAngleSpeed.target_val - 90;  // 目标角度减少90度(右转)
						// 角度规范化，确保在-180~180度范围内
						if(PidAngleSpeed.target_val > 180)
						{
							PidAngleSpeed.target_val = PidAngleSpeed.target_val - 360;
						}
						else if(PidAngleSpeed.target_val < -180)
						{
							PidAngleSpeed.target_val = PidAngleSpeed.target_val + 360;
						}
						zhuanxiang = 0;  // 清除转向标志
						zhuangtai = 5;   // 进入旋转执行状态
						moxing = 1;      // 重置模型识别标志
						break;
						
					default:
						break;
				}
				break;
				
			case 5:  // 执行旋转，等待角度达到目标值
				if(abs(PidAngleSpeed.target_val-angle) <= 2)  // 当前角度接近目标角度
				{
//					key_4 = 0;  // 停止处理图像（重要！）状态2好像已经写过了，置1是在状态9
//					uart_write_byte(UART_1,0x00);  // 向色块识别摄像头发送停止指令
//					// 清空串口接收缓冲区和标志位
//          memset(Serial_RxPacket, 0, sizeof(Serial_RxPacket));
//          Serial_RxFlag = 0;
					zhuangtai = 6;  //进入旋转后的X坐标矫正状态
				}
				Block_rotate(90);   // 调用旋转控制函数，以90度角速度旋转
				break;
				
			case 6:  // 推方块到赛道外
				// 当D1传感器检测到而D0未检测到时，说明方块已经被推到赛道外
				if( gpio_get_level(D0))  // D1为边缘传感器，D0为中心传感器
				{
					CarMovePid(0,0,0);  // 停止小车
					zhuangtai = 7;      // 进入后退状态
				}
				CarMovePid(0.3,0.3,0);  // 以较慢速度直线前进推方块
				break;
			case 7:  // 回退到赛道内
				// 当两个传感器都未检测到时，说明已经回到赛道内
				if( !gpio_get_level(D0))
				{
					zhuangtai = 8;  // 进入停车稳定状态
				}
				else if(gpio_get_level(D0))  // 仍在赛道外，需要继续后退
				{
					CarMovePid(-0.3,-0.3,0);  // 以较慢速度直线后退
				}
				break;
				
			case 8:  // 退到赛道停住，稳定一段时间
				CarMovePid(0,0,0);  // 停止小车
				shuju++;            // 计数器自增
				if(shuju >= 50)     // 等待一定时间确保稳定
				{
					zhuangtai = 9;  // 进入回转状态
					shuju = 0;      // 计数器清零
					PidAngleSpeed.target_val = Go_back_angle;  // 恢复到任务前的角度
				}
				break;
				
			case 9:  // 回转至原始角度，准备继续循迹
				Place_rotate();     // 调用原地旋转函数
				// 当前角度接近目标角度时，任务完成
				if(abs(PidAngleSpeed.target_val-angle) <= 2)
				{
					key_4 = 1;      // 重新开始处理图像
					
					uart_write_byte(UART_1,0x01);  // 向色块识别摄像头发送0x01指令
					
					zhuangtai = 1;  // 回到循迹状态
				}
				break;
				
			case 10:  // 过渡状态，短暂停车稳定
				CarMovePid(0,0,0);  // 停止小车
				shuju++;            // 计数器自增
				if(shuju >= 50)     // 等待一定时间
				{
					zhuangtai = 4;  // 进入转向准备状态
					shuju = 0;      // 计数器清零
				}
				break;
//			case 11:// 旋转后的X坐标矫正
//				// 如果X坐标在目标范围内，进入推方块状态
//        if(abs(160-X) <= 20 && abs(33-Di) <= 5)  // 从150改为160（320/2）
//        {
//           zhuangtai = 6;  // 矫正完成，进入推方块状态
//        }
//        else  // 未对齐，需要调整位置
//        {
//								// X方向调整（左右偏移控制）
//								if(abs(160-X) <= 20)  // 从150改为160
//								{
//									x_difference = 0;  // 不需要调整X方向
//								}
//								else if(X > 180)      // 从170改为180
//								{
//									x_difference = 170-X;  // 目标值改为170
//								}
//								else if(X < 140)      // 从130改为140
//								{
//										x_difference = 150-X;  // 目标值改为150
//								}
//								// Y方向调整（前后偏移控制）
//								if(abs(33-Di) <= 5)  // Di值在目标范围内
//								{
//									y_difference = 0;  // 不需要调整Y方向
//								}
//								else if(Di > 38)      // Di值过大，需要后退
//								{
//									y_difference = 30-Di;  // 计算后退的目标差值 38-8
//									//y_difference = 33-Di;
//								}
//								else if(Di < 28)      // Di值过小，需要前进
//								{
//									y_difference = 36-Di;  // 计算前进的目标差值 28+8
//								}
//								
//								// 使用全向移动控制小车，同时保持角度，对齐方块
//								MotorControlPid_omni_Angle_A(x_difference,y_difference);
//                    
//        }
//        break;
 		
				
			default:
				break;
		}
		

		pit_flag_clear(PIT_CH3);
    }

    __DSB();
}

//==============================================================================
// 函数: LPUART1_IRQHandler
// 描述: UART1中断处理函数 - 处理色块识别摄像头数据
// 功能: 接收以#开头的数据包，用于识别红色色块位置
//==============================================================================
void LPUART1_IRQHandler(void)
{
	//串口接收缓冲变量
	//uint8_t data;
	//uint16_t tmprxIndex = rx1Index;
	//uint16_t tmptxIndex = tx1Index;
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
        // 接收中断
    //#if DEBUG_UART_USE_INTERRUPT                        // 如果开启 debug 串口中断
    //    debug_interrupr_handler();                      // 调用 debug 串口接收处理函数 数据会被 debug 环形缓冲区读取
    //#endif                                              // 如果修改了 DEBUG_UART_INDEX 那这段代码需要放到对应的串口中断去
        // pid调试代码（PID调参接收BUFF区）
//    if(Usart1_ReadCount >= 255) Usart1_ReadCount = 0;
//   Usart1_ReadBuf[Usart1_ReadCount++] = LPUART_ReadByte(LPUART1);
		
		//data = LPUART_ReadByte(LPUART1);
		//if(data == '\n' || data == '\r') 
		//{
			//uart1_flag = 1;
			//rx1Index = 0;
		//	tx1Index = 0;
//		}
//		else if(((rx1Index + 1) % BUFFER_SIZE) != tx1Index)
//			{
//				uart1_Buffer[rx1Index] = data;
//				rx1Index++;
//				rx1Index %= BUFFER_SIZE;
//			}
        // 接收中断1		色块识别摄像头串口
		static uint8_t RxState = 0;													//定义表示当前状态机状态的静态变量
		static uint8_t pRxPacket = 0;												//定义表示当前接收数据位置的静态变量
		
		uint8_t RxData = uart_read_byte(UART_1);								//读取数据寄存器，存放在接收的数据变量
		
//		/*使用状态机的思路，依次处理数据包的不同部分*/
		
//		/*当前状态为0，接收数据包包头*/
		if (RxState == 0)
		{
			if (RxData == '#' && Serial_RxFlag == 0)				//如果数据确实是包头，并且上一个数据包已处理完毕
			{
				RxState = 1;			//置下一个状态
				pRxPacket = 0;			//数据包的位置归零
			}
		}
//		/*当前状态为1，接收数据包数据，同时判断是否接收到了第一个包尾*/
		else if (RxState == 1)
		{
			if (RxData == '\r')			//如果收到第一个包尾
			{
				RxState = 2;			//置下一个状态
			}
			else						//接收到了正常的数据
			{
				Serial_RxPacket[pRxPacket] = RxData;								//将数据存入数据包数组的指定位置
				pRxPacket ++;			//数据包的位置自增
			}
		}
//		/*当前状态为2，接收数据包第二个包尾*/
		else if (RxState == 2)
		{
			if (RxData == '\n')			//如果收到第二个包尾
			{
				RxState = 0;			//状态归0
				Serial_RxPacket[pRxPacket] = '\0';			//将收到的字符数据包添加一个字符串结束标志
				Serial_RxFlag = 1;		//接收数据包标志位置1，成功接收一个数据包
			}
		}	
	}
        
    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART2_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART2))
    {
        // 接收中断
        
    }
        
    LPUART_ClearStatusFlags(LPUART2, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART3_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART3))
    {
        // 接收中断
        
    }
        
    LPUART_ClearStatusFlags(LPUART3, kLPUART_RxOverrunFlag);    // 不允许删除
}

//==============================================================================
// 函数: LPUART4_IRQHandler
// 描述: UART4中断处理函数 - 处理图像分类摄像头数据
// 功能: 接收以@开头的数据包，用于识别环境特征进行图像分类
//==============================================================================
void LPUART4_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
        // 接收中断 
        //flexio_camera_uart_handler();
        //gnss_uart_callback();
		
        // 接收中断2			图像分类摄像头串口
		static uint8_t RxState_1 = 0;													//定义表示当前状态机状态的静态变量
		static uint8_t pRxPacket_1 = 0;												//定义表示当前接收数据位置的静态变量
		
		uint8_t RxData_1 = uart_read_byte(UART_4);								//读取数据寄存器，存放在接收的数据变量
//		
//		/*使用状态机的思路，依次处理数据包的不同部分*/
//		
//		/*当前状态为0，接收数据包包头*/
		if (RxState_1 == 0)
		{
			if (RxData_1 == '@' && Serial_RxFlag_1 == 0)							//如果数据确实是包头，并且上一个数据包已处理完毕
			{
				RxState_1 = 1;			//置下一个状态
				pRxPacket_1 = 0;			//数据包的位置归零
			}
		}
//		/*当前状态为1，接收数据包数据，同时判断是否接收到了第一个包尾*/
		else if (RxState_1 == 1)
		{
			if (RxData_1 == '\r')			//如果收到第一个包尾
			{
				RxState_1 = 2;			//置下一个状态
			}
			else						//接收到了正常的数据
			{
				Serial_RxPacket_1[pRxPacket_1] = RxData_1;								//将数据存入数据包数组的指定位置
				pRxPacket_1 ++;			//数据包的位置自增
			}
		}
		/*当前状态为2，接收数据包第二个包尾*/
		else if (RxState_1 == 2)
		{
			if (RxData_1 == '\n')			//如果收到第二个包尾
			{
				RxState_1 = 0;			//状态归0
				Serial_RxPacket_1[pRxPacket_1] = '\0';			//将收到的字符数据包添加一个字符串结束标志
				Serial_RxFlag_1 = 1;		//接收数据包标志位置1，成功接收一个数据包
			}
		}
    }
        
    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART5_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART5))
    {
        // 接收中断
        camera_uart_handler();
    }
        
    LPUART_ClearStatusFlags(LPUART5, kLPUART_RxOverrunFlag);    // 不允许删除
}

void LPUART6_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART6))
    {
        // 接收中断
        
    }
        
    LPUART_ClearStatusFlags(LPUART6, kLPUART_RxOverrunFlag);    // 不允许删除
}


void LPUART8_IRQHandler(void)
{
    if(kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
    {
        // 接收中断
        wireless_module_uart_handler();
        
    }
        
    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);    // 不允许删除
}


void GPIO1_Combined_0_15_IRQHandler(void)
{
    if(exti_flag_get(B0))
    {
        exti_flag_clear(B0);// 清除中断标志位
    }
    
}


void GPIO1_Combined_16_31_IRQHandler(void)
{
    wireless_module_spi_handler();
    if(exti_flag_get(B16))
    {
        exti_flag_clear(B16); // 清除中断标志位
    }

    
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    flexio_camera_vsync_handler();
    
    if(exti_flag_get(C0))
    {
        exti_flag_clear(C0);// 清除中断标志位
    }

}

void GPIO2_Combined_16_31_IRQHandler(void)
{
    // -----------------* ToF INT 更新中断 预置中断处理函数 *-----------------
    tof_module_exti_handler();
    // -----------------* ToF INT 更新中断 预置中断处理函数 *-----------------
    
    if(exti_flag_get(C16))
    {
        exti_flag_clear(C16); // 清除中断标志位
    }
    
}




void GPIO3_Combined_0_15_IRQHandler(void)
{

    if(exti_flag_get(D4))
    {
        exti_flag_clear(D4);// 清除中断标志位
    }
}









/*
中断函数名称，用于设置对应功能的中断函数
Sample usage:当前启用了周期定时器中断
void PIT_IRQHandler(void)
{
    //务必清除标志位
    __DSB();
}
记得进入中断后清除标志位
CTI0_ERROR_IRQHandler
CTI1_ERROR_IRQHandler
CORE_IRQHandler
FLEXRAM_IRQHandler
KPP_IRQHandler
TSC_DIG_IRQHandler
GPR_IRQ_IRQHandler
LCDIF_IRQHandler
CSI_IRQHandler
PXP_IRQHandler
WDOG2_IRQHandler
SNVS_HP_WRAPPER_IRQHandler
SNVS_HP_WRAPPER_TZ_IRQHandler
SNVS_LP_WRAPPER_IRQHandler
CSU_IRQHandler
DCP_IRQHandler
DCP_VMI_IRQHandler
Reserved68_IRQHandler
TRNG_IRQHandler
SJC_IRQHandler
BEE_IRQHandler
PMU_EVENT_IRQHandler
Reserved78_IRQHandler
TEMP_LOW_HIGH_IRQHandler
TEMP_PANIC_IRQHandler
USB_PHY1_IRQHandler
USB_PHY2_IRQHandler
ADC1_IRQHandler
ADC2_IRQHandler
DCDC_IRQHandler
Reserved86_IRQHandler
Reserved87_IRQHandler
GPIO1_INT0_IRQHandler
GPIO1_INT1_IRQHandler
GPIO1_INT2_IRQHandler
GPIO1_INT3_IRQHandler
GPIO1_INT4_IRQHandler
GPIO1_INT5_IRQHandler
GPIO1_INT6_IRQHandler
GPIO1_INT7_IRQHandler
GPIO1_Combined_0_15_IRQHandler
GPIO1_Combined_16_31_IRQHandler
GPIO2_Combined_0_15_IRQHandler
GPIO2_Combined_16_31_IRQHandler
GPIO3_Combined_0_15_IRQHandler
GPIO3_Combined_16_31_IRQHandler
GPIO4_Combined_0_15_IRQHandler
GPIO4_Combined_16_31_IRQHandler
GPIO5_Combined_0_15_IRQHandler
GPIO5_Combined_16_31_IRQHandler
WDOG1_IRQHandler
RTWDOG_IRQHandler
EWM_IRQHandler
CCM_1_IRQHandler
CCM_2_IRQHandler
GPC_IRQHandler
SRC_IRQHandler
Reserved115_IRQHandler
GPT1_IRQHandler
GPT2_IRQHandler
PWM1_0_IRQHandler
PWM1_1_IRQHandler
PWM1_2_IRQHandler
PWM1_3_IRQHandler
PWM1_FAULT_IRQHandler
SEMC_IRQHandler
USB_OTG2_IRQHandler
USB_OTG1_IRQHandler
XBAR1_IRQ_0_1_IRQHandler
XBAR1_IRQ_2_3_IRQHandler
ADC_ETC_IRQ0_IRQHandler
ADC_ETC_IRQ1_IRQHandler
ADC_ETC_IRQ2_IRQHandler
ADC_ETC_ERROR_IRQ_IRQHandler
PIT_IRQHandler
ACMP1_IRQHandler
ACMP2_IRQHandler
ACMP3_IRQHandler
ACMP4_IRQHandler
Reserved143_IRQHandler
Reserved144_IRQHandler
ENC1_IRQHandler
ENC2_IRQHandler
ENC3_IRQHandler
ENC4_IRQHandler
TMR1_IRQHandler
TMR2_IRQHandler
TMR3_IRQHandler
TMR4_IRQHandler
PWM2_0_IRQHandler
PWM2_1_IRQHandler
PWM2_2_IRQHandler
PWM2_3_IRQHandler
PWM2_FAULT_IRQHandler
PWM3_0_IRQHandler
PWM3_1_IRQHandler
PWM3_2_IRQHandler
PWM3_3_IRQHandler
PWM3_FAULT_IRQHandler
PWM4_0_IRQHandler
PWM4_1_IRQHandler
PWM4_2_IRQHandler
PWM4_3_IRQHandler
PWM4_FAULT_IRQHandler
Reserved171_IRQHandler
GPIO6_7_8_9_IRQHandler*/



