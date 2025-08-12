#include "zf_common_headfile.h"
#include "shanwai.h"
#include "encoder.h"
#include "pid.h"
#include "isr.h"

int warebuf[2];    // 山外串口助手
int Value;

int X=0,Di=0;//X=150,Di=33;

int wenti = 0;


char classification_results[15][50];  // 存储最多15个分类结果，每个最多50字符
uint8_t classification_count = 0;     // 实际分类结果数量
void vcan_sendware(uint8_t *wareaddr, uint32_t waresize)		// 传输协议
{ 
    uint8_t cmdf[2] = {0x03, 0xFC};
    uint8_t cmdr[2] = {0xFC, 0x03};
   
    wireless_uart_send_buffer(cmdf,sizeof(cmdf));
    wireless_uart_send_buffer(wareaddr,waresize);
    wireless_uart_send_buffer(cmdr,sizeof(cmdr));
}

// 调节PID函数
void SW_CJSON_AdjustPID(void)
{
		warebuf[0]= 200;
		warebuf[1] = Motor1Speed*100;
//		warebuf[2] = Motor2Speed*100;
//		warebuf[3] = Motor3Speed*100;
//		warebuf[4] = Motor4Speed*100;
//		warebuf[1] = encoder_data_1;
//		warebuf[2] = encoder_data_2;
//		warebuf[3] = encoder_data_3;
//		warebuf[4] = encoder_data_4;
//	warebuf[1] = encoder_data_3;
//	warebuf[1] = encoder_data_2;
//    
		vcan_sendware((uint8_t*)warebuf,sizeof(warebuf));
//  cjson 的PID上位机调节
		cjson();		// 收取上位机指令并执行的函数

		printf("P:%.3f I:%.3f D:%.3f A:%.3f\r\n",p,i,d,a);
		printf("p:%.3f i:%.3f d:%.3f a:%.3f\r\n",pidMotor1Speed.Kp,pidMotor1Speed.Ki,pidMotor1Speed.Kd,pidMotor1Speed.target_val);
		printf("Motor1Speed:%.3f\r\n",Motor1Speed*100);
	//printf("Motor1Speed:%.3f\r\n",Motor1Speed*100);
//		ANO_DT_Send_F2(motor1_SpeedPWM*100,10*100,motor3_SpeedPWM*100,motor4_SpeedPWM*100);   匿名上位机 函数发送

}

void getdata(void)
{
	if(Serial_RxFlag)
	{
		if(zhuangtai == 1 || zhuangtai == 2 || zhuangtai == 3 || zhuangtai == 4 || zhuangtai == 5 || zhuangtai == 6 )
		{
			if(sscanf((char *)Serial_RxPacket,"%d.%d",&X,&Di)==2)
			{
				//printf("%d,%d",&Value[0],&Value[1]);
				//X=Value;
				//D=Value[1];
				memset(Serial_RxPacket, 0, sizeof(Serial_RxPacket));
				Serial_RxFlag=0;
				//ips200_show_int(70,180,Value[0],5);
				//ips200_show_int(70,200,Value[1],5);
			}
		}
		if(strcmp(Serial_RxPacket, "STOP") == 0)
		{
			wenti++;
			uart_write_byte(UART_1,0x00);
			zhuangtai = 2;
			memset(Serial_RxPacket, 0, sizeof(Serial_RxPacket));
			Serial_RxFlag=0;
		}
	}

}

void getdata_A(void)
{
    if(Serial_RxFlag_1)
    {
        // 查找分割符"|"的位置
        char *delimiter_pos = strchr(Serial_RxPacket_1, '|');
        
        if(delimiter_pos != NULL)
        {
            // 分割符存在，说明有两个数据
            
            // 第一个数据：方向数据（r或l）
            *delimiter_pos = '\0';  // 在分割符位置放置字符串结束符
            char *direction_data = Serial_RxPacket_1;
            
            // 第二个数据：单个分类结果
            char *classification_data = delimiter_pos + 1;
            
            // 处理方向数据
            if(strcmp(direction_data, "r") == 0)
            {
                uart_write_byte(UART_4,0x01);
                zhuanxiang = 2;
            }
            else if(strcmp(direction_data, "l") == 0)
            {
                uart_write_byte(UART_4,0x01);
                zhuanxiang = 1;
            }
            
            // 处理单个分类结果
            // 去除可能的空格和换行符
            char *start = classification_data;
            while(*start == ' ' || *start == '\r' || *start == '\n') start++;
            
            // 找到字符串结束位置，去除尾部的空格和换行符
            char *end = start + strlen(start) - 1;
            while(end > start && (*end == ' ' || *end == '\r' || *end == '\n' || *end == '\0')) 
            {
                *end = '\0';
                end--;
            }
            
            // 如果分类结果不为空且数组未满，添加到历史记录
            if(strlen(start) > 0 && classification_count < 15)
            {
                // 检查是否已经存在相同的分类结果，避免重复
                uint8_t already_exists = 0;
                for(uint8_t i = 0; i < classification_count; i++)
                {
                    if(strcmp(classification_results[i], start) == 0)
                    {
                        already_exists = 1;
                        break;
                    }
                }
                
                // 如果不存在重复，则添加到数组
                if(!already_exists)
                {
                    strncpy(classification_results[classification_count], start, sizeof(classification_results[classification_count]) - 1);
                    classification_results[classification_count][sizeof(classification_results[classification_count]) - 1] = '\0';
                    classification_count++;
                }
            }
        }
        else
        {
            // 没有分割符，只有方向数据（保持兼容性）
            if(strcmp(Serial_RxPacket_1, "r") == 0)
            {
                uart_write_byte(UART_4,0x01);
                zhuanxiang = 2;
            }
            else if(strcmp(Serial_RxPacket_1, "l") == 0)
            {
                uart_write_byte(UART_4,0x01);
                zhuanxiang = 1;
            }
        }
        
        // 清空接收缓冲区
        memset(Serial_RxPacket_1, 0, sizeof(Serial_RxPacket_1));
        Serial_RxFlag_1 = 0;
    }
}

