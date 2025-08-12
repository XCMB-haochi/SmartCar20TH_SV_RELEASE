#ifndef __SHANWAI_H_
#define __SHANWAI_H_
#include "zf_common_headfile.h"

void vcan_sendware(uint8_t *wareaddr, uint32_t waresize);		// 传输协议
void SW_CJSON_AdjustPID(void);// 调节PID函数
void getdata(void);
void getdata_A(void);
extern int X,Di;
extern int wenti;

// 添加分类结果相关的外部变量声明
extern char classification_results[15][50];
extern uint8_t classification_count;
#endif
