#ifndef __CAMERA_H
#define __CAMERA_H
#include "zf_common_headfile.h"

//赛道类型结构体
struct ROAD_TYPE
{
     int8 straight;         //直道
     int8 bend;             //弯道
     int8 Ramp;             //坡道
     int8 Cross;            //十字
     int8 L_Cross;          //入左十字
     int8 R_Cross;          //入右十字
     int8 LeftCirque;       //左环岛
     int8 RightCirque;      //右环岛
     int8 Fork;             //三岔口
     int8 Barn_l_out;       //出左库
     int8 Barn_r_out;       //出右库
     int8 Barn_l_in;        //入左库
     int8 Barn_r_in;        //入右库
};
extern struct ROAD_TYPE road_type;


void Camera_Display(void);                                							// 摄像头处理全流程
void Transfer_Camera(void);                               							// 图像数组转存函数
void Get01change_Dajin(void);                             							// 二值化
uint8 otsuThreshold(uint8 *image, uint16 col, uint16 row);							// 动态阈值
void Pixle_Filter(void);                                  							// 腐蚀（像素滤波）
void Search_Line(uint8 type);                             							// 初次搜线
void Element_Test(void);                                  							// 元素识别
float Process_Curvity(uint8 x1, uint8 y1, uint8 x2, uint8 y2, uint8 x3, uint8 y3);  // 三点法计算赛道曲率
uint8 My_Sqrt(int16 x);																// 自己写的开方函数
void Mid_Col(void);
void Outside_protect(void);															// 出界停车
void check_cheku(uint8 start_point, uint8 end_point ,uint8 qiangdu);                // 识别斑马线
void  Element_Handle(void);															// 元素处理
uint8 Cirque_or_Cross(uint8 type, uint8 startline);									// 判断圆环还是十字（利用圆环的第一段圆弧）
uint8 Tututu(uint8 type);
uint8 RoundaboutGetArc(uint8 type, uint8 num);										// 获取圆环的弧线
void Check_Zhidao(void);															// 用于检测直道的长度
void Handle_Barn_in(uint8 type);													// 入库函数
void Handle_Left_Cirque(void);														// 处理左环岛
void Handle_Right_Cirque(void);														// 处理右环岛
void Diuxian_weizhi_test(uint8 type, uint8 startline, uint8 endline);				// 判断丢线行位置和数目
void La_zhixian(uint8 x_down, uint8 y_down, uint8 x_up, uint8 y_up, uint8 *array);  // 输入两个点的横纵坐标
void Handle_L_Cross(void);															// 处理左斜十字
void Handle_R_Cross(void);															// 处理右斜十字
void Handle_Fork(void);																// 处理三岔
void Sancha_didian(void);															// 三岔找V字底点
void Handle_Cross(void);															// 处理十字
void Check_Cross_Guaidian(uint8 type);  											// 找十字拐点
void Regression(uint8 type, uint8 startline, uint8 endline);						// 最小二乘法计算斜率和截距
void Hua_Xian(uint8 type, uint8 startline, uint8 endline, float parameterB, float parameterA);// 最小二乘法划线
void Blacking(void);																// 画边线和中线(液晶画点,如果屏幕显示的图像进行了缩放就不能适用)
void HDPJ_lvbo(uint8 data[], uint8 N, uint8 size);
void Calculate_Offset_1(void);
void Bianxian_guaidian(uint8 type, uint8 startline, uint8 endline );				// 找边线拐点

extern int16 annulus_s1;
extern uint8 flag_starting_line;
extern uint8 length;
extern uint8 sudu_yingzi;
extern uint8 diuxian_hang, budiuxian_hang;
extern uint8 l_guaidain_x, l_guaidain_y;
extern uint8 r_guaidain_x, r_guaidain_y;
extern uint8 xieshizi_stage;
extern uint8 huandao_stage;                                                         // 环岛阶段标志位
extern uint8 sancha_x, sancha_x_zhengque;
extern uint8 sancha_y, sancha_y_zhengque;
extern uint8 cross_left[2];  														// 第一个下标存图像下方的点的y值
extern uint8 cross_right[2];
extern uint8 m_line_x[MT9V03X_H];                                     				// 储存赛道中线的列
extern uint8 m_second_line_x[MT9V03X_H];                              				// 储存补线后的中线
extern uint8 r_line_x[MT9V03X_H], l_line_x[MT9V03X_H];               				// 储存左右边界的列数，每一行只有一个左边界和一个右边界
extern uint8 r_second_line_x[MT9V03X_H], l_second_line_x[MT9V03X_H]; 				// 储存左右边界的行数，每一行只有一个左边界和一个右边界
extern uint8 r_lose_value, l_lose_value;                         					// 左右丢线数，后面注意要走一次清零
extern int16 l_line_qulv,r_line_qulv;
extern uint8 r_losemax,l_losemax;
extern float parameterA, parameterB;
extern int16 offset;                    //摄像头处理得到的偏差
extern uint8 search_line_end;     //搜线终止行
extern int stop_1;

#endif
