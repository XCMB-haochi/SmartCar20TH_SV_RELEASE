#include "zf_common_headfile.h"
#include "camera.h"
#include "function.h"
#include "math.h"
#include "encoder.h"
#include "motor.h"




float offset_quanzhong [15] = {0.96, 0.92, 0.88, 0.83, 0.77,
                               0.71, 0.65, 0.59, 0.53, 0.47,
                               0.47, 0.47, 0.47, 0.47, 0.47};  // 偏差权重



uint8 kuandu_saidao [MT9V03X_H-1] = {
        131,129,129,127,127,125,123,122,121,119, //80
        118,117,115,113,113,111,109,107,107,105,  //70
        104,103,102,100,99,97,97,95,93,92,  //60
        91,89,88,87,84,84,82,81,79,79,  //50
				76,76,74,73,71,71,69,68,66,65,  //40
        64,62,60,60,58,56,55,53,51,49,  //30
        48,46,45,44,43,41,40,39,38,37,  //20
        35,33,31,29,27,25,23,21,19,17 };//10// 前80行的赛道宽度		

				
				
//uint8 kuandu_saidao [MT9V03X_H-1] = {
//        106, 105, 104, 103, 102, 101, 100, 99, 98, 97,
//        96,  95,  94,  93,  92,  91,  90,  89,  88,  87,
//        86,  85,  84,  83,  82,  81,  80,  79,  78,  77,
//        76,  75,  74,  73,  72,  71,  70,  69,  68,  67,
//        66,  65,  64,  63,  62,  61,  60,  59,  58,  57,
//        56,  55,  54,  53,  52,  51,  50,  49,  48,  47,
//        46,  45,  44,  43,  42,  41,  40,  39,  38,  37,
//        35,  33,  31,  29,  27,   25,  23,  21,  19,  17 }; // 前80行的赛道宽度



struct ROAD_TYPE road_type = {
        .straight      = 0,  // 直道
        .bend          = 0,  // 弯道
        .Ramp          = 0,  // 坡道
        .Cross         = 0,  // 十字
        .L_Cross       = 0,  // 入左十字
        .R_Cross       = 0,  // 入右十字
        .LeftCirque    = 0,  // 左环岛
        .RightCirque   = 0,  // 右环岛
        .Fork          = 0,  // 三岔
        .Barn_l_out    = 0,
        .Barn_r_out    = 0,
        .Barn_l_in     = 0,
        .Barn_r_in     = 0,
};




/****************************START***************************************/
uint8 image_yuanshi[MT9V03X_H][MT9V03X_W];
void Camera_Display(void)//摄像头处理全流程
{

        Transfer_Camera();                         // 图像数组转存函数
        mt9v03x_finish_flag = 0;                   // 在图像使用完毕后  务必清除标志位，否则不会开始采集下一幅图像
        Get01change_Dajin();                       // 二值化
        Pixle_Filter();                            // 腐蚀（像素滤波）
        Search_Line(0);                            // 初次搜线
        Element_Test();                            // 元素识别
        Element_Handle();                          // 元素处理
        Check_Zhidao();                            // 用于检测直道的长度
        Blacking();                                // 画出边界中线
        HDPJ_lvbo(m_line_x, 20, MT9V03X_H -1);     // 中线滤波
        Calculate_Offset_1();                      // 偏差计算

        for(uint8 i=(MT9V03X_H -1); i>search_line_end; i--)
        {
            m_line_x[i] = (l_line_x[i] + r_line_x[i])/2;
        }
        
//        // 显示第71行
//        ips200_show_string(10, MT9V03X_H + 220, "71:");
//        ips200_show_uint(35, MT9V03X_H + 220, l_line_x[71], 3);
//        ips200_show_string(65, MT9V03X_H + 220, "/");
//        ips200_show_uint(75, MT9V03X_H + 220, r_line_x[71], 3);
        
//        // 显示第72行
//        ips200_show_string(110, MT9V03X_H + 220, "72:");
//        ips200_show_uint(135, MT9V03X_H + 220, l_line_x[72], 3);
//        ips200_show_string(165, MT9V03X_H + 220, "/");
//        ips200_show_uint(175, MT9V03X_H + 220, r_line_x[72], 3);
//        
//        // 显示第73行
//        ips200_show_string(10, MT9V03X_H + 240, "73:");
//        ips200_show_uint(35, MT9V03X_H + 240, l_line_x[73], 3);
//        ips200_show_string(65, MT9V03X_H + 240, "/");
//        ips200_show_uint(75, MT9V03X_H + 240, r_line_x[73], 3);
//        
//        // 显示第74行
//        ips200_show_string(110, MT9V03X_H + 240, "74:");
//        ips200_show_uint(135, MT9V03X_H + 240, l_line_x[74], 3);
//        ips200_show_string(165, MT9V03X_H + 240, "/");
//        ips200_show_uint(175, MT9V03X_H + 240, r_line_x[74], 3);
//        
//        // 显示第75行
//        ips200_show_string(10, MT9V03X_H + 260, "75:");
//        ips200_show_uint(35, MT9V03X_H + 260, l_line_x[75], 3);
//        ips200_show_string(65, MT9V03X_H + 260, "/");
//        ips200_show_uint(75, MT9V03X_H + 260, r_line_x[75], 3);
//        
//        // 显示第76行
//        ips200_show_string(110, MT9V03X_H + 260, "76:");
//        ips200_show_uint(135, MT9V03X_H + 260, l_line_x[76], 3);
//        ips200_show_string(165, MT9V03X_H + 260, "/");
//        ips200_show_uint(175, MT9V03X_H + 260, r_line_x[76], 3);
//        
//        // 显示第77行
//        ips200_show_string(10, MT9V03X_H + 280, "77:");
//        ips200_show_uint(35, MT9V03X_H + 280, l_line_x[77], 3);
//        ips200_show_string(65, MT9V03X_H + 280, "/");
//        ips200_show_uint(75, MT9V03X_H + 280, r_line_x[77], 3);
//        
//        // 显示第78行
//        ips200_show_string(110, MT9V03X_H + 280, "78:");
//        ips200_show_uint(135, MT9V03X_H + 280, l_line_x[78], 3);
//        ips200_show_string(165, MT9V03X_H + 280, "/");
//        ips200_show_uint(175, MT9V03X_H + 280, r_line_x[78], 3);
//        
//        // 显示第79行
//        ips200_show_string(10, MT9V03X_H + 300, "79:");
//        ips200_show_uint(35, MT9V03X_H + 300, l_line_x[79], 3);
//        ips200_show_string(65, MT9V03X_H + 300, "/");
//        ips200_show_uint(75, MT9V03X_H + 300, r_line_x[79], 3);
//        
//        // 显示第80行
//        ips200_show_string(110, MT9V03X_H + 300, "80:");
//        ips200_show_uint(135, MT9V03X_H + 300, l_line_x[80], 3);
//        ips200_show_string(165, MT9V03X_H + 300, "/");
//        ips200_show_uint(175, MT9V03X_H + 300, r_line_x[80], 3);

}

/****************************END*****************************************/





/****************************START***************************************/
void Transfer_Camera(void)//图像数组转存函数
{
    for(uint8 y=0; y<MT9V03X_H; y++)       //存储到一个新数组，后续处理（High为120，Width为188，刷新率为50）
    {
        for(uint8 x=0; x<MT9V03X_W; x++)
        {
            image_yuanshi[y][x] = mt9v03x_image[y][x];
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
uint32 Threshold;  //阈值
uint8 image_01[MT9V03X_H][MT9V03X_W];
void Get01change_Dajin(void)//二值化
{   
    uint8 i,j;
    Threshold = otsuThreshold(image_yuanshi[0], MT9V03X_W, MT9V03X_H);
//    ips200_show_uint(0, 200, Threshold, 10);
    for(i = 0;i<MT9V03X_H;i++)
    {
        for(j = 0;j<MT9V03X_W;j++)
        {   // 检查其灰度值是否大于计算得到的阈值
            if(image_yuanshi[i][j]>Threshold)
                image_01[i][j] = 255;  //白  
            else 
                image_01[i][j] = 0;   // 黑
        }
    }
    
}
/****************************END*****************************************/




/****************************START***************************************/
//------------------------------------------------------------------------------------------------------------------
//  @brief     动态阈值
//  @since      v1.0 
//------------------------------------------------------------------------------------------------------------------
uint8 otsuThreshold(uint8 *image, uint16 col, uint16 row)
{
#define GrayScale 256
    uint16 Image_Width  = col;
    uint16 Image_Height = row;
    int X; uint16 Y;
    uint8* data = image;
    int HistGram[GrayScale] = {0};
    
    uint32 Amount = 0;
    uint32 PixelBack = 0;
    uint32 PixelIntegralBack = 0;
    uint32 PixelIntegral = 0;
    int32 PixelIntegralFore = 0;
    int32 PixelFore = 0;
    double OmegaBack=0, OmegaFore=0, MicroBack=0, MicroFore=0, SigmaB=0, Sigma=0; // 类间方差;
    uint32 MinValue=0, MaxValue=0;
    uint8 Threshold = 0;
    
    for (Y = 0; Y <Image_Height; Y++) //Y<Image_Height改为Y =Image_Height；以便进行 行二值化
    {
        //Y=Image_Height;
        for (X = 0; X < Image_Width; X++)
        {
        HistGram[(int)data[Y*Image_Width + X]]++; //统计每个灰度值的个数信息
        }
    }

    for (MinValue = 0; MinValue < 256 && HistGram[MinValue] == 0; MinValue++) ;        //获取最小灰度的值
    for (MaxValue = 255; MaxValue > MinValue && HistGram[MinValue] == 0; MaxValue--) ; //获取最大灰度的值

    if (MaxValue == MinValue)
    {
        return MaxValue;          // 图像中只有一个颜色
    }
    if (MinValue + 1 == MaxValue)
    {
        return MinValue;      // 图像中只有二个颜色
    }

    for (Y = MinValue; Y <= MaxValue; Y++)
    {
        Amount += HistGram[Y];        //  像素总数
    }

    PixelIntegral = 0;
    for (Y = MinValue; Y <= MaxValue; Y++)
    {
        PixelIntegral += HistGram[Y] * Y;//灰度值总数
    }
    SigmaB = -1;
    for (Y = MinValue; Y < MaxValue; Y++)
    {
          PixelBack = PixelBack + HistGram[Y];      //前景像素点数
          PixelFore = Amount - PixelBack;           //背景像素点数
          OmegaBack = (double)PixelBack / Amount;   //前景像素百分比
          OmegaFore = (double)PixelFore / Amount;   //背景像素百分比
          PixelIntegralBack += HistGram[Y] * Y;     //前景灰度值
          PixelIntegralFore = PixelIntegral - PixelIntegralBack;//背景灰度值
          MicroBack = (double)PixelIntegralBack / PixelBack;//前景灰度百分比
          MicroFore = (double)PixelIntegralFore / PixelFore;//背景灰度百分比
          Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore);//g
          if (Sigma > SigmaB)//遍历最大的类间方差g
          {
              SigmaB = Sigma;
              Threshold = (uint8)Y;
          }
    }
   return Threshold;
}
/****************************END*****************************************/


/****************************START***************************************/
void Pixle_Filter(void)//腐蚀（像素滤波,去除偶尔出现的噪点,效果有限）(这个函数有问题,因为当时二值化时用1表示的白,现在用255表示白,得改一下)
{   // 遍历图像的高度，从第 10 行开始到 MT9V03X_H-10 行结束，避免处理图像边缘
    for (uint8 height = 10; height < MT9V03X_H-10; height++)
    {   // 遍历图像的宽度，从第 10 列开始到 MT9V03X_W-10 列结束，同样避免处理图像边缘
        for (uint8 width = 10; width < MT9V03X_W -10; width = width + 1)
        {
            if ((image_01[height][width] == 0) && (image_01[height - 1][width] + image_01[height + 1][width] +image_01[height][width + 1] + image_01[height][width - 1] >=3*255))
            { //一个黑点的上下左右的白点大于等于三个，令这个点为白
                image_01[height][width] = 255;
            }// 如果当前像素不为黑色（值不为 0），并且当前像素上下左右四个像素中至多有两个为白色(值为 255),则将当前像素设为黑色（值为 0）
            else if((image_01[height][width] !=0)&&(image_01[height-1][width]+image_01[height+1][width]+image_01[height][width+1]+image_01[height][width-1]<2*255))
            {
                image_01[height][width] =0;
            }
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
//基础搜线函数
uint8 kuan[MT9V03X_H];
uint8 search_line_end = 10;     //搜线终止行

uint8 m_line_x[MT9V03X_H];                                    //储存赛道中线的列
uint8 r_line_y[MT9V03X_H], l_line_y[MT9V03X_H];               //储存左右边界的行数
uint8 r_line_x[MT9V03X_H], l_line_x[MT9V03X_H];               //储存原始图像的左右边界的列数
uint8 r_second_line_x[MT9V03X_H], l_second_line_x[MT9V03X_H]; //储存补线之后的左右边界值（还未用到）
uint8 m_second_line_x[MT9V03X_H];                             //储存赛道中线的列
uint8 r_lose_value=0, l_lose_value=0;                         //左右丢线数，后面注意要走一次清零
uint8 r_search_flag[MT9V03X_H], l_search_flag[MT9V03X_H];     //是否搜到线的标志
uint8 height, r_width, l_width;                               //循环变量名
uint8 r_losemax,l_losemax;
void Search_Line(uint8 type)     //0为普通模式，1为斑马线模式（只有搜线起始横坐标不同）
{
    uint8 l_flag=0,r_flag=0;
    uint8 l_search_start, r_search_start;                   //搜线起始列坐标
    uint8 r_searchget_flage, l_searchget_flage;             //搜到线时的标志位
    r_searchget_flage=1; l_searchget_flage=1;               //开始搜索是默认为上次搜到线
    r_lose_value=0; l_lose_value=0;                         //左右丢线数，后面注意要走一次清零

    // 从图像的底部向上搜索横线。search_line_end 是一个全局变量，它记录了上一次搜索的结束位置
    for(height=(MT9V03X_H -1); height>search_line_end; height--)
    {
        //确定每行的搜线起始横坐标
        if (type == 0)//普通模式
        {   // 根据上一行搜到的线、丢线情况以及当前行的位置来确定左右搜线的起始位置
            if( (height>MT9V03X_H-5) || ( (l_line_x[height+1] == 0) && (r_line_x[height+1] == MT9V03X_W -1) && (height <MT9V03X_H-4) )  )   //前四行，或者左右都丢线的行
            {
                l_search_start = MT9V03X_W/2;
                r_search_start = MT9V03X_W/2;
            }
            else if((l_line_x[height+1] !=0) && (r_line_x[height+1] !=MT9V03X_W -1) && (height <MT9V03X_H-4))   //左右都不丢线
            {
                l_search_start = l_line_x[height+1]+7;
                r_search_start = r_line_x[height+1]-7;
            }
            else if((l_line_x[height+1] != 0 && r_line_x[height+1] == MT9V03X_W -1) && (height <MT9V03X_H-4))   //左不丢线,右丢线
            {
                l_search_start = l_line_x[height+1]+7;
                r_search_start = MT9V03X_W/2;
            }
            else if((l_line_x[height+1] == 0 && r_line_x[height+1] != MT9V03X_W -1) && (height <MT9V03X_H-4))   //右不丢线,左丢线
            {
                l_search_start = MT9V03X_W/2;
                r_search_start = r_line_x[height+1]-7;
            }
        }
        // 如果当前行及上一行和上两行的中间列都是黑色，并且当前行位置在图像底部之上 40 行
        if( (image_01[height][MT9V03X_W/2] ==0) && (image_01[height -1][MT9V03X_W/2] ==0) && (image_01[height -2][MT9V03X_W/2] ==0) && (height <MT9V03X_H-40)) //搜线终止条件
        {
            search_line_end = height+1;
            break;
        }
        else
        {
            search_line_end = 10;
        }

        // 搜线起始位置向左搜索
        for(l_width=l_search_start; l_width>1; l_width--)      //左边搜线
        {   // 如果遇到黑黑白的情况，则认为找到了左边的线。
            if(image_01[height][l_width -2]==0 && image_01[height][l_width -1]==0 && image_01[height][l_width] !=0 && l_width>2)
            {   //黑黑白
                l_line_x[height] = l_width-1;
                l_line_y[height] = height;
                l_search_flag[height] = 1;
                l_searchget_flage = 1;
                break;
            }
            // 如果搜索到图像边缘还没找到线，则记录丢线情况并更新相关变量
            else if(l_width==2)
            {
                if(l_flag==0)
                {
                    l_flag=1;
                    l_losemax=height;
                }
                l_line_x[height] = 0;
                l_line_y[height] = height;
                l_search_flag[height] = 0;
                l_searchget_flage = 0;
                l_lose_value++;
                break;
            }
        }
        // 从搜线起始位置向右搜索
        for(r_width=r_search_start; r_width<(MT9V03X_W -2); r_width++)      //右边搜线
        {   // 如果遇到白黑黑的情况，则认为找到了右边的线。
            if( image_01[height][r_width ] !=0 && image_01[height][r_width +1]==0 && image_01[height][r_width +2]==0 && r_width<MT9V03X_W-3)
            {   //白黑黑
                r_line_x[height] = r_width+1;
                r_line_y[height] = height;
                r_search_flag[height] = 1;
                r_searchget_flage = 1;
                break;
            }
            else if(r_width==MT9V03X_W -3)
            {
                if(r_flag==0)
                {
                    r_flag=1;
                    r_losemax=height;
                }
                r_line_x[height] = MT9V03X_W -1;
                r_line_y[height] = height;
                r_search_flag[height] = 0;
                r_searchget_flage = 0;
                r_lose_value++;
                break;
            }
        }
        kuan[height]=r_line_x[height] - l_line_x[height];  // 计算每一行搜到的线的宽度
    }
}
/****************************END*****************************************/






/****************************START***************************************/
int16 l_line_qulv=0, r_line_qulv=0;  // 用于存储左右线的曲率

void Element_Test(void)//元素识别
{   // 调用 Process_Curvity 函数计算左车道线的曲率，并存储在变量中
    l_line_qulv = 1000*Process_Curvity(l_line_x[MT9V03X_H-10], MT9V03X_H-10, l_line_x[MT9V03X_H-25], MT9V03X_H-25, l_line_x[MT9V03X_H-40], MT9V03X_H-40);
    r_line_qulv = 1000*Process_Curvity(r_line_x[MT9V03X_H-10], MT9V03X_H-10, r_line_x[MT9V03X_H-25], MT9V03X_H-25, r_line_x[MT9V03X_H-40], MT9V03X_H-40);

    Mid_Col();
//    Outside_protect();  // 出界停车
//    check_cheku(71,64,2); // 车库检测
    
    // 这一行是一系列条件判断，判断当前的车道类型，例如左圆环、右圆环、左斜十字、右斜十字、三岔路、十字路口等
    if(!road_type.Fork && !road_type.LeftCirque && !road_type.RightCirque && !road_type.L_Cross
       && !road_type.R_Cross && !road_type.Cross && !road_type.Barn_l_in && !road_type.Barn_r_in)
    {
        //判断是否有起始线(停车线)
        if(flag_starting_line)
        {   // 遇到停车线次数大于等于 2 时停车
//            if(stop_1 >= 2)
//            {
//                CarMovePid(0,0,0,0);
//            }
        }
        //判断左斜十字和左圆环
        else if(length > 60 && l_lose_value >30 && r_lose_value <3 && fabs(r_line_qulv) <4 && !Tututu(2))//
        {
//            BUZZER_ON;
            if(Cirque_or_Cross(1,l_losemax) >= 38 && road_type.LeftCirque ==0 && road_type.L_Cross ==0 && road_type.Fork==0)  //左侧丢线位置y的下方有较多白点,判断为圆环
            {
                road_type.LeftCirque =1;
                road_type.straight = 0;
                road_type.bend = 0;
            }
            else if(road_type.L_Cross ==0 && road_type.LeftCirque ==0 && road_type.Fork==0 && r_line_x[40] < 120 && r_line_x[43] < 120)//
            {
                //                BUZZER_ON;
                road_type.L_Cross =1;
                road_type.straight = 0;
                road_type.bend = 0;
            }
        }
        //右斜十字和右圆环
        else if(length > 60 && r_lose_value >30 && l_lose_value <3 && fabs(l_line_qulv) <4 && !Tututu(1))//
        {
//            BUZZER_ON;
            if(Cirque_or_Cross(2,r_losemax) > 40 && road_type.RightCirque ==0 && road_type.R_Cross ==0 && road_type.Fork==0)  //左侧丢线位置y的下方有较多白点,判断为圆环
            {
                road_type.RightCirque =1;
                road_type.straight = 0;
                road_type.bend = 0;
            }
            else if(road_type.R_Cross ==0 && road_type.RightCirque ==0 && road_type.Fork==0 && l_line_x[40] > 40 && l_line_x[43] > 40)//
            {
                road_type.R_Cross =1;
                road_type.straight = 0;
                road_type.bend = 0;
            }
        }
        //检测入三岔
        else if(RoundaboutGetArc(1, 15) && RoundaboutGetArc(2, 15))
        {
//            BUZZER_ON;
            road_type.Fork =1;
            road_type.straight = 0;
            road_type.bend = 0;
        }
        //检测十字
        else if(length > 60 && r_lose_value >20 && l_lose_value > 20)
        {
            BUZZER_ON;
            road_type.Cross = 1;
            road_type.straight = 0;
            road_type.bend = 0;
            BUZZER_OFF;
        }
        //排除特殊元素，判断直道和弯道
        else if(sudu_yingzi <= 75)
        {
            road_type.straight =0;
            road_type.bend = 1;    // 弯道
        }
        else  // 如果以上条件都不满足，则判断为直道
        {
            road_type.straight =1; // 直道
            road_type.bend = 0;
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
float Process_Curvity(uint8 x1, uint8 y1, uint8 x2, uint8 y2, uint8 x3, uint8 y3)//三点法计算赛道曲率
{
    float K;
    int S_of_ABC = ((x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)) / 2;
    //面积的符号表示方向
    int16 q1 = (int16)((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
    uint8 AB = My_Sqrt(q1);
    q1 = (int16)((x3 - x2) * (x3 - x2) + (y3 - y2) * (y3 - y2));
    uint8 BC = My_Sqrt(q1);
    q1 = (int16)((x3 - x1) * (x3 - x1) + (y3 - y1) * (y3 - y1));
    uint8 AC = My_Sqrt(q1);
    if (AB * BC * AC == 0)
    {
        K = 0;
    }
    else
        K = (float)4 * S_of_ABC / (AB * BC * AC);
    return K;
}
/****************************END*****************************************/




/****************************START***************************************/
uint8 My_Sqrt(int16 x)//自己写的开方函数
{
    uint8 ans=0, p=0x80;
    while(p!=0)
    {
        ans += p;
        if(ans*ans>x)
        {
            ans -= p;
        }
        p = (uint8)(p/2);
    }
    return (ans);
}
/****************************END*****************************************/





/****************************START***************************************/
uint8 length=0;  // 存储计算得到的长度值
void Mid_Col(void)
{
    int i;
    for(i=MT9V03X_H;i>1;i--) // 从图像的底部开始向上遍历
    {   // 在每一行的第 80 列（假设该列为图像的中间列）进行判断，如果该列的当前行和上两行都是黑色（像素值为0），则跳出循环
        if(image_01[i][80]==0 && image_01[i-1][80]==0 && image_01[i-2][80]==0)
        {
            break;
        }
    }
    length = MT9V03X_H-i;  // 计算得到的长度值为图像的高度减去当前行号 i，赋值给全局变量 length
    //        return length;
}
/****************************END*****************************************/



/****************************START***************************************/
void Outside_protect(void)// 出界停车
{
    uint8 j=0;

    for(uint8 i = l_line_x[MT9V03X_H-1]; i < r_line_x[MT9V03X_H-1]; i++)      //左边搜线
    {
        if(image_01[MT9V03X_H-1][i] == 0)
        {
            j++;
            if(j>MT9V03X_H)
            {
                flag.stop = 1;
            }
        }
    }
}
/****************************END*****************************************/






/****************************START***************************************/
//识别斑马线
uint8 flag_starting_line =0;  // 用于标志是否检测到了斑马线
int stop_1 = 0;               // 遇到斑马线计数
// 车库检测 - 判断斑马线部分
//-------------------------------------------------------------------------------------------------------------------
//  @param      start_point  要检查的起始高度（行数）
//  @param      end_point    要检查的结束高度（行数）
//  @param      qiangdu      黑色块的宽度阈值
void check_cheku(uint8 start_point, uint8 end_point ,uint8 qiangdu)
{
    uint8 times = 0;   // 用于统计符合斑马线条件的行数
    flag_starting_line = 0;  // 用于指示是否检测到斑马线

    for (uint8 height = start_point; height >= end_point; height--)
    {
        uint8 black_blocks_l = 0, black_blocks_r = 0;  // 左/右侧黑色块的计数器
        uint8 cursor_l = 0, cursor_r = 0;   // 用于左/右侧黑色块宽度的临时计数器

        for (uint8 width_l = MT9V03X_W / 2, width_r = MT9V03X_W / 2; width_l >= 1 && width_r < MT9V03X_W - 2; width_l--, width_r++)
        {
            if (image_01[height][width_l] == 0)
            {
                if (cursor_l > 40)
                {
                    break;    // 当黑色元素超过栈长度的操作
                }
                else
                {
                    cursor_l++;
                }
            }
            else
            {   // 如果黑色像素连续超过20个，则跳出循环；否则，继续计数。
                if (cursor_l >= qiangdu && cursor_l <= qiangdu + 8)
                {
                    black_blocks_l++;
                    cursor_l = 0;
                }
                else
                {
                    cursor_l = 0;
                }
            }
            
            if (image_01[height][width_r] == 0)
            {
                if (cursor_r >= 20)
                {
                    break;    // 当黑色元素超过栈长度的操作
                }
                else
                {
                    cursor_r++;
                }
            }
            else
            {   // 如果左侧黑色块的宽度在阈值范围内，则计数一次黑色块，并重置光标计数器。
                if (cursor_r >= qiangdu && cursor_r <= qiangdu + 8)
                {
                    black_blocks_r++;
                    cursor_r = 0;
                }
                else
                {
                    cursor_r = 0;
                }
            }
        }
        // 如果左右侧黑色块的总数在4到8之间，则计数一次符合斑马线特征的行。
        if ((black_blocks_l + black_blocks_r) >= 4 && (black_blocks_l + black_blocks_r) <= 16)
        {
            times++;
        }
        // 如果符合斑马线特征的行数达到一定数量
        if (times >= (start_point - end_point - 5))
        {
            flag_starting_line = 1;
            stop_1 ++;
        }
        else
        {
            flag_starting_line = 0;
        }
    }
//     ips200_show_int(0,230,flag_starting_line,10);
//     ips200_show_int(50,230,stop_1,10);
}
/****************************END*****************************************/






/****************************START***************************************/
//元素处理
uint16 distance_L_Cross_out=0;
uint16 distance_R_Cross_out=0;
uint8 flag_L_shizi_R_turn=0;
uint8 flag_R_shizi_L_turn=0;

int16 annulus_s1=0;
int16 jiaodu_jifen =0;
int16 annulus_jinku_s =0;
void  Element_Handle(void)
{
    /**************入库**********************/
    if(road_type.Barn_l_in)
    {
        Handle_Barn_in(1);
    }
    else if(road_type.Barn_r_in)
    {
        Handle_Barn_in(2);
    }
    /***************圆环*********************/
    if(road_type.LeftCirque)
    {
        Handle_Left_Cirque();
    }
    else if(road_type.RightCirque)
    {
        Handle_Right_Cirque();
    }
    /****************斜十字********************/
//    if(road_type.L_Cross)
//    {
//        Handle_L_Cross();
//    }
//    else if(road_type.R_Cross)
//    {
//        Handle_R_Cross();
//    }
    /****************三岔********************/
//    if(road_type.Fork)
//    {
//        Handle_Fork();
//    }
    /*************十字***********************/
    if(road_type.Cross)
    {
        Handle_Cross();
    }
}
/****************************END*****************************************/





/****************************START***************************************/
uint8 Num=0;  // 存储计数结果
//判断圆环还是十字（利用圆环的第一段圆弧）
uint8 Cirque_or_Cross(uint8 type, uint8 startline)
{//1为左圆环，2为右圆环
    uint8 num =0;
    if(type ==1)  // 判断左侧的圆环
    {
        for(uint8 y=startline; y<startline+10; y++)
        {   // 在每行像素中，从左边界（l_line_x[y]）开始，向左遍历像素。
            for(uint8 x=l_line_x[y]; x>1; x--)
            {   // 如果像素值不为0（即白色），则将计数器 num 的值加1
                if(image_01[y][x] !=0)
                {
                    num ++;
                }
            }
        }
    }
    if(type ==2)  // 判断右侧的圆环
    {   
        for(uint8 y=startline; y<startline+10; y++)
        {   // 从右边界（r_line_x[y]）开始，向右遍历像素
            for(uint8 x=r_line_x[y]; x<MT9V03X_W -2; x++)
            {   // 如果像素值不为0（即白色），则将计数器 num 的值加1
                if(image_01[y][x] !=0)
                {
                    num ++;
                }
            }
        }
    }
    Num=num;
    return num;
}
/*********************END*****************************************/







/****************************START***************************************/
//这个函数接受一个 uint8 类型的参数 type，返回一个 uint8 类型的值（0 或 1）。它的作用是判断图像中的左线或右线是否出现了“突变”，从而检测可能的“弯道”或“边界突变”。
 
uint8 Tututu(uint8 type)
{
    if (type ==1)
    {
        for(uint8 y1 =MT9V03X_H -1; y1>=30; y1=y1-4)
        {
            if(fabs(l_line_x[y1] -l_line_x[y1-1])<4 && (l_line_x[y1] -l_line_x[y1-10]) >8)
            {
                return 1;
            }
        }
    }
    else if (type ==2)
    {
        for(uint8 y1 =MT9V03X_H -1; y1>=30; y1=y1-4)
        {
            if(fabs(r_line_x[y1] -r_line_x[y1-1])<4 && (r_line_x[y1] -r_line_x[y1-10]) <-8)
            {
                return 1;
            }
        }
    }
    return 0;
}
/*********************END*****************************************/






/****************************START***************************************/
//用“连续先向外、再向内”的弯曲特征来判断左/右边线是否出现圆环（环岛）入口的圆弧段，并把圆弧顶端所在行号保存下来。
// 获取圆环的弧线
//-------------------------------------------------------------------------------------------------------------------
//  @param      type  模式
//  @param      num    判断的强度
uint8 bianxian_guaidian_l=0; // 存储圆环弧线的位置
uint8 bianxian_guaidian_r=0;
uint8 RoundaboutGetArc(uint8 type, uint8 num)
{//array待处理数组，type模式，num判断的强度
    uint8 inc = 0, dec = 0;  // 用于记录向右和向左延申的数量
    switch (type) //左边线
    {
        case 1:// 从图像的最低行开始（MT9V03X_H - 1），向上遍历，直到第11行
            for (uint8 i = MT9V03X_H - 1; i > 10; i--)
            {   // 检查当前行和上一行的左边线是否都存在，即未丢线
                if (l_line_x[i] !=0 && l_line_x[i - 1] !=0)   //最低行未丢线
                {
                    if (inc < num)
                    {
                        if (l_line_x[i] < l_line_x[i - 1])  //左边线向右延申
                        {
                            inc++;
                        }
                    }
                    else
                    {
                        if (l_line_x[i] > l_line_x[i - 1])   //左边线向左延申
                        {
                            dec++;
                        }
                    }

                    /* 有弧线 */
                    if (inc >= num && dec >= num)
                    {
                        bianxian_guaidian_l = i + num;
                        return 1;
                    }
                }
                else
                {
                    inc = 0;
                    dec = 0;
                }
            }
            break;

        case 2:  //右边线
            for (uint8 i = MT9V03X_H -1; i > 10; i--)
            {
                if (r_line_x[i] != MT9V03X_W -1 && r_line_x[i - 1] != MT9V03X_W -1)   //最低行未丢线
                {
                    if (inc < num)
                    {
                        if (r_line_x[i] > r_line_x[i - 1])  //右边线向左延申
                        {
                            inc++;
                        }
                    }
                    else
                    {
                        if (r_line_x[i] < r_line_x[i - 1])   //右边线向右延申
                        {
                            dec++;
                        }
                    }
                    /* 有弧线 */
                    if (inc >= num && dec >= num)
                    {// 如果向左和向右的延伸都达到了指定数量 num，则说明存在圆弧线
                        bianxian_guaidian_r = i + num;
                        return 1;
                    }
                }
                else // 如果当前行或上一行的右边线丢失，重置 inc 和 dec
                {
                    inc = 0;
                    dec = 0;
                }
            }
            break;  // 跳出 switch 语句
    }

    return 0;  // 没有找到圆弧线，则返回0
}
/****************************END*****************************************/





/****************************START***************************************/
//直道加速函数，这个函数感觉非必要，看看是否有调用吧
// 在赛道上“量直道”——它统计最近一段赛道左右边线几乎平行的连续行数，并把这段“直道长度”存进全局变量 sudu_yingzi，后续拿去做“速度因子”：直道越长，给的车速越高。
uint8 sudu_yingzi=0;     // 速度因子
void Check_Zhidao(void)  // 用于检测直道的长度
{//这里要考虑搜线终止行
    uint8 inc =0, dec =0;// 用于记录向左和向右延伸的像素数量
    sudu_yingzi =0;
    // 从图像的最底部开始向上遍历，遍历到第2行
    for(uint8 y =MT9V03X_H-1; y >1; y--)
    {   // 检查左边线是否不丢失，并且当前行的左边线位置不小于上一行的左边线位置
        if((l_line_x[y] <=l_line_x[y-1]) && l_line_x[y] !=0)   //两边不丢线才计算直道长度
        {
            inc++;
        }

        if((r_line_x[y] >=r_line_x[y-1]) && r_line_x[y] !=MT9V03X_W -1)
        {
            dec++;
        }
    }
    // 判断向左延伸的像素数量 inc 是否大于等于向右延伸的像素数量 dec
    if(inc>=dec)
    {
        sudu_yingzi =dec;  // 直道的长度取 dec
    }
    else
    {
        sudu_yingzi =inc;
    }
}
/****************************END*****************************************/


/****************************START***************************************/
//入库流程控制器
int8 pass_barn = 1;
int16 close_check_ku_s = 0;
int16 jinku_s = 0;
//入库函数
void Handle_Barn_in(uint8 type)
{//1左入库,2右入库
    if(type == 1)
    {
        if(pass_barn == 1)//第一次经过库
        {
            for(uint8 y =MT9V03X_H-1; y>20; y--)
            {
                l_line_x[y] = r_line_x[y] - kuandu_saidao[MT9V03X_H-1 -y];//补左线
            }
//            close_check_ku_s += Distance_Measure();
            if(close_check_ku_s > 4000)//积分一段距离，打开库检测标志位
            {
                pass_barn++;
                road_type.Barn_l_in = 0;
                flag.open_check_ku = 1;
                close_check_ku_s = 0;
            }
        }
        else if(pass_barn == 2)//第二次经过库
        {
//            jinku_s += Distance_Measure();
            if(jinku_s > 4000)  //积分一段距离停车
            {
                flag.stop = 1;
                jinku_s=0;
            }
        }
    }

    else if(type == 2)
    {
        if(pass_barn == 1)//第一次经过库
        {
            for(uint8 y =MT9V03X_H-1; y>20; y--)
            {
                r_line_x[y] = l_line_x[y] + kuandu_saidao[MT9V03X_H-1 -y];//补右线
            }
//            close_check_ku_s += Distance_Measure();
            if(close_check_ku_s > 4000)//积分一段距离，打开库检测标志位
            {
                pass_barn++;
                road_type.Barn_r_in = 0;
                flag.open_check_ku = 1;
                close_check_ku_s = 0;
            }
        }
        else if(pass_barn == 2)//第二次经过库
        {
//            jinku_s += Distance_Measure();
            if(jinku_s > 4000)//积分一段距离停车
            {
                flag.stop = 1;
                jinku_s=0;
            }
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
/*| 阶段 | 中文场景             | 触发条件（代码里靠什么判断）                               | 补线动作（车会怎么走）                  |
| -- | ---------------- | -------------------------------------------- | ---------------------------- |
| 1  | 远远看见圆环，但还在直道上    | 下方 20 行**全是黑线** ≥15 行，再往上 20 行**全是白线** ≥15 行 | 把左线往右拉一点，让车**贴左**直行          |
| 2  | 继续直行，准备到第一个接口    | 下方 20 行**全是白线** ≥15 行，再往上 20 行**全是黑线** ≥15 行 | 继续贴左直行                       |
| 3  | 刚到第二个接口（真正要进环的口） | 中间 20 行**全是黑线** ≥15 行，再往上 20 行**出现白线** ≥1 行  | 把右线往左拉，让车头**向左拐**            |
| 4  | 真正开始向左拐弯进环       | **纯里程**：再走 2000 mm                           | 不补线，让车按弯走                    |
| 5  | 在环岛里绕圈           | 40~60 行**右线丢线** ≥10 行（=出环口）                  | 不补线，纯循迹                      |
| 6  | 出环岛，回到直道         | 再走 1200 mm                                   | 用**右拐点+左拐点**拉一条临时直线，让车**回正** |
| 7  | 再次直行经过第二个接口      | 再走 1250 mm                                   | 再次贴左补线，**防止再进环**             |
*/
//处理左环岛
uint8 huandao_stage=1;  //环岛阶段标志位
void Handle_Left_Cirque()
{
    //判断在圆环的位置
    switch(huandao_stage)
    {
        case 1:
            Diuxian_weizhi_test(1, MT9V03X_H -1, MT9V03X_H -20);
            if(budiuxian_hang >=15)
            {
                Diuxian_weizhi_test(1, MT9V03X_H -20, MT9V03X_H -40);
                if(diuxian_hang >=15)
                {
                    huandao_stage = 2;  //黑段加白段（1阶段）（补线直行）
                }
            }
            break;
        case 2:
            Diuxian_weizhi_test(1,MT9V03X_H -1, MT9V03X_H -20);
            if(diuxian_hang >=15 && huandao_stage ==2)
            {
                Diuxian_weizhi_test(1, MT9V03X_H -20, MT9V03X_H -40);
                if(budiuxian_hang >=15)
                {
                    huandao_stage =3;  //白段加黑段（2阶段）（补线直行）
                }
            }
            break;
        case 3:
            Diuxian_weizhi_test(1, MT9V03X_H -20, MT9V03X_H -40);
            if(budiuxian_hang >=15 && huandao_stage ==3)
            {
                Diuxian_weizhi_test(1, MT9V03X_H -40, MT9V03X_H -60);
                if(diuxian_hang >=1)
                {
                    huandao_stage =4;  //黑段加白段（3阶段）（拉线进环）
                }
            }
            break;
        case 4:
            annulus_s1 += Distance_Measure();
            if( annulus_s1 > 10000)   //编码器积分大于一个值，进入环岛里面（这个值可以给小一些，车身路径不好）
            {
                huandao_stage =5;     //进入圆环内
                annulus_s1 =0;
            }
            break;
        case 5:
            Diuxian_weizhi_test(2,MT9V03X_H -40, MT9V03X_H -60);
            if(diuxian_hang >=10 && huandao_stage ==5)
            {
                huandao_stage =6;     //出环
            }
            break;
        case 6:
            annulus_s1 += Distance_Measure();
            if(annulus_s1 >3000)//积分
            {
                huandao_stage =7;
                annulus_s1 =0;
            }
            break;
        case 7:
            annulus_s1 += Distance_Measure();
            if(annulus_s1 >5000)  //积分一段距离并补线环岛处理结束(所有标志位清零)
            {
                road_type.LeftCirque = 0;
                huandao_stage =1;
                annulus_s1 =0;
                l_guaidain_x=0, l_guaidain_y=0;
                r_guaidain_x=0, r_guaidain_y=0;
                BUZZER_OFF;
            }
            break;
    }

    //处理
    if(huandao_stage ==1)    //半宽补线补左线
    {
        for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--)  //只有80行的赛道宽度，够用了
        {
            l_line_x[y] = r_line_x[y] - kuandu_saidao[MT9V03X_H-1 -y] ;//-5
//            r_line_x[y] = r_line_x[y] - 5;
        }
    }
    else if((huandao_stage ==2) || (huandao_stage ==3))
    {
        for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--)  //只有80行的赛道宽度，够用了
        {
            l_line_x[y] = r_line_x[y] - kuandu_saidao[MT9V03X_H-1 -y] - 10;
            r_line_x[y] = r_line_x[y] - 10;
        }
    }
    else if(huandao_stage ==4)   //赛道宽度补线
    {
        for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--)  //只有80行的赛道宽度，够用了
        {
					  l_line_x[y] = l_line_x[y] -100;
            r_line_x[y] = l_line_x[y] + kuandu_saidao[MT9V03X_H-1 -y]-100;   //随便给的一个偏移量，给小一点会内切
            
        }
    }
    else if(huandao_stage ==5)   //在环岛
    {
        ;//无需操作
    }
    else if(huandao_stage ==6)   //出环岛
    {
//                if(r_line_x[MT9V03X_H -1] != (MT9V03X_W-1))        //右下拐点存在&&(MT9V03X_H<50)
//                {
//                    for(uint8 y=MT9V03X_H -1; y>10; y--)
//                    {
//                        if(fabs(r_line_x[y] -r_line_x[y+1])<4 && (r_line_x[y]- r_line_x[y-6] < -6))    //这个条件要更加严格一点
//                        {
//                            r_guaidain_y = y;   //没进入这个循环
//                            r_guaidain_x = r_line_x[y];
//                            break;
//                        }
//                    }
//                }
//                else
//                {
        r_guaidain_y = MT9V03X_H -1;
        r_guaidain_x = MT9V03X_W-10;
//                }

        for(uint8 y =MT9V03X_H -50; y>10; y--)
        {
            if((image_01[y][2] == 0) && (image_01[y-1][2]==0) && (image_01[y-2][2]==0))
            {
                l_guaidain_y = y;
                l_guaidain_x = 3;
                break;
            }
        }

        La_zhixian(r_guaidain_x, r_guaidain_y, l_guaidain_x, l_guaidain_y, r_line_x);
    }
    else if(huandao_stage==7)
    {
				for(uint8 y = MT9V03X_H-1; y > 20; y--)
				{
						// 右边界左移 2~3 像素即可
						r_line_x[y] -= 2;
						// 左边界用原识别值，不再人为左移
				}
    }
}
/****************************END*****************************************/






/****************************START***************************************/
/****************************START***************************************/
/*| 阶段 | 中文场景             | 触发条件（代码里靠什么判断）                               | 补线动作（车会怎么走）                  |
| -- | ---------------- | -------------------------------------------- | ---------------------------- |
| 1  | 远远看见圆环，但还在直道上    | 下方 20 行**全是黑线** ≥15 行，再往上 20 行**全是白线** ≥15 行 | 把左线往右拉一点，让车**贴左**直行          |
| 2  | 继续直行，准备到第一个接口    | 下方 20 行**全是白线** ≥15 行，再往上 20 行**全是黑线** ≥15 行 | 继续贴左直行                       |
| 3  | 刚到第二个接口（真正要进环的口） | 中间 20 行**全是黑线** ≥15 行，再往上 20 行**出现白线** ≥1 行  | 把右线往左拉，让车头**向左拐**            |
| 4  | 真正开始向左拐弯进环       | **纯里程**：再走 2000 mm                           | 不补线，让车按弯走                    |
| 5  | 在环岛里绕圈           | 40~60 行**右线丢线** ≥10 行（=出环口）                  | 不补线，纯循迹                      |
| 6  | 出环岛，回到直道         | 再走 1200 mm                                   | 用**右拐点+左拐点**拉一条临时直线，让车**回正** |
| 7  | 再次直行经过第二个接口      | 再走 1250 mm                                   | 再次贴左补线，**防止再进环**             |
*/
//处理右环岛
void Handle_Right_Cirque()
{
    //判断在圆环的位置
    switch(huandao_stage)
    {
        case 1:
            Diuxian_weizhi_test(2, MT9V03X_H -1, MT9V03X_H -20);
            if(budiuxian_hang >=15)
            {
                Diuxian_weizhi_test(2, MT9V03X_H -20, MT9V03X_H -40);
                if(diuxian_hang >=15)
                {
                    huandao_stage =2;  //黑段加白段（1阶段）（补线直行）
                }
            }
            break;

        case 2:
            Diuxian_weizhi_test(2,MT9V03X_H -1, MT9V03X_H -20);
            if(diuxian_hang >=15 && huandao_stage ==2)
            {
                Diuxian_weizhi_test(2, MT9V03X_H -20, MT9V03X_H -40);
                if(budiuxian_hang >=15)
                {
                    huandao_stage =3;  //白段加黑段（2阶段）（补线直行）
                }
            }
            break;

        case 3:
            Diuxian_weizhi_test(2, MT9V03X_H -20, MT9V03X_H -40);
            if(budiuxian_hang >=15 && huandao_stage ==3)
            {
                Diuxian_weizhi_test(2, MT9V03X_H -40, MT9V03X_H -60);
                if(diuxian_hang >=1)
                {
                    huandao_stage =4;  //黑段加白段（3阶段）（拉线进环）
                }
            }
            break;
        case 4:
            annulus_s1 += Distance_Measure();
            if( annulus_s1 >8000)   //编码器积分大于一个值，进入环岛里面（这个值可以给小一些，车身路径不好）
            {
                huandao_stage =5;     //进入圆环内
								all_correctionFactor=0.0030;
                annulus_s1 =0;
            }
            break;
        case 5:
            Diuxian_weizhi_test(1,MT9V03X_H -40, MT9V03X_H -60);
            if(diuxian_hang >=10 && huandao_stage ==5)
            {
                huandao_stage =6;     //出环
							  all_correctionFactor=0.0020;
            }
            break;
        case 6:
            annulus_s1 += Distance_Measure();
            if(annulus_s1 >2500)//积分
            {
                huandao_stage =7;
                annulus_s1 =0;
            }
            break;
        case 7:
            annulus_s1 += Distance_Measure();
            if(annulus_s1 >5000)  //积分一段距离并补线环岛处理结束(所有标志位清零)
            {
                road_type.RightCirque = 0;
                huandao_stage =1;
                annulus_s1 =0;
                l_guaidain_x=0, l_guaidain_y=0;
                r_guaidain_x=0, r_guaidain_y=0;
                BUZZER_OFF;
            }
            break;
    }

    //处理
    if(huandao_stage ==1)    //半宽补线补左线
    {
        for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--)  //只有80行的赛道宽度，够用了
        {
            r_line_x[y] = l_line_x[y] + kuandu_saidao[MT9V03X_H-1 -y] +5;
            l_line_x[y] = l_line_x[y] + 5;
        }
    }
    else if((huandao_stage ==2) || (huandao_stage ==3))
    {
        for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--)  //只有80行的赛道宽度，够用了
        {
            r_line_x[y] = l_line_x[y] + kuandu_saidao[MT9V03X_H-1 -y] + 10;
            l_line_x[y] = l_line_x[y] + 10;
        }
    }
    else if(huandao_stage ==4)   //赛道宽度补线
    {
        for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--)  //只有80行的赛道宽度，够用了
        {
            
            r_line_x[y] = r_line_x[y] + 60;
					  l_line_x[y] = r_line_x[y] - kuandu_saidao[MT9V03X_H-1 -y] + 60;  //随便给的一个偏移量，给小一点会内切
        }
    }
    else if(huandao_stage ==5)   //在环岛
    {
        ;//无需操作
    }
    else if(huandao_stage ==6)   //出环岛
    {
        if(l_line_x[MT9V03X_H -1] != 0)         //左下拐点存在
        {
            for(uint8 y=MT9V03X_H -1; y>10; y--)
            {
                if(fabs(l_line_x[y] -l_line_x[y+1])<4 && (l_line_x[y]- l_line_x[y-6] >6))    //这个条件要更加严格一点
                {
                    l_guaidain_y = y;   //没进入这个循环
                    l_guaidain_x = l_line_x[y];
                    break;
                }

            }
        }
        else
        {
			      // 左拐点直接给死值
            l_guaidain_y = MT9V03X_H -1;// 79
            l_guaidain_x = 90;          // 最左侧第30列
        }
        // 找右拐点：连续三列最右像素为黑（0）
        for(uint8 y =MT9V03X_H -50; y>10; y--)
        {
            if((image_01[y][MT9V03X_W -2] == 0) && (image_01[y-1][MT9V03X_W -2]==0) && (image_01[y-2][MT9V03X_W -2]==0))
            {
                r_guaidain_y = y;
                r_guaidain_x = MT9V03X_W -1;
                break;
            }
        }
				// 用这两个点画一条直线，填充 l_line_x[]
        La_zhixian(l_guaidain_x, l_guaidain_y, r_guaidain_x, r_guaidain_y, l_line_x);
    }
    else if(huandao_stage==7)
    {
				for(uint8 y = MT9V03X_H - 1; y > 20; y--)
				{
						// 右边界右移 2~3 像素，让车略靠赛道左侧
						r_line_x[y] -= 2;
						// 左边界保持原识别值，不再人为移动
				}
    }
}
/****************************END*****************************************/






/****************************START***************************************/
//判断丢线行位置和数目
//统计在给定行范围内，左边或右边赛道线“丢线”和“未丢线”的行数。
uint8 diuxian_hang=0, budiuxian_hang=0;  // 初始化丢线行和未丢线行的计数器
void Diuxian_weizhi_test(uint8 type, uint8 startline, uint8 endline)
{   // 1左2右
    diuxian_hang=0, budiuxian_hang=0;  // 函数开始时，重新初始化计数器
    if(type ==1)//处理左边线，使用 l_search_flag[]
    {
        for(uint8 y=startline; y>=endline; y--) // 从startline到endline反向遍历行
        {
            budiuxian_hang += l_search_flag[y];
            diuxian_hang = (startline-endline+1) -budiuxian_hang; // 计算丢线行数目
        }
    } 
    if(type ==2)//处理右边线，使用 r_search_flag[]
    {
        for(uint8 y=startline; y>=endline; y--)
        {
            budiuxian_hang += r_search_flag[y];
            diuxian_hang = (startline-endline+1) -budiuxian_hang;
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
//本来就是同一边界上的两点拉线
void La_zhixian(uint8 x_down, uint8 y_down, uint8 x_up, uint8 y_up, uint8 *array)    //输入两个点的横纵坐标
{
    for(uint8 i=y_down; i >(y_up-1); i--)         //试试看能不能写>=
    {
        int16 X;
        X = (y_down -i) *(x_up -x_down) /(y_down -y_up) ;
        array[i] = array[y_down] + X;
    }
}
/****************************END*****************************************/




/****************************START***************************************/
//处理左斜十字
void Handle_L_Cross()
{
    switch(xieshizi_stage)
    {
        case 1:
        {
            if(l_lose_value<20)
            {
                xieshizi_stage =2;
            }
        }
        break;
        case 2:
        {
            if(l_lose_value>40 && r_lose_value>22)  //前瞻量需要调
            {
                xieshizi_stage =3;
            }
        }
        break;
        case 3:
        {
//            annulus_s1 += Distance_Measure();
            if(annulus_s1 >2000)
            {
                road_type.L_Cross =0;
                annulus_s1 =0;
                xieshizi_stage =1;
                r_guaidain_x =0;
                r_guaidain_y =0;
                l_guaidain_x =0;
                l_guaidain_y =0;
                BUZZER_OFF;
            }
        }
        break;
    }
    //处理
    if(xieshizi_stage ==1 || xieshizi_stage ==3)
    {
        for(uint8 y =MT9V03X_H-1; y>20; y--)
        {
            l_line_x[y] = r_line_x[y] - kuandu_saidao[MT9V03X_H-1 -y];
        }
    }
    else if(xieshizi_stage ==2)
    {
        ;//不做处理
    }
    //    else if(xieshizi_stage ==3)
    //    {
    //        if(r_line_x[MT9V03X_H -1] != 0)//右下拐点存在，取拐点横坐标
    //        {
    //            for(uint8 y=MT9V03X_H -1; y>30; y--)
    //            {
    //                if(fabs(r_line_x[y] -r_line_x[y+1])<4 && (r_line_x[y]- r_line_x[y-6] <-8))
    //                {
    //                    r_guaidain_x = r_line_x[y];
    //                    r_guaidain_y = y;
    //                    break;
    //                }
    //            }
    //        }
    //        else
    //        {
    //            r_guaidain_x = MT9V03X_W-5;
    //            r_guaidain_y = 60;
    //        }
    //
    //        for(uint8 y = (r_guaidain_y-10); y>10; y--)
    //        {
    //            if(image_01[y][r_guaidain_x] ==0 && image_01[y-1][r_guaidain_x]==0 && image_01[y-2][r_guaidain_x]==0)
    //            {
    //                r_guaidain_y = y;
    //                break;
    //            }
    //        }
    //        La_zhixian(1, MT9V03X_H -1, r_guaidain_x, r_guaidain_y, l_line_x);
    //    }
}
/****************************END*****************************************/


/****************************START***************************************/
//处理右斜十字
uint8 xieshizi_stage=1;
void Handle_R_Cross()
{
    switch(xieshizi_stage)
    {
        case 1:
        {
            if(r_lose_value<20)
            {
                xieshizi_stage =2;
            }
        }
        break;
        case 2:
        {
            if(l_lose_value>22 && r_lose_value>40)  //前瞻量需要调
            {
                xieshizi_stage =3;
            }
        }
        break;
        case 3:
        {
//            annulus_s1 += Distance_Measure();
            if(annulus_s1 >2000)
            {
                road_type.R_Cross =0;
                annulus_s1 =0;
                xieshizi_stage =1;
                r_guaidain_x =0;
                r_guaidain_y =0;
                l_guaidain_x =0;
                l_guaidain_y =0;
                BUZZER_OFF;
            }
        }
        break;
    }
    //处理
    if(xieshizi_stage ==1 || xieshizi_stage ==3)
    {
        for(uint8 y =MT9V03X_H-1; y>20; y--)
        {
            r_line_x[y] = l_line_x[y] + kuandu_saidao[MT9V03X_H-1 -y];
        }
    }
    else if(xieshizi_stage ==2)
    {
        ;//不做处理
    }
    //        else if(xieshizi_stage ==3)
    //        {
    //            if(l_line_x[MT9V03X_H -1] != 0)//右下拐点存在，取拐点横坐标
    //            {
    //                for(uint8 y=MT9V03X_H -1; y>30; y--)
    //                {
    //                    if(fabs(l_line_x[y] -l_line_x[y+1])<4 && (l_line_x[y]- l_line_x[y-6] > 8))
    //                    {
    //                        l_guaidain_x = l_line_x[y];
    //                        l_guaidain_y = y;
    //                        break;
    //                    }
    //                }
    //            }
    //            else
    //            {
    //                l_guaidain_x = 5;
    //                l_guaidain_y = 60;
    //            }
    //
    //            for(uint8 y = (r_guaidain_y-10); y>10; y--)
    //            {
    //                if(image_01[y][l_guaidain_x] ==0 && image_01[y-1][l_guaidain_x]==0 && image_01[y-2][l_guaidain_x]==0)
    //                {
    //                    l_guaidain_y = y;
    //                    break;
    //                }
    //            }
    //            La_zhixian(MT9V03X_W-1, MT9V03X_H -1, l_guaidain_x, l_guaidain_y, r_line_x);
    //        }

}
/****************************END*****************************************/





/****************************START***************************************/
int16 fork_s1 = 0;
int16 fork_s2 = 0;
//处理三岔
uint8 sancha_stage = 1;//三岔阶段标志位
void Handle_Fork()
{
    //判断在三岔口的位置
    switch(sancha_stage)
    {
        case 1:
            if(RoundaboutGetArc(1, 15) && RoundaboutGetArc(2, 15))
            {
                if(bianxian_guaidian_l >= 55 && bianxian_guaidian_r >= 55)
                {
                    bianxian_guaidian_l =0;
                    bianxian_guaidian_r =0;
                    sancha_stage = 2;
                }
            }
            break;
        case 2:
            Sancha_didian();
//            fork_s1 += Distance_Measure();
            if(fork_s1 >= 2500)
            {
                fork_s1 = 0;
                sancha_y_zhengque =0;
                sancha_stage = 3;
            }
            break;
        case 3:
            if(RoundaboutGetArc(1, 10) && RoundaboutGetArc(2, 10))
            {
                if(bianxian_guaidian_l >= 50 && bianxian_guaidian_r >= 50)//避免车身不稳
                {
                    sancha_stage = 4;
                }
            }
            break;
        case 4:
            Sancha_didian();
//            fork_s1 += Distance_Measure();
            if(fork_s1 >= 4000)
            {
                fork_s1 = 0;
                sancha_y_zhengque =0;
                bianxian_guaidian_l =0;
                bianxian_guaidian_r =0;
                sancha_stage = 5;
            }
            break;
    }

    //处理
    if(sancha_stage == 1)
    {
        ;//无需操作
    }
    else if(sancha_stage == 2)
    {
        if(sancha_y_zhengque > 5)
        {
            if(sancha_y_zhengque > 80)
            {
                sancha_y_zhengque = 57;
            }
//            l_line_x[y] = r_line_x[y] - kuandu_saidao[MT9V03X_H-1 -y];
            La_zhixian(MT9V03X_W -1, MT9V03X_H -1, sancha_x_zhengque, sancha_y_zhengque, r_line_x);//拉右线
        }
    }
    else if(sancha_stage == 3)
    {
        ;//无需操作
    }
    else if(sancha_stage == 4)
    {
        if(sancha_y_zhengque > 5)
        {
            if(sancha_y_zhengque > 80)
            {
                sancha_y_zhengque = 57;
            }
            La_zhixian(MT9V03X_W -1, MT9V03X_H -1, sancha_x_zhengque, sancha_y_zhengque, r_line_x);//拉右线
        }
    }
    else if(sancha_stage == 5)
    {
        BUZZER_OFF;
        road_type.Fork = 0;
        sancha_stage = 1;
    }
}
/****************************END*****************************************/



/****************************START***************************************/
//三岔找V字底点
uint8 sancha_x=0, sancha_x_zhengque=0;
uint8 sancha_y=0, sancha_y_zhengque=0;
void Sancha_didian()
{
    float k1,k2;
    sancha_x=0;
    sancha_y=0;

    if(sancha_y_zhengque<60)
    {
        k1=0.35;k2=0.65;
    }
    else
    {
        k1=0.1;k2=0.9;
    }

    for(uint8 x=k1*MT9V03X_W; x <k2*MT9V03X_W; x++)
    {
        for(uint8 y=MT9V03X_H -1; y>10; y--)
        {
            if(image_01[y][x] ==0 && image_01[y-1][x] ==0 && image_01[y-2][x] ==0)
            {
                sancha_x = x;
                sancha_y = y;
                break;
            }
        }
        if( sancha_y >sancha_y_zhengque)
        {
            sancha_y_zhengque = sancha_y;
            sancha_x_zhengque = sancha_x;
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
int16 cross_s = 0;
//处理十字
void Handle_Cross(void)
{
//    cross_s += Distance_Measure();
    if(cross_s > 2000)
    {
        //        BUZZER_OFF;
        cross_s = 0;
        road_type.Cross = 0;
    }

    Check_Cross_Guaidian(1);
    if(cross_left[0] !=0 && cross_left[1] !=0)     //左侧上下拐点都存在
    {//十字一阶段
        La_zhixian(l_line_x[cross_left[0]], cross_left[0], l_line_x[cross_left[1]], cross_left[1], l_line_x);    //输入两个点的横纵坐标
    }
    else if(cross_left[0] ==0 && cross_left[1] !=0)     //只能搜到左上点（十字中）
    {//十字二阶段
        Regression(1, cross_left[1]-10, cross_left[1]);
        Hua_Xian(1, cross_left[1], MT9V03X_H-3, parameterB, parameterA);
    }

    Check_Cross_Guaidian(2);
    if(cross_right[0] !=0 && cross_right[1] !=0)     //右侧上下拐点都存在
    {//十字一阶段
        La_zhixian(r_line_x[cross_right[0]], cross_right[0], r_line_x[cross_right[1]], cross_right[1], r_line_x);    //输入两个点的横纵坐标
    }
    else if(cross_right[0] ==0 && cross_right[1] !=0)     //只能搜到右上点（十字中）
    {//十字二阶段
        Regression(2, cross_right[1]-10, cross_right[1]);
        Hua_Xian(2, cross_right[1], MT9V03X_H-3, parameterB, parameterA);
    }
//    ips200_show_int(0,270,123,10);
}
/****************************END*****************************************/




/****************************START***************************************/
uint8 cross_left[2]  ={0, 0};  //第一个下标存图像下方的点的y值
uint8 cross_right[2] ={0, 0};
void Check_Cross_Guaidian(uint8 type)  //找十字拐点
{
    cross_left[0] =cross_left[1] =cross_right[0] =cross_right[1] =0;

    if (type ==1)
    {
        if(image_01[MT9V03X_H -1][2] ==0)   //左下拐点存在
        {
            for(uint8 y1 =MT9V03X_H -1; y1>=2; y1--)
            {
                if(fabs(l_line_x[y1] -l_line_x[y1-1])<4 && (l_line_x[y1] -l_line_x[y1-10])>10 && l_line_x[y1-10] ==0)
                {
                    cross_left[0]  =y1;
                    break;
                }
            }

            if(cross_left[0] !=0)   //左下拐点找到了,接着找左上拐点
            {
                for(uint8 y2 =cross_left[0] -1; y2>=2; y2--)
                {
                    if(fabs(l_line_x[y2] -l_line_x[y2-1])<4 && l_line_x[y2] -l_line_x[y2-5]< -10 && l_line_x[y2] ==0)
                    {
                        cross_left[1]  =y2-5 -5;
                        break;
                    }
                }
            }
        }
        else  //左下拐点不存在
        {
            for(uint8 y =MT9V03X_H -1; y>=2; y--)
            {
                if(fabs(l_line_x[y] -l_line_x[y-1])<4 && (l_line_x[y] -l_line_x[y-10]) <-10 && l_line_x[y] ==0)
                {
                    cross_left[0]  =0;
                    cross_left[1]  =y-5 -5;
                    break;
                }
            }
        }
    }
    else if(type ==2)
    {
        if(image_01[MT9V03X_H -1][MT9V03X_W -2] ==0)   //右下拐点存在
        {
            for(uint8 y1 =MT9V03X_H -1; y1>=2; y1--)
            {
                if(fabs(r_line_x[y1] -r_line_x[y1-1])<4 && (r_line_x[y1] -r_line_x[y1-10]) <-10 && r_line_x[y1-10] ==MT9V03X_W -1)
                {
                    cross_right[0]  =y1;
                    break;
                }
            }
            if(cross_right[0] !=0)   //右下拐点找到了,接着找右上拐点
            {
                for(uint8 y2 =cross_right[0] -1; y2>=2; y2--)
                {
                    if(fabs(r_line_x[y2] -r_line_x[y2-1])<4 && (r_line_x[y2] -r_line_x[y2-5]) >10 && r_line_x[y2] ==MT9V03X_W -1)
                    {
                        cross_right[1]  =y2-5 -5;
                        break;
                    }
                }
            }
        }
        else  //右下拐点不存在
        {
            for(uint8 y =MT9V03X_H -1; y>=2; y--)
            {
                if(fabs(r_line_x[y] -r_line_x[y-1])<4 && r_line_x[y] -r_line_x[y-10] >10 && r_line_x[y] ==MT9V03X_W -1)
                {
                    cross_right[0]  =0;
                    cross_right[1]  =y-5 -5;
                    break;
                }
            }
        }
    }
}
/****************************END*****************************************/





/****************************START***************************************/
//最小二乘法计算斜率和截距
float parameterA=0, parameterB=0;
void Regression(uint8 type, uint8 startline, uint8 endline)
{//一左，二右，0中间
    uint8 i = 0;
    uint8 sumlines = endline - startline;
    int16 sumX = 0;
    int16 sumY = 0;
    float averageX = 0;
    float averageY = 0;
    float sumUp = 0;
    float sumDown = 0;

    if (type == 0)               //拟合中线
    {
        for (i = startline; i < endline; i++)
        {
            sumX += i;
            sumY += m_line_x[i];
        }
        if (sumlines != 0)
        {
            averageX = sumX*1.0 / sumlines;     //x的平均值
            averageY = sumY*1.0 / sumlines;     //y的平均值
        }
        for (i = startline; i < endline; i++)
        {
            sumUp += (m_line_x[i] - averageY) * (i - averageX);
            sumDown += (i - averageX) * (i - averageX);
        }
        parameterB = sumUp / sumDown;
        parameterA = averageY - parameterB * averageX;
    }
    else if (type == 1)         //拟合左线
    {
        for (i = startline; i < endline; i++)
        {
            sumX += i;
            sumY += l_line_x[i];
        }
        averageX = sumX*1.0 / sumlines;     //x的平均值
        averageY = sumY*1.0 / sumlines;     //y的平均值
        for (i = startline; i < endline; i++)
        {
            sumUp += (l_line_x[i] - averageY) * (i - averageX);
            sumDown += (i - averageX) * (i - averageX);
        }
        parameterB = sumUp / sumDown;
        parameterA = averageY - parameterB * averageX;
    }
    else if (type == 2)             //拟合右线
    {
        for (i = startline; i < endline; i++)
        {
            sumX += i;
            sumY += r_line_x[i];
        }
        averageX = sumX*1.0 / sumlines;     //x的平均值
        averageY = sumY*1.0 / sumlines;     //y的平均值
        for (i = startline; i < endline; i++)
        {
            sumUp += (r_line_x[i] - averageY) * (i - averageX);
            sumDown += (i - averageX) * (i - averageX);
        }
        parameterB = sumUp / sumDown;
        parameterA = averageY - parameterB * averageX;
    }
}
/****************************END*****************************************/



/****************************START***************************************/
//最小二乘法划线
void Hua_Xian(uint8 type, uint8 startline, uint8 endline, float parameterB, float parameterA)
{//一左，二右
    if (type == 1) //左
    {
        for (uint8 i = startline; i < endline; i++)
        {
            l_line_x[i] = (uint8)(parameterB * i + parameterA);
            if (l_line_x[i] < 0)
            {
                l_line_x[i] = 0;
            }
        }
    }
    else if (type == 2)            //右
    {
        for (int i = startline; i < endline; i++)
        {
            r_line_x[i] = (uint8)(parameterB * i + parameterA);
            if (r_line_x[i] > 187)
            {
                r_line_x[i] = 187;

            }
        }
    }
    else if (type == 0)             //中
    {
        for (int i = startline; i < endline; i++)
        {
            m_line_x[i] = (uint8)((l_line_x[i] / 2 + r_line_x[i] / 2));
            if (m_line_x[i] < 0)
            {
                m_line_x[i] = 0;
            }
            if (m_line_x[i] > 185)
            {
                m_line_x[i] = 185;
            }
        }
    }
}
/****************************END*****************************************/



/****************************START***************************************/
//核心功能：把图像中“车道线”的位置涂黑，方便肉眼观察车道线是否正确提取。
//画边线和中线(液晶画点,如果屏幕显示的图像进行了缩放就不能适用)
void Blacking()
{
    for(height=(MT9V03X_H-1); height>search_line_end; height--)
    {   // 将每一行的车道线部分的像素值置为黑色
        image_01[height][m_line_x[height]]=0x00; // m_line_x[height]当前行车道线的中心位置
        image_01[height][l_line_x[height]]=0x00; // l_line_x[height]表示左车道线的位置
        image_01[height][r_line_x[height]]=0x00; // r_line_x[height]表示右车道线的位置
//        image_01[height][50]=0x00;    // 50列设为黑色
//        image_01[height][120]=0x00;   // 120列设为黑色
    }

		
		
		
		
		
		
		
		
		
		
		
//注释这里
/*=============================================================================================================================*/
//    ips200_show_gray_image(0, 0, image_01[0], MT9V03X_W, MT9V03X_H, MT9V03X_W, MT9V03X_H, 0);
//    // 在摄像头图像下方显示offset变量
//    ips200_show_string(10, MT9V03X_H + 10, "offset:");
//    ips200_show_int(120, MT9V03X_H + 10, offset, 5);
/*=============================================================================================================================*/
}

/****************************END*****************************************/








//****************************偏差计算*******************************//
int16 offset;                    //摄像头处理得到的偏差
//int16 shizi_s1;
//void Calculate_Offset()
//{
//
//    uint16 total_midcourt_line =0;            //计算中线值
//    uint16 mid_value = MT9V03X_W/2 -1 ;       //屏幕中间
//
//    for(uint8 y=74; y<78; y++)                //累加控制行的中线值
//    {
//        m_line_x[y] = (l_line_x[y] + r_line_x[y])/2;
//        total_midcourt_line = total_midcourt_line + m_line_x[y];
//    }
//    offset = (total_midcourt_line - 4*mid_value);
//    if((road_type.Barn_r_in == 1) && (pass_barn == 2))
//    {
//        offset =200;
//    }
//    if((road_type.Barn_l_in == 1) && (pass_barn == 2))
//    {
//        offset =-200;
//    }
//}
/****************************END*****************************************/




/****************************START***************************************/
int16 Sum1;
void HDPJ_lvbo(uint8 data[], uint8 N, uint8 size)
{
    Sum1 = 0;
    for(uint8 j =0; j <size; j++)
    {
        if(j <N /2)
        {
            for(uint8 k =0; k <N; k++)
            {
                Sum1 +=data[j +k];
            }
            data[j] =Sum1 /N;
        }
        else
            if(j <size -N /2)
            {
                for(uint8 k =0; k <N /2; k++)
                {
                    Sum1 +=(data[j +k] +data[j -k]);
                }
                data[j] = Sum1 /N;
            }
            else
            {
                for(uint8 k =0; k <size -j; k++)
                {
                    Sum1 +=data[j +k];
                }
                for(uint8 k =0; k <(N -size +j); k++)
                {
                    Sum1 +=data[j -k];
                }
                data[j] = Sum1 /N;
            }
        Sum1 = 0;
    }
}
/****************************END*****************************************/



/****************************START***************************************/
void Calculate_Offset_1(void)
{
      offset = 0; // 从图像的最底部开始向上遍历，遍历到第11行
    
      for(uint8 y =MT9V03X_H -1; y >=10; y--)    //利用近大远小的权重计算偏差(调试完成)
      {   // 消除一些随机噪声
          m_line_x[y] =1.0*(l_line_x[y] +r_line_x[y])/2;    //这句代码并不是没有用,千万不可以删
      }
      
      // 对 m_line_x 数组进行平均滑动滤波，平滑车道线的中心位置
      HDPJ_lvbo(m_line_x, 20, MT9V03X_H -1);   //平均滑动滤波
      
      // 从图像底部向上遍历，遍历区域是倒数第30行到倒数第40行
      //for(uint8 y =MT9V03X_H -30; y >=MT9V03X_H -40; y--) 
      for(uint8 y =MT9V03X_H -15; y >=MT9V03X_H -25; y--)    //利用近大远小的权重计算偏差(调试完成)
      {   // 根据车道线中心位置和图像中心的偏移量，结合权重数组 offset_quanzhong，计算偏移量
          offset += offset_quanzhong[MT9V03X_H-20 -y] *(m_line_x[y] -MT9V03X_W/2);
      }
      
      offset = offset / 2;
      
}
/****************************END*****************************************/

//找边线拐点
uint8 l_guaidain_x=0, l_guaidain_y=0;
uint8 r_guaidain_x=0, r_guaidain_y=0;
void Bianxian_guaidian(uint8 type, uint8 startline, uint8 endline )
{ //每边只有一个拐点的情况
    l_guaidain_x =0;
    l_guaidain_y =0;
    r_guaidain_x =0;
    r_guaidain_y =0;

    //左边线拐点
    if(type ==1)
    {
        if(l_line_x[MT9V03X_H -1] !=0)         //左下拐点存在
        {
            for(uint8 y=startline; y>endline; y--)
            {
                if(fabs(l_line_x[y] -l_line_x[y+1])<4 && (l_line_x[y] -l_line_x[y-3] >8))
                {
                    l_guaidain_y = y;
                    l_guaidain_x = l_line_x[y];
                    break;
                }
            }
        }
    }

    //右边线拐点
    if(type == 2)
    {
        if(r_line_x[MT9V03X_H -1] !=MT9V03X_W -1)         //右下拐点存在
        {
            for(uint8 y=startline; y>endline; y--)
            {
                if(fabs(r_line_x[y] -r_line_x[y+1]) <4 && (r_line_x[y]- r_line_x[y-3]< -8))    //这个条件要更加严格一点
                {
                    r_guaidain_y = y;
                    r_guaidain_x = r_line_x[y];
                    break;
                }
            }
        }
    }
}
/****************************END*****************************************/



