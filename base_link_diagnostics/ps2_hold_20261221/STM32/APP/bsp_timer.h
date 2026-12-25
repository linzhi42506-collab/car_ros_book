#ifndef __BSP_TIMER_H_
#define __BSP_TIMER_H_
#include "ucos_ii.h" 
/********************************************************************************************************/
typedef struct
	{
		float M1Lneth;   //电机1行驶距离
		float M2Lneth;  //电机2行驶距离
		float M3Lneth;  //电机3行驶距离
		float M4Lneth;  //电机4行驶距离
		int M1count; //电机1正交编码计数
		int M2count; //电机2正交编码计数
		int M3count; //电机3正交编码计数
		int M4count; //电机4正交编码计数
		int8u M1Direction; //电机1方向 0反向 1正向
		int8u M2Direction; //电机2方向 0反向 1正向
		int8u M3Direction; //电机3方向 0反向 1正向
		int8u M4Direction; //电机4方向 0反向 1正向
		float M1_rev;  //电机1实际转速
		float M2_rev;	 //电机2实际转速
		float M3_rev;  //电机3实际转速
		float M4_rev;  //电机4实际转速
		float M1speed; //电机1行驶速度
		float M2speed;//电机2行驶速度
		float M3speed;//电机3行驶速度
		float M4speed;//电机4行驶速度
	}_encoder;
extern int16u Timer2_count;

void BSP_TIMER6_Init(int16u ms);

/********************************************************************************************************/
#endif//__BSP_TIMER_H_
