#ifndef _RUNCAR_H_
#define _RUNCAR_H_
#include "ucos_ii.h"
#include <math.h>
#define PI 3.1415926535
#define  OK         0xFF
#define  ERROR      0
#include "sys.h"
//浮点数与HEX快速获取
typedef	union{
		float fv;
		uint8_t cv[4];
}float_union;
typedef	struct{

		float_union		value;//线速度x
		
}comvalue;
//接收数据结构
typedef	struct{

		float_union		linear_vx;//线速度x
		float_union		linear_vy;//线速度y
		float_union		angular_v;//角速度
		
}rcv_data;

//发送数据结构
typedef	struct{
		
		float_union	x_pos;//x方向坐标
		float_union	y_pos;//y方向坐标
		float_union	x_v;//x方向速度
		float_union	y_v;//y方向速度
		float_union	angular_v;//角速度
		float_union	pose_angular;//角度
	
}send_data;

typedef	struct{
		
		float_union	x_a;//x方向加速度
		float_union	y_a;//y方向加速度
		float_union	z_a;//z方向加速度
		float_union	x_g;//x方向陀螺仪
		float_union	y_g;//y方向陀螺仪
		float_union	z_g;//z方向陀螺仪
		float_union	x_m;//x方向磁力计
		float_union	y_m;//y方向磁力计
		float_union	z_m;//z方向磁力计
}send_imu_data;

void Moto_PwmRflash1(int16_t MOTO4_PWM);
typedef  struct pid{
    float SetSpeed;            //?????
    float ActualSpeed;        //?????
    float err;                //?????
    float err_last;            //????????
    float Kp,Ki,Kd;            //????????????
    float voltage;          //?????(????????)
    float integral;            //?????
}PID;
void PID_realize1(float aim_speed,float ActualSpeed);
void PID_init(void);
void Straight_run(void);
void left_angel_run(void) ;
void right_angel_run(void);
void left_run(void)	 ;
void right_run(void);
void left_q_run(void);
void right_q_run(void);
void stop(void);
int8u move(int16u);
void goback(void);
float getVx(int angle,float vel);
float getVy(int angle,float vel);
float getWantSped1(float vx,float vy);
float getWantSped2(float vx,float vy);
float getWantSped3(float vx,float vy);
float getWantSped4(float vx,float vy);
#endif



