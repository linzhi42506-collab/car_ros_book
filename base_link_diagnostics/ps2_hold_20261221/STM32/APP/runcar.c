
#include "stm32f10x.h"

#include "bsp_pwm_output.h"
#include "bsp_usart1.h"
//#include "TIM2.h"
#include "runcar.h"

/* PWM信号电平跳变值 */
u16 CCR1_Val = 500;
u16 CCR2_Val = 500;
u16 CCR3_Val = 500;
u16 CCR4_Val = 500;

float getVx(int angle,float vel)
{
    float vx = 0;
    float temAngle = 0;
    if(angle >= 0 && angle <= 90)
    {
        temAngle = ((float)(90-angle))*PI/180.0;
        vx = vel * cos(temAngle);
    } else if(angle > 90 && angle <= 180)
    {
        temAngle = ((float)(angle-90))*PI/180.0;
        vx = vel * cos(temAngle);
    } else if(angle > 180 && angle <= 270)
    {
        temAngle = ((float)(270-angle))*PI/180.0;
        vx = -(vel * cos(temAngle));
    } else if(angle > 270 && angle < 360)
    {
        temAngle = ((float)(angle-270))*PI/180.0;
        vx = -(vel * cos(temAngle));
    }
    return vx;
}

float getVy(int angle,float vel)
{
    float vy = 0;
    float temAngle = 0;
    if(angle >= 0 && angle <= 90)
    {
        temAngle = ((float)(angle))*PI/180.0;
        vy = vel * cos(temAngle);
    } else if(angle > 90 && angle <= 180)
    {
        temAngle = ((float)(180-angle))*PI/180.0;
        vy = -(vel * cos(temAngle));
    } else if(angle > 180 && angle <= 270)
    {
        temAngle = ((float)(angle-180))*PI/180.0;
        vy = -(vel * cos(temAngle));
    } else if(angle > 270 && angle < 360)
    {
        temAngle = ((float)(360-angle))*PI/180.0;
        vy = vel * cos(temAngle);
    }
    return vy;
}

float getWantSped1(float vx,float vy)
{
    float vel;
    vel = vy - vx;
    return vel;
}

float getWantSped2(float vx,float vy)
{
    float vel;
    vel = vy + vx;
    return vel;
}

float getWantSped3(float vx,float vy)
{
    float vel;
    vel = vy - vx;
    return vel;
}

float getWantSped4(float vx,float vy)
{
    float vel;
    vel = vy + vx;
    return vel;
}
int8u move(int16u Direction)
{
    if(Direction == 0)
    {
        Straight_run();
    } else if(Direction == 90)
    {
        right_run();
    } else if(Direction == 180)
    {
        goback();
    } else if(Direction == 270)
    {
        left_run();
    } else if(Direction == 0xffff)
    {
        stop();
    } else if(Direction == 360)
    {
        left_angel_run();
    } else if(Direction == 361)
    {
        right_angel_run();
    } else
    {
        return ERROR;
    }
    return OK;
}
void Straight_run(void)
{
    TIM1->CCR3=10000;
    TIM1->CCR4=0;
    TIM1->CCR1=0;
    TIM1->CCR2=10000;

    TIM3->CCR1=0;
    TIM3->CCR2=10000;
    TIM3->CCR3=1300;
    TIM3->CCR4=0;
}
void left_angel_run(void)
{
    TIM1->CCR3=1000;
    TIM1->CCR4=0;
    TIM1->CCR1=1000;
    TIM1->CCR2=0;

    TIM3->CCR1=1000;
    TIM3->CCR2=0;
    TIM3->CCR3=1000;
    TIM3->CCR4=0;
}
void right_angel_run(void)
{
    TIM1->CCR3=0;
    TIM1->CCR4=1000;
    TIM1->CCR1=0;
    TIM1->CCR2=1000;

    TIM3->CCR1=0;
    TIM3->CCR2=1000;
    TIM3->CCR3=0;
    TIM3->CCR4=1000;
}
void left_run(void)
{
    TIM1->CCR3=1000;
    TIM1->CCR4=0;
    TIM1->CCR1=1000;
    TIM1->CCR2=0;

    TIM3->CCR1=0;
    TIM3->CCR2=1000;
    TIM3->CCR3=0;
    TIM3->CCR4=1000;
}
void right_run(void)
{
    TIM1->CCR3=0;
    TIM1->CCR4=1000;
    TIM1->CCR1=0;
    TIM1->CCR2=1000;

    TIM3->CCR1=1000;
    TIM3->CCR2=0;
    TIM3->CCR3=1000;
    TIM3->CCR4=0;
}
void stop(void)
{
    TIM1->CCR3=0;
    TIM1->CCR4=0;
    TIM1->CCR1=0;
    TIM1->CCR2=0;

    TIM3->CCR1=0;
    TIM3->CCR2=0;
    TIM3->CCR3=0;
    TIM3->CCR4=0;
}

void right_q_run()
{
    GPIO_ResetBits(GPIOB,GPIO_Pin_4);
    GPIO_SetBits(GPIOB,GPIO_Pin_5);
    GPIO_SetBits(GPIOB,GPIO_Pin_6);
    GPIO_ResetBits(GPIOB,GPIO_Pin_7);


    GPIO_ResetBits(GPIOE,GPIO_Pin_2);
    GPIO_SetBits(GPIOE,GPIO_Pin_3);
    GPIO_SetBits(GPIOE,GPIO_Pin_4);
    GPIO_ResetBits(GPIOE,GPIO_Pin_5);
    //OSTimeDlyHMSM(0, 0, 0,10);
}
void left_q_run()
{

    GPIO_ResetBits(GPIOB,GPIO_Pin_4);
    GPIO_SetBits(GPIOB,GPIO_Pin_5);
    GPIO_SetBits(GPIOB,GPIO_Pin_6);
    GPIO_ResetBits(GPIOB,GPIO_Pin_7);


    GPIO_ResetBits(GPIOE,GPIO_Pin_2);
    GPIO_SetBits(GPIOE,GPIO_Pin_3);
    GPIO_SetBits(GPIOE,GPIO_Pin_4);
    GPIO_ResetBits(GPIOE,GPIO_Pin_5);
    //OSTimeDlyHMSM(0, 0, 0,10);
}

void goback(void)
{
    TIM1->CCR3=0;
    TIM1->CCR4=1000;
    TIM1->CCR1=1000;
    TIM1->CCR2=0;

    TIM3->CCR1=1000;
    TIM3->CCR2=0;
    TIM3->CCR3=0;
    TIM3->CCR4=1000;
}
