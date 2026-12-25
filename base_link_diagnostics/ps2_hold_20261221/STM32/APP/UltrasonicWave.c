/******************** (C) COPYRIGHT 2012 WildFire Team **************************
 * 文件名  : UltrasonicWave.c
 * 描述    ：超声波测距模块，UltrasonicWave_Configuration（）函数
             初始化超声模块，UltrasonicWave_StartMeasure（）函数
			 启动测距，并将测得的数据通过串口1打印出来
 * 实验平台：野火STM32开发板
 * 硬件连接：------------------
 *          | PC8  - TRIG      |
 *          | PC9  - ECHO      |
 *           ------------------
 * 库版本  ：ST3.5.0
 *
 * 作者    ：wildfire team
 * 论坛    ：http://www.amobbs.com/forum-1008-1.html
 * 淘宝    ：http://firestm32.taobao.com
*********************************************************************************/
#include "UltrasonicWave.h"
#include "bsp_usart1.h"
#include "TIM2.h"

#define	TRIG_PORT      GPIOA		//TRIG       
#define	ECHO_PORT      GPIOA		//ECHO 
#define	TRIG_PIN       GPIO_Pin_11   //TRIG       
#define	ECHO_PIN       GPIO_Pin_10	//ECHO   
#define	TRIG_PIN2       GPIO_Pin_9   //TRIG       
#define	ECHO_PIN2       GPIO_Pin_8	//ECHO 
int UltrasonicWave_Distance;      //计算出的距离
/*
 * 函数名：DelayTime_us
 * 描述  ：1us延时函数
 * 输入  ：Time   	延时的时间 US
 * 输出  ：无
 */
void DelayTime_us(int Time)
{
    unsigned char i;
    for ( ; Time>0; Time--)
        for ( i = 0; i < 72; i++ );
}

/*
 * 函数名：UltrasonicWave_Configuration
 * 描述  ：超声波模块的初始化
 * 输入  ：无
 * 输出  ：无
 */
void UltrasonicWave_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = TRIG_PIN;					 //PC8接TRIG
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;		     //设为推挽输出模式
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(TRIG_PORT, &GPIO_InitStructure);	                 //初始化外设GPIO

    GPIO_InitStructure.GPIO_Pin = ECHO_PIN;				     //PC9接ECH0
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;		 //设为输入
    GPIO_Init(ECHO_PORT,&GPIO_InitStructure);						 //初始化GPIOA
	
		GPIO_InitStructure.GPIO_Pin = TRIG_PIN2;					 //PC8接TRIG
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;		     //设为推挽输出模式
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(TRIG_PORT, &GPIO_InitStructure);	                 //初始化外设GPIO

    GPIO_InitStructure.GPIO_Pin = ECHO_PIN2;				     //PC9接ECH0
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;		 //设为输入
    GPIO_Init(ECHO_PORT,&GPIO_InitStructure);						 //初始化GPIOA
}

/*
 * 函数名：UltrasonicWave_CalculateTime
 * 描述  ：计算距离
 * 输入  ：无
 * 输出  ：无
 */
float UltrasonicWave_CalculateTime(void)
{
    return (float)TIM_GetCounter(TIM5);
}

/*
 * 函数名：UltrasonicWave_StartMeasure
 * 描述  ：开始测距，发送一个>10us的脉冲，然后测量返回的高电平时间
 * 输入  ：无
 * 输出  ：无
 */
int UltrasonicWave_StartMeasure(void)
{
		float dis  =0;
    GPIO_SetBits(TRIG_PORT,TRIG_PIN); 		  //送>10US的高电平
    DelayTime_us(30);		                      //延时20US
    GPIO_ResetBits(TRIG_PORT,TRIG_PIN);

    while(!GPIO_ReadInputDataBit(ECHO_PORT,ECHO_PIN))	 ;            //等待高电平
   
		TIM_Cmd(TIM5, ENABLE);  
    while(GPIO_ReadInputDataBit(ECHO_PORT,ECHO_PIN))  ;               //等待低电平
    		//等待低电平
		TIM_Cmd(TIM5, DISABLE);			                                 //定时器2失能
    dis = UltrasonicWave_CalculateTime();									 //计算距离
    TIM_SetCounter(TIM5,0);
    UltrasonicWave_Distance=dis;

    return 	UltrasonicWave_Distance;
}

int UltrasonicWave_StartMeasure2(void)
{
		unsigned int i = 0;
			float dis  =0;

    GPIO_SetBits(TRIG_PORT,TRIG_PIN2); 		  //送>10US的高电平
    DelayTime_us(20);		                      //延时20US
    GPIO_ResetBits(TRIG_PORT,TRIG_PIN2);
		
    while(!GPIO_ReadInputDataBit(ECHO_PORT,ECHO_PIN2))
		{
				i++;
				if(i>1000)
				{
					return 	-1;
				}
		}			//等待高电平
    TIM_Cmd(TIM5, ENABLE);   
		i = 0;		
    while(GPIO_ReadInputDataBit(ECHO_PORT,ECHO_PIN2))
		{
			i++;
				if(i>655000)
				{
					TIM_Cmd(TIM5, DISABLE);		
					TIM_SetCounter(TIM5,0);		
					return 	-2;
				}
		}			//等待低电平
    TIM_Cmd(TIM5, DISABLE);			                                 //定时器2失能
    dis = UltrasonicWave_CalculateTime();									 //计算距离
    TIM_SetCounter(TIM5,0);
    UltrasonicWave_Distance=dis*340/2;
	
    return 	UltrasonicWave_Distance;

}
/******************* (C) COPYRIGHT 2012 WildFire Team *****END OF FILE************/
