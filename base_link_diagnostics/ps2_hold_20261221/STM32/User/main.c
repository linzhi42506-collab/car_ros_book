/**
  ******************************************************************************
  * @file    main.c
  * @author  chenshudong
  * @version V3.5.0
  * @date    08-April-2011
  * @brief   Main program body
  ******************************************************************************
  * @attention
  *
  * THE PRESENT FIRMWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
  * WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE
  * TIME. AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY
  * DIRECT, INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING
  * FROM THE CONTENT OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE
  * CODING INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
  *
  * <h2><center>&copy; COPYRIGHT 2011 STMicroelectronics</center></h2>
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "includes.h"
extern void TIM1_PWM_Init(void);
__align(8) static OS_STK startup_task_stk[STARTUP_TASK_STK_SIZE]; //定义栈

int main(void)
{
    //                                                                                   BSP_SHOCK_INIT();
    //                                                                                   BSP_Init();
    delay_init();       	//延时初始化
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); //中断分组配置
		
    OSInit();
		TIM1_PWM_Init();	 //需要在串口前初始化	定时器1初始化,4个通道PWM控制电机1和电机2 引脚为PA8 PA9 PA10 PA11
    LED_GPIO_Config(); /* LED 端口初始化 PE8 PE9 PE10 PE11*/
		PS2_GPIO_Config(); //PS2引脚初始化 PB12 PB13 PB14 PB15
    Key_GPIO_Config(); //按键初始化  中断 PD10 PE14 PD11
    Buzzer_GPIO_Config();  //蜂鸣器引脚初始化 PE6
    Red_GPIO_Config();   //红外避障引脚初始化 PC4 PC5 PE7																																						//

	  //	                                                                                  EnableInterrupts();
		//	                                                                                  I2C_Configuration();
		//                                                                                    I2C_GPIO_Config();
		//                                                                                   	Init_MPU9250();
		//                                                                                    TIM5_Configuration();
		//                                                                                    UltrasonicWave_Configuration();
		
		Hcsr04Init(); //超声波初始化，使用定时器7进行定时 PE2 PE3 PE4 PE5 
    BSP_UART_Init(UART4,115200); //串口4初始化
    BSP_UART_Init(USART2,115200);  //串口2初始化
    BSP_UART_Init(USART3,115200); //串口3初始化
    BSP_UART_Init(UART5,115200); //串口5初始化
	
		OSTaskCreateExt((void (*)(void *))Task_Start,  
                                    (void *)0,
                                    (OS_STK *)&startup_task_stk[STARTUP_TASK_STK_SIZE - 1],
                                    (INT8U)STARTUP_TASK_PRIO,
                                    (INT16U)STARTUP_TASK_PRIO,
                                    (OS_STK *)&startup_task_stk[0],
                                    (INT32U) STARTUP_TASK_STK_SIZE,
                                    (void*)0,
                                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
		
    OSStart();

    return 0;
}
/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
