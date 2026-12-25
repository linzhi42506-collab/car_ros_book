/**
  ******************************************************************************
  * @file    bsp_led.c
  * @author  lijinnan
  * @version V1.0
  * @date    2015-01-18
  * @brief   测试led
  ******************************************************************************
  * @attention
  *
  * 实验平台:cyb-bot-smartcar-3
  * 网址    :http://www.cyb-bot.com/
  *
  ******************************************************************************
  */ 
	
  
#include "read_red.h"   

 /**
  * @brief  初始化控制LED的IO
  * @param  无
  * @retval 无
  */
void Read_Red_GPIO_Config(void)
{		
		/*定义一个GPIO_InitTypeDef类型的结构体*/
		GPIO_InitTypeDef GPIO_InitStructure;

		/*开启LED的外设时钟*/
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE); 

		/*选择要控制的GPIOB引脚*/															   
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;//E0	

		/*设置引脚模式为通用推挽输出*/
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;   


		/*调用库函数，初始化GPIOB0*/
		
		GPIO_Init(GPIOE, &GPIO_InitStructure);	 
		
	  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;	 //E1
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);	
		/*选择要控制的引脚*/															   
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;	//2
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);  

		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3; //3
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);	
		
	  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;	//4
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);	
		/*选择要控制的引脚*/															   
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;//5
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);  

		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6; //6
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);	
	
	  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;	//7
	
		GPIO_Init(GPIOE, &GPIO_InitStructure);	

}
void Reed_Switch_GPIO_Config(void)
{		
		/*定义一个GPIO_InitTypeDef类型的结构体*/
		GPIO_InitTypeDef GPIO_InitStructure;

		/*开启LED的外设时钟*/
		RCC_APB2PeriphClockCmd( RCC_APB2Periph_GPIOB , ENABLE); 

		/*选择要控制的GPIOB引脚*/															   
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;	

		/*设置引脚模式为通用推挽输出*/
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;   


		/*调用库函数，初始化GPIOB0*/
		GPIO_Init(GPIOB, &GPIO_InitStructure);	 //E0

}
/*********************************************END OF FILE**********************/
