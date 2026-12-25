#ifndef __LED_H
#define __LED_H

#include "stm32f10x.h"
#include "ucos_ii.h" 
/* the macro definition to trigger the led on or off
* 1 - off
8. - 0 - on
9. */
#define ON 0
#define OFF 1
#define KEY_ON	0
#define KEY_OFF	1

#define LED2(a)	if (a)	\
					GPIO_SetBits(GPIOE,GPIO_Pin_9);\
					else		\
					GPIO_ResetBits(GPIOE,GPIO_Pin_9)

#define LED3(a)	if (a)	\
					GPIO_SetBits(GPIOE,GPIO_Pin_10);\
					else		\
					GPIO_ResetBits(GPIOE,GPIO_Pin_10)

#define LED4(a)	if (a)	\
					GPIO_SetBits(GPIOE,GPIO_Pin_11);\
					else		\
					GPIO_ResetBits(GPIOE,GPIO_Pin_11)
					
#define LED1(a)	if (a)	\
					GPIO_SetBits(GPIOE,GPIO_Pin_8);\
					else		\
					GPIO_ResetBits(GPIOE,GPIO_Pin_8)

#define	digitalHi(p,i)			{p->BSRR=i;}			//设置为高电平		
#define digitalLo(p,i)			{p->BRR=i;}				//输出低电平
#define digitalToggle(p,i)		{p->ODR ^=i;}			//输出反转状态


/* 定义控制IO的宏 */
#define LED1_TOGGLE		digitalToggle(GPIOE,GPIO_Pin_8)
#define LED1_OFF		digitalHi(GPIOE,GPIO_Pin_8)
#define LED1_ON			digitalLo(GPIOE,GPIO_Pin_8)

#define LED2_TOGGLE		digitalToggle(GPIOE,GPIO_Pin_9)
#define LED2_OFF		digitalHi(GPIOE,GPIO_Pin_9)
#define LED2_ON			digitalLo(GPIOE,GPIO_Pin_9)

#define LED3_TOGGLE		digitalToggle(GPIOE,GPIO_Pin_10)
#define LED3_OFF		digitalHi(GPIOE,GPIO_Pin_10)
#define LED3_ON			digitalLo(GPIOE,GPIO_Pin_10)

#define LED4_TOGGLE		digitalToggle(GPIOE,GPIO_Pin_11)
#define LED4_OFF		digitalHi(GPIOE,GPIO_Pin_11)
#define LED4_ON			digitalLo(GPIOE,GPIO_Pin_11)

#define BUZZER_TOGGLE		digitalToggle(GPIOE,GPIO_Pin_6)
#define BUZZER_OFF		digitalLo(GPIOE,GPIO_Pin_6)
#define BUZZER_ON			digitalHi(GPIOE,GPIO_Pin_6)

void Encoder_GPIO_Config(void);
void LED_GPIO_Config(void);
void PS2_GPIO_Config(void);
void Buzzer_GPIO_Config(void);
void Buzzer_Open_Config(void);
void Buzzer_Close_Config(void);
void Buzzer_Toggle_Config(void);
void Key1_GPIO_Config(void);
void Key2_GPIO_Config(void);
void Key3_GPIO_Config(void);
void Key_GPIO_Config(void);
void Red_GPIO_Config(void);

uint8_t Key_Scan(GPIO_TypeDef* GPIOx,u16 GPIO_Pin,uint8_t Down_state);

#endif /* __LED_H */
