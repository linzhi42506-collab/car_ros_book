#ifndef __PWM_OUTPUT_H
#define	__PWM_OUTPUT_H

#include "stm32f10x.h"

 void TIM2_PWM_Init(void);
 void	TIM2_GPIO_Config(void);
 void TIM2_Mode_Config(void);
 void PWM_GPIO_Init(void);
 
 void TIM1_PWM_Init(void);
 
 void TIM4_PWM_Init(void);
 void TIM4_Mode_Config(void);
 void TIM3_PWM_Init(void);
 void TIM3_Mode_Config(void);
 void TIM_PWM_Init(void);
 void TIMN_GPIO_Config(void);
 void TIMN_Mode_Config(void);

#endif /* __PWM_OUTPUT_H */

