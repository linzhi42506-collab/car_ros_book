#include "includes.h"
/*
 * 函数名： BSP_Init
 * 描述 ：时钟初始化、硬件初始化
 * 输入 ：无
 * 输出 ：无
 */
void BSP_Init(void)
{
	SystemInit(); /* 配置系统时钟为 72M */
	SysTick_init(); /* 初始化并使能 SysTick 定时器 */
//	LED_GPIO_Config(); /* LED 端口初始化 */
//	Key_GPIO_Config();
}

/*
 * 函数名： SysTick_init
 * 描述 ：配置 SysTick 定时器
 * 输入 ：无
 * 输出 ：无
 */
void SysTick_init(void)
{
	SysTick_Config(SystemCoreClock / 1000); //初始化并使能 SysTick 定时器
}
