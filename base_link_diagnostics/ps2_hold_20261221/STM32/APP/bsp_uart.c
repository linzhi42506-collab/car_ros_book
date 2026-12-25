#include "stm32f10x.h"
#include "os_cpu.h"
#include "BSP.h"
#include "bsp_uart.h"


int32s  UART1SendBuf[UART1_SEND_QUEUE_LENGTH/sizeof(int32s)];
int32s  UART1RecvBuf[UART1_RECV_QUEUE_LENGTH/sizeof(int32s)];

int32s  UART2SendBuf[UART2_SEND_QUEUE_LENGTH/sizeof(int32s)];
int32s  UART2RecvBuf[UART2_RECV_QUEUE_LENGTH/sizeof(int32s)];

int32s  UART3SendBuf[UART3_SEND_QUEUE_LENGTH/sizeof(int32s)];
int32s  UART3RecvBuf[UART3_RECV_QUEUE_LENGTH/sizeof(int32s)];

int32s  UART5SendBuf[UART5_SEND_QUEUE_LENGTH/sizeof(int32s)];
int32s  UART5RecvBuf[UART5_RECV_QUEUE_LENGTH/sizeof(int32s)];

int32s  UART4SendBuf[UART4_SEND_QUEUE_LENGTH/sizeof(int32s)];
int32s  UART4RecvBuf[UART4_RECV_QUEUE_LENGTH/sizeof(int32s)];

int8u   UART1_TXEN_flag = 0;	   //发送中断标志位关闭
int8u   UART2_TXEN_flag = 0;	   //发送中断标志位关闭
int8u   UART3_TXEN_flag = 0;	   //发送中断标志位关闭
int8u   UART5_TXEN_flag = 0;
int8u   UART4_TXEN_flag = 0;
int8u   SKOCK_flag = 0;
/********************************************************************************************************
**函数信息 ：UartWriteFull
**功能描述 ：UART数据队列写满处理程序
**输入参数 ：Buf:指向数据队列
**           Data:将要入队的数据
**输出参数 ：TRUE  :成功
**           FALSE:失败
**调用提示 ：
********************************************************************************************************/
int8u UartWriteFull(DataQueue *Buf, QUEUE_DATA_TYPE Data)
{
    QUEUE_DATA_TYPE temp;

    QueueRead(&temp,(void *)Buf);                   /*数据队列满，将最先接收的数据覆盖*/

    return QueueWrite((void *)Buf, Data);           /* 数据重新入队 */
}
/*********************************************************************************************************
**函数信息 ：QueueWriteStr
** 功能描述: 向指定的数据队列写入字符串
** 输  　入: Data:要写入的数据的指针
** 输　  出: 无
** 全局变量: 无
** 调用模块: QueueWrite
********************************************************************************************************/
void QueueWriteStr(void *buf, char *str, unsigned char n)
{
    while((n--) != 0)
    {
        QueueWrite(buf, *str);      /* 数据入队 */
        str++;
    }
}
/********************************************************************************************************
**函数信息 ：void BSP_UART1_Init(void)
**功能描述 ：UART1初始化函数
**输入参数 ：u32 bps:串口波特率
**输出参数 ：无
**调用提示 ：
********************************************************************************************************/
void BSP_UART_Init(USART_TypeDef* USARTX, int32u BPS)
{
    GPIO_InitTypeDef         GPIO_InitStructure;
    NVIC_InitTypeDef         NVIC_InitStructure;
    USART_InitTypeDef        USART_InitStructure;
    USART_ClockInitTypeDef   USART_ClockInitStructure;
    if(USARTX == UART5)
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);

        /* USART1 GPIO config */
        /* Configure USART1 Tx (PA.09) as alternate function push-pull */
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(GPIOC, &GPIO_InitStructure);

        /* Configure USART1 Rx (PA.10) as input floating */
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
        GPIO_Init(GPIOD, &GPIO_InitStructure);
    }
    if(USARTX == USART1)	//PA9,PA10
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
        GPIO_StructInit(&GPIO_InitStructure);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;		   //推挽输出,UART1-TX
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(GPIOA, &GPIO_InitStructure);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;  //浮空输入,UART1-RX
        GPIO_Init(GPIOA, &GPIO_InitStructure);
    }
		if(USARTX == USART2)	//PA9,PA10
    {
			  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
				GPIO_PinRemapConfig(GPIO_Remap_USART2,ENABLE);
			
        GPIO_StructInit(&GPIO_InitStructure);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;		   //推挽输出,UART2-TX
        GPIO_Init(GPIOD, &GPIO_InitStructure);

        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;  //浮空输入,UART2-RX
        GPIO_Init(GPIOD, &GPIO_InitStructure);
    }
    if(USARTX == USART3) 	//
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD|RCC_APB2Periph_AFIO, ENABLE); //remap时钟|RCC_APB2Periph_AFIO
				RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);//这里要分开打开
				GPIO_PinRemapConfig(GPIO_FullRemap_USART3,ENABLE);
        GPIO_StructInit(&GPIO_InitStructure);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;		   //推挽输出,UART2-TX
        GPIO_Init(GPIOD, &GPIO_InitStructure);

        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;  //浮空输入,UART2-RX
        GPIO_Init(GPIOD, &GPIO_InitStructure);
    }
    if(USARTX==UART4)
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
        GPIO_StructInit(&GPIO_InitStructure);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
        //GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(GPIOC, &GPIO_InitStructure);

        /* Configure USART1 Rx (PA.10) as input floating */
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
        GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
        GPIO_Init(GPIOC, &GPIO_InitStructure);
    }
    USART_InitStructure.USART_BaudRate = BPS;			 //设置波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	   //串口配置初始化

    USART_ClockInitStructure.USART_Clock = USART_Clock_Disable;
    USART_ClockInitStructure.USART_CPOL = USART_CPOL_Low;
    USART_ClockInitStructure.USART_CPHA = USART_CPHA_2Edge;
    USART_ClockInitStructure.USART_LastBit = USART_LastBit_Disable;
    USART_ClockInit(USARTX, &USART_ClockInitStructure);		  //串口时钟初始化

    USART_Init(USARTX, &USART_InitStructure);

    USART_Cmd(USARTX, ENABLE);							   //使能串口

    USART_ITConfig(USARTX,USART_IT_RXNE,ENABLE);		   //接收中断使能
    USART_ClearFlag(USARTX, USART_FLAG_TC);

    if(USARTX==USART1)
    {   //创建UART1发送数据队列
        QueueCreate((void *)UART1SendBuf, sizeof(UART1SendBuf), NULL, (int8u (*)())UartWriteFull);
        //创建UART1接收数据队列
        QueueCreate((void *)UART1RecvBuf, sizeof(UART1RecvBuf), NULL, (int8u (*)())UartWriteFull);
        //UART1中断配置
        NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
        NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
        NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    }
	
		if(USARTX==USART2)
    {   //创建UART1发送数据队列
        QueueCreate((void *)UART2SendBuf, sizeof(UART2SendBuf), NULL, (int8u (*)())UartWriteFull);
        //创建UART1接收数据队列
        QueueCreate((void *)UART2RecvBuf, sizeof(UART2RecvBuf), NULL, (int8u (*)())UartWriteFull);
        //UART1中断配置
        NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
        NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
        NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    }
		
    if(USARTX==USART3)
    {   //创建UART2发送数据队列
        QueueCreate((void *)UART3SendBuf, sizeof(UART3SendBuf), NULL, (int8u (*)())UartWriteFull);
        //创建UART2接收数据队列
        QueueCreate((void *)UART3RecvBuf, sizeof(UART3RecvBuf), NULL, (int8u (*)())UartWriteFull);
        //UART2中断配置
        NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
        NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
        NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    }
    if(USARTX==UART5)
    {   //创建UART1发送数据队列
        QueueCreate((void *)UART5SendBuf, sizeof(UART5SendBuf), NULL, (int8u (*)())UartWriteFull);
        //创建UART1接收数据队列
        QueueCreate((void *)UART5RecvBuf, sizeof(UART5RecvBuf), NULL, (int8u (*)())UartWriteFull);
        //UART1中断配置
        NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
        NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
        NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    }
    if(USARTX==UART4)
    {   //创建UART1发送数据队列
        QueueCreate((void *)UART4SendBuf, sizeof(UART4SendBuf), NULL, (int8u (*)())UartWriteFull);
        //创建UART1接收数据队列
        QueueCreate((void *)UART4RecvBuf, sizeof(UART4RecvBuf), NULL, (int8u (*)())UartWriteFull);
        //UART1中断配置
        NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
        NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
        NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    }
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}


/********************************************************************************************************
**函数信息 ：void USART1_IRQHandler(void)
**功能描述 ：USART1中断服务函数
**输入参数 ：无
**输出参数 ：无
**调用提示 ：
********************************************************************************************************/
void USART1_IRQHandler(void)
{
    int8u queue_read_buf;
    OS_CPU_SR  cpu_sr;
    OS_ENTER_CRITICAL();                         /* Tell uC/OS-II that we are starting an ISR          */
    OSIntNesting++;
    OS_EXIT_CRITICAL();

    if(USART_GetITStatus(USART1,USART_IT_RXNE)==SET)   	//接收中断
    {
        USART_ClearITPendingBit(USART1,USART_IT_RXNE);
        //QueueWriteStr(UART3SendBuf,"cut11!");
        QueueWrite((void *)UART1RecvBuf, USART_ReceiveData(USART1));	//串口1数据进入接收数据队列
    }

    if(USART_GetITStatus(USART1,USART_IT_TXE)==SET)		//发送空中断
    {
        if(QueueRead(&queue_read_buf, UART1SendBuf) == QUEUE_OK)	     //判断串口1发送数据队列是否有有效数据
        {
            USART_SendData(USART1, queue_read_buf);
        }
        else
        {
            USART_ITConfig(USART1,USART_IT_TXE,DISABLE);		        //发送队列空，关发送中断
            UART1_TXEN_flag = 0;
        }
    }

    if(USART_GetFlagStatus(USART1,USART_FLAG_ORE)==SET)	  	//溢出处理
    {
        USART_ClearFlag(USART1,USART_FLAG_ORE);	            //清除ORE
        USART_ReceiveData(USART1);				            //读DR
    }
    OSIntExit();                                 /* Tell uC/OS-II that we are leaving the ISR          */
}


/********************************************************************************************************
**函数信息 ：void USART2_IRQHandler(void)
**功能描述 ：USART2中断服务函数
**输入参数 ：无
**输出参数 ：无
**调用提示 ：
********************************************************************************************************/
void USART2_IRQHandler(void)
{
    int8u queue_read_buf;
    OS_CPU_SR  cpu_sr;
    OS_ENTER_CRITICAL();                         /* Tell uC/OS-II that we are starting an ISR          */
    OSIntNesting++;
    OS_EXIT_CRITICAL();

    if(USART_GetITStatus(USART2,USART_IT_RXNE)==SET)   	//接收中断
    {
        USART_ClearITPendingBit(USART2,USART_IT_RXNE);
        QueueWrite((void *)UART2RecvBuf, USART_ReceiveData(USART2));	//串口1数据进入接收数据队列
    }

    if(USART_GetITStatus(USART2,USART_IT_TXE)==SET)		//发送空中断
    {
        if(QueueRead(&queue_read_buf, UART2SendBuf) == QUEUE_OK)	     //判断串口1发送数据队列是否有有效数据
        {
            USART_SendData(USART2, queue_read_buf);
        }
        else
        {
            USART_ITConfig(USART2,USART_IT_TXE,DISABLE);		        //发送队列空，关发送中断
            UART2_TXEN_flag = 0;
        }
    }

    if(USART_GetFlagStatus(USART2,USART_FLAG_ORE)==SET)	  	//溢出处理
    {
        USART_ClearFlag(USART2,USART_FLAG_ORE);	            //清除ORE
        USART_ReceiveData(USART2);				            //读DR
    }
    OSIntExit();                                 /* Tell uC/OS-II that we are leaving the ISR          */
}
/********************************************************************************************************
**函数信息 ：void USART1_IRQHandler(void)
**功能描述 ：USART3中断服务函数
**输入参数 ：无
**输出参数 ：无
**调用提示 ：
********************************************************************************************************/
void USART3_IRQHandler(void)
{
    int8u queue_read_buf;
    OS_CPU_SR  cpu_sr;
    OS_ENTER_CRITICAL();                         /* Tell uC/OS-II that we are starting an ISR          */
    OSIntNesting++;
    OS_EXIT_CRITICAL();

    if(USART_GetITStatus(USART3,USART_IT_RXNE)==SET)   	//接收中断
    {
        USART_ClearITPendingBit(USART3,USART_IT_RXNE);
        //QueueWriteStr(UART3SendBuf,"cut3!");
        QueueWrite((void *)UART3RecvBuf, USART_ReceiveData(USART3));	//串口2数据进入接收数据队列
    }

    if(USART_GetITStatus(USART3,USART_IT_TXE)==SET)		//发送空中断
    {
        if(QueueRead(&queue_read_buf, UART3SendBuf) == QUEUE_OK)	     //判断串口2发送数据队列是否有有效数据
        {
            USART_SendData(USART3, queue_read_buf);
        }
        else
        {
            USART_ITConfig(USART3,USART_IT_TXE,DISABLE);		        //发送队列空，关发送中断
            UART3_TXEN_flag = 0;
        }
    }

    if(USART_GetFlagStatus(USART3,USART_FLAG_ORE)==SET)	  	//溢出处理
    {
        USART_ClearFlag(USART3,USART_FLAG_ORE);	            //清除ORE
        USART_ReceiveData(USART3);				            //读DR
    }
    OSIntExit();                                 /* Tell uC/OS-II that we are leaving the ISR          */
}
void UART5_IRQHandler(void)
{
    int8u queue_read_buf;
    OS_CPU_SR  cpu_sr;
    OS_ENTER_CRITICAL();                         /* Tell uC/OS-II that we are starting an ISR          */
    OSIntNesting++;
    OS_EXIT_CRITICAL();

    if(USART_GetITStatus(UART5,USART_IT_RXNE)==SET)   	//接收中断
    {
        USART_ClearITPendingBit(UART5,USART_IT_RXNE);
        QueueWrite((void *)UART5RecvBuf, USART_ReceiveData(UART5));	//串口1数据进入接收数据队列
    }

    if(USART_GetITStatus(UART5,USART_IT_TXE)==SET)		//发送空中断
    {
        if(QueueRead(&queue_read_buf, UART5SendBuf) == QUEUE_OK)	     //判断串口1发送数据队列是否有有效数据
        {
            USART_SendData(UART5, queue_read_buf);
        }
        else
        {
            USART_ITConfig(UART5,USART_IT_TXE,DISABLE);		        //发送队列空，关发送中断
            UART5_TXEN_flag = 0;
        }
    }

    if(USART_GetFlagStatus(UART5,USART_FLAG_ORE)==SET)	  	//溢出处理
    {
        USART_ClearFlag(UART5,USART_FLAG_ORE);	            //清除ORE
        USART_ReceiveData(UART5);				            //读DR
    }
    OSIntExit();                                 /* Tell uC/OS-II that we are leaving the ISR          */
}
void UART4_IRQHandler(void)
{
    int8u queue_read_buf;
    OS_CPU_SR  cpu_sr;
    OS_ENTER_CRITICAL();                         /* Tell uC/OS-II that we are starting an ISR          */
    OSIntNesting++;
    OS_EXIT_CRITICAL();

    if(USART_GetITStatus(UART4,USART_IT_RXNE)==SET)   	//接收中断
    {
        USART_ClearITPendingBit(UART4,USART_IT_RXNE);
        QueueWrite((void *)UART4RecvBuf, USART_ReceiveData(UART4));	//串口1数据进入接收数据队列
    }

    if(USART_GetITStatus(UART4,USART_IT_TXE)==SET)		//发送空中断
    {
        if(QueueRead(&queue_read_buf, UART4SendBuf) == QUEUE_OK)	     //判断串口1发送数据队列是否有有效数据
        {
            USART_SendData(UART4, queue_read_buf);
        }
        else
        {
            USART_ITConfig(UART4,USART_IT_TXE,DISABLE);		        //发送队列空，关发送中断
            UART4_TXEN_flag = 0;
        }
    }

    if(USART_GetFlagStatus(UART4,USART_FLAG_ORE)==SET)	  	//溢出处理
    {
        USART_ClearFlag(UART4,USART_FLAG_ORE);	            //清除ORE
        USART_ReceiveData(UART4);				            //读DR
    }
    OSIntExit();                                 /* Tell uC/OS-II that we are leaving the ISR          */
}



void  BSP_SHOCK_INIT(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef  EXTI_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);


    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel = EXTI2_IRQn; //PPP外部中断线
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    EXTI_ClearFlag(EXTI_Line2);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource2);

    EXTI_InitStructure.EXTI_Line = EXTI_Line2;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);
}

void EXTI2_IRQHandler(void)
{
    SKOCK_flag = 1;

    EXTI_ClearFlag(EXTI_Line2);
}



//////////////////////////////////////////////////////////////////
//加入以下代码,支持printf函数,而不需要选择use MicroLIB
#if 1
#pragma import(__use_no_semihosting)
//标准库需要的支持函数
struct __FILE
{
    int handle;

};

FILE __stdout;
//定义_sys_exit()以避免使用半主机模式
_sys_exit(int x)
{
    x = x;
}
//重定义fputc函数
int fputc(int ch, FILE *f)
{
    while((USART2->SR&0X40)==0);//循环发送,直到发送完毕
    USART2->DR = (u8) ch;
    return ch;
}
#endif
