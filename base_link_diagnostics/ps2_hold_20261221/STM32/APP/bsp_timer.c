#include "stm32f10x.h"
//#include "stm32lib.h"
#include "BSP.h"
#include "os_cpu.h"
#include "bsp_timer.h"
#include "PID.h"
#include "motion_guard.h"
int16u Timer2_count=0;
int8u Encoder_count=0;
struct PID Control_1  = {100,20,5,0,0,0,0,0,0}; //左轮PID参数，适于新电机4096
struct PID Control_2 = {100,20,5,0,0,0,0,0,0}; //右轮PID参数，适于新电机4096
struct PID Control_3  = {100,20,5,0,0,0,0,0,0}; //左轮PID参数，适于新电机4096
struct PID Control_4 = {100,20,5,0,0,0,0,0,0}; //右轮PID参数，适于新电机4096
float wheel1Ctr=0;
float wheel2Ctr=0;
float wheel3Ctr=0;
float wheel4Ctr=0;
_encoder Encoder;
#define Perimter 0.2419;//车轮周长（m）
#define K 55.0;//n=cnt/k;k=电机线数/减数比*采集时间*齿数比 ;线数=11 正交乘4=44，减数比1:50，采集时间T=25ms=0.025s，齿数比=1：1=>k=44*50*0.025*1=220
/********************************************************************************************************
**函数信息 ：void TIME2_NVIC_Init(void)
**功能描述 ：中断配置初始化函数
**输入参数 ：无
**输出参数 ：无
**调用提示 ：
********************************************************************************************************/
void TIME6_NVIC_Init(void)
{
    NVIC_InitTypeDef  NVIC_InitStructure;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_0);
    NVIC_InitStructure.NVIC_IRQChannel = TIM6_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}
/********************************************************************************************************
**函数信息 ：void BSP_TIMER2_Init...
**功能描述 ：TIM2Init初始化函数，定时基数为一毫秒
**输入参数 ：int16u ms  定时时间，1毫秒的倍数
**输出参数 ：无
**调用提示 ：RCC_APB1PeriphClockCmd（）
********************************************************************************************************/
void BSP_TIMER6_Init(int16u ms)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);  		//开启TIM2时钟
    TIM_DeInit(TIM6);						 			  		//复位TIM2，可以设置数据
    TIM_TimeBaseStructure.TIM_Period=(9*ms);                		//计数值，计数等于该数则发生中断
    TIM_TimeBaseStructure.TIM_Prescaler= (7200 - 1);     		//分频数,即每72M/7200计数一次
    //TIM_TimeBaseStructure.TIM_Period=(5000-1);                		//计数值，计数等于该数则发生中断
//   TIM_TimeBaseStructure.TIM_Prescaler= (72-1);     		//分频数,即每72M/7200计数一次
    TIM_TimeBaseStructure.TIM_ClockDivision=TIM_CKD_DIV1; 		//采样分频
    TIM_TimeBaseStructure.TIM_CounterMode=TIM_CounterMode_Up; 	//向上计数
    TIM_TimeBaseInit(TIM6, &TIM_TimeBaseStructure);
    TIM_ClearFlag(TIM6, TIM_FLAG_Update);                 		//清除溢出中断标志
    TIM_ITConfig(TIM6,TIM_IT_Update,ENABLE);
    TIM_Cmd(TIM6, ENABLE);                                		//开启定时器

    TIME6_NVIC_Init();                                          //配置TIME中断

    Timer2_count=0;
}
/********************************************************************************************************
**函数信息 ：void TIM2_IRQHandler(void)
**功能描述 ：TIM2中断服务函数
**输入参数 ：无
**输出参数 ：无
**调用提示 ：
********************************************************************************************************/
void TIM6_IRQHandler(void)
{
    OS_CPU_SR  cpu_sr;
    OS_ENTER_CRITICAL();                         /* Tell uC/OS-II that we are starting an ISR          */
    OSIntNesting++;
    OS_EXIT_CRITICAL();

    if ( TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET )
    {
        Encoder_count++;//每次中断计数加1
        if(Encoder_count >= 25)//每25ms读一次编码器
        {
            Encoder.M1count=(TIM2->CNT);//读取左轮编码器计数值
            Encoder.M2count=(TIM5->CNT);
            Encoder.M3count=(TIM4->CNT);
            Encoder.M4count=(TIM8->CNT);
            TIM_SetCounter(TIM5,0);
            TIM_SetCounter(TIM2,0);
            TIM_SetCounter(TIM4,0);
            TIM_SetCounter(TIM8,0);
            if(Encoder.M1count > 2000)//左轮编码器计数值大于2000，说明左轮在转。且是正值（满转4000）
            {
                Encoder.M1Direction = 0;
                Encoder.M1count = 4000- Encoder.M1count;//将计数值转换为正数
            } else
            {
                Encoder.M1Direction = 1;
            }
            if(Encoder.M2count > 2000)
            {
                Encoder.M2Direction = 1;
                Encoder.M2count = 4000- Encoder.M2count;

            } else
            {
                Encoder.M2Direction = 0;
                //Encoder.M2count = 200- Encoder.M2count;
            }
            if(Encoder.M3count > 2000)
            {
                Encoder.M3Direction = 1;
                Encoder.M3count = 4000- Encoder.M3count;
            } else
            {
                Encoder.M3Direction = 0;
            }
            if(Encoder.M4count > 2000)
            {
                Encoder.M4Direction = 0;
                Encoder.M4count = 4000- Encoder.M4count;
            } else
            {
                Encoder.M4Direction = 1;
            }
            Encoder.M1_rev=(double)(Encoder.M1count)/K;//脉冲数 ÷ K(55) → 圈数 M1~M4_rev
            Encoder.M2_rev=(double)(Encoder.M2count)/K;
            Encoder.M3_rev=(double)(Encoder.M3count)/K;
            Encoder.M4_rev=(double)(Encoder.M4count)/K;
            Encoder.M1speed=Encoder.M1_rev*Perimter;      // 车轮速度 m/s
            Encoder.M2speed=Encoder.M2_rev*Perimter;      // 车轮速度 m/s
            Encoder.M3speed=Encoder.M3_rev*Perimter;      // 车轮速度 m/s
            Encoder.M4speed=Encoder.M4_rev*Perimter;      // 车轮速度 m/s
            Encoder.M1Lneth+=Encoder.M1speed*0.025;//路程 t=0.005s
            Encoder.M2Lneth+=Encoder.M2speed*0.025;//路程 t=0.005s
            Encoder.M3Lneth+=Encoder.M3speed*0.025;//路程 t=0.005s
            Encoder.M4Lneth+=Encoder.M4speed*0.025;//路程 t=0.005s
            Encoder_count = 0;
        }
    /* Last gate before PWM. Do not rely on a UART task for expiry. */
    if (!guard_tick(&motion_guard)) {
        TIM1->CCR1=TIM1->CCR2=TIM1->CCR3=TIM1->CCR4=0;
        TIM3->CCR1=TIM3->CCR2=TIM3->CCR3=TIM3->CCR4=0;
        wheel1Ctr=wheel2Ctr=wheel3Ctr=wheel4Ctr=0;
        Control_1.Sum_error=Control_2.Sum_error=Control_3.Sum_error=Control_4.Sum_error=0;
        Control_1.error_1=Control_2.error_1=Control_3.error_1=Control_4.error_1=0;
    } else {
 wheel4Ctr = wheel4Ctr + PID_calculate(&Control_4,Encoder.M4speed);//PID调节
    if(Control_4.OwenValue<0)
    {
        TIM3->CCR3=0;
        TIM3->CCR4=wheel4Ctr;
    } else if(Control_4.OwenValue >0)
    {
        TIM3->CCR3=wheel4Ctr;
        TIM3->CCR4=0;
    } else
    {
        TIM3->CCR3=0;
        TIM3->CCR4=0;

    }

    wheel3Ctr =  wheel3Ctr + PID_calculate(&Control_3,Encoder.M3speed);//PID调节
    if(Control_3.OwenValue < 0)
    {
        TIM3->CCR1=wheel3Ctr;
        TIM3->CCR2=0;

    } else if(Control_3.OwenValue > 0)
    {
        TIM3->CCR1=0;
        TIM3->CCR2=wheel3Ctr;
    } else {
        TIM3->CCR1=0;
        TIM3->CCR2=0;

    }

    wheel2Ctr=  wheel2Ctr + PID_calculate(&Control_2,Encoder.M2speed);//PID调节
    if(Control_2.OwenValue<0)
    {
        TIM1->CCR1=wheel2Ctr;
        TIM1->CCR2=0;

    } else if(Control_2.OwenValue>0)
    {
        TIM1->CCR1=0;
        TIM1->CCR2=wheel2Ctr;
    } else
    {
        TIM1->CCR1=0;
        TIM1->CCR2=0;

    }

    wheel1Ctr=  wheel1Ctr + PID_calculate(&Control_1,Encoder.M1speed);//PID调节
    if(Control_1.OwenValue<0)//看目标带不带负号，决定方向
    {
        TIM1->CCR4=wheel1Ctr;//反向走这个通道发pwm
        TIM1->CCR3=0;

    } else if(Control_1.OwenValue>0)
    {
        TIM1->CCR4=0;
        TIM1->CCR3=wheel1Ctr;//正转向
    } else {
        TIM1->CCR4=0;
        TIM1->CCR3=0;//目标0彻底停放

    }

    }
        TIM_ClearITPendingBit(TIM6, TIM_FLAG_Update);	   //清除中断标志
    }

   
    //接下来是用户代码
    Timer2_count++;

    OSIntExit();                                 /* Tell uC/OS-II that we are leaving the ISR          */

}

