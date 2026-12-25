/****************************************************************************
#
#
#
#
****************************************************************************/
#include <includes.h>



SOFT_WATCH_DOG_TIMER SoftWatchDogTimerList[MAX_SWDT_ID]={0};  	/*需要监控几个任务就包含几个软看门狗*/

bool StopWDTFedMake; 	//是否停止喂硬件看门狗  	



/*************************************************************************************
@ 功能：FeedDog  硬件喂狗  使用的是IWDG
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
void FeedDog(void)
{
	IWDG_ReloadCounter();
};
/*************************************************************************************
@ 功能：WatchDogInit  硬件看门狗初始化	使用的是IWDG
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.8
*************************************************************************************/
void WatchDogInit(void)
{
	//最长1s
	RCC_LSICmd(ENABLE);
	while(RCC_GetFlagStatus( RCC_FLAG_LSIRDY)==RESET);
	
	/* Enable write access to IWDG_PR and IWDG_RLR registers */
	IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
	
	/* IWDG counter clock: 40KHz(LSI) / 32 = 1.25 KHz */
  	IWDG_SetPrescaler(IWDG_Prescaler_32);

 	/* Set counter reload value to 3 (3+1)*1/1.25=5ms,一个节拍1ms */
  	IWDG_SetReload(3);

	/* Reload IWDG counter */
	IWDG_ReloadCounter();

	/* Enable IWDG (the LSI oscillator will be enabled by hardware) */
	IWDG_Enable();
};
/*************************************************************************************
@ 功能：SuspenWdt  挂起软件看门狗
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
void SuspenWdt(SWDT_ID SwdtId)
{
	SOFT_WATCH_DOG_TIMER *SoftWatchDogTimerPtr=SoftWatchDogTimerList;

	SoftWatchDogTimerPtr += (SwdtId-1);
	SoftWatchDogTimerPtr->WatchDogState=SWDT_STAT_SUSPEN;
};
/*************************************************************************************
@ 功能：RunWdt  恢复运行软件看门狗
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
void RunWdt(SWDT_ID SwdtId)
{
	SOFT_WATCH_DOG_TIMER *SoftWatchDogTimerPtr=SoftWatchDogTimerList;

	SoftWatchDogTimerPtr += (SwdtId-1);
	SoftWatchDogTimerPtr->WatchDogState=SWDT_STAT_RUN;
}
/*************************************************************************************
@ 功能：App_TimeTickHook函数调用，判断软看门狗计数值有没减到0？有就停止喂IWDG
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
void SoftWdtISR(void)
{
	SOFT_WATCH_DOG_TIMER *SoftWatchDogTimerPtr=SoftWatchDogTimerList;
	INT8U i=0;

	if(StopWDTFedMake==TRUE)
	{
		return;	
	}
	for(i=0;i<MAX_SWDT_ID;i++)
	{
		if(SoftWatchDogTimerPtr->WatchDogState == SWDT_STAT_RUN)		//运行状态
		{
			if(SoftWatchDogTimerPtr->WatchDogCount != SoftWatchDogTimerPtr->WatchDogCountBack)
			{
				SoftWatchDogTimerPtr->WatchDogCountBack=SoftWatchDogTimerPtr->WatchDogCount;
				SoftWatchDogTimerPtr->WatchDogTime=SoftWatchDogTimerPtr->WatchDogTimeOut;
			}
			else if(--SoftWatchDogTimerPtr->WatchDogTime == 0)
			{
				StopWDTFedMake=TRUE;   	/*代表停止喂硬看门狗*/
				return;
			}
		}
		SoftWatchDogTimerPtr++;
	}
	FeedDog();	//调用硬件喂狗
}

/*************************************************************************************
@ 功能：SoftWDTInit 系统启动时初始化,软看门狗数据结构
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
void SoftWDTInit(void)
{
	memset(SoftWatchDogTimerList,0,sizeof(SOFT_WATCH_DOG_TIMER)*MAX_SWDT_ID);
	StopWDTFedMake=FALSE;

	WatchDogInit();		//初始化硬件看门狗
}

/*************************************************************************************
@ 功能：SoftWdtInit  自己任务开始前用于初始化软看门狗
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
bool SoftWdtInit(SWDT_ID SwdtId,INT16U TimerTop)
{
	SOFT_WATCH_DOG_TIMER *SoftWatchDogTimerPtr=SoftWatchDogTimerList;
	INT16U osTick=0;

	if(SwdtId>MAX_SWDT_ID)
	{
		return	FALSE;	
	}
	
	SoftWatchDogTimerPtr += (SwdtId-1);
	if(SoftWatchDogTimerPtr->WatchDogState==SWDT_STAT_IDLE)
	{
		osTick=(INT16U)OS_TICKS_PER_SEC*TimerTop;	//将s转换为节拍数
		SoftWatchDogTimerPtr->WatchDogTimeOut=osTick;
		SoftWatchDogTimerPtr->WatchDogTime=osTick;
		SoftWatchDogTimerPtr->WatchDogState=SWDT_STAT_RUN;

		return TRUE;
	}
	else
	{
		return FALSE;	
	}
}

/*************************************************************************************
@ 功能：SoftWdtFeed  自己任务循环里面的喂狗
@ 输入参数：
@ 返回值：

@ 创建时间：2011.9.1
*************************************************************************************/
void SoftWdtFeed(SWDT_ID SwdtId)
{
	OS_CPU_SR  cpu_sr;
	SOFT_WATCH_DOG_TIMER *SoftWatchDogTimerPtr=SoftWatchDogTimerList;
	if(SwdtId>MAX_SWDT_ID)
	{
		return;	
	}
	SoftWatchDogTimerPtr += (SwdtId-1);
	OS_ENTER_CRITICAL();
	SoftWatchDogTimerPtr->WatchDogCount++;
	if(SoftWatchDogTimerPtr->WatchDogCount == SoftWatchDogTimerPtr->WatchDogCountBack)
	{
		SoftWatchDogTimerPtr->WatchDogCount++;
	}
	OS_EXIT_CRITICAL();	
}












