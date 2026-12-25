#ifndef __RTOS_DOG_H
#define __RTOS_DOG_H
#include "os_cpu.h"
#include <math.h>
/****************************************************************************
#
#
#
#
****************************************************************************/
typedef enum {PRIO_3=1,dog2=2,dog3=3,dog4=4,dog5=5,dog6=6,dog7=7,dog8=8,dog9=9,dog10=10,dog11=11,dog12=12,dog13=13,MAX_SWDT_ID} SWDT_ID;
typedef enum {FALSE = 0,TRUE = 1} bool;
typedef enum{
SWDT_STAT_IDLE,		//软件看门狗空闲
SWDT_STAT_SUSPEN,	//软件看门狗挂起
SWDT_STAT_RUN		//软件看门狗运行
}SWDT_STAT;

typedef struct soft_watch_dog_timer{
INT16U	WatchDogTimeOut;		//看门狗定时器超时初值
INT16U	WatchDogTime;			//看门狗定时器
INT8U	WatchDogCountBack;		//上一次看门狗喂狗计数
INT8U	WatchDogCount;			//看门狗喂狗计数器
SWDT_STAT	WatchDogState;		//看门狗定时器状态
INT8U	NOUSE8;
}SOFT_WATCH_DOG_TIMER;
/*************************************************************************************
@ 功能：App_TimeTickHook函数调用
@ 输入参数：
@ 返回值：
@ 作者：李小江
@ 创建时间：2011.9.1
*************************************************************************************/
extern void SoftWdtISR(void);
/*************************************************************************************
@ 功能：SoftWDTInit 系统启动是初始化
@ 输入参数：
@ 返回值：
@ 作者：李小江
@ 创建时间：2011.9.1
*************************************************************************************/
extern void SoftWDTInit(void);
/*************************************************************************************
@ 功能：SoftWdtInit  自己任务开始前用于初始化
@ 输入参数：
@ 返回值：
@ 作者：李小江
@ 创建时间：2011.9.1
*************************************************************************************/
extern bool SoftWdtInit(SWDT_ID SwdtId,INT16U TimerTop);
/*************************************************************************************
@ 功能：SoftWdtFeed  自己任务循环里面的喂狗
@ 输入参数：
@ 返回值：
@ 作者：李小江
@ 创建时间：2011.9.1
*************************************************************************************/
extern void SoftWdtFeed(SWDT_ID SwdtId);
extern void FeedDog(void);
extern void WatchDogInit(void);
extern void SuspenWdt(SWDT_ID SwdtId);
extern void RunWdt(SWDT_ID SwdtId);

#endif