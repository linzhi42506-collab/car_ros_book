#ifndef __APP_CFG_H__
#define __APP_CFG_H__

/*******************设置任务优先级*******************/
#define STARTUP_TASK_PRIO 1
#define TASK_UARTHANDLE_PRIO 2
#define TASK_PS2_PRIO 3
#define TASK_RFIDUART_PRIO 4
#define TASK_IOTUART_PRIO 10
#define TASK_RPIUART_PRIO 6
#define TASK_TRACE_PRIO 7
#define TASK_INFRARED_PRIO 8
#define TASK_MONITOR_PRIO 13
#define TASK_PUSH_PRIO 5
#define TASK_LED6_PRIO 11
#define TASK_9D_PRIO 12
#define TASK_HCSR04_PRIO 14


/************设置栈大小（单位为 OS_STK ） ************/
#define STARTUP_TASK_STK_SIZE 800
#define TASK_UARTHANDLE_STK_SIZE 800
#define TASK_PS2_STK_SIZE 800
#define TASK_RFIDUART_STK_SIZE 512
#define TASK_IOTUART_STK_SIZE 800
#define TASK_RPIUART_STK_SIZE 1024

#define TASK_TRACE_STK_SIZE 800
#define TASK_9D_STK_SIZE 800
#define TASK_HCSR04_STK_SIZE 1024

#define TASK_INFRARED_STK_SIZE 800
#define TASK_MONITOR_STK_SIZE 500
#define TASK_PUSH_STK_SIZE 1024
#define TASK_LED6_STK_SIZE 800


#endif
