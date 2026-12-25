#ifndef _APP_H_
#define _APP_H_
#include "ucos_ii.h"
#define  AT_OK         0xFF
#define  AT_ERROR      0

/**************** 用户任务声明 *******************/
void Task_Start(void *p_arg);
void Task_UartHandle(void *p_arg);
void Task_Ps2(void *p_arg);
void Task_RfidUart(void *p_arg);		
void Task_IotUart(void *p_arg);	
void Task_RPiUart(void *p_arg);		
void Task_Trace(void *p_arg);
void Task_9D(void *p_arg);
void Task_Hcsr04(void *p_arg);
void Task_InfraRed(void *p_arg);
void Task_Monitor(void *p_arg);
void Task_Push(void *p_arg);
void Task_LED6(void *p_arg);
void DealComData(void *buf);
void MotionSolution(void);
void pushInfraredObstacleSetting();
void Engine1(int);
void Engine2(int);
int8u RX_CheckSum(int8u *buf, int8u len) ;
void pushMotion(void);
void pushRfid(void);
void pushUwSetting(void);
void pushBeep(void);
void pushEngine();
void pushUw();
void pushInfraredObstacle();
void pushTrace();
void push9D();
void pushPS2();
void pushWarn();
void dealSendData(int8u *buf);
int8_t get_data_analyze(int8u	*pdata);
int8u AT_RecvIII(int8u times,char *respond);
int8u AT_CommandRun(void *UARTXSendBuf,char *command,int8u times,char *respond);
int8u AT_CommandSend(void *sendbuf, char *Command);
int8u AT_CommandRecv(void *recvbuf,int16u timeout);
int8u AT_CommandComp(void *command, char *str);
int8u CheckXor (int8u *Buffer, int16u NByte);
void  UART3_SendData(unsigned char SendData);
void Send_data(unsigned char MAG,unsigned char axis);
#endif 
