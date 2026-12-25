#ifndef __UART_H__
#define __UART_H__
#include "stm32f10x.h"
#include "bsp_queue.h"
#include "ucos_ii.h"
#include <stdio.h>
#define UART1_SEND_QUEUE_LENGTH      256     /* 给UART1发送数据队列分配的空间大小 */
#define UART1_RECV_QUEUE_LENGTH      256     /* 给UART1接收数据队列分配的空间大小 */
#define UART2_SEND_QUEUE_LENGTH      256     /* 给UART1发送数据队列分配的空间大小 */
#define UART2_RECV_QUEUE_LENGTH      256     /* 给UART1接收数据队列分配的空间大小 */
#define UART5_SEND_QUEUE_LENGTH      256     /* 给UART1发送数据队列分配的空间大小 */
#define UART5_RECV_QUEUE_LENGTH      256     /* 给UART1接收数据队列分配的空间大小 */
#define UART3_SEND_QUEUE_LENGTH      512     /* 给UART1发送数据队列分配的空间大小 */
#define UART3_RECV_QUEUE_LENGTH      512     /* 给UART1接收数据队列分配的空间大小 */
#define UART4_SEND_QUEUE_LENGTH      256     /* 给UART1发送数据队列分配的空间大小 */
#define UART4_RECV_QUEUE_LENGTH      256     /* 给UART1接收数据队列分配的空间大小 */

extern int8u   UART1_TXEN_flag;	        //发送中断标志位关闭
extern int8u   UART2_TXEN_flag;	        //发送中断标志位关闭
extern int8u   UART3_TXEN_flag;	        //发送中断标志位关闭
extern int8u   UART5_TXEN_flag;
extern int8u   UART4_TXEN_flag;
extern int8u   SKOCK_flag;

extern int32s  UART1SendBuf[UART1_SEND_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART1RecvBuf[UART1_RECV_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART2SendBuf[UART2_SEND_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART2RecvBuf[UART2_RECV_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART3SendBuf[UART3_SEND_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART3RecvBuf[UART3_RECV_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART5SendBuf[UART5_SEND_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART5RecvBuf[UART5_RECV_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART4SendBuf[UART4_SEND_QUEUE_LENGTH/sizeof(int32s)];
extern int32s  UART4RecvBuf[UART4_RECV_QUEUE_LENGTH/sizeof(int32s)];

void    BSP_UART_Init(USART_TypeDef* USARTX, int32u BPS);
void    QueueWriteStr(void *buf, char *str, unsigned char n);
int8u 	UartWriteFull(DataQueue *Buf, QUEUE_DATA_TYPE Data);	
//int fputc(int ch, FILE *f);
//int fgetc(FILE *f);

void  BSP_SHOCK_INIT(void);

#endif
