#include "includes.h"
#include "read_red.h"
#include "UltrasonicWave.h"
#include "pstwo.h"
#include <math.h>
#include "PID.h"
#include<string.h>
#include "os_cpu.h"

#define PUSHMOTION    //运动参数上报
#define PUSHUWSETTING  //超声波设置上报
#define PUSHRFID  //RFID数据上报
#define PUSHINREDSETTING //红外设置上报
#define PUSHIOTDATA   //无线通讯数据上报
#define PUSHBEEP    //蜂鸣器状态上报
#define PUSHBENGINE    //舵机状态上报
#define PUSHUW    //超声波状态上报
#define PUSHINRED //红外状态上报
#define PUSHTRACE //循迹状态上报
#define PUSHNINED //九轴状态上报
#define PUSHPSTWO //遥控器状态上报

//#define PUSHWARN //警报状态上报

int8u  ATRecvBuf[128] = {0};	   //数据缓冲
int8u  rdidbuf[10] = {0};		   //标签卡保存区
int8u  datatemp[128] = {0};		   //标签卡保存区
int8u  ReceivedOneframe[80] = {0};		   //标签卡保存区
int8u  responseOneframe[50] = {0};		   //标签卡保存区
extern u32 timec;
int16u ATRecv_Num;
int8u uart_tx[128] = {0};	   //协议
#include "motion_guard.h"
#include "uart4_frame.h"
volatile MotionGuard motion_guard;
static unsigned short uart4_len;
#define CBT_USER_CONTORL 2
#define CBT_RUN_SELF 0
float real_ay,real_ax,real_az;
float real_gy,real_gx,real_gz;
float real_my,real_mx,real_mz;
int8u rfidChange1[4] = {0xa2,0x6e,0x27,0xa1};
OS_STK_DATA OS_STK_Size1;
OS_STK_DATA OS_STK_Size2;
OS_STK_DATA OS_STK_Size3;
OS_STK_DATA OS_STK_Size4;
OS_STK_DATA OS_STK_Size5;
OS_STK_DATA OS_STK_Size6;

extern _encoder Encoder;
__align(8) static OS_STK Task_UartHandle_stk[TASK_UARTHANDLE_STK_SIZE];
__align(8) static OS_STK Task_Ps2_stk[TASK_PS2_STK_SIZE];
__align(8) static OS_STK Task_RfidUart_stk[TASK_RFIDUART_STK_SIZE];
__align(8) static OS_STK Task_IotUart_stk[TASK_IOTUART_STK_SIZE];
__align(8) static OS_STK Task_RPiUart_stk[TASK_RPIUART_STK_SIZE];
__align(8) static OS_STK Task_Trace_stk[TASK_TRACE_STK_SIZE];
__align(8) static OS_STK Task_9D_stk[TASK_9D_STK_SIZE];
__align(8) static OS_STK Task_Hcsr04_stk[TASK_HCSR04_STK_SIZE];

__align(8) static OS_STK Task_InfraRed_stk[TASK_INFRARED_STK_SIZE];
__align(8) static OS_STK Task_Monitor_stk[TASK_MONITOR_STK_SIZE];
__align(8) static OS_STK Task_Push_stk[TASK_PUSH_STK_SIZE];
__align(8) static OS_STK task_led6_stk[TASK_LED6_STK_SIZE];

extern void Read_Red_GPIO_Config(void);
extern void Reed_Switch_GPIO_Config(void);
extern void PWM_GPIO_Init(void);
extern void TIM2_PWM_Init(void);
extern void TIM1_PWM_Init(void);
extern void TIM3_PWM_Init(void);
extern void USART3_Config(void);


#define ADC_SAMPLE_NUM  1      //一秒采样多少点
#define ADC_CHANNEL_NUM 5       //ADC采集通道数         进一步取消掉程序中的常熟变量

// ADC1转换的电压值通过MDA方式传到SRAM
extern __IO uint16_t ADC_ConvertedValue[7];
//extern unsigned char TX_DATA[4];  	 //显示据缓存区
//extern short T_X,T_Y,T_Z,T_T;		 //X,Y,Z轴，温度
//extern short G_X,G_Y,G_Z;		 //X,Y,Z轴，温度
//extern short M_X,M_Y,M_Z;		 //X,Y,Z轴，温度
static __IO u32 COUNT;
static __IO uint32_t ADC_SampleValue[8] = {0,0,0,0,0,0,0,0};

int8u EngineH;
int8u EngineV;

int8u fallow = 0;

float length;
float length2;
int8u runMode = 0;
int8u Destination = 0;
int8u nineDstatus = 2;
int8u nextDestination = 1;
int8u parkinout = 0;
int8u changeline = 0;
int8u fanStatus = 0;
int8u ps2key = 0; //PS2按键值
int8u ps2mode = 0; //PS2模式
int8u PStwoAnologData[4] = {0,0,0,0};//PS2摇杆值
int8u InfraredObstacleState[3] = {0,0,0}; //3*红外避障状态

int16u runDirection = 0xffff; //车运动方向
float UltrasonicObstacleLeft = 0; //超声波避障范围， 0不避障
float UltrasonicObstacleRight = 0; //超声波避障范围， 0不避障
volatile int8u warningFlag[5] = {0,0,0,0,0};//警告信息 1：超声波避障
int8u isInfraredObstacle = 0;  //是否红外避障
int8u isBuzzerOpen = 0;
float wantSpeed = 0.6;
int wantang = -1;
float tempwantSpeed = 0.6;
int  tempwantang = -1;
float wheel1Speed = 0;
float wheel2Speed = 0;
float wheel3Speed = 0;
float wheel4Speed = 0;
int wheel1status = 0;
int wheel2status = 0;
int wheel3status = 0;
int wheel4status = 0;
rcv_data	com_x_rcv_data;//数据接收
send_imu_data com_x_send_imu_data;
u8 rfidflag = 0;
extern struct PID Control_1; //左轮PID参数，适于新电机4096
extern struct PID Control_2; //右轮PID参数，适于新电机4096
extern struct PID Control_3; //左轮PID参数，适于新电机4096
extern struct PID Control_4; //右轮PID参数，适于新电机4096
void Task_Start(void *p_arg)
{


    int8u testdata[50] = {0};
    int16u speed4f = 0;
    ADC1_Init();	 //adc初始化 PC0 PC1 PC2 PC3  PA3 PA4 PA5
    //                                                    TIM2_PWM_Init();									//PWMOUT
    TIM3_PWM_Init(); //定时器3初始化,4个通道PWM控制电机3和电机4 引脚为PA6 PA7 PAB0 PB1

    Encoder_GPIO_Config(); //正交编码测速初始化，暂时只测试1号电机的测速

    BSP_TIMER6_Init(1); //定时器6初始化，进行测试定时和串口读取超时
    //                                                   //Read_Red_GPIO_Config();		 //寻线初始化
    //                                     //Reed_Switch_GPIO_Config(); //干簧管初始化
    //                                     //IIC_INIT(); //取消温湿度
    MPU9250_Init();

    (void)p_arg;
    //PID_init();
    memset(uart_tx,0,sizeof(uart_tx));

    OSTaskCreateExt((void (*)(void *))Task_UartHandle,
                    (void *)0,
                    (OS_STK *)&Task_UartHandle_stk[TASK_UARTHANDLE_STK_SIZE - 1],
                    (INT8U)TASK_UARTHANDLE_PRIO,
                    (INT16U)TASK_UARTHANDLE_PRIO,
                    (OS_STK *)&Task_UartHandle_stk[0],
                    (INT32U) TASK_UARTHANDLE_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_Ps2,
                    (void *)0,
                    (OS_STK *)&Task_Ps2_stk[TASK_PS2_STK_SIZE - 1],
                    (INT8U)TASK_PS2_PRIO,
                    (INT16U)TASK_PS2_PRIO,
                    (OS_STK *)&Task_Ps2_stk[0],
                    (INT32U) TASK_PS2_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_RfidUart,
                    (void *)0,
                    (OS_STK *)&Task_RfidUart_stk[TASK_RFIDUART_STK_SIZE - 1],
                    (INT8U)TASK_RFIDUART_PRIO,
                    (INT16U)TASK_RFIDUART_PRIO,
                    (OS_STK *)&Task_RfidUart_stk[0],
                    (INT32U) TASK_RFIDUART_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_IotUart,
                    (void *)0,
                    (OS_STK *)&Task_IotUart_stk[TASK_IOTUART_STK_SIZE - 1],
                    (INT8U)TASK_IOTUART_PRIO,
                    (INT16U)TASK_IOTUART_PRIO,
                    (OS_STK *)&Task_IotUart_stk[0],
                    (INT32U) TASK_IOTUART_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_RPiUart,
                    (void *)0,
                    (OS_STK *)&Task_RPiUart_stk[TASK_RPIUART_STK_SIZE - 1],
                    (INT8U)TASK_RPIUART_PRIO,
                    (INT16U)TASK_RPIUART_PRIO,
                    (OS_STK *)&Task_RPiUart_stk[0],
                    (INT32U) TASK_RPIUART_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_Trace,
                    (void *)0,
                    (OS_STK *)&Task_Trace_stk[TASK_TRACE_STK_SIZE - 1],
                    (INT8U)TASK_TRACE_PRIO,
                    (INT16U)TASK_TRACE_PRIO,
                    (OS_STK *)&Task_Trace_stk[0],
                    (INT32U) TASK_TRACE_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_9D,
                    (void *)0,
                    (OS_STK *)&Task_9D_stk[TASK_9D_STK_SIZE - 1],
                    (INT8U)TASK_9D_PRIO,
                    (INT16U)TASK_9D_PRIO,
                    (OS_STK *)&Task_9D_stk[0],
                    (INT32U) TASK_9D_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_Hcsr04,
                    (void *)0,
                    (OS_STK *)&Task_Hcsr04_stk[TASK_HCSR04_STK_SIZE - 1],
                    (INT8U)TASK_HCSR04_PRIO,
                    (INT16U)TASK_HCSR04_PRIO,
                    (OS_STK *)&Task_Hcsr04_stk[0],
                    (INT32U) TASK_HCSR04_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_InfraRed,
                    (void *)0,
                    (OS_STK *)&Task_InfraRed_stk[TASK_INFRARED_STK_SIZE - 1],
                    (INT8U)TASK_INFRARED_PRIO,
                    (INT16U)TASK_INFRARED_PRIO,
                    (OS_STK *)&Task_InfraRed_stk[0],
                    (INT32U) TASK_INFRARED_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_Monitor,
                    (void *)0,
                    (OS_STK *)&Task_Monitor_stk[TASK_MONITOR_STK_SIZE - 1],
                    (INT8U)TASK_MONITOR_PRIO,
                    (INT16U)TASK_MONITOR_PRIO,
                    (OS_STK *)&Task_Monitor_stk[0],
                    (INT32U) TASK_MONITOR_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_Push,
                    (void *)0,
                    (OS_STK *)&Task_Push_stk[TASK_PUSH_STK_SIZE - 1],
                    (INT8U)TASK_PUSH_PRIO,
                    (INT16U)TASK_PUSH_PRIO,
                    (OS_STK *)&Task_Push_stk[0],
                    (INT32U) TASK_PUSH_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));
    OSTaskCreateExt((void (*)(void *))Task_LED6,
                    (void *)0,
                    (OS_STK *)&task_led6_stk[TASK_LED6_STK_SIZE - 1],
                    (INT8U)TASK_LED6_PRIO,
                    (INT16U)TASK_LED6_PRIO,
                    (OS_STK *)&task_led6_stk[0],
                    (INT32U) TASK_LED6_STK_SIZE,
                    (void*)0,
                    (INT16U)(OS_TASK_OPT_STK_CLR | OS_TASK_OPT_STK_CHK));

    Engine1(10);
    Engine2(10);
    testdata[0] = 0xaa;
    testdata[1] = 0xaa;
    testdata[2] = 0xF1;
    testdata[3] = 0x02;

    SoftWdtInit(PRIO_3,1);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(PRIO_3);
    while (1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);

        if (motion_guard.demand && (warningFlag[0] || warningFlag[1])) {
            OS_CPU_SR cpu_sr=0;
            OS_ENTER_CRITICAL();
            guard_trip(&motion_guard,warningFlag[0] ? 3 : 4);
            OS_EXIT_CRITICAL();
        }
        MotionSolution();
        speed4f = (int16u)(Encoder.M4speed*1000.0);
        testdata[4] = (speed4f&0xff00)>>8;
        testdata[5] = (speed4f&0x00ff);
        testdata[6] = RX_CheckSum(testdata,6);
        QueueWriteStr(UART2SendBuf,testdata,7);

        if(wheel4Speed > 0.6)
        {
            Control_4.OwenValue = 0.6;
        } else if(wheel4Speed < -0.6)
        {
            Control_4.OwenValue = -0.6;
        } else
        {
            Control_4.OwenValue = wheel4Speed;
        }

        if(wheel3Speed > 0.6)
        {
            Control_3.OwenValue = 0.6;
        } else if(wheel3Speed < -0.6)
        {
            Control_3.OwenValue = -0.6;
        } else
        {
            Control_3.OwenValue = wheel3Speed;
        }

        if(wheel2Speed > 0.6)
        {
            Control_2.OwenValue = 0.6;
        } else if(wheel2Speed < -0.6)
        {
            Control_2.OwenValue = -0.6;
        } else
        {
            Control_2.OwenValue = wheel2Speed;
        }

        if(wheel1Speed > 0.6)
        {
            Control_1.OwenValue = 0.6;
        } else if(wheel1Speed < -0.6)
        {
            Control_1.OwenValue = -0.6;
        } else
        {
            Control_1.OwenValue = wheel1Speed;
        }
        { OS_CPU_SR cpu_sr = 0;
          OS_ENTER_CRITICAL();
          guard_applied(&motion_guard);
          OS_EXIT_CRITICAL();
        }
        SoftWdtFeed(PRIO_3);
    }
}



void Task_UartHandle(void *p_arg)	 //中断服务任务
{
    (void)p_arg;
    SoftWdtInit(dog2,1);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog2);
    while(1)
    {
        if((!UART1_TXEN_flag)&&(QueueNData(UART1SendBuf)))	//如果uart1发送中断关闭，同时发送区有数据，开发送中断
        {
            UART1_TXEN_flag = 1;
            USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
            //   OSTimeDlyHMSM(0, 0, 0,100);

        }
        if((!UART5_TXEN_flag)&&(QueueNData(UART5SendBuf)))	//如果uart5发送中断关闭，同时发送区有数据，开发送中断		 zigbee
        {
            UART5_TXEN_flag = 1;
            USART_ITConfig(UART5, USART_IT_TXE, ENABLE);
            // OSTimeDlyHMSM(0, 0, 0,100);

        }
        if((!UART2_TXEN_flag)&&(QueueNData(UART2SendBuf)))	//如果uart2发送中断关闭，同时发送区有数据，开发送中断
        {
            UART2_TXEN_flag = 1;
            USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
            // OSTimeDlyHMSM(0, 0, 0,100);

        }
        if((!UART3_TXEN_flag)&&(QueueNData(UART3SendBuf)))	//如果uart3发送中断关闭，同时发送区有数据，开发送中断		调试
        {
            UART3_TXEN_flag = 1;
            USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
            //  OSTimeDlyHMSM(0, 0, 0,100);

        }


        if((!UART4_TXEN_flag)&&(QueueNData(UART4SendBuf)))	//如果uart4发送中断关闭，同时发送区有数据，开发送中断		 RFID
        {
            UART4_TXEN_flag = 1;
            USART_ITConfig(UART4, USART_IT_TXE, ENABLE);
            //  OSTimeDlyHMSM(0, 0, 0,100);

        }
        OSTimeDlyHMSM(0, 0, 0,10);
        SoftWdtFeed(dog2);
    }
}

/* Single button only. Use the actual poll, not a second mode query.
 * The PS2 task and the UART parser run under matching critical sections. */
void ps2_motion(unsigned char mode,unsigned char ack,unsigned short buttons)
{
    OS_CPU_SR cpu_sr=0;
    unsigned char key=0, valid, moving;
    float x=0.0f,y=0.0f,w=0.0f;
    volatile MotionGuard *g=&motion_guard;
    valid=(mode==0x41 || mode==0x73) && ack==0x5a;
    if (valid) {
        switch ((unsigned short)~buttons) {
        case 1u<<(PSB_PAD_UP-1):    key=PSB_PAD_UP;    x= 0.20f; break;
        case 1u<<(PSB_PAD_DOWN-1):  key=PSB_PAD_DOWN;  x=-0.20f; break;
        case 1u<<(PSB_PAD_LEFT-1):  key=PSB_PAD_LEFT;  y= 0.20f; break;
        case 1u<<(PSB_PAD_RIGHT-1): key=PSB_PAD_RIGHT; y=-0.20f; break;
        case 1u<<(PSB_L1-1):        key=PSB_L1;        w= 0.40f; break;
        case 1u<<(PSB_R1-1):        key=PSB_R1;        w=-0.40f; break;
        default: break;
        }
    }
    OS_ENTER_CRITICAL();
    moving=g->manual_key!=0;
    if (g->fault || (!moving && g->armed)) {
        /* Serial zero frames also reserve the drive for ROS. */
        g->neutral_polls=g->candidate=0;
    } else if (moving && (!valid || key!=g->manual_key)) {
        g->manual_key=g->armed=g->demand=g->applied=0;
        g->neutral_polls=g->candidate=0;
        com_x_rcv_data.linear_vx.fv=0;
        com_x_rcv_data.linear_vy.fv=0;
        com_x_rcv_data.angular_v.fv=0;
    } else if (!valid || !key) {
        g->candidate=0;
        if (valid && buttons==0xffff) {
            if (g->neutral_polls<3) g->neutral_polls++;
        } else g->neutral_polls=0;
    } else if (warningFlag[0] || warningFlag[1]) {
        if (moving) guard_trip(g, warningFlag[0] ? 3 : 4);
        g->neutral_polls=g->candidate=0;
    } else if (moving) {
        g->command_left=80; /* Only a fresh matching PS2 poll can do this. */
    } else if (g->neutral_polls>=3) {
        if (!g->candidate) g->candidate=key;
        else if (g->candidate!=key) g->neutral_polls=g->candidate=0;
        else {
            g->neutral_polls=g->candidate=0;
            g->manual_key=key;
            g->control_left=g->command_left=80;
            g->armed=g->demand=1;
            g->applied=0;
            com_x_rcv_data.linear_vx.fv=x;
            com_x_rcv_data.linear_vy.fv=y;
            com_x_rcv_data.angular_v.fv=w;
        }
    }
    OS_EXIT_CRITICAL();
}

void Task_Ps2(void *p_arg)
{
    int8u ps2keytemp = 0; //PS2按键值
    int Engine1count = 10;
    int Engine2count = 10;
    int Enginecount = 0;
    (void)p_arg;
    SoftWdtInit(dog3,1);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog3);
    while(1)
    {

        OSTimeDlyHMSM(0, 0, 0,10);
				SoftWdtFeed(dog3);
        //printf("Task_Ps2\r\n");

        //ps2数据读取
        ps2mode = PS2_RedLight();
        ps2key = PS2_DataKey();
        ps2_motion(Data[1],Data[2],Handkey);
        PStwoAnologData[0] = PS2_AnologData(PSS_LX);
        PStwoAnologData[1] = PS2_AnologData(PSS_LY);
        PStwoAnologData[2] = PS2_AnologData(PSS_RX);
        PStwoAnologData[3] = PS2_AnologData(PSS_RY);

        if(ps2keytemp == ps2key)
        {
            /* Servo keys do not command the wheels. */
            if(ps2key == PSB_GREEN)
            {
                if(Enginecount == 0)
                {
                    Engine2(--Engine2count);

                    Enginecount = 1;
                }

            } else if(ps2key == PSB_PINK)
            {
                if(Enginecount == 0)
                {
                    Engine1(++Engine1count);
                    Enginecount = 1;
                }

            } else if(ps2key == PSB_RED)
            {
                if(Enginecount == 0)
                {
                    Engine1(--Engine1count);
                    Enginecount = 1;
                }
            } else if(ps2key == PSB_BLUE)
            {
                if(Enginecount == 0)
                {
                    Engine2(++Engine2count);
                    Enginecount = 1;
                }
            } else if(ps2key == 0)
            {
                Enginecount = 0;

            }
        }
        if(Engine2count>20)
        {
            Engine2count = 20;
        }

        if(Engine2count<0)
        {
            Engine2count = 0;
        }

        if(Engine1count<0)
        {
            Engine1count = 0;
        }

        if(Engine1count>20)
        {
            Engine1count = 20;
        }
        ps2keytemp = ps2key;

    }
}

void Task_RfidUart(void *p_arg)
{
    int8u countrfid = 100;
    (void)p_arg;
    memset(rdidbuf,0,10);
    SoftWdtInit(dog4,1);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog4);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        SoftWdtFeed(dog4);
#ifdef PUSHRFID
        if(AT_CommandRecv(UART5RecvBuf, 10) == AT_OK)	//实时接收RFID模块数据
        {
            /* RFID may report IDs only, never control wheels. */
            if (ATRecv_Num >= 5 && ATRecv_Num <= 14 && ATRecvBuf[0]==0xcc &&
                ATRecvBuf[1]==ATRecv_Num && ATRecvBuf[2]==3 &&
                CheckXor(ATRecvBuf,ATRecv_Num)==0) {
                memcpy(rdidbuf, ATRecvBuf+3, ATRecv_Num-4);
            }
            countrfid = 0;
        } else
        {
            if(countrfid >= 60)
            {
                countrfid = 60;
                memset(rdidbuf,0,10);
            } else {
                countrfid++;
            }


        }
#endif
    }
}

void Task_IotUart(void *p_arg)
{
    int i = 0;
    int8u iotData[150];
    (void)p_arg;
    SoftWdtInit(dog5,3);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog5);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        LED1_TOGGLE;
        SoftWdtFeed(dog5);
        //printf("Task_IotUart\r\n");
        if(AT_CommandRecv(UART3RecvBuf, 5) == AT_OK)	//实时接收无线通讯模块数据
        {
#ifdef PUSHIOTDATA
            iotData[0] = ATRecv_Num+1;
            iotData[1] = 0x05;
            for(i = 0; i<ATRecv_Num; i++)
            {
                iotData[i+2] = ATRecvBuf[i];
            }
            dealSendData(iotData);
#endif
        } else
        {
        }
    }
}

void Task_RPiUart(void *p_arg)
{
    static MotionFrame rx;
    int8u byte;
    int16u pending;
    int8u quiet=0;
    (void)p_arg;
    SoftWdtInit(dog6,2);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog6);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        // printf("Task_RPiUart\r\n");
        //LED3_TOGGLE;

        pending=QueueNData(UART4RecvBuf);
        if (!pending) {
            if (++quiet >= 3) { rx.used=0; quiet=0; }
        } else quiet=0;
        while (pending-- && QueueRead(&byte,UART4RecvBuf)==QUEUE_OK) {
            if (!frame_byte(&rx,byte)) continue;
            uart4_len=rx.bytes[1];
            memcpy(datatemp,rx.bytes,uart4_len);
            DealComData(datatemp);//处理数据，解析出vx/vy/w，更新com_x_rcv_data
        }
        SoftWdtFeed(dog6);//喂狗，防止看门狗超时
    }
}

void Task_Trace(void *p_arg)
{
    (void)p_arg;
    SoftWdtInit(dog7,1);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog7);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        /*printf("Task_Trace\r\n");
        printf("光电循迹[0]= %d\r\n",ADC_SampleValue[0]);
        printf("光电循迹[1]= %d\r\n",ADC_SampleValue[1]);
        printf("光电循迹[2]= %d\r\n",ADC_SampleValue[2]);
        printf("光电循迹[3]= %d\r\n",ADC_SampleValue[3]);
        printf("光电循迹[4]= %d\r\n",ADC_SampleValue[4]);
        printf("光电循迹[5]= %d\r\n",ADC_SampleValue[5]);
        printf("光电循迹[6]= %d\r\n",ADC_SampleValue[6]);*/
        //光电循迹
        ADC_SampleValue[0] = ADC_ConvertedValue[0];
        ADC_SampleValue[1] = ADC_ConvertedValue[1];
        ADC_SampleValue[2] = ADC_ConvertedValue[2];
        ADC_SampleValue[3] = ADC_ConvertedValue[3];
        ADC_SampleValue[4] = ADC_ConvertedValue[4];
        ADC_SampleValue[5] = ADC_ConvertedValue[5];
        ADC_SampleValue[6] = ADC_ConvertedValue[6];
        SoftWdtFeed(dog7);
    }
}
int8u RX_CheckSum(int8u *buf, int8u len) //buf为数组，len为数组长度
{
    int8u i, ret = 0;

    for(i=0; i<len; i++)
    {
        ret += *(buf++);
    }
    ret = ret;
    return ret;
}
void Task_9D(void *p_arg)
{
    short Accel[3];
    short Gyro[3];
    short Mag[3];
    int8u testdata[25];
    (void)p_arg;
    SoftWdtInit(dog8,2);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog8);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        SoftWdtFeed(dog8);
        MPU9250_READ_ACCEL(Accel);
        MPU9250_READ_GYRO(Gyro);
        MPU9250_READ_MAG(Mag);
        testdata[0] = 0xaa;
        testdata[1] = 0xaa;
        testdata[2] = 0x02;
        testdata[3] = 0x12;
        testdata[4] = 0x00;
        testdata[5] = Accel[0];
        testdata[6] = 0x00;
        testdata[7] = Accel[1];
        testdata[8] = 0x00;
        testdata[9] = Accel[2];
        testdata[10] = 0x00;
        testdata[11] = Gyro[0];
        testdata[12] = 0x00;
        testdata[13] = Gyro[1];
        testdata[14] = 0x00;
        testdata[15] = Gyro[2];
        testdata[16] = 0x00;
        testdata[17] = Mag[0];
        testdata[18] = 0x00;
        testdata[19] = Mag[1];
        testdata[20] = 0x00;
        testdata[21] = Mag[2];
        testdata[22] = RX_CheckSum(testdata,22);
        QueueWriteStr(UART2SendBuf,testdata,23);
        real_ax = ((float)Accel[1])/204.0;
        real_ay = -(((float)Accel[0])/204.0);
        real_az = -(((float)Accel[2])/204.0);
        real_gx = -Gyro[1];
        real_gy = Gyro[0];
        real_gz = Gyro[2];
        real_mx = Mag[2];
        real_my = Mag[1];
        real_mz = Mag[0];
        //	printf("Task_9D\r\n");
        /*    //读取九轴数据
            READ_MPU9250_ACCEL();    //加速度
            READ_MPU9250_GYRO();      //陀螺
            READ_MPU9250_MAG();	      //磁场
        */
        //	printf("加速度：X轴: %f ,Y轴 : %f,Z轴 : %f\n",real_ax,real_ay,real_az);

        com_x_send_imu_data.x_a.fv = real_ax;
        com_x_send_imu_data.y_a.fv = real_ay;
        com_x_send_imu_data.z_a.fv = real_az;

        com_x_send_imu_data.x_g.fv = real_gx;
        com_x_send_imu_data.y_g.fv = real_gx;
        com_x_send_imu_data.z_g.fv = real_gx;

        com_x_send_imu_data.x_m.fv = real_mx;
        com_x_send_imu_data.y_m.fv = real_my;
        com_x_send_imu_data.z_m.fv = real_mz;


    }
}

/* hc-sr04.c returns 0 for no usable range, including >400 cm.
 * Thresholds are millimetres; 0 disables only that side.
 * A missing reading on an enabled side must not imply a clear path. */
unsigned char uw_alarm(float left_cm,float right_cm,float left_mm,float right_mm)
{
    if (left_mm>0 && left_cm>0 && left_cm<=400 && left_cm*10.0f<left_mm) return 1;
    if (right_mm>0 && right_cm>0 && right_cm<=400 && right_cm*10.0f<right_mm) return 2;
    if (left_mm!=0 && !(left_mm>0 && left_cm>0 && left_cm<=400)) return 3;
    if (right_mm!=0 && !(right_mm>0 && right_cm>0 && right_cm<=400)) return 4;
    return 0;
}

void Task_Hcsr04(void *p_arg)
{


    int8u temp = 0;
    (void)p_arg;
    SoftWdtInit(dog9,2);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog9);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        //printf("Task_Hcsr04\r\n");
        //两路超声波数据
        LED2_TOGGLE;
        SoftWdtFeed(dog9);
#ifdef PUSHUW
        length = Hcsr04GetLength();
        OSTimeDlyHMSM(0, 0, 0,10);
        length2 = Hcsr04GetLength2();

        temp=uw_alarm(length,length2,UltrasonicObstacleLeft,UltrasonicObstacleRight);
        if (temp==1 || temp==2) Buzzer_Open_Config();
        else if (warningFlag[0] && !warningFlag[1]) { BUZZER_OFF; }
        warningFlag[0]=temp;
#endif
    }
}

void Task_InfraRed(void *p_arg)
{
    int8u i = 0;


    int8u temp2 = 0;

    (void)p_arg;
    SoftWdtInit(dog10,1);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog10);
    while(1)
    {

        OSTimeDlyHMSM(0, 0, 0,10);
        SoftWdtFeed(dog10);
        //printf("Task_InfraRed\r\n");
        //红外避障
#ifdef PUSHINREDSETTING
        if(GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_4) == 1)  //红外避障1
        {
            InfraredObstacleState[0] = 0;
        } else
        {
            InfraredObstacleState[0] = 1;
        }
        if(GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_5) == 1) //红外避障2
        {
            InfraredObstacleState[1] = 0;
        } else
        {
            InfraredObstacleState[1] = 1;
        }
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_7) ==  1) //红外避障3
        {
            InfraredObstacleState[2] = 0;
        } else
        {
            InfraredObstacleState[2] = 1;
        }
        if(isInfraredObstacle == 1)
        {
            for(i=0; i<3; i++)
            {
                if(InfraredObstacleState[i] == 1)
                {
                    warningFlag[1] = i+1;
                    isBuzzerOpen = 1;
                    break;
                }
            }
            if(i == 3)
            {
                if(warningFlag[1] != 0)
                {
                    warningFlag[1] = 0;
                    /* No legacy direct PWM writes in serial-only mode. */
                    isBuzzerOpen = 0;
                }

            }
        } else
        {
            if(warningFlag[1] != 0)
            {
                warningFlag[1] = 0;
                BUZZER_OFF;
            }


        }
#endif
        //printf("红外避障：%3d %3d %3d\n",InfraredObstacleState[0],InfraredObstacleState[1],
        //      InfraredObstacleState[2]);
    }
}
void Task_Monitor(void *p_arg)
{

//    u8 err1 =0, err2=0, err3=0,err4 =0, err5=0, err6=0;
    int8u testdata[50];
    (void)p_arg;
    SoftWdtInit(dog11,3);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog11);
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,10);
        testdata[0] = 0xaa;
        testdata[1] = 0xaa;
        testdata[2] = 0x02;
        testdata[3] = 0x05;
        testdata[4] = 0x00;
        SoftWdtFeed(dog11);
        testdata[22] = RX_CheckSum(testdata,22);
        // printf("Task_Monitor\r\n");

        //a = cos(120.0*PI/180.0);
        // printf("\n\nspeed：%.6f   %.6f \n%.6f   %.6f \n",wheel1Speed,wheel2Speed,wheel3Speed,wheel4Speed);
        // a = cos(60*PI/180.0);
        // printf("111: %.8f \n",	a);
#if 0
        /* err1 = OSTaskStkChk( STARTUP_TASK_PRIO, &OS_STK_Size1);
         OSTimeDlyHMSM(0, 0, 0,100);
         err2 = OSTaskStkChk(TASK_UARTHANDLE_PRIO, &OS_STK_Size2);
         OSTimeDlyHMSM(0, 0, 0,100);

         err3 = OSTaskStkChk( TASK_PS2_PRIO, &OS_STK_Size3);
         OSTimeDlyHMSM(0, 0, 0,100);
         err4 = OSTaskStkChk( TASK_RFIDUART_PRIO, &OS_STK_Size4);
         OSTimeDlyHMSM(0, 0, 0,100);
         err5 = OSTaskStkChk(TASK_IOTUART_PRIO, &OS_STK_Size5);
         OSTimeDlyHMSM(0, 0, 0,100);

         err6 = OSTaskStkChk( TASK_RPIUART_PRIO, &OS_STK_Size6);*/
        OSTimeDlyHMSM(0, 0, 0,100);
        {
            /* printf("TASK_1  used/free:%d/%d  usage:%.2lf%% err:%d\r\n", \
                    OS_STK_Size1.OSUsed, OS_STK_Size1.OSFree, (float)( OS_STK_Size1.OSUsed * 100.0 ) / ( OS_STK_Size1.OSUsed + OS_STK_Size1.OSFree), err1);
             printf("TASK_UART  used/free:%d/%d  usage:%.2lf%% err:%d\r\n", \
                    OS_STK_Size2.OSUsed, OS_STK_Size2.OSFree, (float)( OS_STK_Size2.OSUsed * 100.0 ) / ( OS_STK_Size2.OSUsed + OS_STK_Size2.OSFree), err2);
             printf("TASK_PS2  used/free:%d/%d  usage:%.2lf%% err:%d\r\n", \
                    OS_STK_Size3.OSUsed, OS_STK_Size3.OSFree, (float)( OS_STK_Size3.OSUsed * 100.0 ) / ( OS_STK_Size3.OSUsed + OS_STK_Size3.OSFree), err3);

             printf("TASK_RFID  used/free:%d/%d  usage:%.2lf%% err:%d\r\n", \
                    OS_STK_Size4.OSUsed, OS_STK_Size4.OSFree, (float)( OS_STK_Size4.OSUsed * 100.0 ) / ( OS_STK_Size4.OSUsed + OS_STK_Size4.OSFree), err4);
             printf("TASK_IOT  used/free:%d/%d  usage:%.2lf%% err:%d\r\n", \
                    OS_STK_Size5.OSUsed, OS_STK_Size5.OSFree, (float)( OS_STK_Size5.OSUsed * 100.0 ) / ( OS_STK_Size5.OSUsed + OS_STK_Size5.OSFree), err5);
             printf("TASK_RPi  used/free:%d/%d  usage:%.2lf%% err:%d\r\n", \
                    OS_STK_Size6.OSUsed, OS_STK_Size6.OSFree, (float)( OS_STK_Size6.OSUsed * 100.0 ) / ( OS_STK_Size6.OSUsed + OS_STK_Size3.OSFree), err6);
            */
            printf("\r\n");
            printf("光电循迹[0]= %d\r\n",ADC_SampleValue[0]);
            printf("光电循迹[1]= %d\r\n",ADC_SampleValue[1]);
            printf("光电循迹[2]= %d\r\n",ADC_SampleValue[2]);
            printf("光电循迹[3]= %d\r\n",ADC_SampleValue[3]);
            printf("光电循迹[4]= %d\r\n",ADC_SampleValue[4]);
            printf("光电循迹[5]= %d\r\n",ADC_SampleValue[5]);
            printf("光电循迹[6]= %d\r\n",ADC_SampleValue[6]);

            printf("加速度：X轴: %d ,Y轴 : %d,Z轴 : %d\n",T_X,T_Y,T_Z);
            printf("陀螺仪：X轴: %d ,Y轴 : %d,Z轴 : %d\n",G_X,G_Y,G_Z);
            printf("磁力计：X轴: %d ,Y轴 : %d,Z轴 : %d\n",M_X,M_Y,M_Z);



            if(length < 400)
            {
                printf("Distance = %.1fcm\n",length);
            } else {
                printf("Too far\n");
            }
            if(length2 < 400)
            {
                printf("Distance2 = %.1fcm\n",length2);
            } else {
                printf("Too far\n");
            }

            printf("PS2按键 = %d\n",ps2key);
            printf("摇杆： %5d %5d %5d %5d\n",PStwoAnologData[0],PStwoAnologData[1],
                   PStwoAnologData[2],PStwoAnologData[3]);
            printf("PS2模式 = %d\n",ps2mode);

            printf("红外避障：%3d %3d %3d\n",InfraredObstacleState[0],InfraredObstacleState[1],
                   InfraredObstacleState[2]);
            printf("          %02X %02X %02X %02X\n", rdidbuf[0], rdidbuf[1], rdidbuf[2], rdidbuf[3]);

            printf("运动方向:%d\n", runDirection);
            printf("超声波避障范围:%d\n", UltrasonicObstacle);
            printf("是否红外避障:%d\n",isInfraredObstacle);
            printf("报警信息:%3d %3d %3d\n",warningFlag[0],warningFlag[1],
                   warningFlag[2]);


        }
#endif

    }
}
/* 0xA2 / format 0x31. Snapshot before enqueuing to avoid mixing owners. */
void guard_status(unsigned char *info)
{
    OS_CPU_SR cpu_sr=0;
    info[0]=9; info[1]=0xa2; info[2]=0x31;
    OS_ENTER_CRITICAL();
    info[3]=motion_guard.fault; info[4]=motion_guard.armed;
    info[5]=motion_guard.manual_key; info[6]=motion_guard.demand;
    info[7]=warningFlag[0]; info[8]=warningFlag[1];
    info[9]=motion_guard.applied;
    OS_EXIT_CRITICAL();
}

void Task_Push(void *p_arg)		 //推送报警信息数据
{
    int8u i;
    float v1,v2,v3,v4;
    int8u  sendOneframe[50];
    send_data	com_x_send_data;//数据发送
    (void)p_arg;
    SoftWdtInit(dog12,3);				/*初始化软件看门狗，最迟喂狗间隔时间1S*/
    RunWdt(dog12);
    while(1)
    {
        SoftWdtFeed(dog12);
        OSTimeDlyHMSM(0, 0,0,10);
        LED4_TOGGLE;
#ifdef PUSHMOTION
        pushMotion();
        {
            static unsigned char count=0;
            if (++count>=20) {
                unsigned char info[10];
                count=0;
                guard_status(info);
                dealSendData(info);
            }
        }
#endif
#ifdef PUSHRFID
        pushRfid();
#endif
#ifdef PUSHBEEP
        pushBeep();
#endif

#ifdef PUSHBENGINE
        pushEngine();
#endif
#ifdef PUSHUW
        pushUw();
#endif
#ifdef PUSHINRED
        pushInfraredObstacle();
#endif
#ifdef PUSHTRACE
        pushTrace();
#endif
#ifdef PUSHNINED
        push9D();
#endif
#ifdef PUSHPSTWO
        pushPS2();
#endif
#ifdef PUSHWARN
        pushWarn();
#endif
#ifdef PUSHUWSETTING
        pushUwSetting();
#endif
#ifdef PUSHINREDSETTING
        pushInfraredObstacleSetting();
#endif
    }
}

void Task_LED6(void *p_arg)		//预留任务
{

    (void)p_arg;
    while(1)
    {
        OSTimeDlyHMSM(0, 0, 0,500);
				if(isBuzzerOpen == 1)
				{
					BUZZER_ON;
					OSTimeDlyHMSM(0, 0, 0,300);
					BUZZER_OFF;
					OSTimeDlyHMSM(0, 0, 2,0);
				}else
				{
					BUZZER_OFF;
				}
    }
}

void MotionSolution()
{
    float vx;
    float vy;
    float w;
    float AK;
    AK	= 0.21125;
    if((warningFlag[1] != 0))
    {
        vy = 0;   //坐标系转换
        vx = 0;//坐标系转换
        w = 0;
    } else
    {
        vy = com_x_rcv_data.linear_vx.fv;   //坐标系转换
        vx = com_x_rcv_data.linear_vy.fv * -1.0;//坐标系转换
        w = com_x_rcv_data.angular_v.fv;
    }
    wheel1Speed = vy - vx + (w * AK);
    wheel2Speed = vy + vx - (w * AK);
    wheel3Speed = vy - vx - (w * AK);
    wheel4Speed = vy + vx + (w * AK);
}

void Engine1(int rand)
{

    int randtime;
    if(rand > 20)
    {
        rand = 20;
    } else if(rand < 0)
    {
        rand = 0;
    }
    if(EngineH == rand)
    {
        return;
    }
    GPIO_SetBits(GPIOD,GPIO_Pin_14);
    randtime = 700 + 720 + rand*((960)/20);
    delay_us(randtime);//700 - 3300
    GPIO_ResetBits(GPIOD,GPIO_Pin_14);
    EngineH = rand;
}

void Engine2(int rand)
{
    int randtime;
    if(rand > 20)
    {
        rand = 20;
    } else if(rand < 0)
    {
        rand = 0;
    }
    if(EngineV == rand)
    {
        return;
    }
    GPIO_SetBits(GPIOD,GPIO_Pin_15);
    randtime = 700 + 960 + rand*((360)/20);
    delay_us(randtime);//700 - 3300
    GPIO_ResetBits(GPIOD,GPIO_Pin_15);
    EngineV = rand;
}

int8_t get_data_analyze(int8u	*pdata)
{

    OS_CPU_SR cpu_sr=0;
    rcv_data next;
    int moving, accepted;
    if (pdata[0]!=0xcc || pdata[1]!=16 || pdata[2]!=1 || CheckXor(pdata,16)) return 1;
    memcpy(next.linear_vx.cv,pdata+3,4);
    memcpy(next.linear_vy.cv,pdata+7,4);
    memcpy(next.angular_v.cv,pdata+11,4);
    if (!(fabs(next.linear_vx.fv)<=0.6f && fabs(next.linear_vy.fv)<=0.6f &&
          fabs(next.angular_v.fv)<=1.5f)) return 1;
    moving = next.linear_vx.fv!=0 || next.linear_vy.fv!=0 || next.angular_v.fv!=0;
    OS_ENTER_CRITICAL();
    if (moving && (warningFlag[0] || warningFlag[1])) {
        guard_trip(&motion_guard,warningFlag[0] ? 3 : 4);
        accepted=0;
    } else {
        accepted=guard_command(&motion_guard,moving);
        if (accepted) com_x_rcv_data=next;
    }
    OS_EXIT_CRITICAL();
    return accepted ? 0 : 1;

}

void pushMotion()
{
    int i=0;
    float v1,v2,v3,v4;
    send_data	com_x_send_data;//数据发送
    int8u  data[50];
    if(Encoder.M1Direction == 0)
    {
        v1 = Encoder.M1speed*-1.0;
    } else
    {
        v1 = Encoder.M1speed;
    }
    if(Encoder.M2Direction == 0)
    {
        v2 = Encoder.M2speed*-1.0;
    } else
    {
        v2 = Encoder.M2speed;
    }
    if(Encoder.M3Direction == 0)
    {
        v3 = Encoder.M3speed*-1.0;
    } else
    {
        v3 = Encoder.M3speed;
    }
    if(Encoder.M4Direction == 0)
    {
        v4 = Encoder.M4speed*-1.0;
    } else
    {
        v4 = Encoder.M4speed;
    }
    com_x_send_data.x_v.fv	= (((v3+v4)/2.0)+((v1+v2)/2.0))/2;//x方向速度转换坐标系
    com_x_send_data.y_v.fv = ((v2-v3)/2.0)*(-1.0);//y 方向速度
    com_x_send_data.angular_v.fv = ((v4-v2)+(v1-v3))/(4.0*0.21125);//角速度 绕z轴  a + b = 0.21125
    memset(data,0,50);
    data[0] = 0x0d;
    data[1] = 0x01;
    for(i=0; i<4; i++)
    {
        data[i+2] = com_x_send_data.x_v.cv[i];
    }

    for(i=0; i<4; i++)
    {
        data[i+6] = com_x_send_data.y_v.cv[i];
    }

    for(i=0; i<4; i++)
    {
        data[i+10] = com_x_send_data.angular_v.cv[i];
    }
    dealSendData(data);
}

void pushRfid()
{
    int i=0;
    int8u  data[50];

    memset(data,0,50);

    data[0] = 0x05;
    data[1] = 0x03;

    for(i=0; i<4; i++)
    {
        data[i+2] = rdidbuf[i];
    }
    dealSendData(data);
}


void pushUwSetting()
{
    int i=0;
    int8u  data[50];
    comvalue valueleft;
    comvalue valueright;
    memset(data,0,50);
    data[0] = 0x09;
    data[1] = 0x02;
    valueleft.value.fv = UltrasonicObstacleLeft;
    valueright.value.fv = UltrasonicObstacleRight;
    for(i=0; i<4; i++)
    {
        data[i+2] = valueleft.value.cv[i];
    }

    for(i=0; i<4; i++)
    {
        data[i+6] = valueright.value.cv[i];
    }
    dealSendData(data);
}

void pushInfraredObstacleSetting()
{
    int i=0;
    int8u  data[50];
    memset(data,0,50);
    data[0] = 0x02;
    data[1] = 0x04;
    data[2] = isInfraredObstacle;
    dealSendData(data);
}

void pushBeep()
{
    int i=0;
    int8u  data[50];
    memset(data,0,50);
    data[0] = 0x02;
    data[1] = 0x06;
    if(GPIO_ReadOutputDataBit(GPIOE,GPIO_Pin_6) == 1)
    {
        data[2] = 1;
    } else {
        data[2] = 0;
    }
    dealSendData(data);
}

void pushEngine()
{
    int i=0;
    int8u  data[50];
    memset(data,0,50);
    data[0] = 0x03;
    data[1] = 0x07;
    data[2] = EngineH;
    data[3] = EngineV;
    dealSendData(data);
}

void pushUw()
{
    int i=0;
    int8u  data[50];
    comvalue valueleft;
    comvalue valueright;
    memset(data,0,50);
    data[0] = 0x09;
    data[1] = 0x08;
    valueleft.value.fv = length;
    valueright.value.fv = length2;
    for(i=0; i<4; i++)
    {
        data[i+2] = valueleft.value.cv[i];
    }

    for(i=0; i<4; i++)
    {
        data[i+6] = valueright.value.cv[i];
    }
    dealSendData(data);
}

void pushInfraredObstacle()
{
    int i=0;
    int8u  data[50];
    memset(data,0,50);
    data[0] = 0x04;
    data[1] = 0x09;
    data[2] = InfraredObstacleState[0];
    data[3] = InfraredObstacleState[1];
    data[4] = InfraredObstacleState[2];
    dealSendData(data);
}

void pushTrace()
{
    int i=0;
    int8u  data[50];
    memset(data,0,50);
    data[0] = 0x0f;
    data[1] = 0x0a;
    data[2] = ADC_SampleValue[0]>>8;
    data[3] = ADC_SampleValue[0]&0xff;
    data[4] = ADC_SampleValue[1]>>8;
    data[5] = ADC_SampleValue[1]&0xff;
    data[6] = ADC_SampleValue[2]>>8;
    data[7] = ADC_SampleValue[2]&0xff;
    data[8] = ADC_SampleValue[3]>>8;
    data[9] = ADC_SampleValue[3]&0xff;
    data[10] = ADC_SampleValue[4]>>8;
    data[11] = ADC_SampleValue[4]&0xff;
    data[12] = ADC_SampleValue[5]>>8;
    data[13] = ADC_SampleValue[5]&0xff;
    data[14] = ADC_SampleValue[6]>>8;
    data[15] = ADC_SampleValue[6]&0xff;
    dealSendData(data);
}

void push9D()
{
    int i=0;
    int8u  data[100];
    comvalue value;
    memset(data,0,100);
    data[0] = 0x25;
    data[1] = 0x0b;
    value.value.fv = real_ax;
    for(i = 0; i<4; i++)
    {
        data[i+2] = value.value.cv[i];
    }

    value.value.fv = real_ay;
    for(i = 0; i<4; i++)
    {
        data[i+6] = value.value.cv[i];
    }

    value.value.fv = real_az;
    for(i = 0; i<4; i++)
    {
        data[i+10] = value.value.cv[i];
    }

    value.value.fv = real_gx;
    for(i = 0; i<4; i++)
    {
        data[i+14] = value.value.cv[i];
    }

    value.value.fv = real_gy;
    for(i = 0; i<4; i++)
    {
        data[i+18] = value.value.cv[i];
    }

    value.value.fv = real_gz;
    for(i = 0; i<4; i++)
    {
        data[i+22] = value.value.cv[i];
    }

    value.value.fv = real_mx;
    for(i = 0; i<4; i++)
    {
        data[i+26] = value.value.cv[i];
    }

    value.value.fv = real_my;
    for(i = 0; i<4; i++)
    {
        data[i+30] = value.value.cv[i];
    }

    value.value.fv = real_mz;
    for(i = 0; i<4; i++)
    {
        data[i+34] = value.value.cv[i];
    }

    dealSendData(data);
}


void pushPS2()
{
    int i=0;
    int8u  data[50];
    comvalue value;
    memset(data,0,50);
    if(ps2key == 0 && ps2mode == 1 )
    {
        //return;
    }
    data[0] = 0x07;
    data[1] = 0x0c;
    data[2] = ps2key;
    data[3] = ps2mode;
    data[4] = PStwoAnologData[0];
    data[5] = PStwoAnologData[1];
    data[6] = PStwoAnologData[2];
    data[7] = PStwoAnologData[3];
    dealSendData(data);
}

void pushWarn()
{
    int i=0;
    int8u  data[50];
    comvalue value;
    memset(data,0,50);
    data[0] = 0x05;
    data[1] = 0xa1;
    data[2] = warningFlag[0];
    data[3] = warningFlag[1];
    data[4] = warningFlag[2];
    data[5] = warningFlag[3];
    dealSendData(data);
}

void dealSendData(int8u *buf)
{
    int8u  data[200];
    OS_CPU_SR cpu_sr=0;
    int length = 0;
    int i;
    memset(data,0,200);
    length = buf[0];
    data[0] = 0xaa;
    data[1] = length+3;
    for(i=1; i<=length; i++)
    {
        data[i+1] = buf[i];
    }
    data[length+2] = CheckXor(data,length+2);

    OS_ENTER_CRITICAL();
    QueueWriteStr(UART4SendBuf,(char*)data,length+3);
    OS_EXIT_CRITICAL();
    //delay_ms(1);
    // OSTimeDlyHMSM(0, 0,0,1);
}

void DealComData(void *buf)
{
    int8u i;
    comvalue tempValue;
    //QueueWriteStr(UART2SendBuf,datatemp,50);

    memset(ReceivedOneframe,0,80);
    memset(responseOneframe,0,30);

    if (buf != datatemp || uart4_len<5 || uart4_len>sizeof(ReceivedOneframe) ||
        datatemp[0]!=0xcc || datatemp[1]!=uart4_len ||
        CheckXor(datatemp,uart4_len)!=0) return;
    if (datatemp[2]==3 && uart4_len>14) return;
    memcpy(ReceivedOneframe,datatemp,uart4_len);
    uart4_len=0;

    if(ReceivedOneframe[0] == 0xcc) // 0xcc = 上位机(树莓派)下发的命令帧
    {
        //printf("          %02X %02X %02X %02X %02X\n\n\n", ReceivedOneframe[0], ReceivedOneframe[1], ReceivedOneframe[2], ReceivedOneframe[3],ReceivedOneframe[4]);
        responseOneframe[0] = 0xdd;

        switch(ReceivedOneframe[2])//第三个字节是命令字
        {
        case 0x00: //心跳响应，返回0x00，表示正常运行
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = 0x00;
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x01: //设置运动速度和方向
            if(ReceivedOneframe[1] != 0x10)//第一个字节是数据长度，0x10是有效指令长度
            {
                responseOneframe[3] = 0x01;//数据长度错误，返回0x01
            } else {
                if(get_data_analyze((int8u*)ReceivedOneframe) != 0)//解析数据，判断是否有效指令
                {
                    responseOneframe[3] = 0x01;//数据错误，返回0x01
                } else {
                    responseOneframe[3] = 0x00;
                }
            }
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x02: //超声波避障等级
            if(ReceivedOneframe[1] != 0x0c)
            {
                responseOneframe[3] = 0x01;
            } else {
                for(i = 0; i<4; i++)
                {
                    tempValue.value.cv[i] = ReceivedOneframe[i+3];
                }
                UltrasonicObstacleLeft = tempValue.value.fv;
                for(i = 0; i<4; i++)
                {
                    tempValue.value.cv[i] = ReceivedOneframe[i+7];
                }
                UltrasonicObstacleRight = tempValue.value.fv;
                responseOneframe[3] = 0x00;
            }
            //temp = ReceivedOneframe[3]*256 + ReceivedOneframe[4];


            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x03: //读取到卡号

            //memset(rdidbuf,0,10);
            for(i=0; i<(ReceivedOneframe[1]-4); i++)
            {
                rdidbuf[i] = ReceivedOneframe[i+3];
                //rdidbuf[i] = 0;
            }
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = 0x01;
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x04: //设置红外避障
            isInfraredObstacle = ReceivedOneframe[3];
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = 0x00;
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x05: // 无线透传
            QueueWriteStr(UART3SendBuf,(char*)ReceivedOneframe+3,ReceivedOneframe[1]-4);
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = 0x00;
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x06: //设置蜂鸣器状态
            if(ReceivedOneframe[3] == 1)
            {
                isBuzzerOpen = 1;
            } else
            {
                isBuzzerOpen = 0;
            }
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = 0x00;
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x07: //设置舵机
            Engine1(ReceivedOneframe[3]);
            Engine2(ReceivedOneframe[4]);
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = runDirection>>8;
            responseOneframe[3] = 0x00;
            responseOneframe[4] = CheckXor(responseOneframe,4);
            break;
        case 0x53: //获取RFID卡号
            responseOneframe[1] = 0x08;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = rdidbuf[0];
            responseOneframe[4] = rdidbuf[1];
            responseOneframe[5] = rdidbuf[2];
            responseOneframe[6] = rdidbuf[3];
            responseOneframe[7] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x54: //获取超声波避障范围
            responseOneframe[1] = 0x06;
            responseOneframe[2] = ReceivedOneframe[2];
//            responseOneframe[3] = UltrasonicObstacle>>8;
//           responseOneframe[4] = UltrasonicObstacle&0xff;
            responseOneframe[5] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x55: //获取红外避障状态
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = isInfraredObstacle;
            responseOneframe[4] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x57: //获取蜂鸣器状态
            responseOneframe[1] = 0x05;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = isBuzzerOpen;
            responseOneframe[4] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x59: //获取温湿度值
            responseOneframe[1] = 0x08;
            responseOneframe[2] = ReceivedOneframe[2];

            //responseOneframe[7] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x5a: //获取超声波测距
            responseOneframe[1] = 0x08;
            responseOneframe[2] = ReceivedOneframe[2];
            if(length<0 || length>400)
            {
                responseOneframe[3] = 0xff;
                responseOneframe[4] = 0xff;
            } else
            {
                responseOneframe[3] = (int16u)(length*10.0)>>8;
                responseOneframe[4] = (int16u)(length*10.0)&0xff;
            }
            if(length2 < 0 || length2 > 400)
            {
                responseOneframe[5] = 0xff;
                responseOneframe[6] = 0xff;
            } else
            {
                responseOneframe[5] = (int16u)(length2*10.0)>>8;
                responseOneframe[6] = (int16u)(length2*10.0)&0xff;
            }
            responseOneframe[7] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x5b: //获取红外避障传感器状态
            responseOneframe[1] = 0x07;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = InfraredObstacleState[0];
            responseOneframe[4] = InfraredObstacleState[1];
            responseOneframe[5] = InfraredObstacleState[2];
            responseOneframe[6] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x5c: //获取红外避障传感器状态
            responseOneframe[1] = 0x12;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = ADC_SampleValue[0]>>8;
            responseOneframe[4] = ADC_SampleValue[0]&0xff;
            responseOneframe[5] = ADC_SampleValue[1]>>8;
            responseOneframe[6] = ADC_SampleValue[1]&0xff;
            responseOneframe[7] = ADC_SampleValue[2]>>8;
            responseOneframe[8] = ADC_SampleValue[2]&0xff;
            responseOneframe[9] = ADC_SampleValue[3]>>8;
            responseOneframe[10] = ADC_SampleValue[3]&0xff;
            responseOneframe[11] = ADC_SampleValue[4]>>8;
            responseOneframe[12] = ADC_SampleValue[4]&0xff;
            responseOneframe[13] = ADC_SampleValue[5]>>8;
            responseOneframe[14] = ADC_SampleValue[5]&0xff;
            responseOneframe[15] = ADC_SampleValue[6]>>8;
            responseOneframe[16] = ADC_SampleValue[6]&0xff;
            responseOneframe[17] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x5d: //获取红外避障传感器状态
            responseOneframe[1] = 0x16;
            responseOneframe[2] = ReceivedOneframe[2];
            /*responseOneframe[3] = T_X >>8;
            responseOneframe[4] = T_X&0xff;
            responseOneframe[5] = T_Y>>8;
            responseOneframe[6] = T_Y&0xff;
            responseOneframe[7] = T_Z>>8;
            responseOneframe[8] = T_Z&0xff;
            responseOneframe[9] = G_X>>8;
            responseOneframe[10] = G_X&0xff;
            responseOneframe[11] = G_Y>>8;
            responseOneframe[12] = G_Y&0xff;
            responseOneframe[13] = G_Z>>8;
            responseOneframe[14] = G_Z&0xff;
            responseOneframe[15] = M_X>>8;
            responseOneframe[16] = M_X&0xff;
            responseOneframe[17] = M_Y>>8;
            responseOneframe[18] = M_Y&0xff;
            responseOneframe[19] = M_Z>>8;
            responseOneframe[20] = M_Z&0xff;*/
            responseOneframe[21] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        case 0x5e: //获取摇杆数据
            responseOneframe[1] = 0x0a;
            responseOneframe[2] = ReceivedOneframe[2];
            responseOneframe[3] = ps2mode;
            responseOneframe[4] = ps2key;
            responseOneframe[5] = PStwoAnologData[0];
            responseOneframe[6] = PStwoAnologData[1];
            responseOneframe[7] = PStwoAnologData[2];
            responseOneframe[8] = PStwoAnologData[3];
            responseOneframe[9] = CheckXor(responseOneframe,responseOneframe[1]-1);
            break;
        }

        // QueueWriteStr(buf,(char*)responseOneframe,responseOneframe[1]); //响应数据
        //QueueWriteStr(UART2SendBuf,responseOneframe,responseOneframe[1]);
    } else if(ReceivedOneframe[0] == 0xbb)
    {

    }

}
int8u AT_RecvIII(int8u times,char *respond)
{
    while(times--)
    {
        if(AT_CommandRecv(UART1RecvBuf, 1000) != AT_OK)		    //接收AT命令回应
        {
            //QueueWriteStr(UART3SendBuf,"nothing!\r\n");
            continue;
        }
        //	QueueWriteStr(UART3SendBuf,"recv:");
        //	QueueWriteStr(UART3SendBuf, ATRecvBuf);		//将接收的数据发送到UART1
        if(AT_CommandComp(ATRecvBuf,respond))
            return AT_OK;
    }
    return AT_ERROR;						            //AT回应出错
}
/*********************************************************************************************************
**函数信息 ： AT_CommandRun
**功能描述 ： 命令发送、接收和处理
**输入参数 ：【sendbuf】命令发送缓冲区  【COMMAND】命令 【times】如果失败，命令发送重复次数
**输出参数 ：【AT_OK】成功，【AT_ERROR】失败
**调用提示 ：
********************************************************************************************************/
int8u AT_CommandRun(void *UARTXSendBuf, char *command,int8u times,char *respond)
{
    while(times--)
    {
        if(!AT_CommandSend((void*)UARTXSendBuf, command))		//发送AT命令
            continue;
        //QueueWriteStr(UART3SendBuf, command);
        if(!AT_RecvIII(times,respond))		    //接收AT命令回应
            continue;
        return AT_OK;
    }
    return AT_ERROR;
}
/*********************************************************************************************************
**函数信息 ： AT_CommandSend
**功能描述 ： 命令发送
**输入参数 ：【sendbuf】命令发送缓冲区  【COMMAND】命令 【times】如果失败，命令发送重复次数
**输出参数 ：【AT_OK】成功，【AT_ERROR】失败
**调用提示 ：
********************************************************************************************************/
int8u AT_CommandSend(void *sendbuf, char *Command)
{
    if(*Command == '\0')
        return AT_ERROR;
//	QueueWriteStr(sendbuf, Command);		//发送AT命令

    return AT_OK;
}

/*********************************************************************************************************
**函数信息 ： AT_CommandRecv
**功能描述 ： 命令回应数据接收
**输入参数 ：【recvbuf】接收缓冲区   【timeout】接收超时
**输出参数 ：【AT_OK】成功，【AT_ERROR】失败
**调用提示 ： 需要用到定时器 2 和全局变量 Timer2_count
********************************************************************************************************/
int8u AT_CommandRecv(void *recvbuf,int16u timeout)
{
    int16u  i,Queue_Num;
    Timer2_count = 0; 			              //接收超时开始计时
    while(!QueueNData((void*)recvbuf))	      //没有数据，等待
    {
        if(Timer2_count>timeout)
        {
            return AT_ERROR;
        }			  //超时，出错
        OSTimeDly(1);
    }
    ATRecv_Num = 0;
    while(1)
    {
        Queue_Num = QueueNData((void*)recvbuf);
        Timer2_count = 0; 		              //开始计时
        while((Queue_Num == QueueNData((void*)recvbuf)))	 //等待数据接收完成
        {
            if(Timer2_count > 5)
            {
                if(Queue_Num > sizeof(ATRecvBuf)) {
                    int8u unused;
                    while (Queue_Num--) QueueRead(&unused, recvbuf);
                    return AT_ERROR;
                }
                memset(ATRecvBuf,0xff,sizeof(ATRecvBuf));
                ATRecv_Num = Queue_Num;
                for(i=0; i<Queue_Num; i++)
                {
                    QueueRead(&ATRecvBuf[i], (void*)recvbuf);
                }

                return AT_OK;
            }
            OSTimeDly(1);
        }
        OSTimeDly(1);
    }
}
/*********************************************************************************************************
**函数信息 ： AT_CommandComp
**功能描述 ： 比较收到的命令是否与源字符串相同
**输入参数 ：【Command】目标字符串  【str】源字符串
**输出参数 ：【AT_OK】成功，【AT_ERROR】失败
**调用提示 ：
********************************************************************************************************/
int8u AT_CommandComp(void *command, char *str)
{
    if(strstr(command,str) == NULL)
        return AT_ERROR;
    else
        return AT_OK;
}

//RFID校验函数
int8u CheckXor (int8u *Buffer, int16u NByte)
{
    int8u uTemp = 0;
    while(NByte -- > 0) {
        uTemp ^= *Buffer++;
    }
    return(uTemp);
}


void  UART3_SendData(unsigned char SendData)
{
    USART_SendData(USART3, SendData);
    OSTimeDlyHMSM(0, 0, 0,1);
}

/*
*********************************************************************************************************
*                                   定义应用程序钩子函数(HOOK)
*
* 说明 : 这些函数被 os_cpu_c.c 中钩子(HOOK)调用。
*
* 返回 : 无
*********************************************************************************************************
*/

#if (OS_APP_HOOKS_EN > 0)

/* 当一个任务创建完成时，uCOS内核调用该函数。调用时中断是禁止状态 */
void  App_TaskCreateHook (OS_TCB *ptcb)
{
    (void)ptcb;
}

/* 当一个任务被删除后，uCOS内核调用该函数。调用时中断是禁止状态 */
void  App_TaskDelHook (OS_TCB *ptcb)
{
    (void)ptcb;
}

/* 这个函数被idle任务(CPU空闲时)调用。用户可以添加代码让CPU进入睡眠模式。调用时中断是使能状态*/
#if OS_VERSION >= 251
void  App_TaskIdleHook (void)
{
}
#endif

/* 该函数被uC/OS-II的统计任务调用，每秒调用一次。用户可以添加额外的统计代码 */
void  App_TaskStatHook (void)
{
//	DispRunFlag();

   LED3_TOGGLE;

}

/* 该函数在任务切换时被调用。调用时中断是禁止状态 */
#if OS_TASK_SW_HOOK_EN > 0
void  App_TaskSwHook (void)
{
}
#endif

/* 这个函数被 OS_TCBInit()调用，在初始化最后的任务控制块时调用。中断可能是禁止的也可能是使能的 */
#if OS_VERSION >= 204
void  App_TCBInitHook (OS_TCB *ptcb)
{
    (void)ptcb;
}
#endif

/* 这个函数在每次滴答时被调用。中断可能是禁止的也可能是使能的 */
#if OS_TIME_TICK_HOOK_EN > 0
void  App_TimeTickHook (void)
{
    SoftWdtISR();
}
#endif
#endif