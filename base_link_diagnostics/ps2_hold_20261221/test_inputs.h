/* Host peripherals for the supplied, unmodified ultrasonic driver. */
#include "pstwo.h"
#include "hc-sr04.h"
#include <math.h>
extern volatile unsigned char warningFlag[5];
extern unsigned char uw_alarm(float,float,float,float);
extern void ps2_motion(unsigned char,unsigned char,unsigned short);
extern void guard_status(unsigned char *);
extern u32 msHcCount;
static int echo_mode, echo_pin, level, width_us;
static int trigger[6];
static int host_echo(int pin){
    assert(pin==echo_pin);
    if(echo_mode>=0) return echo_mode;
    level=!level;
    return level;
}
void delay_us(u32 n){(void)n;}
void TIM_Cmd(TIM_TypeDef *timer,FunctionalState state){
    assert(timer==TIM7);
    if(state==ENABLE) msHcCount=width_us/1000;
}
uint16_t TIM_GetCounter(TIM_TypeDef *timer){assert(timer==TIM7);return width_us%1000;}
INT8U OSTimeDlyHMSM(INT8U h,INT8U m,INT8U s,INT16U ms){return 0;}
#undef PEin
#undef PEout
#define PEin(n) host_echo(n)
#define PEout(n) trigger[n]
#include "hc-sr04.c"
static void sonar_test(void){
    float (*read_cm)(void);
    for(echo_pin=2;echo_pin<=4;echo_pin+=2){
        read_cm=echo_pin==4?Hcsr04GetLength:Hcsr04GetLength2;
        echo_mode=0;assert(read_cm()==0);
        echo_mode=1;assert(read_cm()==0);
        echo_mode=-1;level=0;
        width_us=58*123;assert(read_cm()==123);
        width_us=58*400;assert(read_cm()==400);
        width_us=58*401;assert(read_cm()==0);
    }
    assert(!uw_alarm(0,0,0,0) && !uw_alarm(374,-1,0,0));
    assert(!uw_alarm(374,0,200,0) && !uw_alarm(0,30,0,300));
    assert(uw_alarm(19,120,200,200)==1 && uw_alarm(100,19,200,200)==2);
    assert(uw_alarm(0,30,200,0)==3 && uw_alarm(30,0,0,200)==4);
    assert(uw_alarm(30,NAN,0,200)==4);
    puts("PASS: both real HC-SR04 functions with simulated echoes/timeouts, threshold gating");
}
static void reset_test(void){
    MotionGuard reset={0};motion_guard=reset;
    warningFlag[0]=warningFlag[1]=0;TIM6_IRQHandler();assert(!pwm());
}
static unsigned short mask_for(int key){
    return (unsigned short)(key?~(1u<<(key-1)):0xffffu);
}
static void pad(int key){ps2_motion(0x41,0x5a,mask_for(key));}
static void neutral(void){pad(0);pad(0);pad(0);}
static void updates(void){
    MotionSolution();
    Control_1.OwenValue=wheel1Speed;Control_2.OwenValue=wheel2Speed;
    Control_3.OwenValue=wheel3Speed;Control_4.OwenValue=wheel4Speed;
    guard_applied(&motion_guard);
}
static void press(int k){
    neutral();pad(k);assert(!motion_guard.demand);pad(k);
    assert(motion_guard.manual_key==k && motion_guard.demand);
    updates();TIM6_IRQHandler();assert(pwm());
}
static void pad_tests(void){
    int i;
    unsigned char info[10]={0};
    int keys[]={PSB_PAD_UP,PSB_PAD_DOWN,PSB_PAD_LEFT,PSB_PAD_RIGHT,PSB_L1,PSB_R1};
    const char *signs[]={"++++","----","+-+-","-+-+","+--+","-++-"};
    reset_test();
    for(i=0;i<100;i++)pad(PSB_PAD_UP);
    assert(!motion_guard.demand);
    for(i=0;i<6;i++){
        const char *s=signs[i];
        float v=i<4?.20f:.40f*.21125f;
        press(keys[i]);
        assert(fabsf(wheel1Speed-(s[0]=='+'?v:-v))<1e-6f);
        assert(fabsf(wheel2Speed-(s[1]=='+'?v:-v))<1e-6f);
        assert(fabsf(wheel3Speed-(s[2]=='+'?v:-v))<1e-6f);
        assert(fabsf(wheel4Speed-(s[3]=='+'?v:-v))<1e-6f);
        channels(TIM1->CCR3,TIM1->CCR4,wheel1Ctr,s[0]);
        channels(TIM1->CCR2,TIM1->CCR1,wheel2Ctr,s[1]);
        channels(TIM3->CCR2,TIM3->CCR1,wheel3Ctr,s[2]);
        channels(TIM3->CCR3,TIM3->CCR4,wheel4Ctr,s[3]);
        guard_status(info);
        assert(info[0]==9 && info[1]==0xa2 && info[2]==0x31 && info[3]==0 &&
               info[4] && info[5]==keys[i] && info[6] && info[9]);
        pad(0);TIM6_IRQHandler();assert(!pwm());
    }
    neutral();ps2_motion(0x73,0x5a,mask_for(5));ps2_motion(0x73,0x5a,mask_for(5));
    assert(motion_guard.demand);
    ps2_motion(0x73,0,mask_for(5));assert(!motion_guard.demand);
    press(5);ps2_motion(0x41,0x5a,mask_for(5)&mask_for(6));TIM6_IRQHandler();assert(!pwm());
    press(5);ps2_motion(0xff,0xff,0xffff);TIM6_IRQHandler();assert(!pwm());
    press(5);pad(7);TIM6_IRQHandler();assert(!pwm());
    for(i=0;i<90;i++)pad(7);
    assert(!motion_guard.demand);
    /* Run the actual TIM6 gate without simulating 10 s of stalled motors. */
    for(i=0;i<6;i++){
        int t;
        press(keys[i]);
        for(t=2;t<=10000;t++){
            if(t%10==0){pad(keys[i]);updates();}
            assert(guard_tick(&motion_guard));
            assert(motion_guard.manual_key==keys[i] && !motion_guard.fault);
        }
        pad(0);TIM6_IRQHandler();
        assert(!motion_guard.demand && !motion_guard.fault && !pwm());
    }
    press(5);
    for(i=2;i<=80;i++){
        if(i%10==0)pad(5);
        if(i<80)assert(guard_tick(&motion_guard));
        else TIM6_IRQHandler();
    }
    assert(!pwm() && motion_guard.fault==2);
    reset_test();
    press(7);
    for(i=2;i<=80;i++){if(i%10==0)updates();TIM6_IRQHandler();if(i<80)assert(motion_guard.demand && !motion_guard.fault);}
    assert(!pwm() && motion_guard.fault==5);
    assert(!command(0,0));neutral();pad(5);pad(5);assert(!motion_guard.demand);
    puts("PASS: 6 PS2 keys, digital/analog, invalid polls, release, factory speeds, 10 s holds, missing polls, control stall");
    reset_test();press(5);
    assert(!command(-.08f,0));TIM6_IRQHandler();assert(!pwm());
    assert(command(0,0));neutral();pad(5);pad(5);assert(!motion_guard.demand);
    assert(command(.08f,0));
    for(i=1;i<=250;i++){
        if(i%10==1){pad(7);updates();}
        TIM6_IRQHandler();
        if(i<250)assert(pwm() && wheel1Speed>0 && !motion_guard.manual_key);
    }
    assert(!pwm() && motion_guard.fault==1);
    guard_status(info);assert(info[3]==1 && !info[4] && !info[5] && !info[6] && !info[9]);
    reset_test();press(5);assert(command(0,0));TIM6_IRQHandler();assert(!pwm());
    for(i=0;i<260;i++){pad(5);TIM6_IRQHandler();}
    assert(!motion_guard.demand);
    press(5);warningFlag[0]=uw_alarm(10,0,200,0);pad(5);TIM6_IRQHandler();
    assert(!pwm() && motion_guard.fault==3);
    reset_test();assert(command(0,0));warningFlag[1]=1;assert(!command(.08f,0));
    assert(motion_guard.fault==4);
    reset_test();warningFlag[0]=uw_alarm(374,0,0,0);direction(.08f,0,0,"++++",0);
    puts("PASS: UART/PS2 arbitration, stale input isolation, alarms, status, 374/0 disabled");
}
