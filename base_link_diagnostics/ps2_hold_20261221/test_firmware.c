/* Link real firmware functions to simulated TIM peripherals, with no hardware I/O. */
#include "includes.h"
#include "motion_guard.h"
#include "uart4_frame.h"
#include "PID.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
TIM_TypeDef fake_timers[9];
INT8U OSIntNesting;
OS_CPU_SR OS_CPU_SR_Save(void){return 0;}
void OS_CPU_SR_Restore(OS_CPU_SR cpu_sr){(void)cpu_sr;}
void OSIntExit(void){--OSIntNesting;}
ITStatus TIM_GetITStatus(TIM_TypeDef *t,uint16_t n){return SET;}
void TIM_ClearITPendingBit(TIM_TypeDef *t,uint16_t n){}
void TIM_SetCounter(TIM_TypeDef *t,uint16_t n){t->CNT=n;}
extern struct PID Control_1,Control_2,Control_3,Control_4;
void TIM6_IRQHandler(void);
extern float wheel1Speed,wheel2Speed,wheel3Speed,wheel4Speed;
extern float wheel1Ctr,wheel2Ctr,wheel3Ctr,wheel4Ctr;
static int command3(float vx,float vy,float wz,int corrupt){
    unsigned char b[16]={0xcc,16,1};
    int i,ok=0;
    MotionFrame f={{0},0};
    memcpy(b+3,&vx,4);
    memcpy(b+7,&vy,4);
    memcpy(b+11,&wz,4);
    b[15]=CheckXor(b,15)^corrupt;
    for(i=0;i<16;i++) if(frame_byte(&f,b[i])) ok=(get_data_analyze(f.bytes)==0);
    return ok;
}
static int command(float vx,int corrupt){return command3(vx,0,0,corrupt);}
static void cycle(void){
    Control_1.OwenValue=Control_2.OwenValue=Control_3.OwenValue=Control_4.OwenValue=0.16f;
    guard_applied(&motion_guard);
}
static int pwm(void){
    return TIM1->CCR1|TIM1->CCR2|TIM1->CCR3|TIM1->CCR4|
           TIM3->CCR1|TIM3->CCR2|TIM3->CCR3|TIM3->CCR4;
}
static void channels(int positive,int negative,float output,char sign){
    assert(output>=1 && output<65535);
    assert(positive==(sign=='+'?(int)output:0));
    assert(negative==(sign=='-'?(int)output:0));
}
static void direction(float x,float y,float w,const char *signs,int asymmetric){
    assert(command(0,0));
    TIM6_IRQHandler();
    assert(!pwm());
    assert(command3(x,y,w,0));
    MotionSolution();
    Control_1.OwenValue=wheel1Speed;
    Control_2.OwenValue=wheel2Speed;
    Control_3.OwenValue=wheel3Speed;
    Control_4.OwenValue=wheel4Speed;
    guard_applied(&motion_guard);
    TIM6_IRQHandler();
    if(asymmetric){
        assert((int)wheel3Ctr!=(int)wheel4Ctr);
        fprintf(stderr,"M3 reverse: CCR1=%u expected=%u M4=%u\n",
                (unsigned)TIM3->CCR1,(unsigned)wheel3Ctr,(unsigned)wheel4Ctr);
        assert(TIM3->CCR1==(unsigned)wheel3Ctr);
    }
    channels(TIM1->CCR3,TIM1->CCR4,wheel1Ctr,signs[0]);
    channels(TIM1->CCR2,TIM1->CCR1,wheel2Ctr,signs[1]);
    channels(TIM3->CCR2,TIM3->CCR1,wheel3Ctr,signs[2]);
    channels(TIM3->CCR3,TIM3->CCR4,wheel4Ctr,signs[3]);
    assert(command(0,0));
    TIM6_IRQHandler();
    assert(!pwm());
}
#include "test_inputs.h"
int main(void){
    int i;
    MotionGuard init={0};
    assert(!command(.167f,0));
    assert(command(0,0));
    assert(command(.167f,0));
    cycle();
    TIM6_IRQHandler();
    assert(pwm());
    assert(command(0,0));
    TIM6_IRQHandler();
    assert(!pwm());
    assert(command(.167f,0));
    for(i=1;i<=46660;i++){
        if(i%10==1)cycle();
        if(i%50==0)assert(!command(.167f,1));
        TIM6_IRQHandler();
        if(i<250) assert(pwm());
        else assert(!pwm());
    }
    assert(motion_guard.fault);
    assert(!command(0,0));
    for(i=0;i<50;i++)assert(!command(.167f,0));
    TIM6_IRQHandler();assert(!pwm());
    puts("PASS: zero startup interlock, zero command, corrupt frames, 250-tick cutoff, 46660 ticks, 50-command burst");
    motion_guard=init;
    assert(command(0,0));assert(command(.16f,0));cycle();
    for(i=1;i<=80;i++){
        if(i==50)assert(command(.16f,0));
        TIM6_IRQHandler();
        if(i<80)assert(pwm());
    }
    assert(!pwm() && motion_guard.fault);
    puts("PASS: control task stalled with command refresh, PWM off at tick 80");
    motion_guard=init;
    direction(-.16f,.08f,0,"----",1);
    direction(-.08f,0,0,"----",0);
    direction(0,.08f,0,"+-+-",0);
    direction(0,-.08f,0,"-+-+",0);
    direction(0,0,.30f,"+--+",0);
    direction(0,0,-.30f,"-++-",0);
    puts("PASS: independent M3 reverse, back, left, right, ccw, cw and PWM off");
    sonar_test();pad_tests();
    return 0;
}
