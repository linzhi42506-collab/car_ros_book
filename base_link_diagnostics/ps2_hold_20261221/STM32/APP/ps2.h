#ifndef __PS2_H__
#define __PS2_H__

#define ENBANK GPIOA
#define ENPORT GPIO_Pin_4
#define MT_CTRL common_mt_ctrl
#define MT_MTS motors
#define SPIPORT hspi1
#define SPEED_XYR speed_xyr
#define CAL_SPEED cal_speed
#define BUFFSIZE 9
#define SPIBANK GPIOA
#define SCK GPIO_Pin_5
#define CMD GPIO_Pin_7
#define DAT GPIO_Pin_6
#define JOY_TH 10

void Ps2_task(mt_ctrltype *ctrl,motortype *mt);

#endif
