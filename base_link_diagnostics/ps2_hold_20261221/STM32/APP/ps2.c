#include "motor.h"
#include "ps2.h"
#include "includes.h"
extern mt_ctrltype MT_CTRL;
extern motortype MT_MTS[4];
//extern SPI_HandleTypeDef SPIPORT;
extern int16s SPEED_XYR[3];
extern uint8_t CAL_SPEED;
uint8_t Txbuf[BUFFSIZE]={0x01,0x42,0xff,0xff,0xff,0xff,0xff,0xff,0xff},Rxbuf[BUFFSIZE]={0};
uint8_t ps2_busy = 0;
uint8_t lastmode = 0;

static void uDelay(uint32_t t)
{
	uint32_t i;
	for(i=0;i<t;++i)
		__nop();
}

void Ps2_task(mt_ctrltype *ctrl,motortype *mt)
{
	uint8_t i,j;
	uint8_t tmp,send;
	static uint32_t time_next = 0;
	uint32_t time_curr = OSTimeGet();//HAL_GetTick();
	if(time_curr <= time_next)
		return;
	if(ps2_busy == 0)
	{
		/*clean buf*/
		for(i=0;i<2;++i)
			Rxbuf[i] = 0;
		
		/*read data from ps2*/
		//HAL_SPI_TransmitReceive_DMA(&SPIPORT,Txbuf,Rxbuf,BUFFSIZE);
		GPIO_ResetBits(ENBANK, ENPORT);
		GPIO_ResetBits(ENBANK, ENPORT);
		uDelay(1);
		for(i=0;i<BUFFSIZE;++i)
		{
			tmp = 0;
			send = Txbuf[i];
			if((send & 0x01) == 0)
				{
					GPIO_ResetBits(SPIBANK, CMD);
				}
				else
				{
					GPIO_ResetBits(SPIBANK, CMD);
				}
				for(j=0;j<8;++j)
			{
				tmp >>= 1;
				send >>= 1;
				GPIO_ResetBits(SPIBANK, SCK);
				uDelay(1);
				if(1 == GPIO_ReadInputDataBit(SPIBANK,DAT))
					tmp |= 0x80;
				uDelay(71);
				GPIO_SetBits(SPIBANK, SCK);
				if((send & 0x01) == 0)
				{
					GPIO_ResetBits(SPIBANK, CMD);
				}
				else
				{
					GPIO_ResetBits(SPIBANK, CMD);
				}
				
				uDelay(74);
			}
			Rxbuf[i] = tmp;
			uDelay(70);
		}
		GPIO_SetBits(ENBANK, ENPORT);
		
		/*slove ps2 data*/
		if((Rxbuf[1]==0x73)&&(Rxbuf[2]==0x5a))
		{
			//mode0
			/*if(lastmode != 0)
			{
				Motor_PID_Enable(ctrl,mt);
				lastmode = 0;
			}*/
			SPEED_XYR[0]=(Rxbuf[7]<<3)-1023;
			SPEED_XYR[1]=-(Rxbuf[8]<<3)+1023;
			SPEED_XYR[2]=(Rxbuf[5]<<3)-1023;
			
			SPEED_XYR[0] = (SPEED_XYR[0] <= JOY_TH && SPEED_XYR[0] >= -JOY_TH)?0:SPEED_XYR[0];
			SPEED_XYR[1] = (SPEED_XYR[1] <= JOY_TH && SPEED_XYR[1] >= -JOY_TH)?0:SPEED_XYR[1];
			SPEED_XYR[2] = (SPEED_XYR[2] <= JOY_TH && SPEED_XYR[2] >= -JOY_TH)?0:SPEED_XYR[2];
			
			CAL_SPEED = 1;
			//Motor_unlock(&MT_CTRL);
			//Set_blink(1,6);//ms
		}
		else if((Rxbuf[1]==0x41)&&(Rxbuf[2]==0x5a))
		{
			//mode1
			//Searchpath(SPEED_XYR,mt);
			//CAL_SPEED = 1;
		}
		/*else 
		{
			Motor_lock(&MT_CTRL);
		}*/
		time_next = time_curr + 10;
		//ps2_busy = 1;
	}
}

