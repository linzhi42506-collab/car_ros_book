#include "AM231X.h"


unsigned char IIC_TX_Buffer[]={0x03,0x00,0x04}; //读温湿度命令（无CRC校验）
unsigned char IIC_RX_Buffer[IIC_RX_Length] = {0x00};//读回的温湿度
unsigned char WR_Flag;
unsigned int Humidity = 0, Temperature = 0;
//***************************************************
u8 WriteNByte(unsigned char sla,unsigned char *s,unsigned char n)
{
   unsigned char i;
   
   IIC_Start();  //启动I2C
   IIC_SendByte(sla);//发送器件地址
	
   if(!READ_SDA)
   {	
      WR_Flag = 1;
			return 0;
   }
   for(i=0;i<n;i++)//写入8字节数据
   {
      IIC_SendByte(*(s+i));
			if(!READ_SDA)
			{
				WR_Flag = 1;
				return(0);
			}
   }
	

   IIC_Stop();
   return 1;
}
u8 ReadNByte(unsigned char Sal, unsigned char *p,unsigned char n)
{
  unsigned char i;
  IIC_Start();    // 启动I2C
  IIC_SendByte((Sal)| 0x01); //发送器件地址
	
  if(!READ_SDA)
  {
  	WR_Flag = 1;
		return 0;
  }

  delay_us(30); // 延时时间必须大于30us 只要大于 30us 以上的值都可以 但是最好不要太长 ，测试时，试过25MS都OK！ 
        
  for(i=0;i<n-1;i++)  //读取字节数据
  {
     *(p+i)=IIC_RecvByte(); //读取数据
     IIC_SendACK(0); 
  }
  *(p+n-1)=IIC_RecvByte();        
	IIC_SendACK(1)	;
  IIC_Stop(); 
  return 1;	 
}
///计算CRC校验码	
unsigned int CRC16(unsigned char *ptr, unsigned char len)
{
   unsigned int crc=0xffff;
   unsigned char i;
   while(len--)
   {
       crc ^=*ptr++;
       for(i=0;i<8;i++)
	   {
	       if(crc & 0x1)
		   {
		      crc>>=1;
			  crc^=0xa001;
		   }
		   else
		   {
		      crc>>=1;
		   }
	   }
   }
   return crc;
}
	//检测CRC校验码是否正确
unsigned char CheckCRC(unsigned char *ptr,unsigned char len)
{
  unsigned int crc;
	crc=(unsigned int)CRC16(ptr,len-2);
	if(ptr[len-1]==(crc>>8) && ptr[len-2]==(crc & 0x00ff))
	{
	    return 0xff;
	}
	else
	{
	   return 0x0;
	}
}
void Waken(void)
{
	IIC_Start();       // 启动I2C
	IIC_SendByte(IIC_Add); // 发送器件地址

	if(!READ_SDA)

	//{printf("---------");}	       // 唤醒指令时 传感器不会回ACK 但是第一定要发检测ACK的时钟 否则会出错
	delay_ms(2);       // 至少延时1个Ms	说明书里，有个最大值 ，实际当中 你只要大于1MS
	IIC_Stop();	
}

void UARTSend_Nbyte(void)
{
		double Tmp1,Tmp2;
		Clear_Data(); // 清除收到数据
		WR_Flag = 0;
		Waken();	  // 唤醒传感器
		//发送读指令
		WriteNByte(IIC_Add,IIC_TX_Buffer,3);//发送读取或写数据命令后，至少等待2MS（给探头返回数据作时间准备）
		delay_ms(2);    //读返回数据
		ReadNByte(IIC_Add,IIC_RX_Buffer,8);
		delay_ms(2);
		IIC_SDA=1;
		IIC_SCL=1;	//确认释放总线
		//通过串口向上发送传感器数据

/***************************************************/
	
 if(WR_Flag == 0)
	 {
			 if(CheckCRC(IIC_RX_Buffer,8))
			 {						
					Tmp1 = IIC_RX_Buffer[2]*256+IIC_RX_Buffer[3];	   	
					Humidity = Tmp1;
					Tmp1=Tmp1/10;				 
					Tmp2 = IIC_RX_Buffer[4]*256+IIC_RX_Buffer[5];
					Temperature = Tmp2;	  
					Tmp2=Tmp2/10;	
					//printf("\n\n--------------温湿度检测---------------\n");			 
				//	printf("湿度：%.1f%%   温度：%.1f℃\n",Tmp1,Tmp2);
			 }
			 else
			 {
					//printf("Data: CRC Wrong\n"); 
			 }
		}
		else
		{
			//printf("Sensor Not Connected\n"); 
		}	   			  
} 

void Clear_Data ()		//接收数据清零
{
	int i;
	for(i=0;i<IIC_RX_Length;i++)
	{
	IIC_RX_Buffer[i] = 0x00;
	}
}






