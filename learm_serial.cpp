#include <sstream>
#include "ros/ros.h"
#include "std_msgs/String.h"
#include <serial/serial.h>
#include <arm_msgs/Armctr.h>

serial::Serial ser;
#define	sBUFFERSIZE	200//send buffer size ´®¿Ú·¢ËÍ»º´æ³¤¶È
unsigned char s_buffer[sBUFFERSIZE];//·¢ËÍ»º´æ
ros::Publisher chatter_pub;
//void cmdCallback(const arm_msgs::Armctr& cmd_data){
void cmdCallback(const arm_msgs::ArmctrConstPtr& cmd_data){
    memset(s_buffer,0,sizeof(s_buffer));
    s_buffer[0] = 0x55;
    s_buffer[1] = 0x55;
   if(cmd_data->cmd == 6)
   {
	s_buffer[2] = 0x05;
	s_buffer[3] = 0x06;
	if(cmd_data->actionid == 0)
	{
		return ;
	}
	s_buffer[4] = cmd_data->actionid;
	s_buffer[5] = cmd_data->actiontimes;
	if(cmd_data->actiontimes == 0)
	{
		s_buffer[5] = 1;
	}
	s_buffer[6] = 0x00;
    	if(ser.isOpen()){
		ser.write(s_buffer,7);
    	}
    }else if(cmd_data->cmd == 7)
    {
    	s_buffer[2] = 0x02;
	s_buffer[3] = 0x07;
    	if(ser.isOpen()){
		ser.write(s_buffer,4);
    	}
    }else if(cmd_data->cmd == 3)
    {
    	s_buffer[2] = 0x17;
	s_buffer[3] = 0x03;
    	s_buffer[4] = cmd_data->prm1;
	s_buffer[5] = cmd_data->prm2;
    	s_buffer[6] = cmd_data->prm3;
    	s_buffer[7] = cmd_data->prm4;
    	s_buffer[8] = cmd_data->prm5;
    	s_buffer[9] = cmd_data->prm6;
    	s_buffer[10] = cmd_data->prm7;
    	s_buffer[11] = cmd_data->prm8;
    	s_buffer[12] = cmd_data->prm9;
    	s_buffer[13] = cmd_data->prm10;
    	s_buffer[14] = cmd_data->prm11;
    	s_buffer[15] = cmd_data->prm12;
	s_buffer[16] = cmd_data->prm13;
	s_buffer[17] = cmd_data->prm14;
	s_buffer[18] = cmd_data->prm15;
	s_buffer[19] = cmd_data->prm16;
	s_buffer[20] = cmd_data->prm17;
	s_buffer[21] = cmd_data->prm18;
	s_buffer[22] = cmd_data->prm19;
	s_buffer[23] = cmd_data->prm20;
	s_buffer[24] = cmd_data->prm21;
    	if(ser.isOpen()){
		ser.write(s_buffer,25);
		chatter_pub.publish(*cmd_data);
		ROS_INFO("serial is send!");	
    	}else
	{
		ROS_INFO("serial is not open!");	
	}
    }else
    {
   	 
    	ROS_INFO("cmd is unknow!");
    }
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "fy_arm_node");
  
  ros::NodeHandle n;
  ros::NodeHandle m("~");
  
  ros::Subscriber cmd_subscriber; 
  chatter_pub = n.advertise<arm_msgs::Armctr>("/learm/joint_state", 1000);
  cmd_subscriber = n.subscribe("/learm/ctr",1000,  &cmdCallback);
  std::string port;
  int baud;
  m.param<std::string>("arm_port",port,"/dev/learm");
  m.param<int>("arm_baud",baud,9600);
 
  try 
  { 
        ser.setPort(port); 
        ser.setBaudrate(baud); 
        serial::Timeout to = serial::Timeout::simpleTimeout(1000); 
        ser.setTimeout(to); 
        ser.open(); 
  }
  catch (serial::IOException& e) 
  { 
      ROS_INFO("leArm unable to open port :%s",port.c_str()); 
      return -1; 
  }     
  if(ser.isOpen()) 
  { 
      ROS_INFO("leArm Serial Port initialized:%s",port.c_str()); 
  } 
  else 
  { 
      return -1;
  } 
  ros::spin();
  


  return 0;
}
