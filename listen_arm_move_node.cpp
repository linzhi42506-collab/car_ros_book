/**
 * ¸ÃÀý³Ì½«¶©ÔÄchatter»°Ìâ£¬ÏûÏ¢ÀàÐÍString
 */
 
#include "ros/ros.h"
#include "std_msgs/String.h"
#include <arm_msgs/Armctr.h>
#include "sensor_msgs/JointState.h"
#include <iostream>
#include <actionlib/server/simple_action_server.h>
#include <control_msgs/FollowJointTrajectoryAction.h>
#include <std_msgs/Float32MultiArray.h>
#include<thread>


using namespace std;
typedef actionlib::SimpleActionServer<control_msgs::FollowJointTrajectoryAction> Server;
#define	sBUFFERSIZE	200//send buffer size ´®¿Ú·¢ËÍ»º´æ³¤¶È
unsigned char s_buffer[sBUFFERSIZE];//·¢ËÍ»º´æ
int arm_value[6];//·¢ËÍ»º´æ
ros::Publisher arm_ctr_pub;
ros::Publisher arm_pub_joint;

std::basic_string<char> Link1;
std::basic_string<char> Link2;
std::basic_string<char> Link3;
std::basic_string<char> Link4;
std::basic_string<char> Link5;
std::basic_string<char> Link6;
 
/* 目标位置 */
double cp1;
double cp2;
double cp3;
double cp4;
double cp5;
double cp6;
 
/* 目标位置 */
double tp1;
double tp2;
double tp3;
double tp4;
double tp5;
double tp6;

int init_joint = 0;

void realjointCallback(const arm_msgs::ArmctrConstPtr& msg)
{
		
    	ROS_INFO("real joint is receive");
    sensor_msgs::JointState js;
    js.name.resize(6);
    js.position.resize(6);
    js.name[0] = "joint_base_second";
    js.name[1] = "joint_second_third";
    js.name[2] = "joint_third_fourth";
    js.name[3] = "joint_fourth_fifth";
    js.name[4] = "joint_fifth_sixth";
    js.name[5] = "joint_sixth_seventh_1_1";
    js.position.clear();
    js.position.push_back(((float)(((msg->prm21*256)+msg->prm20)-500)/636.942675)-1.57);
    js.position.push_back(((float)(((msg->prm18*256)+msg->prm17)-500)/636.942675)-1.57);
    js.position.push_back(((float)(((msg->prm15*256)+msg->prm14)-500)/636.942675)-1.57);
    js.position.push_back(((float)(((msg->prm12*256)+msg->prm11)-500)/636.942675)-1.57);
    js.position.push_back(((float)(((msg->prm9*256)+msg->prm8)-500)/636.942675)-1.57);
    js.position.push_back(((float)(((msg->prm6*256)+msg->prm5)-500)/636.942675)-1.57);
    js.header.stamp = ros::Time::now(); 
    arm_pub_joint.publish(js);
}

// ½ÓÊÕµ½¶©ÔÄµÄÏûÏ¢ºó£¬»á½øÈëÏûÏ¢»Øµ÷º¯Êý
void chatterCallback(const sensor_msgs::JointStateConstPtr& msg)
{
	if(init_joint != 0)
	{
		return;
	}
	init_joint = 1;
	arm_msgs::Armctr value;
	arm_value[0] = ((msg->position[0]+1.57)*636.942675)+500;	
	arm_value[1] = ((msg->position[1]+1.57)*636.942675)+500;	
	arm_value[2] = ((msg->position[2]+1.57)*636.942675)+500;	
	arm_value[3] = ((msg->position[3]+1.57)*636.942675)+500;	
	arm_value[4] = ((msg->position[4]+1.57)*636.942675)+500;
    arm_value[5] = ((msg->position[5]+1.57)*636.942675)+500;
    //arm_value[5] = 1000;
	value.cmd = 3;
	value.prm1 = 0x06;
	value.prm2 = 0xd0;
	value.prm3 = 0x07;
	
	value.prm4 = 0x01;
	value.prm5 = arm_value[5] & 0xff;
	value.prm6 = (arm_value[5] >> 8) &0xff;
		
	
	value.prm7 = 0x02;
	value.prm8 = arm_value[4] & 0xff;
	value.prm9 = (arm_value[4] >> 8) &0xff;
	
	value.prm10 = 0x03;
	value.prm11 = arm_value[3] & 0xff;
	value.prm12 = (arm_value[3] >> 8) &0xff;
	
	value.prm13 = 0x04;
	value.prm14 = arm_value[2] & 0xff;
	value.prm15 = (arm_value[2] >> 8) &0xff;
	
	value.prm16 = 0x05;
	value.prm17 = arm_value[1] & 0xff;
	value.prm18 = (arm_value[1] >> 8) &0xff;
	
	value.prm19 = 0x06;
	value.prm20= arm_value[0] & 0xff;
	value.prm21 = (arm_value[0] >> 8) &0xff;

	arm_ctr_pub.publish(value);
}

void points_control_arm(float position1,float position2,
		float position3,float position4,float position5,float position6)
{
	arm_msgs::Armctr value;
	arm_value[0] = ((position1+1.57)*636.942675)+500;	
	arm_value[1] = ((position2+1.57)*636.942675)+500;	
	arm_value[2] = ((position3+1.57)*636.942675)+500;	
	arm_value[3] = ((position4+1.57)*636.942675)+500;	
	arm_value[4] = ((position5+1.57)*636.942675)+500;
	arm_value[5] = ((position6+1.57)*636.942675)+500;

    value.cmd = 3;
	value.prm1 = 0x06;
	value.prm2 = 0x64;
	value.prm3 = 0x0;
	
	value.prm4 = 0x01;
	value.prm5 =  arm_value[5]& 0xff;
	value.prm6 = (arm_value[5] >> 8) &0xff;
		
	
	value.prm7 = 0x02;
	value.prm8 = arm_value[4] & 0xff;
	value.prm9 = (arm_value[4] >> 8) &0xff;
	
	value.prm10 = 0x03;
	value.prm11 = arm_value[3] & 0xff;
	value.prm12 = (arm_value[3] >> 8) &0xff;
	
	value.prm13 = 0x04;
	value.prm14 = arm_value[2] & 0xff;
	value.prm15 = (arm_value[2] >> 8) &0xff;
	
	value.prm16 = 0x05;
	value.prm17 = arm_value[1] & 0xff;
	value.prm18 = (arm_value[1] >> 8) &0xff;
	
	value.prm19 = 0x06;
	value.prm20= arm_value[0] & 0xff;
	value.prm21 = (arm_value[0] >> 8) &0xff;

	arm_ctr_pub.publish(value);


}

void execute(const control_msgs::FollowJointTrajectoryGoalConstPtr& goal, Server* as)
{
    ros::Rate loop_rate(25);
    ROS_INFO("goal is receive");
    sensor_msgs::JointState js;
    int points_len;
    int result;
    int joint1,joint2,joint3,joint4,joint5,joint6;
    js.name.resize(6);
    js.position.resize(6);
    js.name[0] = "joint_base_second";
    js.name[1] = "joint_second_third";
    js.name[2] = "joint_third_fourth";
    js.name[3] = "joint_fourth_fifth";
    js.name[4] = "joint_fifth_sixth";
    js.name[5] = "joint_sixth_seventh_1_1";
    
    Link1 = "joint_base_second";
    Link2 = goal->trajectory.joint_names[1];
    Link3 = goal->trajectory.joint_names[2];
    Link4 = goal->trajectory.joint_names[3];
    Link5 = goal->trajectory.joint_names[4];
    Link6 = goal->trajectory.joint_names[5];
    js.position.clear();
    points_len = goal->trajectory.points.size();
    for(int co = 0;co<6;co++)
    {
    	if(goal->trajectory.joint_names[co] == "joint_base_second")	
	{
    		js.position.push_back(goal->trajectory.points.at(points_len-1).positions[co]);
		joint1 = co;
	}		
    }
    for(int co = 0;co<6;co++)
    {
    	if(goal->trajectory.joint_names[co] == "joint_second_third")	
	{
    		js.position.push_back(goal->trajectory.points.at(points_len-1).positions[co]);
		joint2 = co;
	}		
    }
    for(int co = 0;co<6;co++)
    {
    	if(goal->trajectory.joint_names[co] == "joint_third_fourth")	
	{
    		js.position.push_back(goal->trajectory.points.at(points_len-1).positions[co]);
		joint3= co;
	}		
    }
    for(int co = 0;co<6;co++)
    {
    	if(goal->trajectory.joint_names[co] == "joint_fourth_fifth")	
	{
    		js.position.push_back(goal->trajectory.points.at(points_len-1).positions[co]);
		joint4 = co;
	}		
    }
    for(int co = 0;co<6;co++)
    {
    	if(goal->trajectory.joint_names[co] == "joint_fifth_sixth")	
	{
    		js.position.push_back(goal->trajectory.points.at(points_len-1).positions[co]);
		joint5 = co;
	}		
    }
    for(int co = 0;co<6;co++)
    {
        if(goal->trajectory.joint_names[co] == "joint_sixth_seventh_1_1")
        {
            js.position.push_back(goal->trajectory.points.at(points_len-1).positions[co]);
            joint6 = co;
        }
    }
    for(int co =0;co<(points_len);co++)
    {
   	points_control_arm(goal->trajectory.points[co].positions[joint1],
			goal->trajectory.points[co].positions[joint2],
			goal->trajectory.points[co].positions[joint3],
			goal->trajectory.points[co].positions[joint4],
			goal->trajectory.points[co].positions[joint5],
			goal->trajectory.points[co].positions[joint6]);
    	loop_rate.sleep();
    }
   /*points_control_arm(js.position[0],
			js.position[1],
			js.position[2],
			js.position[3],
			js.position[4],
			js.position[5]);*/ 

    //js.header.stamp = ros::Time::now(); 
    //arm_pub_joint.publish(js);
 
   
    cp1 = goal->trajectory.points[0].positions[0];
    cp2 = goal->trajectory.points[0].positions[1];
    cp3 = goal->trajectory.points[0].positions[2];
    cp4 = goal->trajectory.points[0].positions[3];
    cp5 = goal->trajectory.points[0].positions[4];
    cp6 = goal->trajectory.points[0].positions[5];
 
    tp1 = goal->trajectory.points[1].positions[0];
    tp2 = goal->trajectory.points[1].positions[1];
    tp3 = goal->trajectory.points[1].positions[2];
    tp4 = goal->trajectory.points[1].positions[3];
    tp5 = goal->trajectory.points[1].positions[4];
    tp6 = goal->trajectory.points[1].positions[5];
    
    ROS_INFO("Recieve action successful!%d",points_len);
   	
   as->setSucceeded();
}
int main(int argc, char **argv)
{
  // ³õÊ¼»¯ROS½Úµã
  ros::init(argc, argv, "listen_arm_move_node");

  // ´´½¨½Úµã¾ä±ú
  ros::NodeHandle n;
  arm_ctr_pub = n.advertise<arm_msgs::Armctr>("/learm/ctr", 1000);
  // ´´½¨Ò»¸öSubscriber£¬¶©ÔÄÃûÎªchatterµÄtopic£¬×¢²á»Øµ÷º¯ÊýchatterCallback
  ros::Subscriber subch = n.subscribe("/joint_states", 1000, chatterCallback);
  ros::Subscriber sub = n.subscribe("/learm/joint_state", 1000, realjointCallback);
  Server server(n, "line_arm_controller/follow_joint_trajectory", boost::bind(&execute, _1, &server), false);
  server.start();
  arm_pub_joint = n.advertise<sensor_msgs::JointState>("/move_group/real_joint_states",10);
//  points_control_arm(0,
//			-1.23456,
//			-1.57,
//			-11241,
//			0,
//			0); 
  ros::spin();
  // Ñ­»·µÈ´ý»Øµ÷º¯Êý
/*
  while (ros::ok())
  {
    ROS_INFO("%s", msg.data.c_str());
    arm_ctr_pub.publish();

    ros::spinOnce();
	
    loop_rate.sleep();
    ++count;
  }*/
  return 0;
}
