// FY serial driver: single-threaded, bounded I/O and latched motion interlock.
// The STM32 must stop independently if this process or the physical link fails.
#include <std_msgs/String.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <limits.h>
#include <cstdlib>
#include <string>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>

#include <tf/transform_datatypes.h>
#include "fy_base.h"
#include "fy_msgs/Uw.h"
#include "fy_msgs/Boolstatus.h"
#include "std_msgs/Bool.h"
#include "std_msgs/ByteMultiArray.h"
#include "fy_msgs/Engine.h"
#include "fy_msgs/Threebool.h"
#include "fy_msgs/Trace.h"
#include "fy_msgs/Ps2.h"
#include "fy_msgs/warn.h"

const unsigned char header[2] = {0xaa, 0xaa};
#define PUBLISH_RATE 50 //hz
#define COMMAND_RATE 20 //hz

#define	sBUFFERSIZE	200//send buffer size 串口发送缓存长度
unsigned char s_buffer[sBUFFERSIZE];//发送缓存

const int SPEED_INFO = 0x01;//小车实时速度数据帧标志
const int IMU_INFO = 0x0b;//小车实时IMU数据帧标志
const int UWSETTING_INFO = 0x02;
const int RFID_INFO = 0x03;
const int INREDSETTING_INFO = 0x04;
const int IOT_INFO = 0x05;
const int BEEP_INFO = 0x06;
const int ENGINE_INFO = 0x07;
const int UW_INFO = 0x08;
const int INRED_INFO = 0x09;
const int TRACE_INFO = 0x0a;
const int PSTWO_INFO = 0x0c;
const int WARN_INFO = 0xa1;

float linear_scale_ = 1.0;
float linear_velocity_x_ = 0;
float linear_velocity_y_ = 0;

boost::asio::io_service iosev;
boost::asio::serial_port sp(iosev);
boost::array<double, 36> odom_pose_covariance = {
        {1e-9, 0, 0, 0, 0, 0,
                0, 1e-3, 1e-9, 0, 0, 0,
                0, 0, 1e6, 0, 0, 0,
                0, 0, 0, 1e6, 0, 0,
                0, 0, 0, 0, 1e6, 0,
                0, 0, 0, 0, 0, 1e-9}};
boost::array<double, 36> odom_twist_covariance = {
        {1e-9, 0, 0, 0, 0, 0,
                0, 1e-3, 1e-9, 0, 0, 0,
                0, 0, 1e6, 0, 0, 0,
                0, 0, 0, 1e6, 0, 0,
                0, 0, 0, 0, 1e6, 0,
                0, 0, 0, 0, 0, 1e-9}};

union receiveHeader
{
    int d;
    unsigned char data[2];
}receive_header;

//联合体，用于浮点数与16进制的快速转换
typedef union{
    unsigned char cvalue[4];
    float fvalue;
}float_union;

//IMU联合体
union Vector3{
    unsigned char cvalue[4];
    float fvalue;
}la_x,la_y,la_z,av_x,av_y,av_z,mf_x,mf_y,mf_z;



float steering_angle_;
//位置 速度 角速度
float_union posx,posy,vx,vy,va,yaw;
float_union uwleft,uwright;
ros::Time current_time,  last_vel_time_;
float vel_dt_ = 0;
float x_pos_ = 0;
float y_pos_ = 0;
float heading_ = 0;

unsigned char getCrc8(unsigned char *ptr, unsigned short len)
{
    unsigned char crc;
    unsigned char i;
    crc = 0;
    while(len--)
    {
        crc ^= *ptr++;
       /* for(i = 0; i < 8; i++)
        {
            if(crc&0x01)
                crc=(crc>>1)^0x8C;
            else
                crc >>= 1;
        }*/
    }
    return crc;
}

/**********************************************************
 * 数据打包，将获取的cmd_vel信息打包并通过串口发送
 * ********************************************************/
using Clock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;
static bool fault = false, armed = false;
static const char *reason = "";
static ros::Publisher state_pub;
static void publishState(const std::string& state) {
    static std::string last;
    if (last == state || !ros::ok()) return;
    last=state;
    std_msgs::String msg;
    msg.data=state;
    state_pub.publish(msg);
    if (fault) ROS_ERROR("STOP LATCHED: %s. Inspect before restart.",reason);
    else ROS_INFO("FY_GUARD %s",state.c_str());
}
static int healthy = 0;
static Clock::time_point feedback, command, sent;
static void trip(const char *why) {
    if (fault) return;
    fault = true;
    sent = Clock::time_point(); // immediate stop on next poll, bypass heartbeat spacing
    armed = false;
    reason=why; // attempt the zero frame before reporting a diagnostic
}
static void checkTimeouts() {
    const auto now = Clock::now();
    if (healthy && now-feedback >= Ms(180)) {
        healthy = 0;
        if (armed) trip("no valid speed feedback");
    }
    if (armed && now-command >= Ms(200)) trip("no fresh command");
}
static void sendFrame(size_t bytes, bool stop=false) {
    checkTimeouts();
    if (fault && !stop) return;
    if (::write(sp.native_handle(), s_buffer, bytes) != static_cast<ssize_t>(bytes))
        trip("serial write failed or incomplete");
}

void data_pack(const geometry_msgs::Twist& cmd_vel){
    //unsigned char i;
    float_union Vx,Vy,Ang_v;
    Vx.fvalue = cmd_vel.linear.x * linear_scale_;
    Vy.fvalue = cmd_vel.linear.y * linear_scale_;
    Ang_v.fvalue = cmd_vel.angular.z;

    memset(s_buffer,0,sizeof(s_buffer));
    //数据打包
    s_buffer[0] = 0xcc;
    s_buffer[1] = 0x10;
    s_buffer[2] = 0x01;
    //Vx
    s_buffer[3] = Vx.cvalue[0];
    s_buffer[4] = Vx.cvalue[1];
    s_buffer[5] = Vx.cvalue[2];
    s_buffer[6] = Vx.cvalue[3];
    //Vy
    s_buffer[7] = Vy.cvalue[0];
    s_buffer[8] = Vy.cvalue[1];
    s_buffer[9] = Vy.cvalue[2];
    s_buffer[10] = Vy.cvalue[3];
    //Ang_v
    s_buffer[11] = Ang_v.cvalue[0];
    s_buffer[12] = Ang_v.cvalue[1];
    s_buffer[13] = Ang_v.cvalue[2];
    s_buffer[14] = Ang_v.cvalue[3];
    //CRC
    s_buffer[15] = getCrc8(s_buffer,15);
    /*
    for(i=0;i<15;i++){
        ROS_INFO("0x%02x",s_buffer[i]);
    }
    */
    // 通过串口下发数据
    if(sp.is_open()){
        sendFrame(16, Vx.fvalue==0 && Vy.fvalue==0 && Ang_v.fvalue==0);
    }
   // ser.write(s_buffer,sBUFFERSIZE);
}


static void stopTick(bool force=false) {
    checkTimeouts();
    if (force || ((!armed || fault) && Clock::now()-sent >= Ms(50))) {
        data_pack(geometry_msgs::Twist());
        sent = Clock::now();
    }
    if (fault) publishState(std::string("LOCKED: ")+reason);
    else publishState(armed ? "ARMED" : (healthy<3 ? "WAIT_FEEDBACK" : "WAIT_ZERO"));
}
void cmdCallback(const geometry_msgs::Twist& msg) {
    checkTimeouts(); // check before a new message can mask a long stall
    if (fault || healthy < 3) return;
    if (!(std::abs(msg.linear.x*linear_scale_)<=0.6 &&
          std::abs(msg.linear.y*linear_scale_)<=0.6 && std::abs(msg.angular.z)<=1.5)) {
        trip("invalid command"); return;
    }
    const bool nonzero = msg.linear.x || msg.linear.y || msg.angular.z;
    if (!armed && nonzero) return;
    command = Clock::now();
    armed = true;
    data_pack(msg);
    if (!fault) sent = Clock::now();
}

void iotCtrCallback(const std_msgs::ByteMultiArray& iotdata){
    //data_pack(cmd_vel);
    int i= 0;
    if (iotdata.data.size()>sizeof(s_buffer)-4) return;
    int length = iotdata.data.size();
    memset(s_buffer,0,sizeof(s_buffer));
    //数据打包
    s_buffer[0] = 0xcc;
    s_buffer[1] = length+4;
    s_buffer[2] = 0x05;
    for(i = 0;i<length;i++)
    {
        s_buffer[i+3] = iotdata.data[i];
    }
    s_buffer[length+3] = getCrc8(s_buffer,length+3);
    
    // 通过串口下发数据
    if(sp.is_open()){
        sendFrame(length+4);
    }
}
//订阅turtle1/cmd_vel话题的回调函数，用于显示速度以及角速度
void beepCtrCallback(const std_msgs::Bool& inred){
    //data_pack(cmd_vel);

    memset(s_buffer,0,sizeof(s_buffer));
    //数据打包
    s_buffer[0] = 0xcc;
    s_buffer[1] = 0x05;
    s_buffer[2] = 0x06;
    if(inred.data == true)
    {
    ROS_INFO("I heard inredset:open");
        s_buffer[3] = 0x01;
    }else
    {
    ROS_INFO("I heard inredset close");
        s_buffer[3] = 0x00; 
    }
    s_buffer[4] = getCrc8(s_buffer,4);
    
    // 通过串口下发数据
    if(sp.is_open()){
        sendFrame(5);
    }
}

//订阅turtle1/cmd_vel话题的回调函数，用于显示速度以及角速度
void engineCtrCallback(const fy_msgs::Engine& engine){
    //data_pack(cmd_vel);

    memset(s_buffer,0,sizeof(s_buffer));
    //数据打包
    s_buffer[0] = 0xcc;
    s_buffer[1] = 0x06;
    s_buffer[2] = 0x07;
    s_buffer[3] = engine.hdata;
    s_buffer[4] = engine.vdata;

    s_buffer[5] = getCrc8(s_buffer,5);
    
    // 通过串口下发数据
    if(sp.is_open()){
        sendFrame(6);
    }
}
//订阅turtle1/cmd_vel话题的回调函数，用于显示速度以及角速度
void inredSetCallback(const fy_msgs::Boolstatus& inred){
    //data_pack(cmd_vel);

    memset(s_buffer,0,sizeof(s_buffer));
    //数据打包
    s_buffer[0] = 0xcc;
    s_buffer[1] = 0x05;
    s_buffer[2] = 0x04;
    if(inred.status == true)
    {
    ROS_INFO("I heard inredset:open");
        s_buffer[3] = 0x01;
    }else
    {
    ROS_INFO("I heard inredset close");
        s_buffer[3] = 0x00; 
    }
    s_buffer[4] = getCrc8(s_buffer,4);
    
    // 通过串口下发数据
    if(sp.is_open()){
        sendFrame(5);
    }
}

//订阅turtle1/cmd_vel话题的回调函数，用于显示速度以及角速度
void uwSetCallback(const fy_msgs::Uw& uwset){
    float_union left,right;
    left.fvalue = uwset.uwleft;
    right.fvalue = uwset.uwright;

    ROS_INFO("I heard uwset: left-[%f],right-[%f]",uwset.uwleft,uwset.uwright);
    memset(s_buffer,0,sizeof(s_buffer));
    //数据打包
    s_buffer[0] = 0xcc;
    s_buffer[1] = 0x0c;
    s_buffer[2] = 0x02;
    //left
    s_buffer[3] = left.cvalue[0];
    s_buffer[4] = left.cvalue[1];
    s_buffer[5] = left.cvalue[2];
    s_buffer[6] = left.cvalue[3];
    //right
    s_buffer[7] = right.cvalue[0];
    s_buffer[8] = right.cvalue[1];
    s_buffer[9] = right.cvalue[2];
    s_buffer[10] = right.cvalue[3];
    //crc
    s_buffer[11] = getCrc8(s_buffer,11);
    
    // 通过串口下发数据
    if(sp.is_open()){
        sendFrame(12);
    }
}



int main(int argc, char** argv )
{
	int i,j;
    unsigned char data[4096];
    char tempdata[1024];
    char readdata[2048];
    memset(tempdata,0,1024);
    memset(readdata,0,2048);
    int tempcount = 0;

    ros::init(argc, argv, "fy_base_node");
    ros::NodeHandle nh_;
    ros::NodeHandle priv("~");
    state_pub=priv.advertise<std_msgs::String>("guard_state",1,true);
    ros::Publisher odom_publisher_,raw_imu_pub,uw_setting,uw_pub,rfid_pub,inredstate_pub,iot_pub,beep_pub,engine_pub,inred_pub,trace_pub,ps2_pub,warn_pub;
    ros::Subscriber cmd_subscriber_,uwset_subscriber,inredset_subscriber,iot_subscriber,beep_subscriber,engine_subscriber;
    tf2_ros::TransformBroadcaster odom_broadcaster_;
    tf2::Quaternion odom_quat;
    geometry_msgs::TransformStamped odom_trans;
    // Keep original global resolution of linear_scale. The vendor launch also
    // sets a private scale, historically ignored. Do not alter calibration.
    nh_.getParam("linear_scale",linear_scale_);
    if (!std::isfinite(linear_scale_) || linear_scale_<=0) return 2;
    raw_imu_pub = nh_.advertise<fy_msgs::Imu>("raw_imu",50);
    uw_setting = nh_.advertise<fy_msgs::Uw>("/fyrobot/uwsettiing",50);
    rfid_pub = nh_.advertise<std_msgs::ByteMultiArray>("/fyrobot/rfid",50);
    inredstate_pub = nh_.advertise<fy_msgs::Boolstatus>("/fyrobot/inredsetting",50);
    iot_pub = nh_.advertise<std_msgs::ByteMultiArray>("/fyrobot/iotdata",50);
    beep_pub = nh_.advertise<std_msgs::Bool>("/fyrobot/beepstatus",50);
    engine_pub = nh_.advertise<fy_msgs::Engine>("/fyrobot/enginestaus",50);
    uw_pub = nh_.advertise<fy_msgs::Uw>("/fyrobot/uwstatus",50);
    inred_pub = nh_.advertise<fy_msgs::Threebool>("/fyrobot/inredstatus",50);
    trace_pub = nh_.advertise<fy_msgs::Trace>("/fyrobot/tracestatus",50);
    ps2_pub = nh_.advertise<fy_msgs::Ps2>("/fyrobot/ps2status",50);
    warn_pub = nh_.advertise<fy_msgs::warn>("/fyrobot/warning",50);
    nav_msgs::Odometry odom;
    fy_msgs::Imu raw_imu_msg;
    fy_msgs::Uw uwsetting_msg;
    fy_msgs::Uw uwstatus_msg;
    std_msgs::ByteMultiArray rfid_msg;
    std_msgs::ByteMultiArray iot_msg;
    fy_msgs::Boolstatus bool_msg;
    std_msgs::Bool stdbool_msg;
    fy_msgs::Engine engine_msg;
    fy_msgs::Threebool inred_msg;
    fy_msgs::Trace trace_msg;
    fy_msgs::Ps2 ps2_msg;
    fy_msgs::warn warn_msg;
    odom_publisher_ = nh_.advertise<nav_msgs::Odometry>("raw_odom", 50);
    cmd_subscriber_ = nh_.subscribe("/cmd_vel",1,  &cmdCallback);
    uwset_subscriber = nh_.subscribe("/fyrobot/uwset", 50,  &uwSetCallback);
    inredset_subscriber = nh_.subscribe("/fyrobot/inredset", 50,  &inredSetCallback);
    iot_subscriber = nh_.subscribe("/fyrobot/iotctr", 50,  &iotCtrCallback);
    beep_subscriber = nh_.subscribe("/fyrobot/beepctr", 50,  &beepCtrCallback);
    engine_subscriber = nh_.subscribe("/fyrobot/enginectr", 50,  &engineCtrCallback);
    std::string port;
    int baud;
    nh_.param<std::string>("port",port,"/dev/ttyAMA0");
    nh_.param<int>("baud",baud,115200);

    boost::system::error_code ec;
    priv.getParam("port",port);
    priv.getParam("baud",baud);
    bool pty_only=false;
    priv.param("pty_only",pty_only,false);
    const bool virtual_port=port.compare(0,9,"/dev/pts/")==0 && port.size()>9 &&
        port.find_first_not_of("0123456789",9)==std::string::npos;
    if (pty_only) {
        if (!virtual_port) { ROS_FATAL("PTY test requires an explicit PTY"); return 2; }
    } else {
        char actual[PATH_MAX], driver[PATH_MAX];
        if ((port!="/dev/ttyAMA0" && port!="/dev/ttyUSB0") || baud!=115200 ||
            !realpath(port.c_str(),actual) || std::string(actual)!="/dev/ttyUSB0" ||
            !realpath("/sys/class/tty/ttyUSB0/device/driver",driver) ||
            std::string(driver)!="/sys/bus/usb-serial/drivers/ftdi_sio") {
            ROS_FATAL("Expected chassis FTDI ttyUSB0 at 115200. Check udev mapping.");
            return 2;
        }
        port=actual;
    }
    sp.open(port,ec);
    if(ec){
        ROS_ERROR("Open serial port error!"); return 2;
    } else{
        if (::flock(sp.native_handle(),LOCK_EX|LOCK_NB)<0 ||
            ::ioctl(sp.native_handle(),TIOCEXCL)<0) {
            ROS_FATAL("Cannot claim serial device exclusively"); return 2;
        }
        // 串口连接
        sp.set_option(boost::asio::serial_port::baud_rate(baud));
        sp.set_option(boost::asio::serial_port::flow_control(boost::asio::serial_port::flow_control::none));
        sp.set_option(boost::asio::serial_port::parity(boost::asio::serial_port::parity::none));
        sp.set_option(boost::asio::serial_port::stop_bits(boost::asio::serial_port::stop_bits::one));
        sp.set_option(boost::asio::serial_port::character_size(8));
    }

    const int fd=sp.native_handle();
    const int flags=fcntl(fd,F_GETFL);
    if (flags<0 || fcntl(fd,F_SETFL, flags|O_NONBLOCK)<0) return 2;
    ROS_INFO("FY_GUARD v1 port=%s scale=%.3f feedback_ms=180 command_ms=200",
             port.c_str(),linear_scale_);
    last_vel_time_=ros::Time::now();
    stopTick(true);
    while(ros::ok()){
        stopTick();
        ros::spinOnce();
        stopTick();
        pollfd portEvent={fd,POLLIN,0};
        const int ready=::poll(&portEvent,1,5);
        if (ready<0 && errno==EINTR) continue;
        if (ready<0 || (portEvent.revents&(POLLERR|POLLHUP|POLLNVAL))) {
            trip("serial link lost"); break;
        }
        if (!ready) continue;
        const int n=::read(fd,readdata,sizeof(readdata));
        if (n<0 && (errno==EAGAIN || errno==EINTR)) continue;
        if (n<=0) { trip("serial read failed"); break; }
        // Discard incomplete bytes which predate an input gap.
        static Clock::time_point received;
        if (Clock::now()-received>=Ms(180)) tempcount=0;
        received=Clock::now();
        memcpy(data,tempdata,tempcount);
        memcpy(data+tempcount,readdata,n);
        const int readlength=n+tempcount;
        tempcount=0;
        for(i=0;i<readlength;i++) {
            if(data[i]==0xaa) {
                const int left=readlength-i;
                const int len=left>=2 ? data[i+1] : 0;
                if(left>=2 && (len<5 || len>100)) continue;
                if(left<2 || len>left) {
                    tempcount=left;
                    memcpy(tempdata,data+i,left);
                    break;
                }
                const int cmd=data[i+2];
                if(data[i+len-1]==getCrc8(data+i,len-1)) {
                    static const int minimum[]={5,16,12,8,5,5,5,6,12,7,18,40,10};
                    if ((cmd<=12 && len<minimum[cmd]) || (cmd==WARN_INFO && len<7) ||
                        (cmd==SPEED_INFO && len!=16)) continue;
                    switch(cmd){
		     
			    case SPEED_INFO:
				    {	
		         
                    		for(int j=0;j<4;j++){
                        		posx.cvalue[j] = 0;//x 坐标
                        		posy.cvalue[j] = 0;//y 坐标
                        		vx.cvalue[j] = data[3+i+j];// x方向速度
                        		vy.cvalue[j] = data[7+i+j];//y方向速度
                        		va.cvalue[j] = data[11+i+j];//角速度
                        		yaw.cvalue[j] = 0;	//yaw 偏航角
                    		}
                    		if (!(std::abs(vx.fvalue)<=2 && std::abs(vy.fvalue)<=2 &&
                              std::abs(va.fvalue)<=10)) { trip("invalid speed feedback"); break; }
                            checkTimeouts();
                            feedback=Clock::now();
                            if (healthy<3) ++healthy;
                            linear_velocity_x_ = vx.fvalue * linear_scale_;
                    		linear_velocity_y_ = vy.fvalue * linear_scale_;

                    		// 积分计算里程计信息
                    		current_time = ros::Time::now();
                    		vel_dt_ = (current_time - last_vel_time_).toSec();
                    		last_vel_time_ = current_time;
                            if (healthy==1 || vel_dt_<0 || vel_dt_>=0.18) vel_dt_=0;

                    		double delta_heading = va.fvalue * vel_dt_; //radians
                    		double delta_x = (linear_velocity_x_ * cos(heading_) - linear_velocity_y_ * sin(heading_)) * vel_dt_; //m
                    		double delta_y = (linear_velocity_x_ * sin(heading_) + linear_velocity_y_ * cos(heading_)) * vel_dt_; //m
                    		//calculate current position of the robot
                    		x_pos_ += delta_x;
                    		y_pos_ += delta_y;
                    		heading_ += delta_heading;


                    		//calculate robot's heading in quaternion angle
                    		//ROS has a function to calculate yaw in quaternion angle
                    		odom_quat.setRPY(0,0,heading_);
                    		// 发布TF
                    		odom_trans.header.frame_id = "odom";
                    		odom_trans.child_frame_id = "base_footprint";
                    		//robot's position in x,y, and z
                    		odom_trans.transform.translation.x = x_pos_;
                    		odom_trans.transform.translation.y = y_pos_;
                    		odom_trans.transform.translation.z = 0.0;
                    		//robot's heading in quaternion
                    		odom_trans.transform.rotation.x = odom_quat.x();
                    		odom_trans.transform.rotation.y = odom_quat.y();
                    		odom_trans.transform.rotation.z = odom_quat.z();
                    		odom_trans.transform.rotation.w = odom_quat.w();
                    		odom_trans.header.stamp = current_time;
                    		//publish robot's tf using odom_trans object
                    		odom_broadcaster_.sendTransform(odom_trans);

                    		// 发布里程计消息
                    		odom.header.stamp = current_time;
                    		odom.header.frame_id = "odom";
                    		odom.child_frame_id = "base_footprint";

                    		//robot's position in x,y, and z
                    		odom.pose.pose.position.x = x_pos_;
                    		odom.pose.pose.position.y = y_pos_;
                    		odom.pose.pose.position.z = 0.0;
                    		//robot's heading in quaternion
                    		odom.pose.pose.orientation.x = odom_quat.x();
                    		odom.pose.pose.orientation.y = odom_quat.y();
                    		odom.pose.pose.orientation.z = odom_quat.z();
                    		odom.pose.pose.orientation.w = odom_quat.w();
                   		// odom.pose.covariance = odom_pose_covariance;
                    		odom.pose.covariance[0] = 0.001;
                    		odom.pose.covariance[7] = 0.001;
                    		odom.pose.covariance[35] = 0.001;

                    		//linear speed from encoders
                    		odom.twist.twist.linear.x = linear_velocity_x_;
                    		odom.twist.twist.linear.y = linear_velocity_y_;
                    		odom.twist.twist.linear.z = 0.0;

                    		odom.twist.twist.angular.x = 0.0;
                    		odom.twist.twist.angular.y = 0.0;
                    		//angular speed from encoders
                    		odom.twist.twist.angular.z = va.fvalue;
                    		//odom.twist.covariance = odom_twist_covariance;
                    		odom.twist.covariance[0] = 0.0001;
                    		odom.twist.covariance[7] = 0.0001;
                    		odom.twist.covariance[35] = 0.0001;

                    		odom_publisher_.publish(odom);
				            break;
				    }
			    case IMU_INFO:
                    		//读取IMU数据
				    {	
                    		for(j=0;j<4;j++){
                        		la_x.cvalue[j] = data[3+i+j];//线速度x
                        		la_y.cvalue[j] = data[7+i+j];
                        		la_z.cvalue[j] = data[11+i+j];
                        		av_x.cvalue[j] = data[15+i+j];//角速度x
                        		av_y.cvalue[j] = data[19+i+j];
                        		av_z.cvalue[j] = data[23+i+j];
                        		mf_x.cvalue[j] = data[27+i+j];//磁场x
                        		mf_y.cvalue[j] = data[31+i+j];
                        		mf_z.cvalue[j] = data[35+i+j];
                    		}
                    		raw_imu_msg.linear_acceleration.x = la_x.fvalue;
                    		raw_imu_msg.linear_acceleration.y = la_y.fvalue;
                    		raw_imu_msg.linear_acceleration.z = la_z.fvalue;
                    		raw_imu_msg.angular_velocity.x = av_x.fvalue;
                    		raw_imu_msg.angular_velocity.y = av_y.fvalue;
                    		raw_imu_msg.angular_velocity.z = av_z.fvalue;
                    		raw_imu_msg.magnetic_field.x = mf_x.fvalue;
                    		raw_imu_msg.magnetic_field.y = mf_y.fvalue;
                    		raw_imu_msg.magnetic_field.z = mf_z.fvalue;
                    		raw_imu_pub.publish(raw_imu_msg);
				            break;
				    }
                case UWSETTING_INFO:
                    {
                    		for(j=0;j<4;j++){
                        		uwleft.cvalue[j] = data[3+i+j];
                        		uwright.cvalue[j] = data[7+i+j];
                    		}
                            uwsetting_msg.uwleft = uwleft.fvalue;
                            uwsetting_msg.uwright = uwright.fvalue;
                            uw_setting.publish(uwsetting_msg);
                        break;
                    }
                case RFID_INFO:
                    {
                            rfid_msg.data.resize(4);
                    		for(j=0;j<4;j++){
                                    if(data[3+i+j] == 0x00)
                                    {
                                    
                        		        rfid_msg.data[j] = 0;
                                    
                                    }else
                                    {
                        		        rfid_msg.data[j] = data[3+i+j];
                                    }
                    		}
                            rfid_pub.publish(rfid_msg);
                        break;
                    }
                case INREDSETTING_INFO:
                    {
                        	
                            if(data[3+i] == 0x01)
                            {
                                bool_msg.status = true;
                            }else
                            {
                                bool_msg.status = false;
                            }
                            inredstate_pub.publish(bool_msg);
                        break;
                    }
                case IOT_INFO:
                    {
                            iot_msg.data.resize(data[1+i]-4);
                    		for(j=0;j<(data[i+1]-4);j++){
                        		iot_msg.data[j] = data[3+i+j];
                    		}
                            iot_pub.publish(iot_msg);
                        break;
                    }
                case BEEP_INFO:
                    {
                            if(data[3+i] == 0x01)
                            {
                                stdbool_msg.data = true;
                            }else
                            {
                                stdbool_msg.data = false;
                            }
                            beep_pub.publish(stdbool_msg);

                        break;
                    }
                case ENGINE_INFO:
                    {
                    		engine_msg.hdata = data[3+i];
                            engine_msg.vdata = data[4+i];
                            engine_pub.publish(engine_msg);
                        break;
                    }
                case UW_INFO:
                    {
                    		for(j=0;j<4;j++){
                        		uwleft.cvalue[j] = data[3+i+j];
                        		uwright.cvalue[j] = data[7+i+j];
                    		}
                            uwstatus_msg.uwleft = uwleft.fvalue;
                            uwstatus_msg.uwright = uwright.fvalue;
                            uw_pub.publish(uwstatus_msg);
                        break;
                    }
                case INRED_INFO:
                    {
                            if(data[3+i] == 0x01)
                            {
                                inred_msg.left = true;
                                
                            }else
                            {
                                inred_msg.left = false;
                            }
                            if(data[4+i] == 0x01)
                            {
                                inred_msg.middle = true;
                                
                            }else
                            {
                                inred_msg.middle = false;
                            }
                            if(data[5+i] == 0x01)
                            {
                                inred_msg.right = true;
                                
                            }else
                            {
                                inred_msg.right = false;
                            }
                            inred_pub.publish(inred_msg);
                        break;
                    }
                case TRACE_INFO:
                    {
                    		trace_msg.adcvalue1 = data[3+i]*256+data[4+i];
                    		trace_msg.adcvalue2 = data[5+i]*256+data[6+i];
                    		trace_msg.adcvalue3 = data[7+i]*256+data[8+i];
                    		trace_msg.adcvalue4 = data[9+i]*256+data[10+i];
                    		trace_msg.adcvalue5 = data[11+i]*256+data[12+i];
                    		trace_msg.adcvalue6 = data[13+i]*256+data[14+i];
                    		trace_msg.adcvalue7 = data[15+i]*256+data[16+i];
                            trace_pub.publish(trace_msg);
                        break;
                    }
                case PSTWO_INFO:
                    {
                    		ps2_msg.key = data[3+i];
                    		ps2_msg.model = data[4+i];
                    		ps2_msg.lefth = data[5+i];
                    		ps2_msg.leftv = data[6+i];
                    		ps2_msg.righth = data[7+i];
                    		ps2_msg.rightv = data[8+i];
                            ps2_pub.publish(ps2_msg);
                        break;
                    }
                case WARN_INFO:
                    {
                    		warn_msg.warn1 = data[3+i];
                    		warn_msg.warn2 = data[4+i];
                    		warn_msg.warn3 = data[5+i];
                    		warn_msg.warn4 = data[6+i];
                            warn_pub.publish(warn_msg);
                        break;
                    }
		     }
	     	     i += (len-1);	     
		}
			
	     } 
	}
    }
    stopTick(true);
    ::ioctl(fd,TIOCNXCL);
    return fault ? 1 : 0;
}
