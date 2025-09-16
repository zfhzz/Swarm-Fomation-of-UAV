#include <iostream>
#include <math.h>
#include <random>
#include <eigen3/Eigen/Dense>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include "quadrotor_msgs/PositionCommand.h"
#include "geometry_msgs/Twist.h"
#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <thread>
#include <chrono>
#include <string>
#include <sstream>

ros::Subscriber cmd_sub;
ros::Subscriber	odom_sub; 
ros::Publisher odom_pub;
ros::Publisher cmd_pub;
quadrotor_msgs::PositionCommand _cmd;
double _init_x, _init_y, _init_z;

bool rcv_cmd = false;
Eigen::Vector3d startpoint;
bool rcv_start_pt = false;
// fstream file
//将经维坐标转化为相对坐标
// Eigen::Vector3d postionChange(Eigen::Vector3d pt){
// 	return pt;
// }	
	// cmd_pub.publish(cmd);
//将机载PC的算法控制命令发送给无人机
void rcvPosCmdCallBack(const quadrotor_msgs::PositionCommand cmd)
{	
	//这个是位置、速度、yaw的获取方式
	// cmd.position.x;
	// cmd.position.y;
	// cmd.position.z;
	// cmd.velocity.x;
	// cmd.velocity.y;
	// cmd.velocity.z;
	geometry_msgs::Twist _cmd;
	//_cmd.linear.x = 5;
	//_cmd.linear.y = 5;
	_cmd.linear.x = cmd.velocity.x;
	_cmd.linear.y = cmd.velocity.y;
	_cmd.linear.z = 0;
	_cmd.angular.z = 0.0;
	cmd_pub.publish(_cmd);
}
//将无人机的数据发送到本地
void rcvOdomCallBack(const nav_msgs::OdometryConstPtr &msg){
	nav_msgs::Odometry odom;
	odom.header.stamp    = ros::Time::now();
	odom.header.frame_id = "world";

	odom.pose.pose.position.x = msg->pose.pose.position.x;
	odom.pose.pose.position.y = msg->pose.pose.position.y;
	odom.pose.pose.position.z = _init_z;
	odom.pose.pose.orientation.w = msg->pose.pose.orientation.w;
	odom.pose.pose.orientation.x = msg->pose.pose.orientation.x;
	odom.pose.pose.orientation.y = msg->pose.pose.orientation.y;
	odom.pose.pose.orientation.z = msg->pose.pose.orientation.z;

	odom.twist.twist.linear.x = msg->twist.twist.linear.x;
	odom.twist.twist.linear.y = msg->twist.twist.linear.y;
	odom.twist.twist.linear.z = msg->twist.twist.linear.z;

	odom.twist.twist.angular.x = msg->twist.twist.angular.x;
	odom.twist.twist.angular.y = msg->twist.twist.angular.y;
	odom.twist.twist.angular.z = msg->twist.twist.angular.z;

	odom_pub.publish(odom);
}
int main (int argc, char** argv) 
{        
    ros::init (argc, argv, "odom_generator");
    ros::NodeHandle nh( "~" );

    nh.param("init_x", _init_x,  0.0);
    nh.param("init_y", _init_y,  0.0);
    nh.param("init_z", _init_z,  0.0);

    cmd_sub  = nh.subscribe("command", 1, rcvPosCmdCallBack);
	cmd_pub = nh.advertise<geometry_msgs::Twist>("control_msg", 1);                      
	odom_sub  = nh.subscribe("odometry_from_uav",1,rcvOdomCallBack);
	odom_pub = nh.advertise<nav_msgs::Odometry>("odometry", 1);
    ros::Rate rate(100);
    bool status = ros::ok();
    while(status) 
    {                   
        ros::spinOnce();
        status = ros::ok();
        rate.sleep();
    }

    return 0;
}
