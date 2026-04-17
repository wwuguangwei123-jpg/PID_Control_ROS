#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include "pid_control/PIDController.hpp" 
#include <tf/transform_broadcaster.h>
// 全局变量或类成员，用于在回调函数中访问
control::PIDController my_pid(0.5, 0.01, 0.1, -50.0, 50.0);
ros::Publisher control_pub;
double target_val = 100.0;

// 回调函数：当接收到传感器数据时自动触发
void stateCallback(const std_msgs::Float64::ConstPtr& msg) {
    double current_val = msg->data;
    
    // 调用你写的 PID 逻辑
    double output = my_pid.calculate(target_val, current_val);
    
    // 打包并发布控制指令
    std_msgs::Float64 control_msg;
    control_msg.data = output;
    control_pub.publish(control_msg);
    
    ROS_INFO("Current: %.2f | Output: %.2f", current_val, output);
}

int main(int argc, char** argv) {
   static tf::TransformBroadcaster br;
   tf::Transform transform;

    // 1. 设置平移 (x, y, z)
   transform.setOrigin(tf::Vector3(current_val/10.0, 0.0, 0.0));

    // 2. 设置旋转 (这里就用到了你之前学的旋转知识)
   tf::Quaternion q;
   q.setRPY(0, 0, 0.785); // 0.785 弧度 ≈ 45度
   transform.setRotation(q);

// 3. 广播坐标系：从“地图(map)”到“机器人(base_link)”
    br.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "map", "base_link"));
    ros::init(argc, argv, "pid_node");
    ros::NodeHandle nh;

    // 创建订阅者：监听传感器的“当前状态”
    ros::Subscriber sub = nh.subscribe("/current_state", 10, stateCallback);
    
    // 创建发布者：发布“控制指令”
    control_pub = nh.advertise<std_msgs::Float64>("/control_effort", 10);

    ROS_INFO("PID Node has started.");
    
    // 循环等待回调
    ros::spin();

    return 0;
}
