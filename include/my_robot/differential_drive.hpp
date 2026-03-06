#ifndef MY_ROBOT__DIFFERENTIAL_DRIVE_HPP_
#define MY_ROBOT__DIFFERENTIAL_DRIVE_HPP_

#include <random>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"          
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tf2_ros/transform_broadcaster.h"

namespace my_robot
{

class DifferentialDriveNode : public rclcpp::Node
{
public:
  
  explicit DifferentialDriveNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions());

private:
  
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  
  int findJoint(const sensor_msgs::msg::JointState & msg, const std::string & name) const;


  double wheel_radius_;      
  double wheel_separation_;  
  double encoder_noise_stddev_;  

  
  double x_     = 0.0;  
  double y_     = 0.0;  
  double theta_ = 0.0;  


  double prev_left_pos_  = 0.0;   
  double prev_right_pos_ = 0.0;   
  rclcpp::Time prev_time_;         
  bool   first_msg_ = true;       


  std::default_random_engine      rng_;    
  std::normal_distribution<double> noise_; 

  
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

  
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  
  
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

} 

#endif
