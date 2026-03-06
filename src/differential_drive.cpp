#include "my_robot/differential_drive.hpp"


#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <cmath>  
#include <chrono>

namespace my_robot
{

DifferentialDriveNode::DifferentialDriveNode(const rclcpp::NodeOptions & opts)
: Node("differential_drive_odometry", opts)
{
  
  this->declare_parameter("wheel_radius",          0.06);
  this->declare_parameter("wheel_separation",      0.31);
  this->declare_parameter("encoder_noise_stddev",  0.001);  // radians

  wheel_radius_          = this->get_parameter("wheel_radius").as_double();
  wheel_separation_      = this->get_parameter("wheel_separation").as_double();
  encoder_noise_stddev_  = this->get_parameter("encoder_noise_stddev").as_double();

  RCLCPP_INFO(this->get_logger(),
    "DiffDrive Odometry | R=%.3fm  d=%.3fm  noise_sigma=%.4f rad",
    wheel_radius_, wheel_separation_, encoder_noise_stddev_);

  
  rng_.seed(static_cast<unsigned>(
    std::chrono::high_resolution_clock::now().time_since_epoch().count()));
  noise_ = std::normal_distribution<double>(0.0, encoder_noise_stddev_);

  
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    std::bind(&DifferentialDriveNode::jointStateCallback, this, std::placeholders::_1));

  
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

  
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(this->get_logger(), "Node started — waiting for /joint_states...");
}


int DifferentialDriveNode::findJoint(
  const sensor_msgs::msg::JointState & msg, const std::string & name) const
{
  for (size_t i = 0; i < msg.name.size(); ++i) {
    if (msg.name[i] == name) return static_cast<int>(i);
  }
  return -1;
}


void DifferentialDriveNode::jointStateCallback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  
  int li = findJoint(*msg, "left_wheel_joint");
  int ri = findJoint(*msg, "right_wheel_joint");

  if (li < 0 || ri < 0) {
    RCLCPP_WARN_ONCE(this->get_logger(),
      "Cannot find left_wheel_joint/right_wheel_joint in /joint_states. "
      "Check joint names in your URDF.");
    return;
  }

  
  double left_pos  = msg->position[li] + noise_(rng_);
  double right_pos = msg->position[ri] + noise_(rng_);

  rclcpp::Time current_time = msg->header.stamp;

  if (first_msg_) {
    // First message: initialise previous state, no kinematics yet.
    prev_left_pos_  = left_pos;
    prev_right_pos_ = right_pos;
    prev_time_      = current_time;
    first_msg_      = false;
    return;
  }

  
  double dt = (current_time - prev_time_).seconds();
  if (dt <= 0.0) return;  // guard against duplicate timestamps

  
  double delta_left  = left_pos  - prev_left_pos_;
  double delta_right = right_pos - prev_right_pos_;

  
  prev_left_pos_  = left_pos;
  prev_right_pos_ = right_pos;
  prev_time_      = current_time;

 
  double v_L = delta_left  * wheel_radius_;
  double v_R = delta_right * wheel_radius_;

  double delta_s     = (v_R + v_L) * 0.5;                  // linear  displacement
  double delta_theta = (v_R - v_L) / wheel_separation_;    // angular displacement

  
  double mid_theta = theta_ + delta_theta * 0.5;

  x_     += delta_s * std::cos(mid_theta);
  y_     += delta_s * std::sin(mid_theta);
  theta_ += delta_theta;

  // Keep theta in [-pi, pi] to avoid numerical drift over long runs
  while (theta_ >  M_PI) theta_ -= 2.0 * M_PI;
  while (theta_ < -M_PI) theta_ += 2.0 * M_PI;

  // Linear and angular velocity for the Twist part of Odometry message
  double lin_vel = delta_s     / dt;
  double ang_vel = delta_theta / dt;

  
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, theta_);

  
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp    = current_time;
  odom_msg.header.frame_id = "odom";            // pose is in odom frame
  odom_msg.child_frame_id  = "base_footprint";  // velocity is in robot frame

  // Pose (where the robot IS)
  odom_msg.pose.pose.position.x    = x_;
  odom_msg.pose.pose.position.y    = y_;
  odom_msg.pose.pose.position.z    = 0.0;  // 2D robot — always on ground
  odom_msg.pose.pose.orientation   = tf2::toMsg(q);

  odom_msg.pose.covariance[0]  = 0.001;   // x uncertainty
  odom_msg.pose.covariance[7]  = 0.001;   // y uncertainty
  odom_msg.pose.covariance[35] = 0.01;    // yaw uncertainty (higher = less sure)

  // Twist (how fast the robot is moving)
  odom_msg.twist.twist.linear.x  = lin_vel;  // m/s forward
  odom_msg.twist.twist.angular.z = ang_vel;  // rad/s rotation

  odom_msg.twist.covariance[0]  = 0.001;
  odom_msg.twist.covariance[7]  = 0.001;
  odom_msg.twist.covariance[35] = 0.01;

  odom_pub_->publish(odom_msg);

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp    = current_time;
  tf_msg.header.frame_id = "odom";
  tf_msg.child_frame_id  = "base_footprint";

  tf_msg.transform.translation.x = x_;
  tf_msg.transform.translation.y = y_;
  tf_msg.transform.translation.z = 0.0;
  tf_msg.transform.rotation      = tf2::toMsg(q);

  tf_broadcaster_->sendTransform(tf_msg);
}

} 


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);   

  auto node = std::make_shared<my_robot::DifferentialDriveNode>();
  rclcpp::spin(node);         

  rclcpp::shutdown();
  return 0;
}
