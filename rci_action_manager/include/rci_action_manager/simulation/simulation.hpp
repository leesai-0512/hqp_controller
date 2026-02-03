#pragma once

#include <memory>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include <Eigen/Dense>

// TODO: 네 실제 헤더로 교체 (ROS2 포팅된 버전이어야 함)
#include "rci_action_manager/servers/jointposture_server.hpp"
#include "rci_action_manager/servers/se3_server.hpp"
#include "rci_action_manager/controller/controller.hpp"
// 예: #include "rci_action_manager/wrappers/openarm_wrapper.hpp"

class SimulationNode final : public rclcpp::Node
{
public:
  SimulationNode();
  void init();

private:
  void joint_state_cb(const sensor_msgs::msg::JointState::SharedPtr msg);
  void step();

  void publish_torque(const Eigen::VectorXd& torque);

private:
  

  // ROS I/O
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_cmd_pub_;
  std_msgs::msg::Float64MultiArray torque_msg_;

  // timer = while 역할
  rclcpp::TimerBase::SharedPtr control_timer_;

  // state
  bool robot_ok_{false};
  int tick_{0};
  int state_dof_, cmd_dof_;  // 로봇 DOF에 맞게 수정
  // Controller/Wrapper (구조 유지)
  std::shared_ptr<RobotController::OpenArmWrapper> ctrl_;  // TODO: 실제 타입명으로 교체

  // Action servers (구조 유지)
  std::unique_ptr<JointPostureActionServer> joint_posture_action_server_;
  std::unique_ptr<SE3ActionServer> se3_action_server_;
};
