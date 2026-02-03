#pragma once

#include <rci_action_manager/servers/action_server_base.hpp>

#include <unsupported/Eigen/MatrixFunctions>
#include <algorithm>
#include <fstream>
#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <string>
#include <iostream>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

// ✅ ROS2 action 타입 (네 .action에 맞게 경로/이름 조정)
#include "rci_interfaces/action/joint_posture.hpp"

using namespace std;

class JointPostureActionServer : public ActionServerBase
{
public:
  using JointPosture = rci_interfaces::action::JointPosture;
  using GoalHandle = rclcpp_action::ServerGoalHandle<JointPosture>;

  JointPostureActionServer(
    std::string name,
    const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<RobotController::OpenArmWrapper>& mu); // ✅ OpenArmWrapper로 통일

  bool compute(const rclcpp::Time& time) override;
  void signalAbort(bool is_aborted) override;

protected:
  void setSucceeded() override;
  void setAborted() override;

  bool computeArm(const rclcpp::Time& time);

private:
  // ROS2 action server
  rclcpp_action::Server<JointPosture>::SharedPtr as_;

  // feedback/result/goal
  JointPosture::Feedback feedback_;
  JointPosture::Result result_;

  std::shared_ptr<const JointPosture::Goal> goal_;
  std::shared_ptr<GoalHandle> active_goal_;

  // ROS1 구조 유지용
  void goalCallback() override;
  void preemptCallback() override;

  // ROS2 callbacks
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const JointPosture::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);

  mutable std::mutex mtx_;
};
