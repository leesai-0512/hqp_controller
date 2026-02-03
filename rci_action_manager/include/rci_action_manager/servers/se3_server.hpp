#pragma once

#include <rci_action_manager/servers/action_server_base.hpp>

#include <Eigen/Dense>
#include <unsupported/Eigen/MatrixFunctions>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <iostream>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

// ✅ ROS2 action 타입 (네 .action에 맞게)
#include "rci_interfaces/action/se3.hpp"

// pinocchio
#include <pinocchio/fwd.hpp>

using namespace std;
using namespace pinocchio;
using namespace Eigen;

class SE3ActionServer : public ActionServerBase
{
public:
  using SE3 = rci_interfaces::action::SE3;
  using GoalHandle = rclcpp_action::ServerGoalHandle<SE3>;

  SE3ActionServer(
    std::string name,
    const rclcpp::Node::SharedPtr& node,
    std::shared_ptr<RobotController::OpenArmWrapper>& mu);  // ✅ 통일

  bool compute(const rclcpp::Time& time) override;
  void signalAbort(bool is_aborted) override;

protected:
  void setSucceeded() override;
  void setAborted() override;
  bool computeArm(const rclcpp::Time& time);

private:
  rclcpp_action::Server<SE3>::SharedPtr as_;

  SE3::Feedback feedback_;
  SE3::Result result_;

  std::shared_ptr<const SE3::Goal> goal_;
  std::shared_ptr<GoalHandle> active_goal_;

  bool isrelative_{true}, iswholebody_{false};

  void goalCallback() override;
  void preemptCallback() override;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const SE3::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);

  mutable std::mutex mtx_;
};
