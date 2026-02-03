#pragma once

#include <memory>
#include <string>
#include <fstream>

#include "rclcpp/rclcpp.hpp"

// ✅ OpenArm wrapper로 통일 (너 프로젝트 실제 경로로 바꿔줘)
#include <rci_action_manager/controller/controller.hpp>
// 예: #include <rci_action_manager/wrappers/openarm_wrapper.hpp>

#define DEBUG_FILE(text) \
if(debug_file_.is_open()) { debug_file_ << text << std::endl; }

class ActionServerBase
{
protected:
  int feedback_header_stamp_{0};
  std::string action_name_;

  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Node::SharedPtr node_;

  bool control_running_{false};
  bool mode_change_{false};

  std::ofstream debug_file_;

  // ✅ 여기부터 OpenArmWrapper로 통일
  std::shared_ptr<RobotController::OpenArmWrapper> mu_;

  ActionServerBase(
    const std::string& name,
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<RobotController::OpenArmWrapper>& mu)
  : action_name_(name), node_(node), mu_(mu)
  {}

  virtual void goalCallback() = 0;
  virtual void preemptCallback() = 0;

public:
  virtual ~ActionServerBase() = default;

  bool isrunning() const { return control_running_; }

  virtual bool compute(const rclcpp::Time& time) = 0;

  virtual void signalAbort(bool /*is_aborted*/)
  {
    setAborted();
  }

protected:
  int iter_per_print_{10};
  int print_count_{0};

  virtual void setSucceeded() {}
  virtual void setAborted() {}
};
