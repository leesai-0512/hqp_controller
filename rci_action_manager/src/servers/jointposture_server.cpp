#include "rci_action_manager/servers/jointposture_server.hpp"

JointPostureActionServer::JointPostureActionServer(
  std::string name,
  const rclcpp::Node::SharedPtr& node,
  std::shared_ptr<RobotController::OpenArmWrapper>& mu)
: ActionServerBase(std::move(name), node, mu)
{
  // ROS2 action server 생성
  as_ = rclcpp_action::create_server<JointPosture>(
    node_,
    action_name_,
    std::bind(&JointPostureActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&JointPostureActionServer::handle_cancel, this, std::placeholders::_1),
    std::bind(&JointPostureActionServer::handle_accepted, this, std::placeholders::_1)
  );
}

rclcpp_action::GoalResponse JointPostureActionServer::handle_goal(
  const rclcpp_action::GoalUUID&,
  std::shared_ptr<const JointPosture::Goal> /*goal*/)
{
  // 필요하면 유효성 체크 후 REJECT 가능
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse JointPostureActionServer::handle_cancel(
  const std::shared_ptr<GoalHandle> /*goal_handle*/)
{
  // ROS1 preempt와 가장 가까운 개념이 cancel
  return rclcpp_action::CancelResponse::ACCEPT;
}

void JointPostureActionServer::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  std::lock_guard<std::mutex> lk(mtx_);

  // 새 goal이 오면 기존 goal 정리 (ROS1 preempt 느낌)
  if (active_goal_ && control_running_) {
    preemptCallback();
  }

  active_goal_ = goal_handle;
  goal_ = goal_handle->get_goal();

  goalCallback();
}

void JointPostureActionServer::goalCallback()
{
  feedback_header_stamp_ = 0;
  mode_change_ = false;

  if (!goal_) return;

  // ✅ 범용적 처리: Action 메시지가 배열(target_joints[], durations[])이라고 가정
  // 팔 개수와 Goal 개수 중 작은 쪽만큼 반복
  size_t num_arms = mu_->state().arms.size();
  size_t num_goals = goal_->target_joints.size(); // Action 파일 수정 필요
  size_t num_durations = goal_->durations.size(); // Action 파일 수정 필요

  for (size_t i = 0; i < std::min(num_arms, num_goals); ++i) {
      // Joint 값 할당 (7 DOF 가정)
      for (int j = 0; j < 7; ++j) {
          if (j < (int)goal_->target_joints[i].position.size()) {
              mu_->state().arms[i].q_ref(j) = goal_->target_joints[i].position[j];
          }
      }
      // Duration 할당
      if (i < num_durations) {
          mu_->state().arms[i].duration = goal_->durations[i];
      }
  }

  start_time_ = node_->now();
  mu_->init_joint_posture_ctrl(start_time_);
  control_running_ = true;
}

void JointPostureActionServer::preemptCallback()
{
  // ROS1: as_.setPreempted(); control_running_=false;
  // ROS2: 기존 goal을 abort로 정리 (원하면 canceled로 바꿀 수 있음)
  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<JointPosture::Result>(result_);
    active_goal_->abort(result);
  }

  control_running_ = false;
  active_goal_.reset();
  goal_.reset();
}

bool JointPostureActionServer::compute(const rclcpp::Time& ctime)
{
  std::lock_guard<std::mutex> lk(mtx_);

  if (!control_running_) return false;
  if (!active_goal_) return false;

  // cancel 처리
  if (active_goal_->is_canceling()) {
    auto result = std::make_shared<JointPosture::Result>(result_);
    active_goal_->canceled(result);
    control_running_ = false;
    active_goal_.reset();
    goal_.reset();
    return false;
  }

  if (!active_goal_->is_active()) {
    return false;
  }

  // ===== ROS1 compute 로직 동일 =====
  mu_->compute_joint_posture_ctrl(ctime);

  double t = (ctime - start_time_).seconds();
  bool all_done = true;
  bool any_timeout = false;
  std::string timeout_reason = "";

  // ✅ 모든 팔에 대해 반복 검사
  for (size_t i = 0; i < mu_->state().arms.size(); ++i) {
      double duration = mu_->state().arms[i].duration;
      Eigen::VectorXd error_vec = (mu_->state().arms[i].q_ref - mu_->state().arms[i].q);
      double q_err = error_vec.norm();

      // [DEBUG] 상태 확인용 로그 (1초마다 출력)
      if (i == 0) {
          std::string status = "";
          if (t <= duration) status += "WaitTime ";
          if (q_err >= 1e-3) status += "Converging ";
          if (status.empty()) status = "Done";

          RCLCPP_INFO(node_->get_logger(), 
              "JointPosture: t=%.3f / dur=%.3f, err=%.6f (th=0.001) [%s]", t, duration, q_err, status.c_str());
      }

      // 완료 조건: 시간 지남 AND 오차 범위 이내
      if (t <= duration || q_err >= 1e-3) {
          all_done = false;
      }

      // 타임아웃 체크
      if (t > duration + 2.0) {
          any_timeout = true;
          int max_idx;
          double max_val = error_vec.cwiseAbs().maxCoeff(&max_idx);
          RCLCPP_ERROR(rclcpp::get_logger("JointPostureActionServer"), 
              "Arm[%zu] Max Error at Joint [%d]: %.6f", i, max_idx, max_val);
          timeout_reason += "[Arm " + std::to_string(i) + " Timeout] ";
      }
  }

  if (all_done) {
    setSucceeded();
    return true;
  }

  if (any_timeout) {
    RCLCPP_ERROR(rclcpp::get_logger("JointPostureActionServer"), 
      "Action Aborted! Reason: %s", timeout_reason.c_str());
    setAborted();
    return false;
  }

  return false;
}

bool JointPostureActionServer::computeArm(const rclcpp::Time& time)
{
  (void)time;
  return true;
}

void JointPostureActionServer::signalAbort(bool /*is_aborted*/)
{
  std::lock_guard<std::mutex> lk(mtx_);
  setAborted();
}

void JointPostureActionServer::setSucceeded()
{
  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<JointPosture::Result>(result_);
    result->is_completed = true;
    active_goal_->succeed(result);
  }

  control_running_ = false;
  active_goal_.reset();
  goal_.reset();
}

void JointPostureActionServer::setAborted()
{
  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<JointPosture::Result>(result_);
    result->is_completed = false;
    active_goal_->abort(result);
  }

  control_running_ = false;
  active_goal_.reset();
  goal_.reset();
}
