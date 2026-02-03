#include "rci_action_manager/servers/se3_server.hpp"

#include <pinocchio/spatial/se3.hpp>

SE3ActionServer::SE3ActionServer(
  std::string name,
  const rclcpp::Node::SharedPtr& node,
  std::shared_ptr<RobotController::OpenArmWrapper>& mu)  // ✅ 통일
: ActionServerBase(std::move(name), node, mu)
{
  as_ = rclcpp_action::create_server<SE3>(
    node_,
    action_name_,
    std::bind(&SE3ActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&SE3ActionServer::handle_cancel, this, std::placeholders::_1),
    std::bind(&SE3ActionServer::handle_accepted, this, std::placeholders::_1)
  );

  isrelative_ = true;
  iswholebody_ = false;
}

rclcpp_action::GoalResponse SE3ActionServer::handle_goal(
  const rclcpp_action::GoalUUID&,
  std::shared_ptr<const SE3::Goal> /*goal*/)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SE3ActionServer::handle_cancel(
  const std::shared_ptr<GoalHandle> /*goal_handle*/)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SE3ActionServer::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  std::lock_guard<std::mutex> lk(mtx_);

  // 새 goal이 들어오면 기존 동작 정리(ROS1 preempt 느낌)
  if (active_goal_ && control_running_) {
    preemptCallback();
  }

  active_goal_ = goal_handle;
  goal_ = goal_handle->get_goal();

  goalCallback();
}

void SE3ActionServer::goalCallback()
{
  feedback_header_stamp_ = 0;
  mode_change_ = false;

  if (!goal_) return;

  isrelative_ = goal_->relative;
  iswholebody_ = goal_->wholebody;

  mu_->state().isrelative = isrelative_;
  mu_->state().iswholebody = iswholebody_;

  // ✅ 범용적 처리: Action 메시지가 배열(target_poses[], durations[])이라고 가정
  size_t num_arms = mu_->state().arms.size();
  size_t num_goals = goal_->target_poses.size(); // Action 파일 수정 필요
  size_t num_durations = goal_->durations.size(); // Action 파일 수정 필요

  for (size_t i = 0; i < std::min(num_arms, num_goals); ++i) {
      Eigen::Vector3d pos(goal_->target_poses[i].position.x,
                          goal_->target_poses[i].position.y,
                          goal_->target_poses[i].position.z);

      Eigen::Quaterniond quat(goal_->target_poses[i].orientation.w,
                              goal_->target_poses[i].orientation.x,
                              goal_->target_poses[i].orientation.y,
                              goal_->target_poses[i].orientation.z);

      mu_->state().arms[i].oMi_ref = pinocchio::SE3(quat.toRotationMatrix(), pos);

      if (i < num_durations) {
          mu_->state().arms[i].duration = goal_->durations[i];
      }
  }

  start_time_ = node_->now();
  mu_->init_se3_ctrl(start_time_);

  control_running_ = true;
}

void SE3ActionServer::preemptCallback()
{
  // ROS2에선 “preempt”가 cancel/새 goal로 표현되므로,
  // 기존 goal은 abort 처리로 정리 (원하면 canceled로 바꿔도 됨)
  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<SE3::Result>(result_);
    active_goal_->abort(result);
  }

  control_running_ = false;
  active_goal_.reset();
  goal_.reset();
}

bool SE3ActionServer::compute(const rclcpp::Time& ctime)
{
  std::lock_guard<std::mutex> lk(mtx_);

  if (!control_running_) return false;
  if (!active_goal_) return false;

  if (active_goal_->is_canceling()) {
    auto result = std::make_shared<SE3::Result>(result_);
    active_goal_->canceled(result);
    control_running_ = false;
    active_goal_.reset();
    goal_.reset();
    return false;
  }

  if (!active_goal_->is_active()) {
    return false;
  }
  // 로직 동일
  mu_->compute_se3_ctrl(ctime);
  const double t = (ctime - start_time_).seconds();
  
  bool all_done = true;
  bool any_timeout = false;

  for (size_t i = 0; i < mu_->state().arms.size(); ++i) {
      double duration = mu_->state().arms[i].duration;
      double pos_err = (mu_->state().arms[i].oMi.translation() - mu_->state().arms[i].oMi_ref.translation()).norm();

      // [DEBUG] 상태 확인용 로그 (1초마다 출력)
      if (i == 0) {
          std::string status = "";
          if (t <= duration) status += "WaitTime ";
          if (pos_err >= 5e-3) status += "Converging ";
          if (status.empty()) status = "Done";

          RCLCPP_INFO(node_->get_logger(), 
              "SE3: t=%.3f / dur=%.3f, err=%.6f (th=0.005) [%s]", t, duration, pos_err, status.c_str());
      }

      if (t <= duration || pos_err >= 5e-3) all_done = false;
      if (t > duration + 2.0) any_timeout = true;
  }

  if (all_done) {
    setSucceeded();
    return true;
  }

  if (any_timeout) {
    setAborted();
    return false;
  }

  return false;
}

bool SE3ActionServer::computeArm(const rclcpp::Time& time)
{
  (void)time;
  return true;
}

void SE3ActionServer::signalAbort(bool /*is_aborted*/)
{
  std::lock_guard<std::mutex> lk(mtx_);
  setAborted();
}

void SE3ActionServer::setSucceeded()
{
  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<SE3::Result>(result_);
    result->is_completed = true;
    active_goal_->succeed(result);
  }
  control_running_ = false;
  active_goal_.reset();
  goal_.reset();
}

void SE3ActionServer::setAborted()
{
  if (active_goal_ && active_goal_->is_active()) {
    auto result = std::make_shared<SE3::Result>(result_);
    result->is_completed = false;
    active_goal_->abort(result);
  }
  control_running_ = false;
  active_goal_.reset();
  goal_.reset();
}
