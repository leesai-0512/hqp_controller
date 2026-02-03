#include "rci_action_manager/simulation/simulation.hpp"

using namespace std::chrono_literals;

SimulationNode::SimulationNode()
: rclcpp::Node("rci_simulation_node") // YAML과 이름을 맞추는 것이 좋습니다.
{
    // 1. 파라미터 선언 및 기본값 설정
    this->declare_parameter("topics.joint_states", "rci_action_manager/joint_states");
    this->declare_parameter("topics.joint_command", "rci_action_manager/joint_command");
    this->declare_parameter("is_bimanual", false);

    // 2. 파라미터 값 읽어오기
    std::string js_topic = this->get_parameter("topics.joint_states").as_string();
    std::string jc_topic = this->get_parameter("topics.joint_command").as_string();
    bool is_bimanual = this->get_parameter("is_bimanual").as_bool();

    this->state_dof_ = 0;
    this->cmd_dof_ = 0;

    std::vector<std::string> prefixes;
    if (is_bimanual) {
        prefixes = {"left_arm", "right_arm"};
    } else {
        prefixes = {"arm"}; // 접두어 없음 (Single Arm)
    }

    for (const auto& prefix : prefixes) {
        std::string p = prefix.empty() ? "" : prefix + ".";
        
        this->declare_parameter(p + "state_dof", 7);
        this->declare_parameter(p + "arm_dof", 7);
        this->declare_parameter(p + "gripper_dof", 2);
        this->declare_parameter(p + "gripper_ctrl", false);

        int s_dof = this->get_parameter(p + "state_dof").as_int();
        int a_dof = this->get_parameter(p + "arm_dof").as_int();
        int g_dof = this->get_parameter(p + "gripper_dof").as_int();
        bool g_ctrl = this->get_parameter(p + "gripper_ctrl").as_bool();

        this->state_dof_ += s_dof;
        if (g_ctrl) {
            this->cmd_dof_ += a_dof + g_dof;
        } else {
            this->cmd_dof_ += a_dof;
        }
    }
    std::cout << "cmd_dof_: " << cmd_dof_ << std::endl;

    // 3. 읽어온 변수를 사용하여 서브스크라이버/퍼블리셔 생성
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        js_topic, // 변수 사용
        rclcpp::SensorDataQoS(),
        std::bind(&SimulationNode::joint_state_cb, this, std::placeholders::_1)
    );

    joint_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        jc_topic, // 변수 사용
        rclcpp::QoS(1).reliable()
    );
}

void SimulationNode::init() // ✅ shared_from_this()가 안전해지는 시점
{
    // 2. shared_from_this()를 사용하는 로직을 모두 여기로 옮깁니다.
    ctrl_ = std::make_shared<RobotController::OpenArmWrapper>(true, shared_from_this());
    ctrl_->initialize();
    joint_posture_action_server_ = std::make_unique<JointPostureActionServer>(
        "rci_action_manager/joint_posture_control", shared_from_this(), ctrl_);

    se3_action_server_ = std::make_unique<SE3ActionServer>(
        "rci_action_manager/se3_control", shared_from_this(), ctrl_);

    // 타이머도 객체가 완전히 생성된 후 시작하는 것이 안전합니다.
    control_timer_ = this->create_wall_timer(
        1ms,
        std::bind(&SimulationNode::step, this)
    );

    RCLCPP_INFO(get_logger(), "SimulationNode initialized and servers started.");
}

void SimulationNode::joint_state_cb(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  robot_ok_ = true;
  // std::cout <<"callback ok" << std::endl;
  if (msg->position.size() < state_dof_ || msg->velocity.size() < state_dof_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "JointState size too small. pos=%zu vel=%zu (need >= %d)",
      msg->position.size(), msg->velocity.size(), state_dof_);
    return;
  }

  Eigen::VectorXd q(state_dof_), v(state_dof_);
  for (int i = 0; i < state_dof_; ++i) {
    q(i) = msg->position[i];
    v(i) = msg->velocity[i];
  }

  // ROS1 franka_update -> 네 wrapper 함수명에 맞게
  ctrl_->openarm_update(q, v);  // TODO: 실제 API로 변경
}

void SimulationNode::publish_torque(const Eigen::VectorXd& torque)
{
  torque_msg_.data.resize(cmd_dof_);

  for (int i = 0; i < cmd_dof_; ++i) {
    torque_msg_.data[i] = (i < torque.size()) ? torque(i) : 0.0;
  }

  joint_cmd_pub_->publish(torque_msg_);
}

void SimulationNode::step()
{
  if (!robot_ok_) return;
  auto start_time = std::chrono::high_resolution_clock::now();
  const auto now = this->now();
  // heavy compute
  ctrl_->compute_all_terms();

  // 네 구조 유지: goal 없으면 compute()가 알아서 return
  joint_posture_action_server_->compute(now);
  se3_action_server_->compute(now);
  const bool running =
    joint_posture_action_server_->isrunning() ||
    se3_action_server_->isrunning();
  if (!running) {
    // 기본 동작(원하면 중력보상)
    Eigen::VectorXd G(cmd_dof_);
    G.setZero();
    G = ctrl_->state().openarm.G;
    publish_torque(G);
  } else {
    Eigen::VectorXd tau(cmd_dof_);
    tau.setZero();
    tau = ctrl_->state().openarm.torque;
    publish_torque(tau);
  }
  auto end_time = std::chrono::high_resolution_clock::now();

  // 3. 소요 시간 계산 (마이크로초 단위)
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
  // RCLCPP_INFO(this->get_logger(), "Step execution time: %ld us", duration);
//   ++tick_;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SimulationNode>();
  node->init();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
