#pragma once
#ifndef __openarm_ctrl__
#define __openarm_ctrl__

// -------------------------
// Pinocchio
// -------------------------
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/parsers/srdf.hpp>

// (충돌/거리 계산이 openarm에서도 필요하면 유지)
#include <hpp/fcl/distance.h>
#include <hpp/fcl/collision_object.h>
#include <hpp/fcl/shape/geometric_shapes.h>

// -------------------------
// Eigen
// -------------------------
#include <Eigen/QR>
#include <Eigen/Dense>

// -------------------------
// ROS2
// -------------------------
#include <rclcpp/rclcpp.hpp>

// -------------------------
// Math / HQP
// -------------------------
#include "rci_hqp_controller/math/util.hpp"

// Tasks (남길 것만)
#include "rci_hqp_controller/tasks/task_joint_posture.hpp"
#include "rci_hqp_controller/tasks/task_se3_goal.hpp"
#include "rci_hqp_controller/tasks/task_joint_bound.hpp"
#include "rci_hqp_controller/tasks/task_avoid_singularity.hpp"
// #include "rci_hqp_controller/tasks/task_torque_bound.hpp"          // 네 프로젝트 실제 파일명에 맞춰

// Trajectory (남길 것만)
#include "rci_hqp_controller/trajectory/trajectory_base.hpp"
#include "rci_hqp_controller/trajectory/trajectory_posture.hpp"
#include "rci_hqp_controller/trajectory/trajectory_se3.hpp"

// Robot wrapper / Solver
#include "rci_hqp_controller/robot/robot_wrapper.hpp"
#include "rci_hqp_controller/solver/hqp_solver.hpp"

#include <fstream>
#include <memory>
#include <string>

using namespace Eigen;
using namespace pinocchio;

namespace RobotController {

class OpenArmWrapper
{
    public:
        // ✅ ROS1: (bool, ros::NodeHandle&)
        // ✅ ROS2: (bool, rclcpp::Node::SharedPtr)
        OpenArmWrapper(const bool& issimulation, const rclcpp::Node::SharedPtr& node);
        ~OpenArmWrapper() = default;

        void initialize();

        // ✅ ROS1: franka_update(q,v)
        // ✅ OpenArm: openarm_update(q,v)로 일관성
        void openarm_update(Eigen::VectorXd& q, Eigen::VectorXd& v);

        void compute_all_terms();

        // ✅ ROS1: (ros::Time)
        // ✅ ROS2: (rclcpp::Time)
        void init_joint_posture_ctrl(const rclcpp::Time& time);
        void compute_joint_posture_ctrl(const rclcpp::Time& time);

        void init_se3_ctrl(const rclcpp::Time& time);
        void compute_se3_ctrl(const rclcpp::Time& time);

        // 로그/파일은 유지해도 되고 없애도 됨
        void txtClose();
        void txtData();
        void txtOpen();

        State& state() { return state_; }   // State는 기존 프로젝트 구조 가정

    private:
        State state_;

        //   std::shared_ptr<rcihqp::robot::RobotWrapper> robot_;
        bool issimulation_{false};

        pinocchio::Model model_;
        pinocchio::Data data_;

        // 시간 관련 (원래 있던 필드)
        bool isfinished_{false};
        double time_{0.0};
        double stime_{0.0};

        // DOF 관련 (openarm만)
        int nq_{0}, nv_{0}, na_{0};
        int narm_{0}, ngripper_{0};
        std::vector<int> arm_dofs_;      // [0]: arm1, [1]: arm2 ...
        std::vector<int> gripper_dofs_;  // [0]: gripper1, [1]: gripper2 ...
        int ctrl_mode_{0}, iter_{0};

        // ✅ ROS1 NodeHandle -> ROS2 Node shared ptr로 보관
        rclcpp::Node::SharedPtr node_;

        // 파일 로깅 (원하면 유지)
        std::ofstream fout_arm, fout_ee, fout_time, fout_hqp_res;

        // -------------------------
        // Tasks (요청대로 최소만 남김)
        // -------------------------
        std::shared_ptr<rcihqp::tasks::TaskJointPosture> postureTask_;
        std::shared_ptr<rcihqp::tasks::TaskSE3Goal> eeTask_;

        std::shared_ptr<rcihqp::tasks::TaskTorqueBounds> torqueBoundsTask_;
        std::shared_ptr<rcihqp::tasks::TaskJointBounds> jointBoundsTask_;
        std::shared_ptr<rcihqp::tasks::TaskAvoidSingularity> avoidSingularityTask_;

        std::shared_ptr<rcihqp::robot::RobotWrapper> robot_;
        // -------------------------
        // Trajectory (openarm posture + ee)
        // -------------------------
        std::vector<std::shared_ptr<rcihqp::trajectory::TrajectoryPostureCubic>> trajPosture_cubic_;
        std::vector<std::shared_ptr<rcihqp::trajectory::TrajectorySE3Cubic>> trajEE_cubic_;

        // Solver
        std::shared_ptr<rcihqp::solver::HQPSolver> solver_;

        // Samples (필요하면 유지)
        std::vector<rcihqp::trajectory::TrajectorySample> sampleEE_, samplePosture_;
};

} // namespace RobotController

#endif
