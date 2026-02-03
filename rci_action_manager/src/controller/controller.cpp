#include "rci_action_manager/controller/controller.hpp"

#include <stdexcept>

using namespace pinocchio;
using namespace Eigen;
using namespace std;

using namespace rcihqp;
using namespace rcihqp::trajectory;
using namespace rcihqp::math;
using namespace rcihqp::tasks;
using namespace rcihqp::solver;
using namespace rcihqp::robot;

namespace RobotController {

    OpenArmWrapper::OpenArmWrapper(const bool& issim, const rclcpp::Node::SharedPtr& node)
    : issimulation_(issim), node_(node)
    {
    time_ = 0.0;
    }

    static Eigen::VectorXd get_vec_param_or_throw(const rclcpp::Node::SharedPtr& node, const std::string& name, int expected_size)
    {
        std::vector<double> v;
        if (!node->get_parameter(name, v)) {
            throw std::runtime_error("Missing required parameter: " + name);
        }
        if (expected_size > 0 && static_cast<int>(v.size()) != expected_size) {
            throw std::runtime_error("Parameter '" + name + "' size mismatch. expected="
            + std::to_string(expected_size) + " got=" + std::to_string(v.size()));
        }
        Eigen::VectorXd out(v.size());
        for (size_t i = 0; i < v.size(); ++i) out(static_cast<int>(i)) = v[i];
        return out;
    }

    static double get_double_param_or_default(const rclcpp::Node::SharedPtr& node, const std::string& name, double def)
    {
        double x = def;
        node->get_parameter_or(name, x, def);
        return x;
    }

    static int get_int_param_or_default(const rclcpp::Node::SharedPtr& node, const std::string& name, int def)
    {
        int x = def;
        node->get_parameter_or(name, x, def);
        return x;
    }

void OpenArmWrapper::initialize()
{

    // -------------------------

    // 1) 파라미터 선언 (Bimanual 구조)

    // -------------------------

    node_->declare_parameter<std::string>("robot.urdf", "");
    node_->declare_parameter<double>("ctrl.default_posture_duration", 0.1);
    
    // Bimanual 여부 확인 (기본값 false)
    bool is_bimanual = false;
    node_->get_parameter_or("is_bimanual", is_bimanual, false);
    state_.is_bimanual = is_bimanual;

    // 각 팔에 대한 파라미터 선언 루프
    std::vector<std::string> sides_param = is_bimanual ? std::vector<std::string>{"left_arm", "right_arm"} : std::vector<std::string>{"arm"};
    
    // 구조체 및 벡터 리사이즈
    state_.arms.resize(sides_param.size());
    arm_dofs_.resize(sides_param.size());
    gripper_dofs_.resize(sides_param.size());

    for (size_t i = 0; i < sides_param.size(); ++i) {
        std::string side = sides_param[i];

        node_->declare_parameter<std::string>(side + ".ee_frame", side + "_hand_tcp");
        node_->declare_parameter<std::vector<double>>(side + ".gains.posture_kp", std::vector<double>(7, 100.0));
        node_->declare_parameter<std::vector<double>>(side + ".gains.ee_kp", std::vector<double>(6, 1000.0));
        // Limits (YAML에 있다면 각 팔별로 읽는 것이 좋음)
        node_->declare_parameter<std::vector<double>>(side + ".limits.joint_lb", std::vector<double>(7, -2.89));
        node_->declare_parameter<std::vector<double>>(side + ".limits.joint_ub", std::vector<double>(7, 2.89));
    } 


    // 1. URDF 로드 및 로봇 모델 생성 (이 부분은 동일)
    std::string urdf_filename = node_->get_parameter("robot.urdf").as_string();
    robot_ = std::make_shared<RobotWrapper>(urdf_filename);
    model_ = robot_->model();
    data_ = robot_->data();
    for (int i = 0; i < model_.njoints; ++i) {
        // model_.names[i]는 i번째 조인트의 이름입니다.
        RCLCPP_INFO(node_->get_logger(), "Joint Index [%d]: %s", i, model_.names[i].c_str());
    }
    nq_ = model_.nq;
    nv_ = model_.nv; 
    std::cout << "nq: " << nq_ << std::endl;
    std::cout << "nv_: " << nv_ << std::endl;

    // Pinocchio용 전체 상태 벡터 초기화
    state_.q_full.setZero(nq_);
    state_.v_full.setZero(nv_);

    postureTask_ = std::make_shared<TaskJointPosture>("posture_goal", *robot_);
    eeTask_ = std::make_shared<TaskSE3Goal>("se3_goal", *robot_, is_bimanual);
    std::vector<Eigen::VectorXd> posture_kp_list;
    std::vector<Eigen::VectorXd> ee_kp_list;
    // -------------------------
    // 2) 좌/우 Task 및 파라미터 로드 루프
    // -------------------------
    for (size_t i = 0; i < sides_param.size(); ++i) {
        std::string prefix = sides_param[i];

        int arm_dof = node_->get_parameter(prefix + ".arm_dof").as_int();
        int gripper_dof = node_->get_parameter(prefix + ".gripper_dof").as_int();
        
        // --- 게인 읽기 ---
        Eigen::VectorXd p_kp = get_vec_param_or_throw(node_, prefix + ".gains.posture_kp", arm_dof);
        Eigen::VectorXd p_kd = 2.0 * p_kp.cwiseSqrt();
        
        Eigen::VectorXd e_kp = get_vec_param_or_throw(node_, prefix + ".gains.ee_kp", 6);
        Eigen::VectorXd e_kd = 2.0 * e_kp.cwiseSqrt();

        posture_kp_list.push_back(p_kp);
        ee_kp_list.push_back(e_kp);

        narm_ += arm_dof;
        ngripper_ += gripper_dof;

        // --- 벡터에 할당 ---
        arm_dofs_[i] = arm_dof;
        gripper_dofs_[i] = gripper_dof;
        state_.arms[i].ee_frame = node_->get_parameter(prefix + ".ee_frame").as_string();
        state_.arms[i].id       = robot_->jointid(state_.arms[i].ee_frame);
    }

    Eigen::VectorXd final_posture_kp(narm_);
    Eigen::VectorXd final_ee_kp(is_bimanual ? 12 : 6); 
    
    if (is_bimanual) {
        final_posture_kp << posture_kp_list[0], posture_kp_list[1];
        final_ee_kp << ee_kp_list[0], ee_kp_list[1];
    } else {
        final_posture_kp = posture_kp_list[0];
        final_ee_kp = ee_kp_list[0];
    }

    Eigen::VectorXd final_posture_kd = 2.0 * final_posture_kp.cwiseSqrt();
    Eigen::VectorXd final_ee_kd = 2.0 * final_ee_kp.cwiseSqrt();
    postureTask_->Kp(final_posture_kp);
    postureTask_->Kd(final_posture_kd);

    eeTask_->Kp(final_ee_kp);
    eeTask_->Kd(final_ee_kd);

    auto init_manipulator = [&](manipulator_state& arm, int arm_dof) {
        arm.q.setZero(arm_dof);
        arm.v.setZero(arm_dof);
        arm.q_des.setZero(arm_dof);
        arm.v_des.setZero(arm_dof);
        arm.q_ref.setZero(arm_dof);
        arm.v_ref.setZero(arm_dof);
        arm.torque.setZero(arm_dof);
        arm.acc.setZero(arm_dof);
        arm.ee_offset.setZero(3); // x, y, z

        arm.G.setZero(arm_dof);
        arm.M.setZero(arm_dof, arm_dof);
        arm.damping.setZero(arm_dof);
        
    };

    auto init_gripper = [&](manipulator_state& arm, int gripper_dof) {
        arm.gripper_q.setZero(gripper_dof);
        arm.gripper_v.setZero(gripper_dof);
        arm.gripper_v_des.setZero(gripper_dof);
        arm.gripper_torque.setZero(gripper_dof);

    };

    init_manipulator(state_.openarm, narm_);
    for (size_t i = 0; i < state_.arms.size(); ++i) {
        init_manipulator(state_.arms[i], arm_dofs_[i]);
    }
    
    init_gripper(state_.openarm, ngripper_);
    for (size_t i = 0; i < state_.arms.size(); ++i) {
        init_gripper(state_.arms[i], gripper_dofs_[i]);
    }
    
    // 샘플 벡터 크기 초기화
    samplePosture_.resize(state_.arms.size());
    sampleEE_.resize(state_.arms.size());

    // -------------------------
    // 3) Bounds (이건 안전을 위해 하나로 합쳐진 리미트를 쓰는 게 편함)
    // -------------------------
    // YAML에서 전체 리미트를 가져오거나, 좌우를 합쳐서 14차원으로 만듭니다.
    // 여기서는 편의상 통합 리미트 변수가 있다고 가정합니다.
    jointBoundsTask_ = std::make_shared<TaskJointBounds>("joint_bounds", *robot_);
    // jointBoundsTask_->setJointBounds(full_joint_lb, full_joint_ub);

    // 4. Solver 및 Trajectory (나머지 동일)
    solver_ = std::make_shared<HQPSolver>();
    
    for (size_t i = 0; i < state_.arms.size(); ++i) {
        std::string suffix = std::to_string(i);
        trajPosture_cubic_.push_back(std::make_shared<TrajectoryPostureCubic>("traj_posture_" + suffix));
        trajEE_cubic_.push_back(std::make_shared<TrajectorySE3Cubic>("traj_ee_" + suffix));
    }

    RCLCPP_INFO(node_->get_logger(), "Bimanual OpenArmWrapper (Split Tasks) Initialized.");
}

    void OpenArmWrapper::openarm_update(Eigen::VectorXd& q, Eigen::VectorXd& v)
    {
        // 1. 전체 로봇 상태 저장 (Pinocchio용, Arm + Gripper)
        if (q.size() == state_.q_full.size()) {
            state_.q_full = q;
            state_.v_full = v;
        } else {
            // 사이즈 불일치 시 예외처리 또는 리사이즈 (상황에 따라)
            state_.q_full = q; 
            state_.v_full = v;
        }
        
        // 2. 파싱: 전체 벡터에서 Arm과 Gripper를 분리
        int full_idx = 0;
        int arm_accum_idx = 0;

        for (size_t i = 0; i < state_.arms.size(); ++i) {
            // Arm
            if (arm_dofs_[i] > 0) {
                // 개별 팔 상태 업데이트
                state_.arms[i].q = state_.q_full.segment(full_idx, arm_dofs_[i]);
                state_.arms[i].v = state_.v_full.segment(full_idx, arm_dofs_[i]);
                
                // openarm(제어용 통합 팔) 상태 업데이트 (Gripper 제외하고 이어붙임)
                state_.openarm.q.segment(arm_accum_idx, arm_dofs_[i]) = state_.arms[i].q;
                state_.openarm.v.segment(arm_accum_idx, arm_dofs_[i]) = state_.arms[i].v;
                
                full_idx += arm_dofs_[i];
                arm_accum_idx += arm_dofs_[i];
            }
            // Gripper
            if (gripper_dofs_[i] > 0) {
                state_.arms[i].gripper_q = state_.q_full.segment(full_idx, gripper_dofs_[i]);
                state_.arms[i].gripper_v = state_.v_full.segment(full_idx, gripper_dofs_[i]);
                
                full_idx += gripper_dofs_[i];
            }
        }
    }

    void OpenArmWrapper::compute_all_terms()
    {
        // 1. 전체 모델에 대해 동역학 계산 (Gripper 포함)
        robot_->computeAllTerms(data_, state_.openarm.q, state_.openarm.v);

        // 2. Arm 부분만 추출하여 M, G 구성
        // openarm.M/G는 Solver가 사용할 "순수 팔" 동역학이어야 함
        state_.openarm.G.setZero();
        state_.openarm.M.setZero();

        int full_idx = 0;
        int arm_accum_idx = 0;

        for (size_t i = 0; i < state_.arms.size(); ++i) {
            int dof = arm_dofs_[i];
            int g_dof = gripper_dofs_[i];

            // 개별 팔 M, G 추출 (전체 행렬에서 해당 팔의 블록만 가져옴)
            state_.arms[i].G = robot_->nonLinearEffects(data_).segment(full_idx, dof);
            state_.arms[i].M = robot_->mass(data_).block(full_idx, full_idx, dof, dof);
            state_.arms[i].oMi = robot_->oMi(data_, state_.arms[i].id);
            
            // 통합 openarm M, G 구성 (Block Diagonal 가정)
            state_.openarm.G.segment(arm_accum_idx, dof) = state_.arms[i].G;
            state_.openarm.M.block(arm_accum_idx, arm_accum_idx, dof, dof) = state_.arms[i].M;

            full_idx += dof + g_dof; // Gripper 인덱스 건너뛰기
            arm_accum_idx += dof;
        }
        
        // 주의: state_.openarm.M을 robot_->mass(data_)로 바로 대입하면 Gripper 행/열까지 포함되어 사이즈가 안 맞음!
        // 위 루프에서 Arm 부분만 발라내어 채웠으므로 별도 대입 불필요.
    }

    void OpenArmWrapper::init_joint_posture_ctrl(const rclcpp::Time& time)
    {
        for (size_t i = 0; i < state_.arms.size(); ++i) {
            trajPosture_cubic_[i]->setInitSample(state_.arms[i].q);
            trajPosture_cubic_[i]->setDuration(state_.arms[i].duration);
            trajPosture_cubic_[i]->setStartTime(time.seconds());
            trajPosture_cubic_[i]->setGoalSample(state_.arms[i].q_ref);
        }
    }

    void OpenArmWrapper::compute_joint_posture_ctrl(const rclcpp::Time& time)
    {
        solver_->removeTask();

        for (size_t i = 0; i < state_.arms.size(); ++i) {
            trajPosture_cubic_[i]->setCurrentTime(time.seconds());
            // const 참조를 멤버 변수(non-const)에 복사 -> const 문제 해결
            samplePosture_[i] = trajPosture_cubic_[i]->computeNext();
        }
        
        if (state_.arms.size() == 1) {
            postureTask_->setReference(samplePosture_[0]);
        } else {
            // Bimanual (assuming 2)
            postureTask_->setReference(samplePosture_[0], samplePosture_[1]);
        }

        // compute task
        postureTask_->compute(data_, state_);

        // jointBoundsTask_->compute(data_, state_);
        // torqueBoundsTask_->compute(data_, state_);
        // avoidSingularityTask_->compute(data_, state_);

        solver_->addEqTask(postureTask_->getConstraint());

        // 필요하면 아래를 ineq로 추가 (원래 네 se3_ctrl에선 주석이었음)
        // solver_->addInEqTask(jointBoundsTask_->getConstraint());
        // solver_->addInEqTask(torqueBoundsTask_->getConstraint());
        // solver_->addEqTask(avoidSingularityTask_->getConstraint());


        // solve
        Eigen::VectorXd sol = solver_->solveHQP();
        // std::cout << "sol.size(): " << sol.size() << std::endl;
        state_.openarm.torque = state_.openarm.M * sol.head(narm_) + state_.openarm.G;

        // // ⚠️ 여기서 "segment(13,15)" 같은 하드코딩은 caroca+franka 구조의 흔적이었음
        // // openarm-only로 가면 HQP 솔 벡터에서 arm torque가 어디에 있는지 정확히 정해야 함.
        // // 일단 가장 보수적으로: solver가 arm torque narm_를 반환한다고 가정하고 head(narm_) 사용.
        // // 너 HQP solver 출력 정의에 맞게 여기만 확정하면 됨.
        // state_.openarm.torque = sol.head(narm_) + state_.openarm.G;
    }

    void OpenArmWrapper::init_se3_ctrl(const rclcpp::Time& time)
    {
        state_.stime = time.seconds();

        // posture는 현재 자세 고정(원래 로직 유지)
        // state_.openarm.q_ref = state_.openarm.q;

        // trajPosture_cubic_->setInitSample(state_.openarm.q);
        // trajPosture_cubic_->setDuration(0.1);
        // trajPosture_cubic_->setStartTime(time.seconds());
        // trajPosture_cubic_->setGoalSample(state_.openarm.q_ref);
        // se3 goal trajectory
        for (size_t i = 0; i < state_.arms.size(); ++i) {
            trajEE_cubic_[i]->setStartTime(time.seconds());
            trajEE_cubic_[i]->setDuration(state_.arms[i].duration);
            trajEE_cubic_[i]->setInitSample(state_.arms[i].oMi);
            state_.arms[i].oMi_init = state_.arms[i].oMi;
        }
        if (state_.isrelative) {
            for (size_t i = 0; i < state_.arms.size(); ++i) {
                state_.arms[i].oMi_ref.translation() = state_.arms[i].oMi.translation() + state_.arms[i].oMi_ref.translation();
                state_.arms[i].oMi_ref.rotation()    = state_.arms[i].oMi.rotation() * state_.arms[i].oMi_ref.rotation();
            }
        }
        for (size_t i = 0; i < state_.arms.size(); ++i) {
            trajEE_cubic_[i]->setGoalSample(state_.arms[i].oMi_ref);
        }
        // txtOpen();
    }

    void OpenArmWrapper::compute_se3_ctrl(const rclcpp::Time& time)
    {
        state_.time = time.seconds() - state_.stime;

        solver_->removeTask();

        // posture hold (현재 posture 유지)
        // trajPosture_cubic_->setCurrentTime(time.seconds());
        // samplePosture_ = trajPosture_cubic_->computeNext();
        // postureTask_->setReference(samplePosture_);
        // ee goal left
        for (size_t i = 0; i < state_.arms.size(); ++i) {
            trajEE_cubic_[i]->setCurrentTime(time.seconds());
            // const 참조를 멤버 변수(non-const)에 복사
            sampleEE_[i] = trajEE_cubic_[i]->computeNext();
        }

        if (state_.arms.size() == 1) {
            eeTask_->setReference(sampleEE_[0]);
        } else {
            // Bimanual
            eeTask_->setReference(sampleEE_[0], sampleEE_[1]);
        }
        // compute
        eeTask_->compute(data_, state_);

        // postureTask_->compute(data_, state_);

        // jointBoundsTask_->compute(data_, state_);
        // torqueBoundsTask_->compute(data_, state_);
        // avoidSingularityTask_->compute(data_, state_);

        // add tasks (네가 원래 se3에서 posture를 주석했는데, openarm-only에서는 posture hold가 필요해서 eq로 넣는 게 보통 안전)
        solver_->addEqTask(eeTask_->getConstraint());
        // solver_->addEqTask(postureTask_->getConstraint());
        // 필요하면 추가
        // solver_->addEqTask(avoidSingularityTask_->getConstraint());
        // solver_->addInEqTask(jointBoundsTask_->getConstraint());
        // solver_->addInEqTask(torqueBoundsTask_->getConstraint());
        
        Eigen::VectorXd sol = solver_->solveHQP();
        // std::cout << "sol.size(): " << sol.size() << std::endl;
        // OpenArm torque
        state_.openarm.torque = state_.openarm.M * sol.head(narm_) + state_.openarm.G;
        // txtData();
    }

    // -------------------------
    // Logging (필요하면 유지)
    // -------------------------
    void OpenArmWrapper::txtClose()
    {
        eeTask_->txtClose();

        solver_->txtClose();
        fout_arm.close();
        fout_ee.close();
        fout_time.close();
        fout_hqp_res.close();
    }

    void OpenArmWrapper::txtOpen()
    {
        eeTask_->txtOpen();
        solver_->txtOpen();

        // 파일 경로도 파라미터로 빼고 싶으면 동일하게 declare/get 하면 됨
        std::string filepath_arm = "/home/home/matlab/openarm_q.txt";
        std::string filepath_ee  = "/home/home/matlab/se3_pose.txt";
        std::string filepath_t   = "/home/home/matlab/time.txt";
        std::string filepath_hqp = "/home/home/matlab/hqp_res.txt";

        fout_arm.open(filepath_arm, std::ios::out);
        fout_ee.open(filepath_ee, std::ios::out);
        fout_time.open(filepath_t, std::ios::out);
        fout_hqp_res.open(filepath_hqp, std::ios::out);
    }

    void OpenArmWrapper::txtData()
    {
    //     solver_->txtData();

    //     // joint q
    //     for (int i = 0; i < narm_; ++i) {
    //         fout_arm << std::setw(10) << std::left << state_.openarm_l.q(i) << '\t';
    //     }
    //     fout_arm << "\n";

    //     // ee pose (oMi)
    //     Eigen::VectorXd pos_vec(6);
    //     Eigen::Vector3d rpy;
    //     pinocchio::Motion pos_mo;

    //     pos_mo.linear()  = state_.oMi.translation();
    //     pos_mo.angular() = pinocchio::log3(state_.oMi.rotation());
    //     rpy = rotationMatrixToEulerAngles(state_.oMi.rotation());

    //     pos_vec = pos_mo.toVector();
    //     pos_vec.tail(3) = rpy;

    //     for (int i = 0; i < 6; ++i) {
    //         fout_ee << std::setw(10) << std::left << pos_vec(i) << '\t';
    //     }
    //     fout_ee << "\n";

    //     fout_time << std::setw(10) << std::left << state_.time << "\n";
    }

} // namespace RobotController
