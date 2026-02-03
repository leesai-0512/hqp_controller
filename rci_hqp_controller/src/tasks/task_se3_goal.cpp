#include "rci_hqp_controller/tasks/task_se3_goal.hpp"


namespace rcihqp{
    namespace tasks{
        using namespace math;
        using namespace pinocchio;
        using namespace robot;
        TaskSE3Goal::TaskSE3Goal(std::string name, RobotWrapper & robot, bool is_bimanual)
        :m_taskname(name), m_robot(robot){
            m_dof = robot.nv();
            m_narms = is_bimanual ? 2 : 1;

            m_oMi_des.resize(m_narms);
            m_active_arms.resize(m_narms);
            m_J.setZero(6*m_narms,m_dof);
            m_Kp.setZero(6*m_narms);
            m_Kd.setZero(6*m_narms);
            m_p_error_vec.setZero(6*m_narms);
            m_v_error_vec.setZero(6*m_narms);
            m_v.setZero(6*m_narms);
            m_p.setZero(6*m_narms);
            m_a_des.setZero(6*m_narms);

            m_constraint_Eq.CE.setZero(6*m_narms,m_dof);
            m_constraint_Eq.ce.setZero(6*m_narms);
            m_constraint_Eq.name = m_taskname;
            
            // m_ref.resize(6*m_narms); // This is incorrect.
            // In the SE3 task, pose, velocity, and acceleration have different dimensions.
            m_ref.pos.resize(12 * m_narms); // Pose is 12D (3 trans + 9 rot_mat) per arm
            m_ref.vel.resize(6 * m_narms);  // Velocity is 6D (twist) per arm
            m_ref.acc.resize(6 * m_narms);  // Acceleration is 6D (twist) per arm
        }
        void TaskSE3Goal::setReference(TrajectorySample & ref)
        {
            m_ref = ref;
            vectorToSE3(ref.pos, m_oMi_des[0]);

            // m_v_ref = Motion(ref.vel);
            // m_a_ref = Motion(ref.acc);
        }
        void TaskSE3Goal::setReference(TrajectorySample & ref_l, TrajectorySample & ref_r)
        {
            std::cout << "in set ref" << std::endl;
            m_ref.pos << ref_l.pos, ref_r.pos;
            m_ref.vel << ref_l.vel, ref_r.vel;
            m_ref.acc << ref_l.acc, ref_r.acc;
            std::cout << "1" << std::endl;
            vectorToSE3(ref_l.pos, m_oMi_des[0]);
            std::cout << "1" << std::endl;
            vectorToSE3(ref_r.pos, m_oMi_des[1]);
            std::cout << "out set ref" << std::endl;
            // m_v_ref = Motion(ref.vel);
            // m_a_ref = Motion(ref.acc);
        }
        void TaskSE3Goal::Kp(Eigen::VectorXd& Kp){
            m_Kp = Kp;
        }
        void TaskSE3Goal::Kd(Eigen::VectorXd Kd){
            m_Kd = Kd;
        }
        
        EqualityData TaskSE3Goal::getConstraint(){return m_constraint_Eq;}

        void TaskSE3Goal::compute(Data& data, State &state){

            // 1. State에서 활성화된 팔 포인터 연결 (범용적 처리)
            for (size_t i = 0; i < state.arms.size() && i < m_active_arms.size(); ++i) {
                m_active_arms[i] = &state.arms[i];
            }

            // 2. 각 팔에 대해 SE3 오차 및 Jacobian 계산
            for (int i = 0; i < m_narms; ++i) {
                // 설정된 팔 개수보다 실제 팔 개수가 적으면 중단 (Safety)
                if (i >= (int)state.arms.size()) break;

                manipulator_state* arm = m_active_arms[i];
                pinocchio::Model::Index id = arm->id;
                
                Eigen::MatrixXd J(6, m_dof); J.setZero();
                Eigen::VectorXd v(6), p_err(6), a_des(6);
                
                m_robot.velocity(data, id, v);
                m_robot.JacobianLocal(data, id, J);
                
                errorInSE3(arm->oMi, m_oMi_des[i], p_err);
                
                Eigen::VectorXd Kp = m_Kp.segment(i * 6, 6);
                Eigen::VectorXd Kd = m_Kd.segment(i * 6, 6);
                
                a_des = Kp.cwiseProduct(p_err) - Kd.cwiseProduct(v);
                
                m_constraint_Eq.CE.block(i * 6, 0, 6, m_dof) = J;
                m_constraint_Eq.ce.segment(i * 6, 6) = a_des;

            }
            
        }

        void TaskSE3Goal::txtOpen(){
            
            std::string filepath = "/home/home/matlab/desired_se3_pose.txt";
            fout.open(filepath,std::ios::out);

        }
        void TaskSE3Goal::txtData(){

            // Eigen::VectorXd pos_vec;
            // Eigen::Vector3d rpy;
            // pinocchio::Motion pos_mo;
            

            // pos_vec.resize(6);
            // pos_mo.linear() = m_oMi_des.translation();
            // pos_mo.angular() = pinocchio::log3(m_oMi_des.rotation());
            // rpy = rotationMatrixToEulerAngles(m_oMi_des.rotation());
            // pos_vec = pos_mo.toVector();
            // pos_vec.tail(3) = rpy;


            // for(int i =0; i<6; i++){
            //     fout << std::setw(10) << std::left << pos_vec(i) << '\t';
            //     }
            // fout << "\n";
            

        }
        void TaskSE3Goal::txtClose(){
            fout.close();
        }

    }
    
}