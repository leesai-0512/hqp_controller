#include "rci_hqp_controller/tasks/task_joint_posture.hpp"


namespace rcihqp{
    namespace tasks{

        using namespace math;
        using namespace pinocchio;
        using namespace robot;

        TaskJointPosture::TaskJointPosture(std::string name,RobotWrapper & robot)
        :m_taskname(name), m_robot(robot){
            int dof = m_robot.nv();
            m_dof = dof;
            m_Kp.setZero(dof);
            m_Kd.setZero(dof);
            m_p_error_vec.setZero(dof);
            m_v_error_vec.setZero(dof);
            m_v.setZero(dof);
            m_p.setZero(dof);
            m_a_des.setZero(dof);
            m_ref.resize(dof);
            I.setIdentity(dof,dof);

            m_constraint_Eq.CE.setIdentity(dof,dof);
            m_constraint_Eq.ce.setZero(dof);

        }
        void TaskJointPosture::setReference(TrajectorySample & ref)
        {
            m_ref = ref;
        }
        void TaskJointPosture::setReference(TrajectorySample & ref_l, TrajectorySample & ref_r)
        {
            m_ref.pos << ref_l.pos, ref_r.pos;
            m_ref.vel << ref_l.vel, ref_r.vel;
            m_ref.acc << ref_l.acc, ref_r.acc;
        }
        void TaskJointPosture::Kp(Eigen::VectorXd& Kp){
            m_Kp = Kp;
        }
        void TaskJointPosture::Kd(Eigen::VectorXd Kd){
            m_Kd = Kd;
        }
        EqualityData TaskJointPosture::getConstraint(){return m_constraint_Eq;}

        void TaskJointPosture::compute(Data& data, State &state){
            m_p_error_vec = m_ref.pos - state.openarm.q;
            m_v_error_vec = m_ref.vel - state.openarm.v;
            m_a_des = m_Kp.cwiseProduct(m_p_error_vec) - m_Kd.cwiseProduct(state.openarm.v);
            // std::cout << "state_openarm_q_error\n" << m_p_error_vec.transpose() << std::endl;
            // std::cout << "state_openarm_v\n" << state.openarm.v.transpose() << std::endl;
            // std::cout << "kd * v\n" << (m_Kd.cwiseProduct(state.openarm.v)).transpose() << std::endl;
            // later frame
            m_constraint_Eq.ce = m_a_des;
            // std::cout << "a_des\n" << m_a_des.transpose() << std::endl;

            m_constraint_Eq.name = m_taskname;

        }

    }

}