#ifndef __task_se3_goal_hpp__
#define __task_se3_goal_hpp__

#include "rci_hqp_controller/robot/robot_wrapper.hpp"
#include "rci_hqp_controller/trajectory/trajectory_base.hpp"
#include "rci_hqp_controller/math/util.hpp"
#include "rci_hqp_controller/math/constraint_equality.hpp"
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <fstream>


namespace rcihqp{
    namespace tasks{

        class TaskSE3Goal
        {
        public:
            typedef pinocchio::Model Model;
            typedef pinocchio::Data Data;
            typedef pinocchio::Motion Motion;
            typedef pinocchio::SE3 SE3;
            typedef robot::RobotWrapper RobotWrapper;
            typedef math::EqualityData EqualityData;
            typedef trajectory::TrajectorySample TrajectorySample;

            TaskSE3Goal(std::string name, RobotWrapper & robot, bool is_bimanual);
            void setReference(TrajectorySample & ref);
            void setReference(TrajectorySample & ref_l, TrajectorySample & ref_r);
            void compute(Data& data,State &state);
            EqualityData getConstraint();
            void Kp(Eigen::VectorXd& Kp);
            void Kd(Eigen::VectorXd Kd);
            void txtOpen();
            void txtData();
            void txtClose();
        protected:
            Eigen::MatrixXd m_J;
            Eigen::VectorXd m_Kp, m_Kd;
            Eigen::VectorXd m_p_error_vec, m_v_error_vec;
            Eigen::VectorXd m_p,m_v;
            Eigen::VectorXd m_a_des;
            Motion m_p_error, m_v_error;
            TrajectorySample m_ref;
            // SE3 m_oMi_des, m_oMi;
            std::vector<SE3> m_oMi_des;
            std::vector<manipulator_state*> m_active_arms;
            robot::RobotWrapper &m_robot;
            // Model::Index m_joint_id;
            math::EqualityData m_constraint_Eq;
            int m_dof, m_narms;

            std::string m_taskname;
            ofstream fout;


        };

    }
}
#endif 