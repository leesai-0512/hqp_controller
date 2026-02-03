#ifndef __task_joint_posture_hpp__
#define __task_joint_posture_hpp__

#include "rci_hqp_controller/robot/robot_wrapper.hpp"
#include "rci_hqp_controller/trajectory/trajectory_base.hpp"
#include "rci_hqp_controller/math/util.hpp"
#include "rci_hqp_controller/math/constraint_equality.hpp"
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace rcihqp{
    namespace tasks{

        class TaskJointPosture
        {

        public:
            typedef pinocchio::Model Model;
            typedef pinocchio::Data Data;
            typedef pinocchio::Motion Motion;
            typedef pinocchio::SE3 SE3;
            typedef robot::RobotWrapper RobotWrapper;
            typedef math::EqualityData EqualityData;
            typedef trajectory::TrajectorySample TrajectorySample;
            TaskJointPosture(std::string name, RobotWrapper & robot);
            void setReference(TrajectorySample & ref);
            void setReference(TrajectorySample & ref_l,TrajectorySample & ref_r);
            void compute(Data& data,State &state);
            EqualityData getConstraint();
            void Kp(Eigen::VectorXd& Kp);
            void Kd(Eigen::VectorXd Kd);
        protected:
            Eigen::MatrixXd I;
            Eigen::VectorXd m_Kp, m_Kd;
            Eigen::VectorXd m_p_error_vec, m_v_error_vec;
            Eigen::VectorXd m_p,m_v;
            Eigen::VectorXd m_a_des;
            Motion m_p_error, m_v_error;
            TrajectorySample m_ref;
            robot::RobotWrapper &m_robot;
            math::EqualityData m_constraint_Eq;
            std::string m_taskname;
            Model::Index m_joint_id;
            int m_dof;


        };

    }
}
#endif 