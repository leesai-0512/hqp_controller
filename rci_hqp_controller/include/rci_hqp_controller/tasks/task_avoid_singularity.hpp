#ifndef __task_avoid_singularity_hpp__
#define __task_avoid_singularity_hpp__

#include "rci_hqp_controller/robot/robot_wrapper.hpp"
#include "rci_hqp_controller/trajectory/trajectory_base.hpp"
#include "rci_hqp_controller/math/util.hpp"
#include "rci_hqp_controller/math/constraint_equality.hpp"
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <fstream>
#include <Eigen/Dense>
#include <Eigen/QR>


namespace rcihqp{
    namespace tasks{

        class TaskAvoidSingularity
        {
        public:
            typedef pinocchio::Model Model;
            typedef pinocchio::Data Data;
            typedef pinocchio::Motion Motion;
            typedef pinocchio::SE3 SE3;
            typedef robot::RobotWrapper RobotWrapper;
            typedef math::EqualityData EqualityData;
            typedef trajectory::TrajectorySample TrajectorySample;

            TaskAvoidSingularity(std::string name, RobotWrapper & robot);
            void setReference(TrajectorySample & ref);
            void compute(Data& data,Manipulator_State &state);
            EqualityData getConstraint();
            void Kp(Eigen::VectorXd& Kp);
            void Kd(Eigen::VectorXd Kd);
            void txtOpen();
            void txtData();
            void txtClose();

        protected:
            Eigen::MatrixXd m_J, m_J_s, m_J_ns;
            Eigen::MatrixXd m_U, m_V;
            Eigen::VectorXd m_singular_value;
            Eigen::VectorXd m_Kp, m_Kd;
            Eigen::VectorXd m_p_error_vec, m_v_error_vec;
            Eigen::VectorXd m_p,m_v;
            Eigen::VectorXd m_a_des;
            Motion m_p_error, m_v_error;
            TrajectorySample m_ref;
            SE3 m_oMi_des, m_oMi;
            robot::RobotWrapper &m_robot;
            Model::Index m_joint_id;
            math::EqualityData m_constraint_Eq;
            std::string m_taskname;
            ofstream fout;
            int m_nsingular;
            


        };

    }
}
#endif 