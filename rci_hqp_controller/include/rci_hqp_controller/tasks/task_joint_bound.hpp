#ifndef __task_joint_bound_hpp__
#define __task_joint_bound_hpp__

#include "rci_hqp_controller/robot/robot_wrapper.hpp"
#include "rci_hqp_controller/trajectory/trajectory_base.hpp"
#include "rci_hqp_controller/math/util.hpp"
#include "rci_hqp_controller/math/constraint_inequality.hpp"
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

namespace rcihqp{
    namespace tasks{

        class TaskTorqueBounds
        {

        public:
            typedef pinocchio::Model Model;
            typedef pinocchio::Data Data;
            typedef pinocchio::Motion Motion;
            typedef pinocchio::SE3 SE3;
            typedef robot::RobotWrapper RobotWrapper;
            typedef math::InEqualityData InEqualityData;
            typedef trajectory::TrajectorySample TrajectorySample;
            int dim() const;
            TaskTorqueBounds(std::string name, RobotWrapper & robot);
            void compute(Data& data,State &state);
            InEqualityData getConstraint();
            void setTorqueBounds(Eigen::VectorXd &lower, Eigen::VectorXd& upper);
            Eigen::VectorXd getTorqueLowerBounds();
            Eigen::VectorXd getTorqueUpperBounds();

        protected:
            Eigen::VectorXd m_torque_lb, m_torque_ub;
            math::InEqualityData m_constraint_InEq;
            robot::RobotWrapper &m_robot;
            std::string m_taskname;
            int m_nv, m_na;



        };


        class TaskJointBounds
        {
        public:

            typedef pinocchio::Model Model;
            typedef pinocchio::Data Data;
            typedef pinocchio::Motion Motion;
            typedef pinocchio::SE3 SE3;
            typedef robot::RobotWrapper RobotWrapper;
            typedef math::InEqualityData InEqualityData;
            typedef trajectory::TrajectorySample TrajectorySample;
            
            TaskJointBounds(std::string  name, RobotWrapper & robot);

            int dim() const;
            void Kp(double& Kp);
            void Kd(double Kd);
            void alpha(double& alpha);
            void compute(Data& data,Manipulator_State &state);
            InEqualityData getConstraint();

            void setJointBounds(Eigen::VectorXd &lower, Eigen::VectorXd& upper);
            Eigen::VectorXd getJointLowerBounds();
            Eigen::VectorXd getJointUpperBounds();

            protected:

                Eigen::VectorXd m_joint_lb, m_joint_ub, m_qlim;
                double m_Kp,m_Kd;
                math::InEqualityData m_constraint_InEq;
                robot::RobotWrapper &m_robot;
                std::string m_taskname;
                int m_nv, m_na;
                double m_alpha;
                

        };

    }
}
#endif 