#include <rci_hqp_controller/tasks/task_joint_bound.hpp>

namespace rcihqp
{
  namespace tasks
  {
    using namespace math;
    using namespace trajectory;
    using namespace pinocchio;

    TaskTorqueBounds::TaskTorqueBounds(std::string name, RobotWrapper & robot)
    :m_taskname(name), m_robot(robot), m_nv(robot.nv())
    {
      m_torque_lb.setZero(8);
      m_torque_ub.setZero(8);
      m_constraint_InEq.CI.setZero(16,28);
      m_constraint_InEq.ci.setZero(16);

    }

    int TaskTorqueBounds::dim() const
    { return m_nv; }

    void TaskTorqueBounds::setTorqueBounds(Eigen::VectorXd &lower, Eigen::VectorXd& upper)
    {

      m_torque_lb = lower;
      m_torque_ub = upper;
    }

    Eigen::VectorXd TaskTorqueBounds::getTorqueLowerBounds(){
      return m_torque_lb;
    }
    Eigen::VectorXd TaskTorqueBounds::getTorqueUpperBounds(){
      return m_torque_ub;
    }

    InEqualityData TaskTorqueBounds::getConstraint()
    {
      return m_constraint_InEq;
    }

 
    void TaskTorqueBounds::compute(Data& data,State &state)
    {
        // Eigen::VectorXd fmax(8), fmin(8), tau_min(7),tau_max(7), torque_min(15),torque_max(15);

        // for(int i=0; i<8;i++){
        //     fmax(i) = 1000;
        //     fmin(i) = 50;
        // }

        // for(int i=0; i<7;i++){
        //     tau_max(i) = 200;
        //     tau_min(i) = -200;
        // }

        // tau_max = m_wholebody_tilda_M.bottomRightCorner(7,7) * tau_max;
        // tau_min = m_wholebody_tilda_M.bottomRightCorner(7,7) * tau_min;
        
        // fmax = fmax-m_wholebody_tilda_G.head(8);
        // fmin = fmin-m_wholebody_tilda_G.head(8);
        
        // torque_max.head(8) = fmax;
        // torque_max.tail(7) = tau_max;
        // torque_min.head(8) = -fmin;
        // torque_min.tail(7) = -tau_min;

        m_constraint_InEq.CI.block<8,8>(0,13) = -Eigen::MatrixXd::Identity(8,8);
        m_constraint_InEq.CI.block<8,8>(8,13) = Eigen::MatrixXd::Identity(8,8);
        m_constraint_InEq.name = m_taskname;

    }

    // joint limit

    TaskJointBounds::TaskJointBounds(std::string name,RobotWrapper & robot):
      m_taskname(name), m_robot(robot), m_nv(robot.nv())
    {
      m_joint_lb.setZero(7);
      m_joint_ub.setZero(7);
      m_qlim.setZero(14);
      m_constraint_InEq.CI.setZero(14,28);
      m_constraint_InEq.ci.setZero(14);
      m_alpha = 5*M_PI/180;
      // m_alpha = 0;
    }

    int TaskJointBounds::dim() const
    { return m_nv; }

    void TaskJointBounds::setJointBounds(Eigen::VectorXd &lower, Eigen::VectorXd& upper)
    {

      m_qlim.head(7) = lower;
      m_qlim.tail(7) = upper;
    }
    void TaskJointBounds::Kp(double& Kp){m_Kp = Kp;}
    void TaskJointBounds::Kd(double Kd){m_Kd = Kd;}
    void TaskJointBounds::alpha(double &alpha){m_alpha = alpha;}

    Eigen::VectorXd TaskJointBounds::getJointLowerBounds(){
      return m_joint_lb;
    }
    Eigen::VectorXd TaskJointBounds::getJointUpperBounds(){
      return m_joint_ub;
    }

    InEqualityData TaskJointBounds::getConstraint()
    {
      return m_constraint_InEq;
    }

    void TaskJointBounds::compute(Data& data,Manipulator_State &state)
    {
        for (int i=0; i<7; i++)
        {
            if(state.q(i)< m_qlim(i) + m_alpha ){

                m_joint_lb(i) = m_Kp * ((m_qlim(i)+ m_alpha)- state.q(i))-m_Kd * state.v(i);
                m_joint_ub(i) = 200;
                // std::cout << "lower" << std::endl;

            }else if(state.q(i)> m_qlim(i+7) - m_alpha){
                m_joint_ub(i) =  m_Kp * ((m_qlim(i+7)-m_alpha) - state.q(i)) - m_Kd * state.v(i);
                m_joint_lb(i) = -200;
                // std::cout << "upper" << std::endl;
            }
            else{
                m_joint_ub(i) = 200;
                m_joint_lb(i) = -200;
                // std::cout << "not" << std::endl;
            }
            
        }
        // m_joint_upper_bound = m_wholebody_tilda_M.bottomRightCorner(7,7) * m_joint_upper_bound;
        // m_joint_lower_bound = m_wholebody_tilda_M.bottomRightCorner(7,7) * m_joint_lower_bound ;

        m_constraint_InEq.CI.block<7,7>(0,6) = -Eigen::MatrixXd::Identity(7,7);
        m_constraint_InEq.CI.block<7,7>(7,6).setIdentity();
        m_constraint_InEq.ci.head(7) = m_joint_ub;
        m_constraint_InEq.ci.tail(7) = -m_joint_lb;
        m_constraint_InEq.name = m_taskname;

    }

  }
}
