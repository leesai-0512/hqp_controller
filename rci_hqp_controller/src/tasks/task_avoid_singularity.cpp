#include "rci_hqp_controller/tasks/task_avoid_singularity.hpp"


namespace rcihqp{
    namespace tasks{
        using namespace math;
        using namespace pinocchio;
        using namespace robot;
        TaskAvoidSingularity::TaskAvoidSingularity(std::string name,RobotWrapper & robot)
        :m_taskname(name), m_robot(robot){

            m_J.setZero(6,robot.nv());
            m_Kp.setZero(6);
            m_Kd.setZero(6);
            m_p_error_vec.setZero(6);
            m_v_error_vec.setZero(6);
            m_v.setZero(6);
            m_p.setZero(6);
            m_a_des.setZero(6);
            m_U.setZero(6,6);
            m_singular_value.setZero(6);
            m_V.setZero(7,7);
            m_nsingular = 0;
            m_joint_id = m_robot.model().getJointId("panda_joint7");
            m_constraint_Eq.CE.setZero(6,28);
            m_constraint_Eq.ce.setZero(6);
            m_constraint_Eq.name = m_taskname;


        }
        void TaskAvoidSingularity::setReference(TrajectorySample & ref)
        {
            m_ref = ref;
            vectorToSE3(ref.pos, m_oMi_des);

            // m_v_ref = Motion(ref.vel);
            // m_a_ref = Motion(ref.acc);
        }
        void TaskAvoidSingularity::Kp(Eigen::VectorXd& Kp){
            m_Kp = Kp;
        }
        void TaskAvoidSingularity::Kd(Eigen::VectorXd Kd){
            m_Kd = Kd;
        }
        void TaskAvoidSingularity::txtOpen(){
            
            std::string filepath = "/home/home/matlab/desired_se3_pose.txt";
            fout.open(filepath,std::ios::out);

        }
        void TaskAvoidSingularity::txtData(){

            Eigen::VectorXd pos_vec;
            Eigen::Vector3d rpy;
            pinocchio::Motion pos_mo;
            

            pos_vec.resize(6);
            pos_mo.linear() = m_oMi_des.translation();
            pos_mo.angular() = pinocchio::log3(m_oMi_des.rotation());
            rpy = rotationMatrixToEulerAngles(m_oMi_des.rotation());
            pos_vec = pos_mo.toVector();
            pos_vec.tail(3) = rpy;


            for(int i =0; i<6; i++){
                fout << pos_vec(i) << '\t';
                }
            fout << "\n";
            

        }
        void TaskAvoidSingularity::txtClose(){
            fout.close();
        }

        EqualityData TaskAvoidSingularity::getConstraint(){return m_constraint_Eq;}

        void TaskAvoidSingularity::compute(Data& data,Manipulator_State &state){

            Eigen::MatrixXd I = Eigen::MatrixXd::Identity(7,7);

            m_robot.JacobianLocal(data,m_joint_id,m_J);
            errorInSE3(m_oMi,m_oMi_des,m_p_error_vec);
            m_a_des = m_Kp.cwiseProduct(m_p_error_vec)- m_Kd.cwiseProduct(m_v);
            m_nsingular = 0;
            Eigen::JacobiSVD<Eigen::MatrixXd> svd(m_J.topRightCorner(6,7), Eigen::ComputeThinU | Eigen::ComputeThinV);
            

            m_U = svd.matrixU();
            m_singular_value = svd.singularValues();
            m_V = svd.matrixV();

            for(int i = 0; i < m_singular_value.size(); i++){
                if(m_singular_value(i) < 0.3){
                    m_nsingular += 1;
                }
            }
            m_J_ns.setZero(m_U.cols() - m_nsingular,m_J.cols());
            m_J_s.setZero(m_nsingular, m_J.cols());

            m_J_ns = m_U.topLeftCorner(m_U.rows(), m_U.cols() - m_nsingular).transpose() * m_J;
            m_J_s = m_U.topRightCorner(m_U.rows(), m_nsingular).transpose() * m_J.topRightCorner(6,7).setZero();

            m_constraint_Eq.CE.topLeftCorner(m_J_ns.rows(),13) = m_J_ns;
            m_constraint_Eq.CE.bottomLeftCorner(m_J_s.rows(),13) = m_J_s;

            // m_constraint_Eq.ce.head(13) = -state.G;
            // m_constraint_Eq.ce.tail(6) = m_a_des;
            
        }

    }
    
}