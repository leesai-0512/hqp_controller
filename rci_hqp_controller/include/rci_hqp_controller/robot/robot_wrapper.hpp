#ifndef __robots_robot_wrapper_hpp__
#define __robots_robot_wrapper_hpp__

#include <iostream>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/spatial/fwd.hpp>
#include <string>
#include <vector>
#include <eigen3/Eigen/Dense>
#include <Eigen/Dense>

using namespace std;
using namespace Eigen;
using namespace pinocchio;

typedef struct Manipulator_State {
    Eigen::VectorXd q;
    Eigen::VectorXd v;
    Eigen::VectorXd q_des;
    Eigen::VectorXd v_des;
    Eigen::VectorXd q_ref;
    Eigen::VectorXd v_ref;
    Eigen::VectorXd torque;
    Eigen::VectorXd acc;

    Eigen::VectorXd gripper_q;
    Eigen::VectorXd gripper_v;
    Eigen::VectorXd gripper_q_des;
    Eigen::VectorXd gripper_v_des;
    Eigen::VectorXd gripper_torque;

    SE3 oMi_ref;
    SE3 oMi_init;
    SE3 oMi;

    Eigen::VectorXd ee_offset;
    std::vector<SE3> oMi_ref_array;
    std::vector<double> duration_array;
    int array_cnt;

    Eigen::MatrixXd M;
    Eigen::VectorXd G;
    Eigen::VectorXd damping;

    double duration;
    bool isrelative;
    bool isgrasp;
    std::vector<bool> isrelative_array;
    std::string ee_frame;

    pinocchio::Model::Index id;
    

} manipulator_state;

typedef struct Gripper {
    Eigen::VectorXd q;
    Eigen::VectorXd v;
    Eigen::VectorXd q_des;
    Eigen::VectorXd v_des;
    Eigen::VectorXd q_ref;
    Eigen::VectorXd v_ref;
    Eigen::VectorXd torque;
    Eigen::VectorXd acc;

    std::vector<double> duration_array;
    int array_cnt;

    double duration;
    bool isgrasp;

    pinocchio::Model::Index id;


} gripper_state;

typedef struct State {   
    
    std::vector<manipulator_state> arms; // Generic container for 1 or 2 arms
    manipulator_state openarm;

    // Pinocchio용 전체 상태 (Arm + Gripper)
    Eigen::VectorXd q_full;
    Eigen::VectorXd v_full;

    Eigen::VectorXd hqp_res;
    Eigen::MatrixXd adj_mat;
    
    double time;
    double stime;
    
    double duration;
    bool reset;
    bool isrelative;
    bool iswholebody;
    bool is_bimanual;
} state;  

namespace rcihqp{
    namespace robot{
        class RobotWrapper{
            public:
            typedef pinocchio::Model Model;
            typedef pinocchio::Data Data;
            typedef pinocchio::Motion Motion;
            typedef pinocchio::Frame Frame;
            typedef pinocchio::SE3 SE3;
            RobotWrapper(const std::string & filename);
            Model model(); 
            int nq();
            int nv();
            int na();
            void computeAllTerms(Data &data, Eigen::VectorXd& q, Eigen::VectorXd&v);
            Data data();
            Eigen::MatrixXd mass(Data &data);
            Eigen::VectorXd nonLinearEffects(Data &data);
            SE3 oMi(Data &data, Model::JointIndex &id);
            void oMi(Data &data, Model::JointIndex &id,SE3 &oMi);
            void velocity(Data &data, Model::Index &id, Eigen::VectorXd &v);
            // Motion velocity(Data &data, Model::Index &id);
            void JacobianLocal(Data &data, Model::Index &id, Eigen::MatrixXd &J);
            void JacobianWorld(Data &data, Model::Index &id, Eigen::MatrixXd &J);
            Model::Index jointid(std::string name);
            Eigen::Vector3d TranslationVector(double x, double y, double z);
            
            
            
            private:
            Model m_model;
            Data m_data;
        };
    }//ns robot

} //ns rcihqp

#endif 