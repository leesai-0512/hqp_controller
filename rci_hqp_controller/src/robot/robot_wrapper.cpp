#include "rci_hqp_controller/robot/robot_wrapper.hpp"

using namespace pinocchio;

namespace rcihqp{
    namespace robot{
        RobotWrapper::RobotWrapper(const std::string & filename){

            pinocchio::urdf::buildModel(filename,m_model);
            // m_data(m_model);

        }
        Eigen::Vector3d RobotWrapper::TranslationVector(double x, double y, double z){
            Eigen::Vector3d robot_translationVector;
            robot_translationVector<<x,y,z;
            return robot_translationVector;
        }
        Model RobotWrapper::model(){return m_model;}
        int RobotWrapper::nq() { return m_model.nq; }
        int RobotWrapper::nv() { return m_model.nv; }
        int RobotWrapper::na() { return m_model.nv; }

        void RobotWrapper::computeAllTerms(Data &data, Eigen::VectorXd& q, Eigen::VectorXd&v){

            pinocchio::computeAllTerms(m_model, data, q, v);

            data.M.triangularView<Eigen::StrictlyLower>()
                    = data.M.transpose().triangularView<Eigen::StrictlyLower>();

            // computeAllTerms does not compute the com acceleration, so we need to call centerOfMass
            // Check this line, calling with zero acceleration at the last phase compute the CoM acceleration.
            pinocchio::centerOfMass(m_model, data, q,v,false);
            pinocchio::updateFramePlacements(m_model, data);
            pinocchio::centerOfMass(m_model, data, q, v, Eigen::VectorXd::Zero(nv()));
            pinocchio::ccrba(m_model, data, q, v);

        }
        Data RobotWrapper::data(){Data data(m_model); return data;}
        Eigen::MatrixXd RobotWrapper::mass(Data &data){return data.M;}
        Eigen::VectorXd RobotWrapper::nonLinearEffects(Data &data){return data.nle;}
        SE3 RobotWrapper::oMi(Data &data, Model::Index &id){ return data.oMi[id];}
        void RobotWrapper::oMi(Data &data, Model::Index &id, SE3 &oMi){ oMi = data.oMi[id]; }
        void RobotWrapper::velocity(Data &data, Model::Index &id, Eigen::VectorXd &v){ v = data.v[id].toVector();}
        void RobotWrapper::JacobianLocal(Data &data, Model::Index &id, Eigen::MatrixXd &J){
            pinocchio::getJointJacobian(m_model, data, id,LOCAL, J);
        }
        void RobotWrapper::JacobianWorld(Data &data, Model::Index &id, Eigen::MatrixXd &J){
            pinocchio::getJointJacobian(m_model, data, id,LOCAL_WORLD_ALIGNED, J);
        }
        Model::Index RobotWrapper::jointid(std::string name){return m_model.getJointId(name);}

    }
}