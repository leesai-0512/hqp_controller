#ifndef __solver_hqp_hpp__
#define __solver_hqp_hpp__

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/model.hpp"
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/parsers/srdf.hpp"
 
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/geometry.hpp"
#include "pinocchio/multibody/geometry.hpp"
#include "pinocchio/multibody/model.hpp"
#include "pinocchio/spatial/fcl-pinocchio-conversions.hpp"

#include <iostream>
#include <vector>
#include <algorithm>
#include <eigen3/Eigen/Dense>
#include <eiquadprog/eiquadprog.hpp>
#include <rci_hqp_controller/math/constraint_equality.hpp>
#include <rci_hqp_controller/math/constraint_inequality.hpp>
#include <string>
#include <fstream>

namespace rcihqp{
    namespace solver{
        class HQPSolver{
            public:
                typedef math::EqualityData EqualityData;
                typedef math::InEqualityData InEqualityData;
                std::vector<EqualityData> m_constraint_Eq;
                std::vector<InEqualityData> m_constraint_InEq;

                Eigen::MatrixXd cost_Q;
                Eigen::VectorXd cost_C;
                Eigen::VectorXd hqp_res;
                Eigen::VectorXd m_slack1, m_slack2, m_slack3;
                double hqp_time;
                void addEqTask(EqualityData constraint);
                void addInEqTask(InEqualityData constraint);
                Eigen::VectorXd solveHQP();
                void removeTask(){m_constraint_Eq.clear(); m_constraint_InEq.clear();}
                void set_cost_function(Eigen::MatrixXd A, Eigen::VectorXd b);
                void txtOpen();
                void txtData();
                void txtClose();

            private:

                std::ofstream fout_slack1, fout_slack2, fout_slack3, fout_hqp_time;
                


        };
    }
}
#endif 