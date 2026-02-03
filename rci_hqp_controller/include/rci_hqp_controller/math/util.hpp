#ifndef __math_utils_hpp__
#define __math_utils_hpp__

#include <pinocchio/spatial/se3.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <eigen3/Eigen/Dense>
#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>

namespace rcihqp{
    namespace math{
        
        void errorInSE3 (pinocchio::SE3 & M,pinocchio::SE3 & Mdes, Eigen::VectorXd &error_vec);
        void vectorToSE3(Eigen::VectorXd &vec, pinocchio::SE3 & M);
        void SE3ToVector(pinocchio::SE3 & M, Eigen::VectorXd &vec);
        Eigen::Vector3d rotationMatrixToEulerAngles(const Eigen::Matrix3d& R);
        
    }

}
#endif 