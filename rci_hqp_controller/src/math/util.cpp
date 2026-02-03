#include "rci_hqp_controller/math/util.hpp"

namespace rcihqp{
    namespace math{

        void vectorToSE3(Eigen::VectorXd &vec, pinocchio::SE3 &M){
            typedef Eigen::Matrix<double,3,3> Matrix3;
            M.translation() = vec.head(3);
            M.rotation() =  Eigen::Map<const Matrix3>(&vec(3), 3, 3);
        }

        void SE3ToVector( pinocchio::SE3 & M, Eigen::VectorXd &vec)
        {
            assert(vec.size()==12);
            vec.head(3) = M.translation();
            typedef Eigen::Matrix<double,9,1> Vector9;
            vec.tail(9) = Eigen::Map<const Vector9>(&M.rotation()(0), 9);
        }

        void errorInSE3(pinocchio::SE3 &M, pinocchio::SE3 &Mdes, Eigen::VectorXd &error_vec){
            pinocchio::SE3 M_err = M.inverse() * Mdes;
            pinocchio::Motion error;
            error.linear() = M_err.translation();
            error.angular() = pinocchio::log3(M_err.rotation());
            error_vec = error.toVector();
        }
        Eigen::Vector3d rotationMatrixToEulerAngles(const Eigen::Matrix3d& R) {

            Eigen::Vector3d rpy;
            // 롤피치요우 각도를 계산합니다.
            rpy[1] = asin(-R(2, 0)); // pitch

            if (cos(rpy[1]) > 1e-6) { // pitch이 90도나 -90도가 아닌 경우
                rpy[0] = atan2(R(2, 1), R(2, 2)); // roll
                rpy[2] = atan2(R(1, 0), R(0, 0)); // yaw
            } else { // pitch이 90도나 -90도인 경우
                rpy[0] = atan2(-R(1, 2), R(1, 1)); // roll
                rpy[2] = 0.0; // yaw을 0으로 설정합니다.
            }

            return rpy;
        }


    }
}