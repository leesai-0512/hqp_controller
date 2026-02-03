#ifndef __math_constraint_equality_hpp__
#define __math_constraint_equality_hpp__

#include <iostream>
#include <vector>

#include <algorithm>
#include <eigen3/Eigen/Dense>
#include <eiquadprog/eiquadprog.hpp>
#include <string>
#include <fstream>

namespace rcihqp{
    namespace math{
        class EqualityData{
        public:
        EqualityData(){}
        EqualityData(const std::string& taskname,const Eigen::MatrixXd& matrix, const Eigen::VectorXd& vector)
            :name(taskname),CE(matrix), ce(vector){}

        Eigen::MatrixXd CE;
        Eigen::VectorXd ce;
        std::string name;
    };

    }
}

#endif 