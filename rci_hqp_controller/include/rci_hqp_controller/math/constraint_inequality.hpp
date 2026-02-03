#ifndef __math_constraint_inequality_hpp__
#define __math_constraint_inequality_hpp__

#include <iostream>
#include <vector>

#include <algorithm>
#include <eigen3/Eigen/Dense>
#include <eiquadprog/eiquadprog.hpp>
#include <string>
#include <fstream>

namespace rcihqp{
    namespace math{
        class InEqualityData{
            public:
            InEqualityData(){}
            InEqualityData(const std::string& taskname,const Eigen::MatrixXd& matrix, const Eigen::VectorXd& vector)
                :name(taskname),CI(matrix), ci(vector){}

            Eigen::MatrixXd CI;
            Eigen::VectorXd ci;
            std::string name;
        };


    }
}
#endif 