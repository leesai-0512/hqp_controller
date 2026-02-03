#include <rci_hqp_controller/solver/hqp_solver.hpp>
using namespace std;

namespace rcihqp{
    namespace solver{

        void HQPSolver::addEqTask(EqualityData constraint){

            m_constraint_Eq.push_back(constraint);
        }

        void HQPSolver::addInEqTask(InEqualityData constraint){

            m_constraint_InEq.push_back(constraint);
        }

        Eigen::VectorXd HQPSolver::solveHQP(){
            
            // 1. Determine variable size dynamically
            int n_vars = 0;
            if (!m_constraint_Eq.empty()) {
                n_vars = m_constraint_Eq[0].CE.cols();
            } else if (!m_constraint_InEq.empty()) {
                n_vars = m_constraint_InEq[0].CI.cols();
            } else {
                return Eigen::VectorXd::Zero(0);
            }

            Eigen::VectorXi activeSet(0);
            size_t activeSetSize;
            Eigen::MatrixXd temp_CE,Q,CE,CI;
            Eigen::VectorXd temp_ce0,C,ce0,ci0;
            
            // Store current inequality limits to update them with slack results
            std::vector<Eigen::VectorXd> current_ineq_ci;
            for(const auto& ineq : m_constraint_InEq) {
                current_ineq_ci.push_back(ineq.ci);
            }

            int task_num = m_constraint_Eq.size();
            int row_size = 0;
            
            hqp_res.setZero(n_vars);

            for(int i=0; i<task_num + 1 ;i++){
                
                int slack_eq_dim = 0;
                int slack_ineq_dim = 0;

                if(i<task_num)
                {
                    slack_eq_dim = m_constraint_Eq[i].CE.rows();
                    row_size += m_constraint_Eq[i].ce.size();
                }

                // Calculate total rows for all inequalities (Global inequalities)
                int total_ineq_rows = 0;
                for (const auto& ineq : m_constraint_InEq) {
                    total_ineq_rows += ineq.CI.rows();
                }
                slack_ineq_dim = total_ineq_rows;

                int variable_size = n_vars + slack_eq_dim + slack_ineq_dim;

                Q.setZero(variable_size,variable_size);
                C.setZero(variable_size);
                
                CE.setZero(row_size,variable_size);
                ce0.setZero(row_size);

                // CI: [Inequalities | Slack InEq] AND [Slack InEq >= 0]
                int ci_rows = total_ineq_rows + slack_ineq_dim;
                CI.setZero(ci_rows, variable_size);
                ci0.setZero(ci_rows);

                // --- Setup Cost Function (Q) ---
                if(i<task_num) { // Priority levels: minimize slack
                    for(int k=0; k<n_vars; k++) Q(k,k) = 1e-10;
                }
                else { // Final level: minimize x (regularization)
                    for(int k=0; k<n_vars; k++) Q(k,k) = 1e-5;
                    // You can add specific weights for parts of x here if needed
                }
        
                // Cost for Equality Slack
                for (int k = 0; k < slack_eq_dim; k++) {
                    Q(n_vars + k, n_vars + k) = 1e5;
                }
                // Cost for Inequality Slack (Higher weight than equality tasks to enforce safety)
                // Usually physical limits (inequalities) should be strictly respected.
                for (int k = 0; k < slack_ineq_dim; k++) {
                    Q(n_vars + slack_eq_dim + k, n_vars + slack_eq_dim + k) = 1e10;
                }

                // --- Setup Inequality Constraints (CI) ---
                int current_ci_row = 0;
                int current_slack_idx = 0;

                for(size_t j=0; j < m_constraint_InEq.size(); j++){
                    int rows = m_constraint_InEq[j].CI.rows();
                    int cols = m_constraint_InEq[j].CI.cols();

                    // -C * x
                    CI.block(current_ci_row, 0, rows, cols) = -m_constraint_InEq[j].CI;
                    
                    // + I * v_ineq
                    CI.block(current_ci_row, n_vars + slack_eq_dim + current_slack_idx, rows, rows) = Eigen::MatrixXd::Identity(rows, rows);
                    
                    // + d (using updated limits)
                    ci0.segment(current_ci_row, rows) = current_ineq_ci[j];

                    current_ci_row += rows;
                    current_slack_idx += rows;
                }
                
                // Slack positivity: v_ineq >= 0
                CI.block(current_ci_row, n_vars + slack_eq_dim, slack_ineq_dim, slack_ineq_dim) = Eigen::MatrixXd::Identity(slack_ineq_dim, slack_ineq_dim);

                // --- Setup Equality Constraints (CE) ---
                if(i > 0) { // Previous tasks (Hard)
                    CE.topLeftCorner(temp_CE.rows(), n_vars) = temp_CE;
                    ce0.head(temp_ce0.size()) = temp_ce0;
                }
                
                if(i < task_num){ // Current task (Soft)
                    int current_rows = m_constraint_Eq[i].CE.rows();
                    int start_row = row_size - current_rows;
                    
                    CE.block(start_row, 0, current_rows, n_vars) = m_constraint_Eq[i].CE;
                    CE.block(start_row, n_vars, current_rows, slack_eq_dim) = Eigen::MatrixXd::Identity(slack_eq_dim, slack_eq_dim);
                    ce0.tail(m_constraint_Eq[i].ce.size()) = -m_constraint_Eq[i].ce;
                }
            
                hqp_res.resize(variable_size);
                eiquadprog::solvers::solve_quadprog(Q,C,CE.transpose(),ce0,CI.transpose(),ci0,hqp_res,activeSet,activeSetSize);

                // --- Update for Next Iteration ---
                if(i < task_num){
                    temp_CE.resize(row_size, n_vars);
                    temp_ce0.resize(row_size);
                    temp_CE = CE.topLeftCorner(row_size, n_vars);
                    
                    // Fix slack for equality
                    ce0.tail(slack_eq_dim) += hqp_res.segment(n_vars, slack_eq_dim);
                    temp_ce0 = ce0;
                } else {
                    temp_CE.resize(0,0);
                    temp_ce0.resize(0);
                }

                // Fix slack for inequality (Relax bounds)
                if (slack_ineq_dim > 0) {
                    Eigen::VectorXd ineq_slack_val = hqp_res.segment(n_vars + slack_eq_dim, slack_ineq_dim);
                    int idx = 0;
                    for (size_t j = 0; j < m_constraint_InEq.size(); ++j) {
                        int rows = m_constraint_InEq[j].CI.rows();
                        current_ineq_ci[j] += ineq_slack_val.segment(idx, rows);
                        idx += rows;
                    }
                }

                if(i==0){
                    m_slack1 = hqp_res.segment(n_vars, slack_eq_dim);

                }else if (i == 1){
                    m_slack2 = hqp_res.segment(n_vars, slack_eq_dim);

                }else if (i == 2){
                    m_slack3 = hqp_res.segment(n_vars, slack_eq_dim);

                }
                
            }
            
            return hqp_res.head(n_vars);

        }

        void HQPSolver::txtOpen(){
            
            std::string filepath_slack1 = "/home/home/matlab/slack1.txt";
            fout_slack1.open(filepath_slack1,std::ios::out);

            std::string filepath_slack2 = "/home/home/matlab/slack2.txt";
            fout_slack2.open(filepath_slack2,std::ios::out);

            std::string filepath_slack3 = "/home/home/matlab/slack3.txt";
            fout_slack3.open(filepath_slack3,std::ios::out);

            std::string filepath_hqp_time = "/home/home/matlab/hqp_time.txt";
            fout_hqp_time.open(filepath_hqp_time,std::ios::out);

        }
        void HQPSolver::txtData(){

            if(m_slack1.size() > 0) { for(int i = 0; i< m_slack1.size(); i++){
                fout_slack1 << std::setw(10) << std::left << m_slack1(i) << '\t';
                }}
            fout_slack1 << "\n";

            if(m_slack2.size() > 0) { for(int i = 0; i< m_slack2.size(); i++){
                    fout_slack2 << std::setw(10) << std::left << m_slack2(i) << '\t';
                }}
            fout_slack2 << "\n";

            if(m_slack3.size() > 0) { for(int i = 0; i< m_slack3.size(); i++){
                    fout_slack3 << std::setw(10) << std::left << m_slack3(i) << '\t';
                }}
            fout_slack3 << "\n";

            fout_hqp_time << std::setw(10) << std::left << hqp_time << '\t';
            fout_hqp_time << "\n";

            
            

        }
        void HQPSolver::txtClose(){
            fout_slack1.close();
            fout_slack2.close();
            fout_hqp_time.close();
        }


        void HQPSolver::set_cost_function(Eigen::MatrixXd A, Eigen::VectorXd b){
            int size = A.cols();

            cost_Q.resize(size,size);
            cost_C.resize(size);
            cost_Q = 2 * A.transpose() * A;
            cost_C = 2 * b.transpose() * A;
        }

    }
}
