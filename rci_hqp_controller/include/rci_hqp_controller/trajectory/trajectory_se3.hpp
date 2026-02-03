#ifndef __trajectory_se3_hpp__
#define __trajectory_se3_hpp__

#include "rci_hqp_controller/trajectory/trajectory_base.hpp"
#include <pinocchio/spatial/se3.hpp>

namespace rcihqp{
    namespace trajectory{
        class TrajectorySE3Cubic : public TrajectoryBase
		{
		public:
            typedef pinocchio::SE3 SE3;

			TrajectorySE3Cubic(const std::string & name);
			TrajectorySE3Cubic(const std::string & name, const SE3 & init_M, const SE3 & goal_M, const double & duration, const double & stime);

			unsigned int size() const;
			const TrajectorySample & operator()(double time);
			const TrajectorySample & computeNext();
			void getLastSample(TrajectorySample & sample) const;
			bool has_trajectory_ended() const;
			void setReference(const SE3 & ref);
			void setInitSample(const SE3 & init_M);
			void setGoalSample(const SE3 & goal_M);
			void setDuration(const double & duration);
			void setCurrentTime(const double & time);
			void setStartTime(const double & time);
			const std::vector<Eigen::VectorXd> & getWholeTrajectory();

			double cubic(double time, double stime, double duration)
			{
				double x_t;
                double a0,a1,a2,a3;

				if(time < stime)
				{
					x_t = 0;
				}
				else if(time > stime + duration)
				{
					x_t = 1;
				}
				else
				{
                    a0 = 0;
                    a1 = 0.0; //m_init.vel(i);
                    a2 = 3.0 / pow(duration, 2);
                    a3 = -1.0 * 2.0 / pow(duration, 3);
                    x_t = a0 + a1* (time - stime) + a2 * pow(time-stime,2) + a3 * pow(time-stime,3);
				}
				return x_t;
			}
			
		protected:
			SE3 m_ref;
			SE3 m_init, m_goal, m_cubic;
			double m_duration, m_stime, m_time;
			std::vector<Eigen::VectorXd> traj_;

		};
    }

}
#endif 
    
