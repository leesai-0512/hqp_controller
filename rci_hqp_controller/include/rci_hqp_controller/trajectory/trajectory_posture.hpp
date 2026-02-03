#ifndef __trajectory_posture_hpp__
#define __trajectory_posture_hpp__

#include "rci_hqp_controller/trajectory/trajectory_base.hpp"

namespace rcihqp{
    namespace trajectory{

        class TrajectoryPostureCubic : public TrajectoryBase
		{
		public:


			TrajectoryPostureCubic(const std::string & name);
			TrajectoryPostureCubic(const std::string & name, Eigen::VectorXd init_M, Eigen::VectorXd goal_M, const double & duration, const double & stime);

			unsigned int size() const;
			const TrajectorySample & operator()(double time);
			const TrajectorySample & computeNext();
			void getLastSample(TrajectorySample & sample) const;
			bool has_trajectory_ended() const;
			void setReference(Eigen::VectorXd ref);
			void setInitSample(Eigen::VectorXd init_M);
			void setGoalSample(Eigen::VectorXd goal_M);
			void setDuration(const double & duration);
			void setCurrentTime(const double & time);
			void setStartTime(const double & time);
            const std::vector<Eigen::VectorXd> & getWholeTrajectory();

		protected:
			Eigen::VectorXd m_ref;
			Eigen::VectorXd m_init, m_goal, m_cubic;
			double m_duration, m_stime, m_time;
            std::vector<Eigen::VectorXd> traj_;
		};

    }
}
#endif 