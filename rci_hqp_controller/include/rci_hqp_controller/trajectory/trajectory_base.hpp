#ifndef __trajectory_base_hpp__
#define __trajectory_base_hpp__

#include <vector>
#include <eigen3/Eigen/Dense>
#include <cmath>
namespace rcihqp{
    namespace trajectory{
        class TrajectorySample
        {
            public:  

                Eigen::VectorXd pos, vel, acc;

                TrajectorySample(unsigned int size=0)
                {
                    resize(size, size);
                }

                TrajectorySample(unsigned int size_pos, unsigned int size_vel)
                {
                    resize(size_pos, size_vel);
                }

                void resize(unsigned int size)
                {
                    resize(size, size);
                }

                void resize(unsigned int size_pos, unsigned int size_vel)
                {
                    pos.setZero(size_pos);
                    vel.setZero(size_vel);
                    acc.setZero(size_vel);
                }
        };


        class TrajectoryBase
        {
            public:

                TrajectoryBase(const std::string & name):
                    m_name(name){}

                virtual unsigned int size() const = 0;

                virtual const TrajectorySample & operator()(double time) = 0;

                virtual const TrajectorySample & computeNext() = 0;

                virtual const TrajectorySample & getLastSample() const { return m_sample; }

                virtual void getLastSample(TrajectorySample & sample) const = 0;

                virtual bool has_trajectory_ended() const = 0;

                virtual const std::vector<Eigen::VectorXd> & getWholeTrajectory() = 0;

            protected:
                std::string m_name;
                TrajectorySample m_sample;
        };

    }
}
#endif 