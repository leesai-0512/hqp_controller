#include "rci_hqp_controller/trajectory/trajectory_posture.hpp"
#include<iostream>
#include<fstream>
using namespace std;
namespace rcihqp
{
  namespace trajectory
  {
    //// Trj cubic
    TrajectoryPostureCubic::TrajectoryPostureCubic(const std::string & name)
      :TrajectoryBase(name)
    {}

    TrajectoryPostureCubic::TrajectoryPostureCubic(const std::string & name, Eigen::VectorXd init_M, Eigen::VectorXd goal_M, const double & duration, const double & stime)
        :TrajectoryBase(name)
    {
      setGoalSample(goal_M);
      setInitSample(init_M);
      setDuration(duration);
      setStartTime(stime);
    }
    unsigned int TrajectoryPostureCubic::size() const
    {
      return (unsigned int)m_sample.pos.size();
    }

    const TrajectorySample & TrajectoryPostureCubic::operator()(double)
    {
      return m_sample;
    }

    const TrajectorySample & TrajectoryPostureCubic::computeNext()
    {
      if (m_time < m_stime)
      {
        m_sample.pos = m_init;		
        return m_sample;
      }
      else if (m_time > m_stime + m_duration)
      {
        m_sample.pos = m_goal;

        return m_sample;
      }
      else {
        double a0, a1, a2, a3;
        Eigen::VectorXd cubic_tra, cubic_vel;
        cubic_tra.resize(m_init.size());
        cubic_vel.resize(m_init.size());
        // joint posture일경우 7*1벡터
        for (int i = 0; i < m_init.size(); i++) {
            a0 = m_init(i);
            a1 = 0.0; //m_init.vel(i);
            a2 = 3.0 / pow(m_duration, 2) * (m_goal(i) - m_init(i));
            a3 = -1.0 * 2.0 / pow(m_duration, 3) * (m_goal(i) - m_init(i));

            cubic_tra(i) = a0 + a1 * (m_time - m_stime) + a2 * pow(m_time - m_stime, 2) + a3 * pow(m_time - m_stime, 3);
            cubic_vel(i) = a1 + 2 * a2* (m_time - m_stime) + a3 * pow(m_time - m_stime, 2);
        }
        m_sample.pos = cubic_tra;
        m_sample.vel = cubic_vel;
        return m_sample;
      }
    }

    void TrajectoryPostureCubic::getLastSample(TrajectorySample & sample) const
    {
      sample = m_sample;
    }

    bool TrajectoryPostureCubic::has_trajectory_ended() const
    {
      return true;
    }
    // use function
    void TrajectoryPostureCubic::setGoalSample(Eigen::VectorXd goal_M)
    {
      m_goal = goal_M;
      this->setReference(m_goal);
    }
    void TrajectoryPostureCubic::setInitSample(Eigen::VectorXd init_M)
    {
      m_init = init_M;
    }
    void TrajectoryPostureCubic::setDuration(const double & duration)
    {
      m_duration = duration;
    }
    void TrajectoryPostureCubic::setCurrentTime(const double & time)
    {
      m_time = time;
    }
    void TrajectoryPostureCubic::setStartTime(const double & time)
    {
      m_stime = time;
    }

    void TrajectoryPostureCubic::setReference(const Eigen::VectorXd ref) {
        m_sample.pos = ref;
        m_sample.vel.setZero(ref.size());
        m_sample.acc.setZero(ref.size());
    }

    const std::vector<Eigen::VectorXd> & TrajectoryPostureCubic::getWholeTrajectory(){
      traj_.clear();
      double time = m_stime;
      while (time <= m_stime + m_duration){
        this->setCurrentTime(time);
        this->computeNext();
        traj_.push_back(m_sample.pos);
        time += 0.001;
      }

      return traj_;
    }

}
}
