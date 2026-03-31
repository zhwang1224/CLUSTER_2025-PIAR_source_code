#ifndef _MOTIFTRAFFICMANAGER_HPP_
#define _MOTIFTRAFFICMANAGER_HPP_

#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <map>

#include "config_utils.hpp"
#include "stats.hpp"
#include "trafficmanager.hpp"

class MotifTrafficManager : public TrafficManager {

protected:
  float _time_ratio;
  int _max_outstanding;
  int _last_id;
  int _last_pid;

  Stats *_fileInject_time;
  double _overall_min_fileInject_time;
  double _overall_avg_fileInject_time;
  double _overall_max_fileInject_time;

  std::ostream *_sent_packets_out;

  // virtual void _Inject();
  virtual void _RetireFlit(Flit *f, int dest);
  virtual void _ClearStats();
  virtual bool _SingleSim();
  virtual void _UpdateOverallStats();
  virtual std::string _OverallStatsCSV(int c = 0) const;

public:
  MotifTrafficManager(const Configuration &config, const std::vector<Network *> &net);
  virtual ~MotifTrafficManager();

  virtual void WriteStats(std::ostream &os = std::cout) const;
  virtual void DisplayStats(std::ostream &os = std::cout) const;
  virtual void DisplayOverallStats(std::ostream &os = std::cout) const;
};

#endif