#include <limits>
#include <sstream>
#include <fstream>
#include <vector>
#include <queue>
#include <map>
#include <iostream>
#include "packet_reply_info.hpp"
#include "random_utils.hpp"
#include "motiftrafficmanager.hpp"

MotifTrafficManager::MotifTrafficManager(const Configuration &config, const std::vector<Network *> &net)
    : TrafficManager(config, net), _last_id(-1), _last_pid(-1),
      _overall_min_fileInject_time(0), _overall_avg_fileInject_time(0),
      _overall_max_fileInject_time(0) {
  _time_ratio = config.GetFloat("time_ratio");
  _max_outstanding = config.GetInt("max_outstanding_requests");
  _fileInject_time = new Stats(this, "fileInject_time", 1.0, 1000);
  _stats["fileInject_time"] = _fileInject_time;
  injectionFileAddress = config.GetStr("motif_file");

  std::string sent_packets_out_file = config.GetStr("sent_packets_out");
  if (sent_packets_out_file == "") {
    _sent_packets_out = NULL;
  } else {
    _sent_packets_out = new std::ofstream(sent_packets_out_file.c_str());
  }
}

MotifTrafficManager::~MotifTrafficManager() {
  delete _fileInject_time;
  if (_sent_packets_out) delete _sent_packets_out;
}

void MotifTrafficManager::_RetireFlit(Flit *f, int dest) {
  _last_id = f->id;
  _last_pid = f->pid;
  TrafficManager::_RetireFlit(f, dest);
}

void MotifTrafficManager::_ClearStats() {
  TrafficManager::_ClearStats();
  _fileInject_time->Clear();
}

bool MotifTrafficManager::_SingleSim() {
  if (!injectionFileAddress.empty()) {
    _packet_seq_no.assign(_nodes, 0);
    _last_id = -1;
    _last_pid = -1;
    _sim_state = running;

    int start_time = _time;
    std::cout << "Reading injection file: " << injectionFileAddress << std::endl;

    std::ifstream infile(injectionFileAddress);
    std::string line;
    std::getline(infile, line); // 跳过标题行

    // 解析 CSV 文件，CSV 格式：index,src,dst,inject_time,packet_size
    while (std::getline(infile, line)) {
      std::istringstream iss(line);
      std::string token;
      MotifEntry entry;

      std::getline(iss, token, ','); entry.inject_time = std::stoi(token);
      std::getline(iss, token, ','); entry.src = std::stoi(token);
      std::getline(iss, token, ','); entry.dst = std::stoi(token);
      std::getline(iss, token, ','); entry.packet_size = std::stoi(token);

      if (entry.src < 0 || entry.src >= _nodes || entry.dst < 0 || entry.dst >= _nodes) {
        std::cerr << "Invalid src/dst in motif: " << line << std::endl;
        continue;
      }

      _per_src_motif_queue[entry.src].push(entry);
    }
    infile.close();

    std::cout << "Loaded motif packets. Unique srcs: " << _per_src_motif_queue.size() << std::endl;

    do {
      _Step();
      if (_sent_packets_out) *_sent_packets_out << _packet_seq_no << std::endl;

      // 检查是否所有源的队列均为空
      bool all_motif_injected = true;
      for (auto &[src, queue] : _per_src_motif_queue) {
        if (!queue.empty()) {
          all_motif_injected = false;
          break;
        }
      }
      if (all_motif_injected) {
        _sim_state = draining;
        _drain_time = _time;
        break;
      }
    } while (true);

    std::cout << "All packets injected. Time used: " << _time - start_time << " cycles." << std::endl;

    int sent_time = _time;
    std::cout << "Waiting for all flits to drain..." << std::endl;

    int empty_steps = 0;
    bool packets_left = false;
    for (int c = 0; c < _classes; ++c) {
      packets_left |= !_total_in_flight_flits[c].empty();
    }

    while (packets_left) {
      _Step();
      ++empty_steps;
      if (empty_steps % 1000 == 0) {
        _DisplayRemaining();
        std::cout << ".";
      }
      packets_left = false;
      for (int c = 0; c < _classes; ++c) {
        packets_left |= !_total_in_flight_flits[c].empty();
      }
    }

    std::cout << std::endl << "Injection completed in " << _time - sent_time << " cycles." << std::endl;
    std::cout << "Last packet ID: " << _last_pid << ", last flit ID: " << _last_id << std::endl;

    _fileInject_time->AddSample(_time - start_time);
    UpdateStats();
    DisplayStats();
  } else {
    std::cout << "\nError: No injection file specified.\n" << std::endl;
    return false;
  }

  _sim_state = draining;
  _drain_time = _time;
  return true;
}

// void MotifTrafficManager::_Inject() {
//   int cl = 0;
//   // 对每个源检查队列，只有当当前时间 _time 大于或等于包的 inject_time 时才注入
//   for (auto &[src, queue] : _per_src_motif_queue) {
//     while (!queue.empty() && _time >= queue.front().inject_time) {
//       const MotifEntry entry = queue.front();
//       queue.pop();

//       int pid = _cur_pid++;
//       Flit::FlitType packet_type = Flit::ANY_TYPE;
//       // 使用 CSV 中定义的数据包大小
//       int size = entry.packet_size;

//       int subnetwork = ((packet_type == Flit::ANY_TYPE) ? RandomInt(_subnets - 1) : _subnet[packet_type]);
//       bool watch = gWatchOut && (_packets_to_watch.count(pid) > 0);
//       bool record = _measure_stats[cl];

//       for (int i = 0; i < size; ++i) {
//         Flit *f = Flit::New();
//         f->id = _cur_id++;
//         f->pid = pid;
//         f->watch = watch | (gWatchOut && (_flits_to_watch.count(f->id) > 0));
//         f->subnetwork = subnetwork;
//         f->src = src;
//         f->ctime = _time;
//         f->record = record;
//         f->cl = cl;

//         _total_in_flight_flits[cl].insert({f->id, f});
//         if (record) _measured_in_flight_flits[cl].insert({f->id, f});

//         f->type = packet_type;
//         f->head = (i == 0);
//         f->tail = (i == size - 1);
//         f->dest = f->head ? entry.dst : -1;
//         f->pri = 0;
//         f->vc = -1;

//         _partial_packets[src][cl].push_back(f);
//       }
//     }
//   }
// }

void MotifTrafficManager::_UpdateOverallStats() {
  TrafficManager::_UpdateOverallStats();
  _overall_min_fileInject_time += _fileInject_time->Min();
  _overall_avg_fileInject_time += _fileInject_time->Average();
  _overall_max_fileInject_time += _fileInject_time->Max();
}

std::string MotifTrafficManager::_OverallStatsCSV(int c) const {
  std::ostringstream os;
  os << TrafficManager::_OverallStatsCSV(c) << ','
     << _overall_min_fileInject_time / static_cast<double>(_total_sims) << ','
     << _overall_avg_fileInject_time / static_cast<double>(_total_sims) << ','
     << _overall_max_fileInject_time / static_cast<double>(_total_sims);
  return os.str();
}

void MotifTrafficManager::WriteStats(std::ostream &os) const {
  TrafficManager::WriteStats(os);
  os << "fileInject_time = " << _fileInject_time->Average() << ";" << std::endl;
}

void MotifTrafficManager::DisplayStats(std::ostream &os) const {
  TrafficManager::DisplayStats();
  os << "Minimum fileInject duration = " << _fileInject_time->Min() << std::endl;
  os << "Average fileInject duration = " << _fileInject_time->Average() << std::endl;
  os << "Maximum fileInject duration = " << _fileInject_time->Max() << std::endl;
}

void MotifTrafficManager::DisplayOverallStats(std::ostream &os) const {
  TrafficManager::DisplayOverallStats(os);
  os << "Overall min fileInject duration = " 
     << _overall_min_fileInject_time / static_cast<double>(_total_sims) 
     << " (" << _total_sims << " samples)" << std::endl
     << "Overall avg fileInject duration = " 
     << _overall_avg_fileInject_time / static_cast<double>(_total_sims) 
     << " (" << _total_sims << " samples)" << std::endl
     << "Overall max fileInject duration = " 
     << _overall_max_fileInject_time / static_cast<double>(_total_sims) 
     << " (" << _total_sims << " samples)" << std::endl;
}
