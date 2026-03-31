// Modified TraceTrafficManager: each src injects one packet per cycle, using pre-loaded CSV (index,src,dst)

#include <limits>
#include <sstream>
#include <fstream>
#include <vector>
#include <queue>
#include <map>
#include "packet_reply_info.hpp"
#include "random_utils.hpp"
#include "tracetrafficmanager.hpp"

TraceTrafficManager::TraceTrafficManager(const Configuration &config, const vector<Network *> &net)
    : TrafficManager(config, net), _last_id(-1), _last_pid(-1),
      _overall_min_fileInject_time(0), _overall_avg_fileInject_time(0),
      _overall_max_fileInject_time(0) {
  _time_ratio = config.GetFloat("time_ratio");
  _max_outstanding = config.GetInt("max_outstanding_requests");
  _fileInject_time = new Stats(this, "fileInject_time", 1.0, 1000);
  _stats["fileInject_time"] = _fileInject_time;
  injectionFileAddress = config.GetStr("trace_file");     

  string sent_packets_out_file = config.GetStr("sent_packets_out");
  if (sent_packets_out_file == "") {
    _sent_packets_out = NULL;
  } else {
    _sent_packets_out = new ofstream(sent_packets_out_file.c_str());
  }
}

TraceTrafficManager::~TraceTrafficManager() {
  delete _fileInject_time;
  if (_sent_packets_out) delete _sent_packets_out;
}

void TraceTrafficManager::_RetireFlit(Flit *f, int dest) {
  _last_id = f->id;
  _last_pid = f->pid;
  TrafficManager::_RetireFlit(f, dest);
}

void TraceTrafficManager::_ClearStats() {
  TrafficManager::_ClearStats();
  _fileInject_time->Clear();
}

// void TraceTrafficManager::_Inject() {
//   cout << "Injecting packets..." << endl;
//   int cl = 0;
//   for (auto &[src, queue] : _per_src_trace_queue) {
//     if (!queue.empty()) {
//       // cout << "Injecting from src " << src << endl;
//       const TraceEntry entry = queue.front();
//       // cout << "queue size " << queue.size() << endl;
//       queue.pop();
//       // cout << "queue size " << queue.size() << endl;

//       int pid = _cur_pid++;
//       Flit::FlitType packet_type = Flit::ANY_TYPE;
//       int size = 5; // fixed size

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

bool TraceTrafficManager::_SingleSim() {
  if (!injectionFileAddress.empty()) {
    _packet_seq_no.assign(_nodes, 0);
    _last_id = -1;
    _last_pid = -1;
    _sim_state = running;

    int start_time = _time;
    cout << "Reading injection file: " << injectionFileAddress << endl;

    std::ifstream infile(injectionFileAddress);
    std::string line;
    std::getline(infile, line); // skip header
    
    while (std::getline(infile, line) ) {
      std::istringstream iss(line);
      std::string token;
      TraceEntry entry;
    
      std::getline(iss, token, ','); // index (ignored)
      std::getline(iss, token, ','); entry.src = std::stoi(token);
      std::getline(iss, token, ','); entry.dst = std::stoi(token);
    
      if (entry.src < 0 || entry.src >= _nodes || entry.dst < 0 || entry.dst >= _nodes) {
        std::cerr << "Invalid src/dst in trace: " << line << std::endl;
        continue;
      }
    
      _per_src_trace_queue[entry.src].push(entry);
    }
    infile.close();

    cout << "Loaded trace packets. Unique srcs: " << _per_src_trace_queue.size() << endl;

    do {
      _Step();
      if (_sent_packets_out) *_sent_packets_out << _packet_seq_no << endl;

      // Stop when all queues are empty
      bool all_trace_injected = true;
      for (auto &[src, queue] : _per_src_trace_queue) {
        // cout<< "src, queue.size() = " << src<<","<<queue.size() << endl;

        if (!queue.empty()) {
          all_trace_injected = false;
          break;
        }
      }
      if (all_trace_injected) {
        _sim_state = draining;
        _drain_time = _time;
        break;
      }
    } while (true);

    cout << "All packets injected. Time used: " << _time - start_time << " cycles." << endl;

    int sent_time = _time;
    cout << "Waiting for all flits to drain..." << endl;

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
        cout << ".";
      }
      packets_left = false;
      for (int c = 0; c < _classes; ++c) {
        packets_left |= !_total_in_flight_flits[c].empty();
      }
    }

    cout << endl << "Injection completed in " << _time - sent_time << " cycles." << endl;
    cout << "Last packet ID: " << _last_pid << ", last flit ID: " << _last_id << endl;

    _fileInject_time->AddSample(_time - start_time);
    UpdateStats();
    DisplayStats();
  } else {
    cout << "\nError: No injection file specified.\n" << endl;
    return 0;
  }

  _sim_state = draining;
  _drain_time = _time;
  return 1;
}

void TraceTrafficManager::_UpdateOverallStats() {
  TrafficManager::_UpdateOverallStats();
  _overall_min_fileInject_time += _fileInject_time->Min();
  _overall_avg_fileInject_time += _fileInject_time->Average();
  _overall_max_fileInject_time += _fileInject_time->Max();
}

string TraceTrafficManager::_OverallStatsCSV(int c) const {
  ostringstream os;
  os << TrafficManager::_OverallStatsCSV(c) << ','
     << _overall_min_fileInject_time / (double)_total_sims << ','
     << _overall_avg_fileInject_time / (double)_total_sims << ','
     << _overall_max_fileInject_time / (double)_total_sims;
  return os.str();
}

void TraceTrafficManager::WriteStats(ostream &os) const {
  TrafficManager::WriteStats(os);
  os << "fileInject_time = " << _fileInject_time->Average() << ";" << endl;
}

void TraceTrafficManager::DisplayStats(ostream &os) const {
  TrafficManager::DisplayStats();
  os << "Minimum fileInject duration = " << _fileInject_time->Min() << endl;
  os << "Average fileInject duration = " << _fileInject_time->Average() << endl;
  os << "Maximum fileInject duration = " << _fileInject_time->Max() << endl;
}

void TraceTrafficManager::DisplayOverallStats(ostream &os) const {
  TrafficManager::DisplayOverallStats(os);
  os << "Overall min fileInject duration = " << _overall_min_fileInject_time / (double)_total_sims << " (" << _total_sims << " samples)" << endl
     << "Overall avg fileInject duration = " << _overall_avg_fileInject_time / (double)_total_sims << " (" << _total_sims << " samples)" << endl
     << "Overall max fileInject duration = " << _overall_max_fileInject_time / (double)_total_sims << " (" << _total_sims << " samples)" << endl;
}