// $Id$

/*
 Copyright (c) 2007-2015, Trustees of The Leland Stanford Junior University
 All rights reserved.

 Redistribution and use in source and binary forms, with or without
 modification, are permitted provided that the following conditions are met:

 Redistributions of source code must retain the above copyright notice, this 
 list of conditions and the following disclaimer.
 Redistributions in binary form must reproduce the above copyright notice, this
 list of conditions and the following disclaimer in the documentation and/or
 other materials provided with the distribution.

 THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE 
 DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
 ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef _ROUTER_HPP_
#define _ROUTER_HPP_

#include <string>
#include <vector>
#include <tuple>

#include "timed_module.hpp"
#include "flit.hpp"
#include "credit.hpp"
#include "flitchannel.hpp"
#include "channel.hpp"
#include "config_utils.hpp"
#include "window.hpp"
#include "cwindow.hpp"
#include "windowd.hpp"


typedef Channel<Credit> CreditChannel;

class Router : public TimedModule {

protected:

  static int const STALL_BUFFER_BUSY;
  static int const STALL_BUFFER_CONFLICT;
  static int const STALL_BUFFER_FULL;
  static int const STALL_BUFFER_RESERVED;
  static int const STALL_CROSSBAR_CONFLICT;

  int _id;
  
  int _inputs;
  int _outputs;
  
  int _classes;

  int _input_speedup;
  int _output_speedup;
  
  double _internal_speedup;
  double _partial_internal_cycles;

  int _crossbar_delay;
  int _credit_delay;
  
  vector<FlitChannel *>   _input_channels;
  vector<CreditChannel *> _input_credits;
  vector<FlitChannel *>   _output_channels;
  vector<CreditChannel *> _output_credits;
  vector<bool>            _channel_faults;
  // for dragonfly fault tolerance
  vector<bool>            _if_FD_sent;
  vector<set<pair<int, int>>>     _fault_table_0;
  vector<set<pair<int, int>>>     _fault_table_x;
  set<pair<int, int>>             _fault_ports_table;
  vector<tuple<int, int, int>>      QvalueUpdate;

  int64_t* qtable;
  vector<int> _GCU;

#ifdef TRACK_FLOWS
  vector<vector<int> > _received_flits;
  vector<vector<int> > _stored_flits;
  vector<vector<int> > _sent_flits;
  vector<vector<int> > _outstanding_credits;
  vector<vector<int> > _active_packets;
#endif

#ifdef TRACK_STALLS
  vector<int> _buffer_busy_stalls;
  vector<int> _buffer_conflict_stalls;
  vector<int> _buffer_full_stalls;
  vector<int> _buffer_reserved_stalls;
  vector<int> _crossbar_conflict_stalls;
#endif

  virtual void _InternalStep() = 0;

public:
  Router( const Configuration& config,
	  Module *parent, const string & name, int id,
	  int inputs, int outputs );

  static Router *NewRouter( const Configuration& config,
			    Module *parent, const string & name, int id,
			    int inputs, int outputs );

  virtual void AddInputChannel( FlitChannel *channel, CreditChannel *backchannel );
  virtual void AddOutputChannel( FlitChannel *channel, CreditChannel *backchannel );
 
  inline FlitChannel * GetInputChannel( int input ) const {
    assert((input >= 0) && (input < _inputs));
    return _input_channels[input];
  }
  inline FlitChannel * GetOutputChannel( int output ) const {
    assert((output >= 0) && (output < _outputs));
    return _output_channels[output];
  }

  virtual void ReadInputs( ) = 0;
  virtual void Evaluate( );
  virtual void WriteOutputs( ) = 0;

  void OutChannelFault( int c, bool fault = true );
  bool IsFaultyOutput( int c ) const;

  inline int GetID( ) const {return _id;}

  inline Router* GetPointer(){
    return this;
  }

  virtual bool GetCongest_g(int i)  const {
    return false; // dragonfly iq_router
  }

  virtual bool GetCongest_l(int i, int out_port, bool p_vs_vc)  const {
    return false; // dragonfly iq_router
  }

  virtual bool GetCongest_l_r(int i, int out_port, bool p_vs_vc)  const {
    return false; // dragonfly iq_router
  }

  virtual bool GetCongest_l_rs(int i, int out_port, bool p_vs_vc)  const {
    return false; // dragonfly iq_router
  }

  virtual bool GetCongest_l_i(int i, int out_port, bool p_vs_vc)  const {
    return false; // dragonfly iq_router
  }

  virtual int GetCongestOverTh(int i, int out_port, bool p_vs_vc)  const {
    return -1; // dragonfly iq_router
  }

  virtual int GetWindow(int i, int out_port)  const {
    return -1; // dragonfly iq_router
  }

  virtual int GetUsedCredit(int o) const = 0;
  virtual int GetUsedCreditx(int o, int vc) const {
    return -1; // dragonfly iq_router
  }
  virtual int GetBufferOccupancy(int i) const = 0;
  virtual int GetContentionFactor(int port) const = 0;
  virtual float GetRScout() const = 0;

  // for TPR
  virtual float GetDestCi(int i) const = 0;
  virtual float GetPort_thri(int i) const = 0;
  virtual float GetDestGrpCi(int i) const = 0;
  virtual float GetThr_GrpCi(int i) const = 0;

  // for Qadp
  virtual int GetQvalue(int dest_group, int src_PE, int port) const = 0;
  virtual std::pair<int, int> GetBestQvalue(int dest_group, int src_PE) const = 0;
  virtual void UpdateQvalue(int target_index, int r_time, int Q_y) const = 0;

  // Returns the set<int> in the ith _fault_table_0
  inline set<pair<int, int>>  GetFaultTable0(int i) const {
    assert((i >= 0) && (static_cast<size_t>(i) < _fault_table_0.size()));
    return _fault_table_0[i];
  }

  // Returns the set<int> in the ith _fault_table_x
  inline set<pair<int, int>>  GetFaultTableX(int i) const {
    assert((i >= 0) && (static_cast<size_t>(i) < _fault_table_x.size()));
    return _fault_table_x[i];
  }

  // Returns fault_ports_table
  inline set<pair<int, int>>  GetFaultPortsTable() const {
    return _fault_ports_table;
  }

  inline std::tuple<int, int, int> GetQvalueUpdateAt(int index) const {
    assert(index >= 0 && static_cast<size_t>(index) < QvalueUpdate.size());
    return QvalueUpdate[index];
  }

  inline void UpdateQvalueFirst(int index, int newFirst) {
    assert(index >= 0 && static_cast<size_t>(index) < QvalueUpdate.size());
    std::get<1>(QvalueUpdate[index]) = newFirst;
  }

  inline void UpdateQvalueSecond(int index, int newSecond) {
    assert(index >= 0 && static_cast<size_t>(index) < QvalueUpdate.size());
    std::get<2>(QvalueUpdate[index]) = newSecond;
  }

  inline void UpdateQvalueTargetindex(int index, int target_index) {
    assert(index >= 0 && static_cast<size_t>(index) < QvalueUpdate.size());
    std::get<0>(QvalueUpdate[index]) = target_index;
  }

  inline void PrintQvalueUpdate() const {
    int n = static_cast<int>(QvalueUpdate.size());
    for(int i = 0; i < n; ++i) {
      // 从 tuple 里解包
      auto [target_index, r_time, Q_y] = GetQvalueUpdateAt(i);
      // 输出格式可以根据需要改
      * gWatchOut << "QvalueUpdate[" << i << "] -> "
                << "target_index=" << target_index << ", "
                << "r_time="     << r_time << ", "
                << "Q_y="       << Q_y << "\n";
    }
  }

  inline void PrintQtable(int g_g, int g_p) const {

    int num_groups = g_g;
    int num_pes   = g_p;
    int num_ports = g_p * 3 - 1;

    for(int dg = 0; dg < num_groups; ++dg) {
      for(int pe = 0; pe < num_pes; ++pe) {
        // 打印行头
        *gWatchOut << "Q[" << dg << "][" << pe << "] = {";
        // 打印所有 port 对应的 Q 值
        for(int pt = 0; pt < num_ports; ++pt) {
          int idx = (dg * num_pes + pe) * num_ports + pt;
          *gWatchOut << qtable[idx];
          if(pt != num_ports - 1) *gWatchOut << ", ";
        }
        *gWatchOut << "}" << std::endl;
      }
    }
  }

#ifdef TRACK_BUFFERS
  virtual int GetUsedCreditForClass(int output, int cl) const = 0;
  virtual int GetBufferOccupancyForClass(int input, int cl) const = 0;
#endif

#ifdef TRACK_FLOWS
  inline vector<int> const & GetReceivedFlits(int c) const {
    assert((c >= 0) && (c < _classes));
    return _received_flits[c];
  }
  inline vector<int> const & GetStoredFlits(int c) const {
    assert((c >= 0) && (c < _classes));
    return _stored_flits[c];
  }
  inline vector<int> const & GetSentFlits(int c) const {
    assert((c >= 0) && (c < _classes));
    return _sent_flits[c];
  }
  inline vector<int> const & GetOutstandingCredits(int c) const {
    assert((c >= 0) && (c < _classes));
    return _outstanding_credits[c];
  }

  inline vector<int> const & GetActivePackets(int c) const {
    assert((c >= 0) && (c < _classes));
    return _active_packets[c];
  }

  inline void ResetFlowStats(int c) {
    assert((c >= 0) && (c < _classes));
    _received_flits[c].assign(_received_flits[c].size(), 0);
    _sent_flits[c].assign(_sent_flits[c].size(), 0);
  }
#endif

  virtual vector<int> UsedCredits() const = 0;
  virtual vector<int> FreeCredits() const = 0;
  virtual vector<int> MaxCredits() const = 0;

#ifdef TRACK_STALLS
  inline int GetBufferBusyStalls(int c) const {
    assert((c >= 0) && (c < _classes));
    return _buffer_busy_stalls[c];
  }
  inline int GetBufferConflictStalls(int c) const {
    assert((c >= 0) && (c < _classes));
    return _buffer_conflict_stalls[c];
  }
  inline int GetBufferFullStalls(int c) const {
    assert((c >= 0) && (c < _classes));
    return _buffer_full_stalls[c];
  }
  inline int GetBufferReservedStalls(int c) const {
    assert((c >= 0) && (c < _classes));
    return _buffer_reserved_stalls[c];
  }
  inline int GetCrossbarConflictStalls(int c) const {
    assert((c >= 0) && (c < _classes));
    return _crossbar_conflict_stalls[c];
  }

  inline void ResetStallStats(int c) {
    assert((c >= 0) && (c < _classes));
    _buffer_busy_stalls[c] = 0;
    _buffer_conflict_stalls[c] = 0;
    _buffer_full_stalls[c] = 0;
    _buffer_reserved_stalls[c] = 0;
    _crossbar_conflict_stalls[c] = 0;
  }
#endif

  inline int NumInputs() const {return _inputs;}
  inline int NumOutputs() const {return _outputs;}

  vector<CircularQueue> * local_window ;
  vector<CircularQueue> * global_window ;
  vector<CircularQueue> * local_window_vc ;
  vector<CircularQueue> * global_window_vc ;

  vector<CWINDOW> * contention_factor ;

  vector<CWINDOW> * Contention_Counter_vc;
  vector<CWINDOW> * Real_Counter_vc;
  vector<CWINDOW> * Queue_Counter_vc;

  // for TPR
  vector<CWINDOW> * DestCi;
  vector<CWINDOW> * Port_thri;
  vector<CWINDOW> * DestGrpCi;
  vector<CWINDOW> * Thr_GrpCi;

  // for UGAL_LE
  vector<bool> * Congestion_Indicator_vc;

  vector<CircularQueueD> * rs_window ;

};

#endif
