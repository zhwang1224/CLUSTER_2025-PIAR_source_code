#ifndef _DRAGONFLY_HPP_
#define _DRAGONFLY_HPP_

#include "network.hpp"
#include "routefunc.hpp"
#include "pair_hash.hpp"

#include <string>

class DragonFlyNew: public Network {
    int _a;
    int _g;
    int _h; 
    int _p;
    int _N; //no of routers 
    int _packet_size;
    string _routing;    //this would be used to parameterise routing.
                        //so the same routing function can be used to behave differently
                        //based on the parameter passed from the config file.
    
                        //Accepted values for _routing: 
                                //min
                                //vlb 
                                //UGAL_L
                                //UGAL_L_two_hop
                                //UGAL_L_threshold

    string _ugal_multiply_mode;
                        //options: pathlen_based / one_vs_two
                        //During ugal path selection, 
                            //pathlen_based = > Q_min * len(min) <= Q_vlb * len(vlb)
                            //one_vs_two =>   Q_min * 1 <= Q_vlb * 2
    int _five_hop_percentage;

    
    int _radix; //router radix. = _a-1 + _h + _p
    
    int _threshold; //only needed for threshold based routing.
    
    int _local_latency;  //link latency. 
    int _global_latency;

    string _arrangement;

    int _fail_link_num;

    vector<bool> _fail_channels; // To track failed channels
    vector<bool> _fail_switches; // To track failed switches

    void _setGlobals();
    void _setRoutingMode();
    void _AllocateArrays();
    void _ComputeSize(const Configuration &config);
    void _BuildNet(const Configuration &config);

    void _BuildGraphForLocal();
    void _BuildGraphForGlobal(string arrangement);
    void _CreatePortMap();
    
    void _discover_djkstra_paths();
    void _generate_common_neighbors_for_group_pair();


public:
    DragonFlyNew (const Configuration &config, const string & name);
    static void RegisterRoutingFunctions();

    void InsertRandomFaults( const Configuration &config ){};
    void InsertSwitchFaults( const Configuration &config ){};

};

int select_shortest_path(int src_router, int dst_router, std::vector<int> & pathVector);
int select_shortest_path_djkstra(int src_router, int dst_router, std::vector<int> & pathVector);    
int find_port_to_node(int current_router, int next_router);

int allocate_vc(const Flit *f, int prev_router, int current_router, int next_router, int current_vc);

void min_djkstra_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void min_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void min_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject );


void vlb_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void vlb_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

int select_vlb_path_old(int src_router, int dst_router, std::vector<int> & pathVector); //probably unnecessary

int select_vlb_path_regular(const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector);

int select_vlb_path(const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector);

int select_vlb_path_inside_group(int src_router, int dst_router, std::vector<int> & pathVector);

int vlb_intermediate_node_vanilla(const Flit *f, int src_router, int dst_router);
int ugal_vlb_intermediate_node_vanilla(const Flit *f, int src_router, int dst_router);

int generate_vlb_path_from_given_imdt_node(int src_router, int dst_router, int imdt_router,  std::vector<int> & pathVector, string shortest_path_mode);

int generate_imdt_nodes(const Flit *f, int src_router, int dst_router, int no_of_nodes_to_generate, std::vector<int> & imdt_nodes, string routing_mode, int min_q_len);

int ugal_generate_imdt_nodes(const Flit *f, int src_router, int dst_router, int no_of_nodes_to_generate, std::vector<int> & imdt_nodes, string routing_mode, int min_q_len);

int select_vlb_node(const Flit *f, int src_router, int dst_router, bool with_src_dst);

int select_vlb_node_inside_group(int src_router, int dst_router, bool with_src_dst);

int select_vlb_node_all_group(int src_router, int dst_router, bool with_src_dst);
/*
UGAL routing
*/
void UGAL_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void UGAL_L_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void UGAL_G_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void UGAL_LE_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void UGAL_LEW_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

void PAR_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject);

int select_PAR_path(const Router *r, const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector, string routing_mode);

int select_UGAL_path(const Router *r, const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector, string routing_mode);

int make_UGAL_L_path_choice(const Router *r, const Flit *f, int no_of_min_paths_to_consider, int no_of_VLB_paths_to_consider, std::vector< std::vector<int> > paths, int chosen_tier);

int make_UGAL_G_path_choice(const Router *r, const Flit *f, int no_of_min_paths_to_consider, int no_of_VLB_paths_to_consider, std::vector< std::vector<int> > paths, int chosen_tier);

int make_PAR_path_choice(const Router *r, const Flit *f, int no_of_min_paths_to_consider, int no_of_VLB_paths_to_consider, std::vector< std::vector<int> > paths, int chosen_tier);

int find_port_queue_len_to_node(const Router *r, int current_router, int next_router);

int generate_in_group_vlb_paths(const Flit *f, int src_router, int dst_router, int no_of_nodes_to_generate, std::vector< std::vector<int> >::iterator start, std::vector< std::vector<int> >::iterator finish);

int dragonflynew_path_nmin(int rID, int src_router, int dst_router, int imdt, std::vector<int> & pathVector);

int dragonflynew_path_min(int rID, int src_router, int dst_router, std::vector<int> & pathVector);

int make_UGAL_G_choice(int rID, int src_router, int dst_router, int imdt);

int make_PAR_choice(const Router *r, int min_port, int nmin_port, int min_queue_size, int nmin_queue_size, int min_multiplier, int vlb_multiplier );

//just for testing
void print_2d_vector(std::vector < std::vector <int> > &vect);

template <typename T>
void print_container(T &container);

template <typename T>
void fisher_yates_shuffle(T &container, int size);

//for ugal path comparison stat collection
void log_ugal_stats(int min_or_vlb_choice, int min_multiplier, int vlb_multiplier);

// for hopcnt based min routing and vlb routing
int dragonflynew_hopcnt_nmin(int src_router, int dst_router, int imdt);

int dragonflynew_hopcnt_min(int src_router, int dst_router);

int router_global_index(int rid, int output);

int make_PIAR_choice(const Router *r, const Flit *f, int rID, int dst_router, std::vector<std::pair<int, int >> & pathset_min, std::vector<std::pair<int, int >> & pathset_nmin, 
                    std::vector<std::pair<int, int >> & pathset_snmin, std::vector<std::pair<int, int >> & pathset_onmin);

void PIAR_dragonflynew( const Router *r, const Flit *f, int in_channel, 
		       OutputSet *outputs, bool inject );

#endif

