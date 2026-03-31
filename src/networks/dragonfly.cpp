#include "booksim.hpp"

#include <limits>
#include <vector>
#include <unordered_map>
#include <sstream>
#include <unordered_set>
#include <algorithm>
#include <fstream>

#include "random_utils.hpp"
#include "combinations.hpp"

#include "dragonfly.hpp"

#include "djkstra.hpp"
#define INF 9999    
    //this is critical for djkstra to work. Don't change it.

#include "global_stats.hpp"
#include "globals.hpp"


#define MAX(X,Y) ((X>Y)?(X):(Y))

//#define DRAGON_LATENCY

using namespace std;

#define FLIT_TO_TRACK -1

int g_a;
int g_g;
int g_h;
int g_p;
int g_N;
int g_threshold;
int g_packet_size;

#define LOCAL_LINK_WEIGHT 1
#define GLOBAL_LINK_WEIGHT 10

string g_routing_function;

string g_routing_mode; 
string g_ugal_multiply_mode;
string g_ugal_local_vs_global_switch;

string g_vc_allocation_mode;
    
std::vector < std::vector <int> > g_graph;
std::vector < std::vector <int> > g_link_weights;
std::vector < std::vector <int> > g_link_widths;

//std::vector < std::unordered_map< int, std::pair<int,int> > > g_port_map; 

std::unordered_map < std::pair<int, int>, int, pair_hash > g_global_link_frequency;

std::unordered_map< std::pair<int, int>, std::pair<int,int>, pair_hash >  g_port_map; 

//g_distance and g_parents are populated by djkstra; will be used in djkstra routing
std::vector< std::vector< int >> g_distance;
std::vector< std::vector< std::vector<int> > > g_parents;

//We need all the channels between groups for routing
std::vector< std::vector < std::vector <std::pair<int,int> > > > g_inter_group_links;

//For 4-hop-vlb-path generation, we need a list of i-nodes connected to each
//pair of groups.

//std::vector< std::vector <std::vector <int> >> g_group_pair_vs_common_nodes;

std::unordered_map < std::pair<int, int>, std::vector<int>, pair_hash > g_group_pair_vs_common_nodes;


//data structres needed to 2-hop neighbor cache.
std::vector < std::unordered_set <int> > two_hop_neighbors_set;
std::vector < std::vector <int> > two_hop_neighbors_vector;

//data structure needed for 1-hop neighbor cache
std::vector < std::unordered_set <int> > one_hop_neighbors_set;
std::vector < std::vector <int> > one_hop_neighbors_vector;

//flie handle to write Q_len data
//ofstream g_q_len_file;


// For Ugal_g, we need to keep a global array of all the router objects
std::vector <Router *> all_routers;

DragonFlyNew::DragonFlyNew(const Configuration &config, const string &name) : Network(config, name){
    
    cout << "inside DragonFlyNew() constructor ..." << endl;

    //these three needs to be parameterized later
    //_a = 4;
    //_g = 4;
    //_arrangement = "absolute_improved";
    _a = config.GetInt("df_a");
    _g = config.GetInt("df_g");
    _packet_size = config.GetInt("packet_size");
    _arrangement = config.GetStr("df_arrangement");
    
    _routing = config.GetStr("routing_function");


    _threshold = config.GetInt("routing_threshold");

    _local_latency = config.GetInt("local_latency");
    _global_latency = config.GetInt("global_latency");

    _ugal_multiply_mode = config.GetStr("ugal_multiply_mode");

    _five_hop_percentage = config.GetInt("five_hop_percentage");
    
    // FOR FAIL_LINK    
    _fail_link_num = config.GetInt("link_failures");
    
    g_vc_allocation_mode = config.GetStr("vc_allocation_mode");

    gIsDragonfly = true;

    //just going with the default settings. No immediate plan to change.
    _h = _a/2;
    _p = _a/2;
    
    _N = _a * _g;
    _radix = _a - 1 + _h + _p; //channels to intra-group routers + inter-group routers + to PEs
    
    cout << "_a: " << _a << "  _g: " << _g << "  _h: " << _h << "  _p: " << _p << "  _arrangement: "  << _arrangement << endl; 
    
    cout << "local link latency: " << _local_latency << endl;
    cout << "global link latency: " << _global_latency << endl;
    cout << "latency threshold: " << config.GetFloat("latency_thres") << endl;

    cout << "Routing function: " << _routing << endl;
    cout << "ugal multiply mode: " << _ugal_multiply_mode << endl;

    cout << "vc_allocation_mode: " << g_vc_allocation_mode << endl;
    cout << "fail_link_num: " << _fail_link_num << endl;

    // cout << "Routing threshold: " << _threshold << endl;

    _setGlobals();
    _setRoutingMode();
    _AllocateArrays();
    _BuildGraphForLocal();
    _BuildGraphForGlobal(_arrangement);
    _CreatePortMap();
    
    _ComputeSize( config );
    _Alloc( );
    _BuildNet( config );
    
    _discover_djkstra_paths();

    //this is only required for restricted routing where 4_hop paths are used. 
    //set a conditional accordingly.
    _generate_common_neighbors_for_group_pair();

    cout << "Done with DragonFlyNew() constructor ..." << endl;
    
}

void print_2d_vector(std::vector < std::vector <int> > &vect){
    std::size_t ii, jj; 
    
    //cout << "vector contents:" << endl;
    for ( ii = 0; ii < vect.size(); ii++){
        *gWatchOut << ii << " : ";
        for (jj=0; jj < vect[ii].size(); jj++){
            *gWatchOut << vect[ii][jj] << " ";
        }
        *gWatchOut << endl;
    }
    //cout << "printing done." << endl;
    
}

//mostly to print vectors, and may be sets as well.
template <typename T>
void print_container(T &container){
    for (auto it = container.begin(); it != container.end(); it++){
        cout << *it << " ";
    }
    cout << endl;
}

    
void test_vector_of_maps(std::vector < std::unordered_map< int, std::pair<int,int> > > &vect_map){
    //randomly add some elements in the vector map
    vect_map[10][5] = std::pair<int, int>(50,55);
    vect_map[10][7] = std::pair<int, int>(70,77);
    vect_map[2][3] = std::pair<int, int>(30,33);
    vect_map[6][1] = std::make_pair(10,11);
    
    std::size_t ii;
    cout << "vector contents:" << endl;
    for(ii=0; ii < vect_map.size(); ii++){
        cout << ii << " : ";
        for(auto it = vect_map[ii].begin(); it != vect_map[ii].end(); it++){
            cout << "<" << it->first << " , " << it->second.first << "," << it->second.second << ">  ";
        }
        cout << endl;
    }
    cout << "printing done." << endl;
    
}

void DragonFlyNew::_setGlobals(){
    /*
    dragonfly parameters. we need to access some of them from the routing function.
    so made them global.
    */
    g_a = _a;
    g_g = _g;
    g_h = _h;
    g_p = _p;
    g_N = _N;
    gK = _p;

    g_routing_function = _routing;
    g_packet_size = _packet_size;
    g_threshold = _threshold;
}

void DragonFlyNew::_setRoutingMode(){
    
    // possible supported routings: 
    // min/ vlb/ UGAL_L/ UGAL_L_two_hop / UGAL_L_threshold/
    // PAR
    if ((_routing == "PIAR_Fault_Tolerant")||(_routing == "DFT")){
        // for fault tolerant
        gPB = true;
        gWIN_vc = true;
        // gRS = true;
        gFT = true;
    }
    if ((_routing == "SIM")){
        // for fault tolerant
        // gPB = true;
        // gSIM = true;
        gCF = true;
    }
    if ((_routing == "PIAR")||(_routing == "DOAR")||(_routing == "PIAR_w")){
        gPB = true;
        // gRS = true;
        //gWIN = true;
        gWIN_vc = true;
        // Global_channel_utilization = true;
        //gCRT = true;
    }
    if ((_routing == "PIAR_p")){
        gPB = true;
        // gRS = true;
        gWIN = true;
        // gWIN_vc = true;
        //gCRT = true;
    }
    if ((_routing == "Qadp")){
        Qadp = true;

    }
    
    if((_routing == "UGAL_LE")||(_routing == "UGAL_LEW")){
        gCF = true;
    }
    if((_routing == "UGAL_L")){
        //gTPR = true;
    }
    if((_routing == "TPR")){
        gTPR = true;
    }
    if ((_routing == "min" || _routing == "vlb")){
        // gPB = true;
        // gWIN = true;
        // gWIN_vc = true;
        // gFT = true;
    }
    if ((_routing == "PAR_W2L_avg_offset")||
                (_routing == "PAR_W2L_avg")||
                (_routing == "PAR_W2L_offset")||
                (_routing == "PAR_W2L")||
                (_routing == "UGAL_LEW")){
        gWIN = true;
    }

    if ((_routing == "UGAL_G")){
        g_ugal_local_vs_global_switch = "global";

    } else if ( (_routing == "UGAL_L")  || 
                (_routing == "PAR") || 
                (_routing == "PAR_threshold") || 
                (_routing == "PAR_W2L")|| 
                (_routing == "PAR_W2L_qavg")||
                (_routing == "PAR_W2L_qavg_offset")) {
        g_ugal_local_vs_global_switch = "local";

    } else{
        g_ugal_local_vs_global_switch = "not_applicable";
    }
    cout << "g_ugal_local_vs_global_switch: " << g_ugal_local_vs_global_switch << endl;

    //possible modes: vanilla, two_hop, threshold,  not_applicable

    if ((_routing == "vlb") || 
        (_routing == "UGAL_L") || 
        (_routing == "UGAL_G") || 
        (_routing == "PAR")|| 
        (_routing == "PAR_threshold") || 
        (_routing == "PAR_W2L")|| 
        (_routing == "PAR_W2L_qavg")||
        (_routing == "PAR_W2L_qavg_offset")) {
            
        g_routing_mode = "vanilla";
    } 
    else{
        g_routing_mode = "not_applicable";    
    }
    cout << "g_routing_mode: " << g_routing_mode << endl;


    //set ugal_multiply_mode
    g_ugal_multiply_mode = _ugal_multiply_mode;

}


void DragonFlyNew::_AllocateArrays(){
    
    cout << "inside _AllocateArrays() ... " << endl;
    
    g_graph.resize(_N);
    for (std::size_t ii=0; ii < g_graph.size(); ii++){
        g_graph[ii] = std::vector<int> (_h + _a - 1, -1);  //-1 default value
    }
    
    g_link_weights.resize(_N);
    for (std::size_t ii=0; ii < g_link_weights.size(); ii++){
        g_link_weights[ii] = std::vector<int> (_h + _a - 1, -1);  //-1 default value
    }
    
    g_link_widths.resize(_N);
    for (std::size_t ii=0; ii < g_link_widths.size(); ii++){
        g_link_widths[ii] = std::vector<int> (_h + _a - 1, -1);  //-1 default value
    }
    
    g_inter_group_links.resize(_g, std::vector< std::vector <std::pair<int,int>> >  (_g) );

    //g_group_pair_vs_common_nodes.resize(_g, std::vector < std::vector <int>> (_g));
    
    /*g_port_map.resize(_N);
    for( int ii = 0; ii < g_port_map.size(); ii++ ){
        g_port_map[ii] = std::unordered_map< int, std::pair<int,int> > ();
    }*/

    //print_2d_vector(g_link_weights);
    //test_vector_of_maps(g_port_map);
    
    cout << "done with _AllocateArrays() ... " << endl;
    
}
    
void DragonFlyNew::_ComputeSize(const Configuration &config){
    cout << "_Computesize starts ..." << endl;
    
    //values needs to be provided
    PiggyPack::_size = gK;

    //_nodes -> no of PEs
    _nodes = _a * _g * _p;
    cout << "_nodes: " << _nodes << endl;
    
    //_size -> no of routers
    _size = _a * _g;
    cout << "_size: " << _size << endl;
    
    //_channels -> no of uni-directional links between routers only
    _channels = _size * ( _h + _a - 1) ; //each node's degree = global degree + local degree
    cout << "_channels: " << _channels << endl;
    
    cout << "_ComputeSize ends ..." << endl;
}
    
// build the network     
void DragonFlyNew::_BuildNet(const Configuration &config){
    cout << "inside _BuildNet() ..." << endl;
    
    int node, dst, count, channel_id, idx, width, channel_count1, channel_count2, kk, link_type;
    ostringstream router_name; 
    
    all_routers.resize(_N);

    //******************************************************************
    // create the routers
    //******************************************************************
    for(node = 0; node < _N; node++){
        router_name.str("");
        router_name << "router";
        router_name << "_" << node;
        //cout << router_name.str() << endl;        
        _routers[node] = Router::NewRouter( config, this, router_name.str(), 
                    node, _radix, _radix );     //_radix's are the # of input and output ports, respectively
        _timed_modules.push_back(_routers[node]);
        all_routers[node] = _routers[node];
    }
    
    std::cout << "Routers created ..." << std::endl;
    
    //******************************************************************
    // add inject/eject channels connected to the processor nodes
    //******************************************************************
    for(node = 0; node < _N; node++){
        for (count = 0; count < _p; count++ ) {
            channel_id = _p * node +  count;
                                    //if _p == 3:   
                                        //for router 0, channel_id is 0,1,2
                                        //for router 1, channel_id is 3,4,5 
                                        // and so on.
            _routers[node]->AddInputChannel( _inject[channel_id], _inject_cred[channel_id] );
                            // _inject and _inject_cred arrays are initialized in _alloc()
            _routers[node]->AddOutputChannel( _eject[channel_id], _eject_cred[channel_id] );
            //if(node == 0)cout<< "channel_id = "<< channel_id<<endl;  
            // Set the latencies of the inject and eject channels
            _inject[channel_id]->SetLatency(1);
            _inject_cred[channel_id]->SetLatency(1);
	        _eject[channel_id]->SetLatency(1);
            _eject_cred[channel_id]->SetLatency(1);
        }
    }
    
    std::cout << "PEs connected ..." << std::endl;
    
    
    //******************************************************************
    // add out/in channels connected to other routers in the same group
    //******************************************************************
    for(node = 0; node < _N; node++){
        for(idx = 0; idx < (_h + _a - 1); idx++){
            dst = g_graph[node][idx];
            width = g_link_widths[node][idx];
            link_type = g_link_weights[node][idx];

            for (kk = 0; kk < width; kk++){
                //connect the channels
                channel_count1 = g_port_map[std::make_pair(node,dst)].first;
                channel_count1 = ((g_a-1)+g_h)*node + (channel_count1 - g_p);
                //*gWatchOut<<"node = "<< node<< "  dst = "<<dst<<"  channel_count1 = "<<channel_count1<<" ";

                if (link_type == LOCAL_LINK_WEIGHT){
                    _chan[channel_count1]->SetLatency(_local_latency);
                    _chan_cred[channel_count1]->SetLatency(_local_latency);
                    //*gWatchOut<< " 1"<<endl;
                }
                else if (link_type == GLOBAL_LINK_WEIGHT){
                    _chan[channel_count1]->SetLatency(_global_latency);
                    _chan_cred[channel_count1]->SetLatency(_global_latency);
                    _chan[channel_count1]->SetGlobal();
                    _chan_cred[channel_count1]->SetGlobal();
                    // *gWatchOut<< " 2"<<endl;
                }

                _routers[node] -> AddOutputChannel(_chan[channel_count1], _chan_cred[channel_count1]);
                
            }
            for (kk = 0; kk < width; kk++){
                //connect the channels
                channel_count2 = g_port_map[std::make_pair(dst,node)].first;
                channel_count2 = ((g_a-1)+g_h)*dst + (channel_count2-g_p);
                //*gWatchOut<<"node = "<< node<< "  dst = "<<dst<<"  channel_count2 = "<<channel_count2<<" ";

                if (link_type == LOCAL_LINK_WEIGHT){
                    _chan[channel_count2]->SetLatency(_local_latency);
                    _chan_cred[channel_count2]->SetLatency(_local_latency);
                    //*gWatchOut<< " 1"<<endl;
                }
                else if (link_type == GLOBAL_LINK_WEIGHT){
                    _chan[channel_count2]->SetLatency(_global_latency);
                    _chan_cred[channel_count2]->SetLatency(_global_latency);
                    _chan[channel_count2]->SetGlobal();
                    _chan_cred[channel_count2]->SetGlobal();
                    //*gWatchOut<< " 2"<<endl;
                }
                //*gWatchOut<< "node = "<< node<< "  dst = "<<dst<<"  channel_count2 = "<<channel_count2<<endl;
                _routers[node] -> AddInputChannel(_chan[channel_count2], _chan_cred[channel_count2]);
                
            }
            //*gWatchOut << "channel1 " << channel_count1 << " , node: " << node << " , dst: " << dst << " ,width: " << width << " ,channel_count1: " << channel_count1 <<" ,channel_count2: " << channel_count2 << endl;
        }
    }
    //then go through the list and connect the links.
    cout << "done with _BuildNet() ..." << endl;
}
    
void DragonFlyNew :: _BuildGraphForLocal(){
    //For each group, each node is connected with every other node in the group.
    //The weight of each link is 1.
  
    //global data types to be populated:
    //std::vector < std::vector <int> > g_graph;
    //std::vector < std::vector <int> > g_link_weights;
    
    int node;
    int neighbor;
    int node_group;
    int count;
    
    for(node = 0; node < _N; node++){
        //cout << "node " << node << endl;
        node_group = node/_a;
        //cout << "node group: " << node/_a << endl;
        
        //cout << "neighbors: ";
        for(neighbor = node_group * _a, count = 0; neighbor < node_group *_a + _a; neighbor++ ){
            
            if (neighbor != node){
                //cout << neighbor << " ";
            
                //add it to graph
                // node's neighbor list is g_graph[node]
                g_graph[node][count] = neighbor;
                g_link_weights[node][count] = LOCAL_LINK_WEIGHT;
                count += 1;
            }
            
        } 
        //cout << endl;
    }
    
    //    cout << "\nTest printing the graph:" << endl;    
    //    print_2d_vector(g_graph);
    //    cout << "\nTest printing the link weights:" << endl;
    //    print_2d_vector(g_link_weights);
    //    
}

void DragonFlyNew :: _BuildGraphForGlobal(string arrangement){
    /*

    Different methods are implemented according to different arrangement
    this part of the code implements absolute_arrangement.
    */
    
    cout << "_BuilfGraphForGlobal() starts ..." << endl;
    
    //make a vector of links in the format of (src,dst) pairs
    std::vector< std::pair<int,int> > global_links; 
    
    // arrangement is "absoulute_arrangement"
    if (arrangement == "absolute_arrangement"){
        std::vector <int> node_degree(_N, 0);   //a vector of length equal to total nodes, initialized to 0
        
        int src_node_id;
        int dst_node_id;
        
        int src_group;
        int src_node;

        int dest_group;
        int dest_node;
        
        for(src_group = 0; src_group < _g; src_group++){
            dest_group = 0;
            dest_node = 0;
            if(src_group == dest_group) dest_group++;
            for (src_node = 0; src_node < _a; src_node++){ 
                while(node_degree[(_a * src_group) + src_node] < _h){
                    
                    if ((dest_group != src_group) && (node_degree[(_a * dest_group) + dest_node] < _h)) {
                        src_node_id = (_a * src_group) + src_node;
                        dst_node_id = (_a * dest_group) + dest_node; 
                        
                        node_degree[src_node_id] += 1;
                        node_degree[dst_node_id] += 1;
                        
                        global_links.push_back(std::make_pair(src_node_id, dst_node_id));
                    }
                        
                    // select the next group if the current group is done   
                    dest_group += 1;
                    
                    // if all the groups are done, we need dest_node++ and go to the next group
                    if (dest_group % _g == 0){
                        dest_node += 1;
                        dest_node %= _a;
                        dest_group %= _g;
                    }
                }
                
            }
        }
    }
    
    else{
        cout << "Error. Arrangement unsupported: " << arrangement << endl;
        exit(1);
    }
                
    //links connected. Test print.
    //    for(int ii=0; ii < global_links.size(); ii++){
    //        *gWatchOut << "link " << ii << " : " << global_links[ii].first << " , " << global_links[ii].second << endl;
    //    }
        
    //get frequency of the links
    for(std::size_t ii = 0; ii < global_links.size(); ii++){
        //cout<< global_links[ii].first << " , " << global_links[ii].second << endl;
        if ( g_global_link_frequency.find(global_links[ii]) != g_global_link_frequency.end() ){
            g_global_link_frequency[global_links[ii]] += 1;
        }else{
            g_global_link_frequency[global_links[ii]] = 1;
        }
    }
        
    //frequency counted. Test print.
    //    for(auto it = g_global_link_frequency.begin(); it!= g_global_link_frequency.end(); it++){
    //        *gWatchOut << it->first.first << "," << it->first.second << " -> " << it->second << endl;
    //    }

    int freq_a, freq_b, freq_max;
    for(std::size_t ii=0; ii < global_links.size(); ii++){
        if (g_global_link_frequency.find(global_links[ii]) != g_global_link_frequency.end()){
            freq_a = g_global_link_frequency[global_links[ii]];
        }else{
            freq_a = 0;
        }
    
        if (g_global_link_frequency.find( std::make_pair( global_links[ii].second, global_links[ii].first) ) != g_global_link_frequency.end()){
            freq_b = g_global_link_frequency[std::make_pair( global_links[ii].second, global_links[ii].first)];
        }else{
            freq_b = 0;
        }
    
        freq_max = freq_a > freq_b? freq_a : freq_b;
        
        g_global_link_frequency[global_links[ii]] = freq_max;
        g_global_link_frequency[std::make_pair( global_links[ii].second, global_links[ii].first)] = freq_max;
        
        //cout <<  global_links[ii].first << " , " << global_links[ii].second << " , " << freq_a << " , " << freq_b << " , " << freq_max << endl;
    }
            
    //    cout << "\n both way links: " << endl;
    //    for(auto it = g_global_link_frequency.begin(); it!= g_global_link_frequency.end(); it++){
    //        *gWatchOut << it->first.first << "," << it->first.second << " -> " << it->second << endl;
    //    }
        
    //Links and their weights found. Now populate the graph accordingly.
    int src, dst, freq;
    int src_group, dst_group;
    int ii, jj;
    for(auto it = g_global_link_frequency.begin(); it != g_global_link_frequency.end(); it++){
        src = it->first.first;
        dst = it->first.second;
        freq = it->second;
        //cout << src << " , " << dst << " , " << freq << endl;
            
        //add it to src's neighbor list
        for(ii = 0; g_graph[src][ii] != -1; ii++);
        
        g_graph[src][ii] = dst;
        g_link_weights[src][ii] = GLOBAL_LINK_WEIGHT;
        
        //        cout << "graph[" << src << "]: ";
        //        for(ii = 0; ii < _h + _a - 1; ii++){
        //            cout << g_graph[src][ii] << " ";
        //        }
        //        cout << endl;

        //our links are unidirectional. So adding to the destination's neighbor list is not needed.
        
        //also, populate the g_inter_group_links vector.
        src_group = src/_a;
        dst_group = dst/_a;
        
        for(jj=0; jj < freq; jj++){
            g_inter_group_links[src_group][dst_group].push_back(std::make_pair(src,dst));
        }
    }
        
    // *gWatchOut << "\nTest printing the graph:" << endl;    
    // print_2d_vector(g_graph);
    // *gWatchOut << "\nTest printing the link weights:" << endl;
    // print_2d_vector(g_link_weights);
       
    // *gWatchOut << "test printing the g_inter_group_links ..." << endl; 
    // for(int ii = 0; ii<_g; ii++){
    //     for(int jj = 0; jj<_g; jj++){
    //         *gWatchOut << ii << "," << jj << " : ";
    //         for (int kk = 0; kk < g_inter_group_links[ii][jj].size(); kk++){
    //             *gWatchOut << "(" << g_inter_group_links[ii][jj][kk].first << "," << g_inter_group_links[ii][jj][kk].second << ")" << " ";
    //         }
    //         *gWatchOut << endl;
            
    //     }
        
    // }

}

void DragonFlyNew :: _CreatePortMap(){

    int port_count;
    
    std::size_t node;
    int dst;
    
    int ii;
    int width;
    
    for (node = 0; node < g_graph.size(); node++){
        //first go through the local nodes
        port_count = _p;    //no fo PEs on eahc router
        
        for(ii = 0; ii < _a - 1; ii++ ){
            dst = g_graph[node][ii];
            g_link_widths[node][ii] = 1;    //by default, all local links has a width of 1
            g_port_map[std::make_pair(node,dst)] = std::make_pair(port_count, port_count);
            port_count += 1;
        }
    
        //now go through the global nodes
        for(ii = _a - 1 ; ii < _a - 1 + _h; ii++){
            dst = g_graph[node][ii];
            width = g_global_link_frequency[std::make_pair(node, dst)];
            
            g_link_widths[node][ii] = width;
            g_port_map[std::make_pair(node,dst)] = std::make_pair(port_count, port_count+width-1);
            
            port_count += width;
        }
    }
            
    //test print g_link_widths
    //cout << "\nTest printing the link widths:" << endl;
    //print_2d_vector(g_link_widths);
        
    //test print the g_port_map
    //    for (auto it = g_port_map.begin(); it != g_port_map.end(); it++){
    //            *gWatchOut << "(" << it->first.first << "," << it->first.second << ") , ( " << it->second.first << "," << it->second.second << ")  ";  
    //            *gWatchOut << endl;  
    //    }
}

void DragonFlyNew :: _generate_common_neighbors_for_group_pair(){
    // for each group pair, it lists the nodes that has global links to 
    // each of these groups.
    // Say, node 0 has global links to groups 2,3,4 and 5.
    // Then group pairs (2,3), (2,4), (2,5), (3,4), (3,5) and (4,5) all will
    // list 0 as one such node.

    // So we need to generate all the possible combinations of length two.
    // use conbinations() in combinations.cpp.
    

    //cout << "inside _generate_common_neighbor_nodes_for_group_pair()" << endl;

    int node;
    int ii;
    int start, end, len; 
    int src_node, dst_node, src_group, dst_group;

    //cache for combination generation funtion. We'll probably call combination
    //with a single pair of arguments for a single execution, so it makes sense
    //to cache the value.
    //pair<int,int> vs vector<vector<int>>
    std::unordered_map < std::pair<int, int>, std::vector <std::vector <int> >, pair_hash > combination_cash;

    std::pair<int,int> group_pair;
    std::vector< std::vector<int> > combos;

    //go through the graph
    for(node = 0; node < _N; node ++){
        
        //cout << "node: " << node << endl; 

        start = _a - 1;
        end = g_graph[node].size();
        len = end - start;

        //for combinations we need cash of type pair<int,int> vs vector<vector<int>>
        
        if (combination_cash.find( std::make_pair(len,2) ) != combination_cash.end() ){
            //cout << "cash hit with " << len << ",2" << endl;
            combos = combination_cash[std::make_pair(len,2)];
        }else{
            combinations(len, 2, combos);
            //cout << "cash miss for " << len << ",2. Adding." << endl; 
            combination_cash[std::make_pair(len,2)] = combos;
        }
        
        //generate group pair for each combo
        for (ii = 0; ii < static_cast<int>(combos.size()); ii++){
            src_node = g_graph[node][start + combos[ii][0]];
            dst_node = g_graph[node][start + combos[ii][1]];
            src_group = src_node / _a;
            dst_group = dst_node / _a;

            group_pair = std::make_pair(src_group, dst_group);

            if (g_group_pair_vs_common_nodes.find(group_pair) != g_group_pair_vs_common_nodes.end()){
                g_group_pair_vs_common_nodes[group_pair].push_back(node);   
            }else{
                g_group_pair_vs_common_nodes[group_pair] = {node};
            }

            group_pair = std::make_pair(dst_group, src_group);

            if (g_group_pair_vs_common_nodes.find(group_pair) != g_group_pair_vs_common_nodes.end()){
                g_group_pair_vs_common_nodes[group_pair].push_back(node);   
            }else{
                g_group_pair_vs_common_nodes[group_pair] = {node};
            }            
        }
    }

    // cout << "g_group_pair_vs_common_nodes contents: " << endl;
    
    // for (auto it = g_group_pair_vs_common_nodes.begin(); it != g_group_pair_vs_common_nodes.end(); it++){
    //     cout << it->first.first << "," << it->first.second << " : ";
    //     for(ii = 0 ; ii < it->second.size(); ii++){
    //         cout << it->second[ii] << " ";
    //     }
    //     cout << endl;
    // }

    // cout << "leaving _generate_common_neighbor_nodes_for_group_pair()" << endl;
}


    
    
void DragonFlyNew :: RegisterRoutingFunctions(){
    cout << "inside _RegisterRoutingFunctions() ..." << endl;
    // path selection functions
    gRoutingFunctionMap["min_path_dragonflynew"] = &min_path_dragonflynew;

    gRoutingFunctionMap["min_djkstra_dragonflynew"] = &min_djkstra_path_dragonflynew;
    
    gRoutingFunctionMap["vlb_path_dragonflynew"] = &vlb_path_dragonflynew;

    gRoutingFunctionMap["UGAL_path_L_dragonflynew"] = &UGAL_path_dragonflynew;
    
    gRoutingFunctionMap["UGAL_path_G_dragonflynew"] = &UGAL_path_dragonflynew;

    // Traditional solution
    gRoutingFunctionMap["min_dragonflynew"] = &min_dragonflynew;

    gRoutingFunctionMap["vlb_dragonflynew"] = &vlb_dragonflynew;

    gRoutingFunctionMap["UGAL_L_dragonflynew"] = &UGAL_L_dragonflynew;
    
    gRoutingFunctionMap["UGAL_G_dragonflynew"] = &UGAL_G_dragonflynew;

    gRoutingFunctionMap["UGAL_LE_dragonflynew"] = &UGAL_LE_dragonflynew;

    gRoutingFunctionMap["UGAL_LEW_dragonflynew"] = &UGAL_LEW_dragonflynew;

    gRoutingFunctionMap["PAR_dragonflynew"] = &PAR_dragonflynew;

    gRoutingFunctionMap["PAR_W2L_dragonflynew"] = &PAR_dragonflynew;
    gRoutingFunctionMap["PAR_W2L_offset_dragonflynew"] = &PAR_dragonflynew;
    gRoutingFunctionMap["PAR_threshold_dragonflynew"] = &PAR_dragonflynew;
    gRoutingFunctionMap["PAR_W2L_avg_dragonflynew"] = &PAR_dragonflynew;
    gRoutingFunctionMap["PAR_W2L_avg_offset_dragonflynew"] = &PAR_dragonflynew;

    gRoutingFunctionMap["PIAR_dragonflynew"] = &PIAR_dragonflynew;

    cout << "done with _RegisterRoutingFunctions() ..." << endl;
}

void min_djkstra_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){
    
    bool flag = false;

    //First check if it is an injection port. If yes, do accordingly.
    
    if(inject) {
        outputs->Clear( ); //doesn't matter really. If the flit is at injection,
                            //means it was just generated, so the outputset is empty anyway.

        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        //if((f->watch) && ((f->id == 0) || (f->id == 100) ) ) {
        /*if(((f->id == 0) || (f->id == 100) ) ) {
            cout << "inside inject block for flit:" << f->id << endl;
        }*/

        // g_total_flit += 1;

    return;
    }
    
    //gather necessary info from the flit
    outputs -> Clear();
    
    int current_router = r->GetID();
    int prev_router;
    int next_router;
    
    int out_port = -33;    //instead of setting all the default error values to -1, we used different values in different places. Works kinda like different error codes, helps in debugging.
    
    int out_vc = 0;
    
    int dst_PE = f->dest;
    int dst_router = dst_PE / g_p;
    //int selected_min_path_hop_count;

    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(current_router == dst_router){
        out_vc = 1;
        //out_vc = RandomInt(gNumVCs-1);
            //This could be a static VC as well. But a PE is basically a exit drain for packets,
            //so differentiating between VCs doesn't seem neceesary. Rather just draining them as fast as possible.
        
        //find the port that goes to the destination processing node
        out_port = dst_PE % g_p;
        
    }
    else if (f->hop_count == 0){   //source router
        //Call path-generator function to generate the complete path from the src and
        //    dest router using djkstra table.
        std::vector<int> pathVector;
        
        //cout << "calling select_shortest_path_djkstra() for src, dst pair: " << current_router << "," << dst_router << endl;
        int temp = select_shortest_path_djkstra(current_router, dst_router, pathVector);
        
        if (flag){
            cout << "value from select_shortest_path_djkstra() returned: " << temp << endl;
            cout << "the path returned is: ";
            for(std::size_t ii = 0; ii < pathVector.size(); ii++){
                cout << pathVector[ii] << " ";
            }
            cout << endl;
        }

        //Save the whole path in the flit
        f->path = std::move(pathVector);
        
        //now get the port to the next hop node 
        out_port = find_port_to_node(current_router, f->path[1]);
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        //collect path stat
        // g_total_min_flit += 1;
        
        //selected_min_path_hop_count = f->path.size() - 1;
    
    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        out_port = find_port_to_node(current_router, f->path[ f->hop_count + 1]);
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->path[f->hop_count - 1];
            next_router =  f->path[f->hop_count + 1];
            out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
        }
        
        //increase hop_count
        f->hop_count += 1;
        
        
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
    
}

/*
For routing:
- We need to populate the djkstra parents table. That requires:
    - Making the adjacency list
    - Declaring the parents and weighs data strucures.
    - Call djkstra

- This needs to be done in the constructor, after the network is built.
    
- Finally, use the parents data structure to generate paths between every S-D 
pair as required.
*/

void DragonFlyNew :: _discover_djkstra_paths(){
    //go through the graph
    
    //for every node, add all it's neighbors and their weights as adjacency list.
    
    //adjacency_list can be local. parents (and weights, though we dont use it 
    //anywhere now) needs to be global so that the routing functions can access them.
    
    cout << "\ninside _discover_djkstra_paths()" << endl;
    
    std::vector < std::vector < std::pair<int,int> > > weighted_adjacency_list(_N);
    int dst, weight;
    
    for( int src = 0; src < _N; src++){
        weighted_adjacency_list[src].resize(g_graph[src].size());
    }    
    
    for( int src = 0; src < _N; src++){
        for( std::size_t jj = 0; jj < g_graph[src].size(); jj++){
            dst = (int)g_graph[src][jj];
            weight = (int)g_link_weights[src][jj];
            //cout << "(src,dst,weight) : " << src << ", " << dst << ", " << weight << endl;
            weighted_adjacency_list[src][jj] = std::make_pair(dst, weight);
        }
    }
    
    //    cout << "weighted_adjacency_list generated. Test printing:" << endl;
    //    for( int src = 0; src < _N; src ++){
    //        cout << src << " : ";
    //        for( int jj = 0; jj < weighted_adjacency_list[src].size(); jj++){
    //            cout << "(" << weighted_adjacency_list[src][jj].first << ", " << weighted_adjacency_list[src][jj].second << " ) ,";
    //        }
    //        cout << endl;
    //    
    //    }
    
    //allocate arrays
    g_distance.resize(_N, std::vector< int >(_N,INF));
    g_parents.resize(_N, std::vector< std::vector<int> >(_N));
    cout << "g_distance and g_parents allocated." << endl;

    //now call djkstra
    all_pair_djkstra(_N, weighted_adjacency_list, g_distance, g_parents);
    cout << "all_pair_djkstra() returned." << endl;
    
}

int select_shortest_path_djkstra(int src_router, int dst_router, std::vector<int> & pathVector){
    /*
    For a particular src and dst router pair, generate all the djkstra minimal paths.
    If there are more than one, randomly select one. 
    Copy the selected path in pathVector.
    Return 1 if path found, -1 if not. 
    */

    bool flag = false;

    //need to pass the flit in definition if we really need to track here.
    /*if (f->id == FLIT_TO_TRACK){
        flag = true;
    }*/

    if(flag){
        cout << "inside select_shortest_path_djkstra() " <<  endl;
        cout << "src:" << src_router << endl;
        cout << "dst:" << dst_router << endl;
    }
    
    int selected_path_id;
    int path_count;
    
    std::vector< std::vector<int> > final_paths;
    
    generate_path(src_router, dst_router, g_parents, final_paths);
    
    path_count = final_paths.size();
    
    if (path_count == 0){
        cout << "no paths found between router pairs " << src_router << " and " << dst_router << endl; 
        return -1;
    }else{
        selected_path_id = RandomInt(path_count-1); //RandomInt gets a number in the range[0,max], inclusive.
        pathVector = std::move(final_paths[selected_path_id]); 
        return 1;
    }
    
}

int find_port_to_node(int current_router, int next_router){
    /*
    As the name suggests. Get the port and return.
    
    Each router first have _p number of PEs connected. Jump over them.
    Then go through the graph. Check each neighbor, count how many channels go to it.
    Stop when the next_router is found.
    If more than one channel goes to next_router, randomly select one.
    
    Return -1 if no port found.
    */
    
    //we already populated g_port_map for this purpose
    
    auto port_range = g_port_map[std::make_pair(current_router, next_router)];
    
    int selected = RandomInt(port_range.second - port_range.first); 
                    //range returned by g_port_map is a closed range. For example, for port 5 it'll return (5,5) pair
                    //RandomInt also returns an int in the range [0, x]. So subtracting 1 is not needed in this case.
    
    return (port_range.first + selected);
            //There was an error here. Instead of first, I put second and 
            //added "selected" to it. However, this didnt throw any error
            //as none of the dragonfly links we used had more than 1 channel.
            //So, first and second were always same and could be used //interchangebly. The error only became apparent in Edison.
            //Here updating it without rigorous testing, so leaving a breadcrumb.  
    
}

int find_next_router(int current_router, int out_port){

    // find the next router by the current router and the output port
    // the output port need to - g_p to get the correct index in the graph
    int next_router = g_graph[current_router][out_port-g_p];
    
    return next_router;
}

void min_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){
    
    bool flag = false;

    if(inject) {
        outputs->Clear( ); //doesn't matter really. If the flit is at injection,
                            //means it was just generated, so the outputset is empty anyway.

        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        //if((f->watch) && ((f->id == 0) || (f->id == 100) ) ) {
        /*if(((f->id == 0) || (f->id == 100) ) ) {
            cout << "inside inject block for flit:" << f->id << endl;
        }*/

        // g_total_flit += 1;

        return;
    }
    
    //gather necessary info from the flit
    outputs -> Clear();
    
    int current_router = r->GetID();
    int prev_router;
    int next_router;
    
    int out_port = -33;    //instead of setting all the default error values to -1, we used different values in different places. Works kinda like different error codes, helps in debugging.
    
    int out_vc = 0;
    
    int dst_PE = f->dest;
    int dst_router = dst_PE / g_p;
    //int selected_min_path_hop_count;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(current_router == dst_router){
        //out_vc = RandomInt(gNumVCs-1);
        out_vc = 1;
            //This could be a static VC as well. But a PE is basically a exit drain for packets,
            //so differentiating between VCs doesn't seem neceesary. Rather just draining them as fast as possible.
        
        //find the port that goes to the destination processing node
        out_port = dst_PE % g_p;
        
    }
    else if (f->hop_count == 0){   //source router
    
        std::vector<int> pathVector;
        
        //cout << "calling select_shortest_path() for src, dst pair: " << current_router << "," << dst_router << endl;
        
        int temp = select_shortest_path(current_router, dst_router, pathVector);
        
        if (flag){
            cout << "value from select_shortest_path() returned: " << temp << endl;
            cout << "the path returned is: ";
            for(std::size_t ii = 0; ii < pathVector.size(); ii++){
                cout << pathVector[ii] << " ";
            }
            cout << endl;
        }

        //Save the whole path in the flit
        f->path = std::move(pathVector);
        
        //now get the port to the next hop node 
        out_port = find_port_to_node(current_router, f->path[1]);
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;
    
    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        out_port = find_port_to_node(current_router, f->path[ f->hop_count + 1]);
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->path[f->hop_count - 1];
            next_router =  f->path[f->hop_count + 1];
            out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
        }

        //increase hop_count
        f->hop_count += 1;
        
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
    
}


int select_shortest_path(int src_router, int dst_router, std::vector<int> & pathVector){
    /*
    Get the src and dest group.
    Get destination group.
            - Get a list of nodes in current group that goes directly to the destination group. [g_inter_group_links maintains this list. Just look it up.]
            - Pick one randomly.
            - Then have a path from src_router -> gateway_router -> gateway_router_at_dst_group -> dst_router.  
            
    Copy the selected path in pathVector.
    Return 1 if path found, -1 if not. 
    */
    

    int src_group, dst_group;
    int link_to_select;
    std::pair<int,int> selected_global_link;
    
    src_group = (int)src_router / g_a;
    dst_group = (int)dst_router / g_a;
            
    //case 0: src and dst are in the same group.
    if (src_group == dst_group){
        pathVector = {src_router, dst_router};
    }
    
    //case 1: src and dst are in different groups
    else{
        if (g_inter_group_links[src_group][dst_group].size() == 0){
            cout << "no paths found between router pairs " << src_router << " and " << dst_router << endl; 
            return -1;
        }
        
        link_to_select = RandomInt(g_inter_group_links[src_group][dst_group].size() - 1); 
        selected_global_link = g_inter_group_links[src_group][dst_group][link_to_select];
        
        if ((src_router == selected_global_link.first) && (dst_router == selected_global_link.second)){
            pathVector = {src_router, dst_router};
        }
        else if (src_router == selected_global_link.first){
            pathVector = {src_router, selected_global_link.second, dst_router};
        }
        else if (dst_router == selected_global_link.second){
            pathVector = {src_router, selected_global_link.first, dst_router};
        }
        else{
            pathVector = {src_router, selected_global_link.first, selected_global_link.second, dst_router};
        }
    }
    return 1;

}

void vlb_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){
    
    bool flag = false;

    if(inject) {
        outputs->Clear( ); //doesn't matter really. If the flit is at injection,
                            //means it was just generated, so the outputset is empty anyway.

        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        return;
    }
        
    //gather necessary info from the flit
    outputs -> Clear();
    
    int current_router = r->GetID();
    int prev_router;
    int next_router;

    int out_port = -33;    //instead of setting all the default error values to -1, we used different values in different places. Works kinda like different error codes, helps in debugging.
    
    int out_vc = 0;
    
    int dst_PE = f->dest;
    int dst_router = dst_PE / g_p;
    
    //int selected_vlb_path_hop_count;

    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(current_router == dst_router){
        //out_vc = RandomInt(gNumVCs-1);
        out_vc = 3;
            //This could be a static VC as well. But a PE is basically a exit drain for packets,
            //so differentiating between VCs doesn't seem neceesary. Rather just draining them as fast as possible.
        
        //find the port that goes to the destination processing node
        out_port = dst_PE % g_p;
        
    }
    else if (f->hop_count == 0){   //source router
        //actual VLB routing needs to happen here.
        
        std::vector<int> pathVector;
        
        //cout << "calling select_vlb_path() for src, dst pair: " << current_router << "," << dst_router << endl;
        
        //int temp = select_vlb_path_regular(f, current_router, dst_router, pathVector);
        int temp = select_vlb_path(f, current_router, dst_router, pathVector);
                //this function supports both regular and restricted vlb modes.

        if (flag){
            cout << "value from select_vlb_path() returned: " << temp << endl;
            cout << "the path returned is: ";
            for(std::size_t ii = 0; ii < pathVector.size(); ii++){
               cout << pathVector[ii] << " ";
            }
            cout << " : pathlen " << pathVector.size() -1;
            cout << endl;       
        }

        //Save the whole path in the flit
        f->path = std::move(pathVector);
        
        //now get the port to the next hop node 
        out_port = find_port_to_node(current_router, f->path[1]);
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;
    
    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        out_port = find_port_to_node(current_router, f->path[ f->hop_count + 1]);
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->path[f->hop_count - 1];
            next_router =  f->path[f->hop_count + 1];
            out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
        }

        //increase hop_count
        f->hop_count += 1;
        
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
    
}
        
int select_vlb_path_old(int src_router, int dst_router, std::vector<int> & pathVector){
    
    bool flag = false;

    int src_group, dst_group;
    std::pair<int,int> selected_global_link;
    
    int ii, jj;
    std::vector<int> gateway_router_list;
    int chosen_gateway;
    int selected_group;
    int imdt_router;
    
    src_group = src_router / g_a;
    dst_group = dst_router / g_a;
    
    //case 0: src and dst are in the same group.
    if (src_group == dst_group){
        pathVector = {src_router, dst_router};
    }
    
    //case 1: src and dst are in different groups
    else{
        
        //find the groups directly connected with the source
            //the graph contains links for each node. ignore the local links, just check the global links.
            //for each global link, get the group it leads to.
            //maintain a list of groups conencted to this src_router.
            //now imdt_node selection: 
                //First, randomly choose one group from this list.
                //Then, randomly choose a node from the chosen group.
            //This way, the group with more global_link to will have more selection probability,
                //which seems logical.
            
        std::vector<int> first_half_pathVector;
        
        //cout << "global neighbors of " << src_router << " : ";
        for(ii = g_a-1; ii < static_cast<int>(g_graph[src_router].size()); ii++){ //loop starts from (g_a-1) to avoid local neighbors
            //cout << g_graph[src_router][ii] << " " << (int)g_graph[src_router][ii]/g_a << endl;
            for (jj=0; jj < g_link_widths[src_router][ii]; jj++){
                gateway_router_list.push_back( (int)g_graph[src_router][ii] );        
            }
        }
        
        //        cout << "gateway routers: " ; 
        //        for(ii=0; ii< gateway_router_list.size(); ii++){
        //            cout << gateway_router_list[ii] << " ";
        //        }
        //        cout << endl;
        //        
        chosen_gateway = gateway_router_list[ RandomInt(gateway_router_list.size() - 1) ];
        //cout << "chosen_gateway: " << chosen_gateway << endl;
        
        selected_group = chosen_gateway / g_a;
        //cout << "selected_group: " << selected_group << endl;
        
        imdt_router = (selected_group * g_a) + RandomInt(g_a-1);
        //cout << "imdt_router: " << imdt_router << endl; 
                 
        //generate route to the selected node
        first_half_pathVector.push_back(src_router);
        first_half_pathVector.push_back(chosen_gateway);
        if (imdt_router != chosen_gateway){
            first_half_pathVector.push_back(imdt_router);
        } 
        
        //        cout << "first half of the path: ";
        //        for (ii = 0; ii < first_half_pathVector.size(); ii++){
        //            cout << first_half_pathVector[ii] << " ";
        //        }
        //        cout << endl;
        //        
        
        //first half of the path is formed. Now generate the imdt->dest block.
        //For this, unmodified min-routing is being used. 
        //So we can just call the select_shortest_path() function
        
        std::vector<int> second_half_pathVector;
        
        //cout << "calling select_shortest_path() for src, dst pair: " << current_router << "," << dst_router << endl;
        
        select_shortest_path(imdt_router, dst_router, second_half_pathVector);
        
        if (flag){
               cout << "second half of the path: ";
               for (ii = 0; ii < static_cast<int>(second_half_pathVector.size()); ii++){
                   cout << second_half_pathVector[ii] << " ";
               }
               cout << endl;      
        }

        //join the two vectors
        pathVector.reserve(first_half_pathVector.size() + second_half_pathVector.size());
        pathVector.insert(pathVector.end(), first_half_pathVector.begin(), first_half_pathVector.end());
        pathVector.insert(pathVector.end(), second_half_pathVector.begin() + 1, second_half_pathVector.end());
        
        //        cout << "joined path: ";
        //        for (ii = 0; ii < pathVector.size(); ii++){
        //            cout << pathVector[ii] << " ";
        //        }
        //        cout << endl;
        //        
    }
    return 1;

}


int select_vlb_path_regular(const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector){
    /*
        Plain vanilla VLB routing.
        
        Randomly select an intermediate node not within the group.
        
        Get paths from src to imdt, and then from imdt to dst.
        
        Join the paths. Win. 
        
        Returns:    The selected path in pathVector.
                    
                    The selected intermediate path used to generate the path. 
                    This helps to avoid duplicate paths in UGAL routing where multiple VLB paths are considered.
        
        
        The flit is passed for debugging.
        */    
        
    //cout << "inside select_vlb_path_regular for " << "src: " << src_router << " dest: " << dst_router << "  " << endl;
    
    int src_group, dst_group;
    std::pair<int,int> selected_global_link;
    
    std::vector<int> gateway_router_list;
    int imdt_router;

    src_group = src_router / g_a;
    dst_group = dst_router / g_a;
        
    //cout << "src_group: " << src_group << " dst_group: " << dst_group << endl; 
    
    //case 0: src and dst are in the same group.
    if (src_group == dst_group){
        //pathVector = {src_router, dst_router};
        
        imdt_router = select_vlb_path_inside_group(src_router, dst_router, pathVector);
        
        //        cout << "same group. path: ";
        //        for(ii = 0; ii < pathVector.size(); ii++){
        //            cout << pathVector[ii] << " ";
        //        }
        //        cout << endl;
    }
    
    //case 1: src and dst are in differnet groups 
    else{
        std::vector<int> first_half_pathVector;
        std::vector<int> second_half_pathVector;
        
        //select intermediate node 
        //shipping it out to a separate function for easy modifications.
        imdt_router = vlb_intermediate_node_vanilla(f, src_router, dst_router);
        
        select_shortest_path(src_router, imdt_router, first_half_pathVector);
        select_shortest_path(imdt_router, dst_router, second_half_pathVector);
        
        
        //join the two vectors
        pathVector.reserve(first_half_pathVector.size() + second_half_pathVector.size());
        pathVector.insert(pathVector.end(), first_half_pathVector.begin(), first_half_pathVector.end());
        pathVector.insert(pathVector.end(), second_half_pathVector.begin() + 1, second_half_pathVector.end());
        
    }
    
    //test printing
    //    cout << "imdt: " << imdt_router << "  path: ";
    //    for(ii = 0; ii < pathVector.size(); ii++){
    //        cout << pathVector[ii] << " ";
    //    }
    //    cout << endl;
    //    
    return imdt_router;
}



int select_vlb_path(const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector){
    /*
        VLB routing with regular and restricted mode support.
        
        For regular, randomly select an intermediate node not within the group.

        For restricted, randomly select an intermediate node from a pool that fulfills a specific condition.
        
        Get min paths from src to imdt, and then from imdt to dst. Depending on
        routing mode, the paths can be df_min or djkstra_min.
        
        Join the paths. Win. 
        
        Returns:    The selected path in pathVector.
                    
                    The selected intermediate node used to generate the path. 
                    This helps to avoid duplicate paths in UGAL routing where multiple VLB paths are considered.
        
        
        The flit is passed for debugging.
        */    
        
    //cout << "inside select_vlb_path_regular for " << "src: " << src_router << " dest: " << dst_router << "  " << endl;
    
    int src_group, dst_group;
    std::pair<int,int> selected_global_link;
    
    std::vector<int> gateway_router_list;
    //int imdt_router;
    int ii;
    bool flag = false;

    std::vector<int> imdt_nodes;
    int no_of_VLB_paths_to_consider = 1;
    imdt_nodes.resize(no_of_VLB_paths_to_consider);   //we are only considering one vlb path 
    
    src_group = src_router / g_a;
    dst_group = dst_router / g_a;
        
    //cout << "src_group: " << src_group << " dst_group: " << dst_group << endl; 
    
    //case 0: src and dst are in the same group.
    if (src_group == dst_group){
        //pathVector = {src_router, dst_router};
        
        // also need to change
        // add the possibility of selecting the src and dst as the intermediate node
        imdt_nodes[0] = select_vlb_path_inside_group(src_router, dst_router, pathVector);
        
        if (flag){
            cout << "same group. path: ";
            for(ii = 0; ii < static_cast<int>(pathVector.size()); ii++){
               cout << pathVector[ii] << " ";
            }
        cout << endl;
        }
    }
    
    //case 1: src and dst are in differnet groups 
    else{
        generate_imdt_nodes(f, src_router, dst_router, no_of_VLB_paths_to_consider, imdt_nodes, g_routing_mode, -1);
                        // The last parameter is min_q_len, which is only
                        // relevant for multi-tier routing.
        //vlb routing 加入源组和目标组的中间路由器，若选中则使用最短路径
        if(imdt_nodes[0] / g_a == src_group || imdt_nodes[0] / g_a == dst_group )
        {
            select_shortest_path(src_router, dst_router, pathVector);
        }else{
            if ((g_routing_mode == "restricted_src_only") || (g_routing_mode == "restricted_src_and_dst") ||(g_routing_mode == "four_hop_restricted")||(g_routing_mode == "four_hop_some_five_hop_restricted")){
                //generate djkstra paths
                generate_vlb_path_from_given_imdt_node(src_router, dst_router, imdt_nodes[0], pathVector, "djkstra");
            }

            else if (g_routing_mode == "vanilla"){
                generate_vlb_path_from_given_imdt_node(src_router, dst_router, imdt_nodes[0], pathVector, "generic"); 
            }else{
                cout << "Unsupported routing mode: " << g_routing_mode << " Exiting." << endl;
                exit(-1);
            }
        }
    }
    
    //test printing
    if (flag){
       cout << "imdt: " << imdt_nodes[0] << "  path: ";
       for(ii = 0; ii < static_cast<int>(pathVector.size()); ii++){
           cout << pathVector[ii] << " ";
       }
       cout << endl;
    }

    return imdt_nodes[0];
}

int generate_vlb_path_from_given_imdt_node(int src_router, int dst_router, int imdt_router,  std::vector<int> & pathVector, string shortest_path_mode){
    /*
    This funtion is handy when we are generating the intermediate nodes from an outside
    function following some specific scheme. In that case, this function just accepts that
    intermediate node and generate the complete path. No fuss.
    */
    
    /*
    Skipping error checking. Assumption is that the outer function does all these.    
    */

    if ((shortest_path_mode != "generic") && (shortest_path_mode != "djkstra")){
        cout << "Error! Unsupported shortest_path_mode passed to generate_vlb_path_from_given_imdt_node(). Exiting." << endl;
        exit(-21);  //just a random error value. No further significance.

    }

    std::vector<int> first_half_pathVector;
    std::vector<int> second_half_pathVector;
    
    if (shortest_path_mode == "generic"){    
        select_shortest_path(src_router, imdt_router, first_half_pathVector);
        select_shortest_path(imdt_router, dst_router, second_half_pathVector);
    }
    else if (shortest_path_mode == "djkstra"){
        select_shortest_path_djkstra(src_router, imdt_router, first_half_pathVector);
        select_shortest_path_djkstra(imdt_router, dst_router, second_half_pathVector);        
    }

    //join the two vectors
    pathVector.reserve(first_half_pathVector.size() + second_half_pathVector.size());
    pathVector.insert(pathVector.end(), first_half_pathVector.begin(), first_half_pathVector.end());
    pathVector.insert(pathVector.end(), second_half_pathVector.begin() + 1, second_half_pathVector.end());
    
    return 1; // means nothing at this point.
}

int select_vlb_path_inside_group(int src_router, int dst_router, std::vector<int> & pathVector){
    /*  Both src and dst are within the same group. 
        So generate a vlb path inside the group.
        Basically, randomly pick an intermediate node in the group.
        Then, {src, imdt, dst}
        
        Returns:
            The path itself in pathVector.
            The intermediate node selected to make the path. The info may be useful in UGAL to avoid duplicate paths.
    */
    //safety check
    int src_group = src_router / g_a;
    
    if (src_group != (dst_router / g_a)){
        cout << "Error in calling select_vlb_path_inside_group()" << endl;
        return -1; //error
    }
    
    int imdt_router = src_group * g_a + RandomInt(g_a - 1); //RandomInt gets a number in the range[0,max], inclusive.
    
    // while ((imdt_router == src_router) || (imdt_router == dst_router)){
    //     imdt_router = src_group * g_a + RandomInt(g_a - 1);
    // } 
    if(imdt_router == src_router || imdt_router == dst_router){
        // use the min path
        pathVector = {src_router, dst_router};
    }else
    {   // use the nomin path
        pathVector = {src_router, imdt_router, dst_router};
    }
        
    return imdt_router; //success
}
        
        
int vlb_intermediate_node_vanilla(const Flit *f, int src_router, int dst_router){
    /*
    Just select a node not part of either source group or destination group.
        
    The flit is passed for debugging.
    */
    
    bool flag = false;
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }

    int imdt_node, imdt_group;
    
    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;
        
    if (flag){
        cout << "inside vlb_intermediate_node_vanilla() " << endl;
        cout << "src: " << src_router << " , src_group: " << src_group << endl;
        cout << "dst: " << dst_router << " , dst_group: " << dst_group << endl;
    }

    imdt_node = RandomInt(g_N - 1); //RandomInt gets a number in the range[0,max], inclusive.
    imdt_group = imdt_node / g_a;

    if(flag){
        cout << "imdt_node: " << imdt_node << " , imdt_group: " << imdt_group << endl;
    }
    
    // if the selected node is in src or dst group, retry.
    // while ((imdt_group == src_group) || (imdt_group == dst_group)){
    //     imdt_node = RandomInt(g_N - 1); //RandomInt gets a number in the range[0,max], inclusive. 
    //     imdt_group = imdt_node / g_a;

    //     if(flag){
    //         cout << "imdt_node: " << imdt_node << " , imdt_group: " << imdt_group << endl;
    //     }
    // }
     
    // if (flag){
    //     cout << "returning imdt_node: " << imdt_node << endl;
    // }    
    return imdt_node;
}

int ugal_vlb_intermediate_node_vanilla(const Flit *f, int src_router, int dst_router){
    /*
    Just select a node not part of either source group or destination group.
        
    The flit is passed for debugging.
    */
    
    bool flag = false;
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }

    int imdt_node, imdt_group;
    
    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;
        
    if (flag){
        cout << "inside vlb_intermediate_node_vanilla() " << endl;
        cout << "src: " << src_router << " , src_group: " << src_group << endl;
        cout << "dst: " << dst_router << " , dst_group: " << dst_group << endl;
    }

    imdt_node = RandomInt(g_N - 1); //RandomInt gets a number in the range[0,max], inclusive.
    imdt_group = imdt_node / g_a;

    if(flag){
        cout << "imdt_node: " << imdt_node << " , imdt_group: " << imdt_group << endl;
    }
    
    // if the selected node is in src or dst group, retry.
    // while ((imdt_group == src_group) || (imdt_group == dst_group)){
    //     imdt_node = RandomInt(g_N - 1); //RandomInt gets a number in the range[0,max], inclusive. 
    //     imdt_group = imdt_node / g_a;

    //     if(flag){
    //         cout << "imdt_node: " << imdt_node << " , imdt_group: " << imdt_group << endl;
    //     }
    // }
     
    // if (flag){
    //     cout << "returning imdt_node: " << imdt_node << endl;
    // }    
    return imdt_node;
}

template <typename T>
void fisher_yates_shuffle(T &container, int size){
  for(int ii = size-1; ii > 0; ii--){
      //pick a random index from 0 to ii
      int jj = RandomInt(ii-1); //RandomInt is inclusive of ii
                                //here, using ii-1 means a node can not be paired with itself.
      //swap 
      std::swap(container[ii], container[jj]);
  }
}

void UGAL_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){
    
    bool flag = false;
    
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }
    
    if (flag){
        cout << "inside UGAL_dragonflynew() for flit: " << f-> id << endl;
        cout << "routing mode: " << g_routing_mode << endl;
        cout << "hop_count: " << f->hop_count;
        cout << " vc: " << f->vc << endl;
        
    }
    
    
    if(inject) {

        outputs->Clear( ); //doesn't matter really. If the flit is at injection,
                            //means it was just generated, so the outputset is empty anyway.

        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
        
        if (flag){
            cout << "injecting flit: " << f->id << " with vc: " << inject_vc << endl;
        }
          
        return;
    }
    
    
    //gather necessary info from the flit
    outputs -> Clear();
    
    int current_router = r->GetID();
    if (flag){
        cout << "current router:" << current_router << endl;
    }

    int prev_router = -1;
    int next_router = -1;
    
    int out_port = -33;    //instead of setting all the default error values to -1, we used different values in different places. Works kinda like different error codes, helps in debugging.
    
    int out_vc = 0;
    
    int dst_PE = f->dest;
    int dst_router = dst_PE / g_p;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(current_router == dst_router){
        //out_vc = RandomInt(gNumVCs-1);
        out_vc = 3;
            //This could be a static VC as well. But a PE is basically a exit drain for packets,
            //so differentiating between VCs doesn't seem neceesary. Rather just draining them as fast as possible.
        
        //find the port that goes to the destination processing node
        out_port = dst_PE % g_p;
        
        if (flag){
            cout << "destination router. ejecting through port " << out_port << " through vc " << out_vc << endl;
        }
    }
    
    else if (f->hop_count == 0){   //source router
        //if it is at the source router, then the input port must be a PE. Check if it is any different.
        if (flag){
            cout << "inside source router ..." << endl;
        }
        
        if (in_channel >= g_p){
            cout << "EXCEPTION! Source router but port is not smaller than p" << endl;
            cout << "flitID: " << f->id << " src: " << f->src << " dest: " << f->dest  << " rID: " << r->GetID() << endl;
    
            cout << "p: " << g_p << " in_channel: " << in_channel << endl;
        }
        
    
        //actual UGAL routing needs to happen here.
        
        std::vector<int> pathVector;
        
        if (flag){
            cout << "dest router: " << dst_router << endl;
        }
        
        int temp; 
        
        temp = select_UGAL_path(r, f, current_router, dst_router, pathVector, g_routing_mode);
        
        if (flag){
            cout << "select_ugal_path() returned: " << temp << endl;
            cout << "the path returned is: ";
                for(std::size_t ii = 0; ii < pathVector.size(); ii++){
                    cout << pathVector[ii] << " ";
                }
                cout << endl;
                
        }
        //Save the whole path in the flit
        f->path = std::move(pathVector);
        
        //now get the port to the next hop node 
        out_port = find_port_to_node(current_router, f->path[1]);
        
        if(flag){
            cout << "port to next router is: " << out_port << endl;
        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;
    
    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        out_port = find_port_to_node(current_router, f->path[ f->hop_count + 1]);
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->path[f->hop_count - 1];
            next_router =  f->path[f->hop_count + 1];
            out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;
        
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
    
    if (flag){
        cout << "leaving UGAL_dragonflynew() for flit: " << f-> id << endl;
    }
    
}


int allocate_vc(const Flit *f, int prev_router, int current_router, int next_router, int current_vc){
    
    // Previously we just used incremental VC allocation. That got us burned in
    // Valhalla. So finally writing a function to optimize VC allocation that avoids
    // any potential deadlocks. 
       
    // Logic:
    // If packet in src_router: vc -> 0

    // Else: //packet not in src_router
    //     If the packet just arrived in this group: vc += 1

    //     Else:   //not src, not just arrived in the group
    //         If the next hop is local: vc += 1

    //         Else: //not src, not just arrived in this group, next hop global
    //             Do nothing.

    // //The src_router or dst_router cases will be handled outside anyway.
    // //So this funciton will only be called when the packet is en route.   
    // cout<<"allocate_vc called for "<<f->id<<"  prev_router: "<<prev_router<<"  current_router: "<<current_router<<"  next_router: "<<next_router<<"  current_vc: "<<current_vc<<endl;
    assert((current_vc != -1) && (prev_router != -1) && (current_router != -1) && (next_router != -1));

    bool flag = false;
    // if ((f->id > 82959) && (f->id < 82969)){
    //     flag = true;
    // }

    if (flag){
        cout << "allocate_vc called for ";
        cout << "  flit: " << f->id;
        cout << "  prev_router: " << prev_router;
        cout << "  current_router: " << current_router;
        cout << "  next_router: " << next_router;
        cout << "  current_vc: " << current_vc;
        cout << endl;
    }

    int return_vc = -1;

    //Did the packet just arrive in the group?
    if ((prev_router / g_a) != (current_router / g_a)){ //new group arrival
        return_vc = current_vc + 1;
        if (flag){
            cout << "New arrival. Vc set to: " << return_vc << endl;
        }
    }
    else{   //not new arrival
        if ((current_router / g_a) == (next_router / g_a)){ //local link
            return_vc = current_vc + 1;
            if (flag){
                cout << "Local link. Vc set to: " << return_vc << endl;       
            }
        }
        else{   //global link
            return_vc = current_vc;
            if (flag){
                cout << "Global link. Vc set to: " << return_vc << endl;
            }
        }
    }

    return return_vc;
}

// in booksim, the intermediate node is fixed in both decisions, and the shortest path must be the one chosen in the first round of decisions.
// therefore the ugal needs to be modified to take this and the flit needs to save the first intermediate node. 
// also the flit.cpp has the mutable int intm, we need to use it. let's test this 
void PAR_path_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){
    
    bool flag = false;
    
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }
    
    if (flag){
        cout << "inside PAR_dragonflynew() for flit: " << f-> id << endl;
        cout << "routing mode: " << g_routing_mode << endl;
    }
    
    
    if(inject) {
        outputs->Clear( ); //doesn't matter really. If the flit is at injection,
                            //means it was just generated, so the outputset is empty anyway.

        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
        
        if (flag){
            cout << "injecting flit: " << f->id << " with vc: " << inject_vc << endl;
        }
          
        return;
    }
    
    
    //gather necessary info from the flit
    outputs -> Clear();
    
    int current_router = r->GetID();
    if (flag){
        cout << "current router:" << current_router << endl;
    }
    
    int out_port = -1;    //instead of setting all the default error values to -1, we used different values in different places. Works kinda like different error codes, helps in debugging.
    
    int out_vc = 0;
    int next_router = -1;
    int prev_router = -1;
    
    int dst_PE = f->dest;
    int dst_router = dst_PE / g_p;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(current_router == dst_router){
        //out_vc = RandomInt(gNumVCs-1);
        out_vc = 4;
            //This could be a static VC as well. But a PE is basically a exit drain for packets,
            //so differentiating between VCs doesn't seem neceesary. Rather just draining them as fast as possible.
        
        //find the port that goes to the destination processing node
        out_port = dst_PE % g_p;
        
        if (flag){
            cout << "destination router. ejecting through port " << out_port << " through vc " << out_vc << endl;
        }
    }
    
    else if (f->hop_count == 0){   //source router
        //if it is at the source router, then the input port must be a PE. Check if it is any different.
        if (flag){
            cout << "inside source router ..." << endl;
        }
        
        if (in_channel >= g_p){
            cout << "EXCEPTION! Source router but port is not smaller than p" << endl;
            cout << "flitID: " << f->id << " src: " << f->src << " dest: " << f->dest  << " rID: " << r->GetID() << endl;
    
            cout << "p: " << g_p << " in_channel: " << in_channel << endl;
        }
        
        //actual UGAL routing needs to happen here.
        
        std::vector<int> pathVector;
        
        if (flag){
            cout << "dest router: " << dst_router << endl;
        }
        
        int temp; 
        
        temp = select_PAR_path(r, f, current_router, dst_router, pathVector, g_routing_mode);
        
        if (flag){
            cout << "select_ugal_path() returned: " << temp << endl;
            cout << "the path returned is: ";
                for(std::size_t ii = 0; ii < pathVector.size(); ii++){
                    cout << pathVector[ii] << " ";
                }
                cout << endl;
                
        }
        //Save the whole path in the flit
        f->path = std::move(pathVector);
        
        //now get the port to the next hop node 
        out_port = find_port_to_node(current_router, f->path[1]);
        
        if(flag){
            cout << "port to next router is: " << out_port << endl;
        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;
    
    }
  
    else if ((f->hop_count == 1) && (f->PAR_need_to_revaluate == true)) {
        //if it is out of source group already, PAR is not needed
        int src_router = f->src / g_p;
        int src_group = src_router / g_a;

        //cout<< "1" <<endl;
        if ( (current_router >= (src_group*g_a)) && (current_router < (src_group*g_a + g_a) ) ){
            
            //Still in the source group. PAR code goes here.

            std::vector<int> pathVector;
            int temp; 
        
            temp = select_PAR_path(r, f, current_router, dst_router, pathVector, g_routing_mode);
            
            if (flag){
                //cout << "inside PAR_dragonflynew() for flit: " << f-> id << endl;
                cout << "the complete path stored in the flit is: ";
                    for(std::size_t ii = 0; ii < f->path.size(); ii++){
                        cout << f->path[ii] << " ";
                    }
                    cout << endl;
            }

            if (flag){
                cout << "the interminal path: ";
                    for(int ii = 0; ii < static_cast<int>(pathVector.size()); ii++){
                        cout << pathVector[ii] << " ";
                    }
                    cout << endl;
            }
            //Path returned, now replace the old path with the new one.
            
            //Because we are saving the complete path in the flit, 
            //it makes  sense to include the previous node as well.
            pathVector.insert(pathVector.begin(), src_router);

            f->path = std::move(pathVector);

            out_port = find_port_to_node(current_router, f->path[f->hop_count + 1]);
        
            //assign vc 
            if (g_vc_allocation_mode == "incremental"){
                out_vc = f->hop_count;
            }
            else{
                prev_router = f->path[f->hop_count - 1];
                next_router =  f->path[f->hop_count + 1];
                out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
            }

            f->hop_count += 1;

            if (flag){
                cout << "values returned from PAR: " << temp << endl;
                cout << "the complete path: ";
                    for(std::size_t ii = 0; ii < f->path.size(); ii++){
                        cout << f->path[ii] << " ";
                    }
                    cout << endl;
                cout << "out port: " << out_port << endl;
                cout << "vc: " << out_vc << endl;
                cout << "hop count: " << f->hop_count << endl;
            }
        
            

        }else{
            //PAR path correction not necessary. Business as usual.
            //get port to the next hop node
            out_port = find_port_to_node(current_router, f->path[ f->hop_count + 1]);
            
            //assign vc 
            if (g_vc_allocation_mode == "incremental"){
                out_vc = f->hop_count;
            }
            else{
                prev_router = f->path[f->hop_count - 1];
                next_router =  f->path[f->hop_count + 1];
                out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
            }

            
            if (flag){
                cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
            }
            
            //increase hop_count
            f->hop_count += 1;
            
        }

        
    }
    else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        out_port = find_port_to_node(current_router, f->path[ f->hop_count + 1]);
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->path[f->hop_count - 1];
            next_router =  f->path[f->hop_count + 1];
            out_vc = allocate_vc(f, prev_router, current_router, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
    
    if (flag){
        cout << "leaving PAR_dragonflynew() for flit: " << f-> id << endl;
    }    
}


int select_UGAL_path( const Router *r, const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector, string routing_mode){
        
    bool flag = false;
    
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }
        
    if (flag){
        cout << "inside select_UGAL_path() for flit " << f->id << endl;
    }
    
    int no_of_MIN_paths_to_consider = 1;        
                            //At present it doesn't support any other value.
                            //But can change this in future

    int no_of_VLB_paths_to_consider = 1;  //can change this in future 
    
    int ii, temp, chosen_pathID;
        
    std::vector< std::vector<int> > paths;
    std::vector<int> imdt_nodes;
    
    int min_q_len;
    int chosen_tier = 0; //only useful for multi-tiered routing
    
    //this block is to take care fo the PAR second-hop revaluation special case.
    if (f->PAR_need_to_revaluate == true){
        no_of_MIN_paths_to_consider = 1;
            //at this point, it is redundant. 
            //But in future if we support more that one min paths,
            //the resetting it to 1 here would be crucial.
    }


    paths.resize(no_of_MIN_paths_to_consider + no_of_VLB_paths_to_consider); 
                        //1 min path, the rest non-min paths
    imdt_nodes.resize(no_of_VLB_paths_to_consider, -1);
        
    //individual paths need not be initialized, as select_shortest_path() and select_vlb_path_regular() initialize the vectors themselves.
    
    //get the shortest path
    if (f->PAR_need_to_revaluate == true){
        if (flag){
            cout << "using djkstra shortest path. " << endl;
        }
        temp = select_shortest_path_djkstra(src_router, dst_router, paths[0]);
        //temp = select_shortest_path(src_router, dst_router, paths[0]);
    }
    else{
        temp = select_shortest_path(src_router, dst_router, paths[0]);
    }

    //temp = select_shortest_path(src_router, dst_router, paths[0]);

    if (flag){
        cout << "select_shortest_path() returned " << temp << endl;
    }

    if (temp != 1){
        cout << "Error! No min path found. Exiting." << endl;
        exit(-1);
    }
    
    //get the q_len to the shortest path
    min_q_len = find_port_queue_len_to_node(r, paths[0][0], paths[0][1]);
    

    //Now, get the non-min paths
    
    int src_group, dst_group;

    src_group = src_router / g_a;
    dst_group = dst_router / g_a;

    //First, check if src and dst are in the same group
    if (src_group == dst_group){
    //if(0 == 1){
        //no_of_VLB_paths_to_consider = 6;
        if (no_of_VLB_paths_to_consider > (g_a - 2)){
            cout << "Error: not enough in-group nodes to choose from. Exiting." << endl;
            exit(-9); //-9 is just an error flag. no other meaning.
        }

        //select in-group nodes only as imdt nodes
        generate_in_group_vlb_paths(f, src_router, dst_router, no_of_VLB_paths_to_consider, paths.begin()+no_of_MIN_paths_to_consider, paths.end());

    }else{

        chosen_tier = ugal_generate_imdt_nodes(f, src_router, dst_router, no_of_VLB_paths_to_consider, imdt_nodes, routing_mode, min_q_len);
        if (flag){
            cout << "chosen_tier " << chosen_tier << endl;
            cout << "selected imdt nodes:";
            for(std::size_t jj = 0; jj < imdt_nodes.size(); jj++){
                cout << imdt_nodes[jj] << " ";
            }
            cout << endl;
        }

        for(ii = 0; ii < no_of_VLB_paths_to_consider; ii++){
            // if we choose a intm node that is in src_group or dst_group, we need to use the min path as the vlb path.
            // if we use the min path as the vlb path, then the congestion will be the same as the min path
            // after the choice of the min path or nomin path, the final path will always be the min path.
            if(imdt_nodes[ii]/ g_a == src_group || imdt_nodes[ii]/ g_a == dst_group){
                select_shortest_path(src_router, dst_router, paths[ii+no_of_MIN_paths_to_consider]);
            }else
            {
                if ((g_routing_mode == "restricted_src_only") || (g_routing_mode == "restricted_src_and_dst") || ( routing_mode == "four_hop_restricted") || ( routing_mode == "three_hop_restricted")  || ( routing_mode == "four_hop_some_five_hop_restricted")){
            
                    //generate djkstra paths
                    generate_vlb_path_from_given_imdt_node(src_router, dst_router, imdt_nodes[ii], paths[ii+no_of_MIN_paths_to_consider], "djkstra");
                }
                else{
                    generate_vlb_path_from_given_imdt_node(src_router, dst_router, imdt_nodes[ii], paths[ii+no_of_MIN_paths_to_consider], "generic"); 
                                //the first no_of_MIN_paths_to_consider element in paths[] array is used for min path
                }
            }
        }
    }

    if (flag){
        cout << "generate_vlb_path_from_given_imdt_node() returned " << endl;
        cout << "genrated paths:" << endl;
        for(std::size_t jj = 0; jj < paths.size(); jj++){
            cout << "path " << jj << " : ";
            for(std::size_t kk=0; kk < paths[jj].size(); kk++){
                cout << paths[jj][kk] << " ";
            }
            cout << endl;
        }
    }
    
    //paths generated, now compare Q length and select one
    if (g_ugal_local_vs_global_switch == "local"){
        chosen_pathID = make_UGAL_L_path_choice(r, f, no_of_MIN_paths_to_consider, no_of_VLB_paths_to_consider, paths, chosen_tier);
    }else if (g_ugal_local_vs_global_switch == "global"){
        chosen_pathID = make_UGAL_G_path_choice(r, f, no_of_MIN_paths_to_consider, no_of_VLB_paths_to_consider, paths, chosen_tier);
    }else{
        cout << "Error. invalid g_ugal_local_vs_global_switch value: " << g_ugal_local_vs_global_switch << endl;
        exit(-1);
    }
    
    if (flag){
        cout << "chosen ugal_l path id: " << chosen_pathID << endl;
        cout << "chosen path: ";
        for(std::size_t kk=0; kk < paths[chosen_pathID].size(); kk++){
            cout << paths[chosen_pathID][kk] << " ";
        }
        cout << endl;
    }

    //decide here if a min path was selected in UGAL. If yes, mark it for PAR routing.
        
    if (chosen_pathID < no_of_MIN_paths_to_consider){
        f->PAR_need_to_revaluate = true;
                //for PAR routing only. For others, it will have no effect.
    }

    //Now copy the chosen path in pathVector
    pathVector = paths[chosen_pathID];  //vector assignment operator invokes a deep copy, so safe.
    
    return 1;   //to indicate success, no other significance at this moment.
}

int select_PAR_path( const Router *r, const Flit *f, int src_router, int dst_router, std::vector<int> & pathVector, string routing_mode){
        
    bool flag = false;
    
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }
        
    if (flag){
        cout << "inside select_UGAL_path() for flit " << f->id << endl;
    }
    
    int no_of_MIN_paths_to_consider = 1;        
                            //At present it doesn't support any other value.
                            //But can change this in future

    int no_of_VLB_paths_to_consider = 1;  //can change this in future 
    
    int ii, temp, chosen_pathID;
        
    std::vector< std::vector<int> > paths;
    std::vector<int> imdt_nodes;
    
    //bool isinsrc_or_dst_group = false;
    int min_q_len;
    int chosen_tier = 0; //only useful for multi-tiered routing
    
    //this block is to take care fo the PAR second-hop revaluation special case.
    if (f->PAR_need_to_revaluate == true){
        no_of_MIN_paths_to_consider = 1;
            //at this point, it is redundant. 
            //But in future if we support more that one min paths,
            //the resetting it to 1 here would be crucial.
    }


    paths.resize(no_of_MIN_paths_to_consider + no_of_VLB_paths_to_consider); 
                        //1 min path, the rest non-min paths
    imdt_nodes.resize(no_of_VLB_paths_to_consider, -1);
        
    if (f->PAR_need_to_revaluate == true){
        if (flag){
            cout << "using djkstra shortest path. " << endl;
        }
        // there is a question here, why use the djkstra shortest path instead of the min path, use the original shortest maybe ok?
        temp = select_shortest_path_djkstra(src_router, dst_router, paths[0]);
        //temp = select_shortest_path(src_router, dst_router, paths[0]);
    }
    else{
        temp = select_shortest_path(src_router, dst_router, paths[0]);
    }

    //temp = select_shortest_path(src_router, dst_router, paths[0]);

    if (flag){
        cout << "select_shortest_path() returned " << temp << endl;
    }

    if (temp != 1){
        cout << "Error! No min path found. Exiting." << endl;
        exit(-1);
    }
    
    //get the q_len to the shortest path
    min_q_len = find_port_queue_len_to_node(r, paths[0][0], paths[0][1]);
    

    //Now, get the non-min paths
    
    int src_group, dst_group;

    src_group = src_router / g_a;
    dst_group = dst_router / g_a;

    //First, check if src and dst are in the same group
    if (src_group == dst_group){
    //if(0 == 1){
        //no_of_VLB_paths_to_consider = 6;
        if (no_of_VLB_paths_to_consider > (g_a - 2)){
            cout << "Error: not enough in-group nodes to choose from. Exiting." << endl;
            exit(-9); //-9 is just an error flag. no other meaning.
        }
        //select_shortest_path(src_router, dst_router, paths[1]);
        generate_in_group_vlb_paths(f, src_router, dst_router, no_of_VLB_paths_to_consider, paths.begin()+no_of_MIN_paths_to_consider, paths.end());


    }else{
        chosen_tier = ugal_generate_imdt_nodes(f, src_router, dst_router, no_of_VLB_paths_to_consider, imdt_nodes, routing_mode, min_q_len);
        if (flag){
            cout << "chosen_tier " << chosen_tier << endl;
            cout << "selected imdt nodes:";
            for(std::size_t jj = 0; jj < imdt_nodes.size(); jj++){
                cout << imdt_nodes[jj] << " ";
            }
            cout << endl;
        }

        for(ii = 0; ii < no_of_VLB_paths_to_consider; ii++){
            // if we choose a intm node that is in src_group or dst_group, we need to use the min path as the vlb path.
            // if we use the min path as the vlb path, then the congestion will be the same as the min path
            // after the choice of the min path or nomin path, the final path will always be the min path.
            if(imdt_nodes[ii]/ g_a == src_group || imdt_nodes[ii]/ g_a == dst_group){
                select_shortest_path(src_router, dst_router, paths[ii+no_of_MIN_paths_to_consider]);
            }else{
                if ((g_routing_mode == "restricted_src_only") || (g_routing_mode == "restricted_src_and_dst") || ( routing_mode == "four_hop_restricted") || ( routing_mode == "three_hop_restricted")  || ( routing_mode == "four_hop_some_five_hop_restricted")){
            
                    //generate djkstra paths
                    generate_vlb_path_from_given_imdt_node(src_router, dst_router, imdt_nodes[ii], paths[ii+no_of_MIN_paths_to_consider], "djkstra");
                }
                else{
                    generate_vlb_path_from_given_imdt_node(src_router, dst_router, imdt_nodes[ii], paths[ii+no_of_MIN_paths_to_consider], "generic"); 
                                //the first no_of_MIN_paths_to_consider element in paths[] array is used for min path
                }
            }
        }  
    }

    //paths generated, now compare Q length and select one
    if (g_ugal_local_vs_global_switch == "local"){
        chosen_pathID = make_PAR_path_choice(r, f, no_of_MIN_paths_to_consider, no_of_VLB_paths_to_consider, paths, chosen_tier);
    }else if (g_ugal_local_vs_global_switch == "global"){
        chosen_pathID = make_UGAL_G_path_choice(r, f, no_of_MIN_paths_to_consider, no_of_VLB_paths_to_consider, paths, chosen_tier);
    }else{
        cout << "Error. invalid g_ugal_local_vs_global_switch value: " << g_ugal_local_vs_global_switch << endl;
        exit(-1);
    }
    
    if (flag){
        cout << "chosen ugal_l path id: " << chosen_pathID << endl;
        cout << "chosen path: ";
        for(std::size_t kk=0; kk < paths[chosen_pathID].size(); kk++){
            cout << paths[chosen_pathID][kk] << " ";
        }
        cout << endl;
    }

    //decide here if a min path was selected in UGAL. If yes, mark it for PAR routing.
        
    if (chosen_pathID < no_of_MIN_paths_to_consider){
        f->PAR_need_to_revaluate = true;
                //for PAR routing only. For others, it will have no effect.
    }else{
        f->PAR_need_to_revaluate = false;
    }

    //Now copy the chosen path in pathVector
    pathVector = paths[chosen_pathID];  //vector assignment operator invokes a deep copy, so safe.
    
    return 1;   //to indicate success, no other significance at this moment.
}

int generate_in_group_vlb_paths(const Flit *f, int src_router, int dst_router, int no_of_nodes_to_generate, std::vector< std::vector<int> >::iterator start, std::vector< std::vector<int> >::iterator finish){

    //we already checked that there are enough in group nodes to choose from.

    //Repeat no_of_nodes_to_generate times
        //Randomly choose an inter-group nodes.
        //if it is equal to src, dst, or any other node previously encountered, discard it and re-do.
    bool flag = false;

    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }

    if(flag){
        cout << "inside generate_in_group_vlb_paths() for flit " << f->id << endl;
        cout << "src_router: " << src_router << " , dst_router: " << dst_router << endl;   
    }

    std::unordered_set <int> node_cache;
    int ii;
    int src_group = src_router / g_a;
    int imdt_node = -1;

    for(ii = 0; ii < no_of_nodes_to_generate; ii++){
        //while( (imdt_node == -1) ||(imdt_node == src_router) || (imdt_node == dst_router) ||( node_cache.find(imdt_node) != node_cache.end())){
        while( (imdt_node == -1) ||( node_cache.find(imdt_node) != node_cache.end())){
                imdt_node = src_group * g_a + RandomInt(g_a - 1); //RandomInt gets a number in the range[0,max], inclusive.
                if (flag){
                    cout << "imdt_node generated: " << imdt_node << endl;
                }
        }
        node_cache.insert(imdt_node);
    }
    
    if (flag){
        cout << "generated imdt nodes: ";
        for(auto it = node_cache.begin(); it != node_cache.end(); it++){
            cout << *it << " ";
        }
        cout << endl;
    }

    auto it2 = node_cache.begin();
    for(auto it = start; it != finish; it++, it2++){
        // if intm node is src or dst, then the path is just src, dst, i.e., min path.
        if(*it2 == src_router|| *it2 == dst_router){
            (*it).push_back(src_router);
            (*it).push_back(dst_router);
        }else{
            (*it).push_back(src_router);
            (*it).push_back(*it2);
            (*it).push_back(dst_router);
        }

    }

    if(flag){
        cout << "returning from generate_in_group_vlb_paths()" << endl;
    }


    return 0; //no meaning.
}


int generate_imdt_nodes(const Flit *f, int src_router, int dst_router, int no_of_nodes_to_generate, std::vector<int> & imdt_nodes, string routing_mode, int min_q_len){
    /*
    A function that generates a list of intermeaidate nodes to generate VLB paths through, 
    for a given src_router and dst_router.
    
    Depending on routing_mode, different functions are called to generate intermeaidate nodes.
    
    The general constraints are:
        1) The generated nodes need to be unique
        2) A intermediate group can not belong to the same group as src or dst.
    
    The flit is passed just for debugging.
    */
    
    bool flag = false;

    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }

    std::unordered_set<int> node_cache;
    int ii;
    int imdt_node = -1;

    int chosen_tier = 0; //only needed for multi-tiered routing.

    if (flag){
        cout << "no_of_nodes_to_generate: " << no_of_nodes_to_generate << endl;
        cout << "routing mode: " << routing_mode << endl;
    }    

    //routing modes: vanilla_ugal, two_hop, threshold,  not_applicable
    for(ii = 0; ii < no_of_nodes_to_generate; ii++){
        while( (imdt_node == -1) || ( node_cache.find(imdt_node) != node_cache.end() ) ){

            if (routing_mode == "vanilla" ){
                imdt_node = vlb_intermediate_node_vanilla(f, src_router, dst_router);
                if (flag){
                    cout << "intermediate node generator function returned: " << imdt_node << endl; 
                }
            }
            else{
                cout << "Error! Unsupported routing_mode: " << routing_mode << " ! Exiting." << endl;
                exit(-1);
            }
        }
        node_cache.insert(imdt_node);
        imdt_nodes[ii] = imdt_node;
        f->intm = imdt_node;
    }
    return chosen_tier; 
                        //helpful for stats collection in multi-tiered routing. 
                        //For other routings, the default value of 0 will be passed back.

}

int ugal_generate_imdt_nodes(const Flit *f, int src_router, int dst_router, int no_of_nodes_to_generate, std::vector<int> & imdt_nodes, string routing_mode, int min_q_len){
    /*
    A function that generates a list of intermeaidate nodes to generate VLB paths through, 
    for a given src_router and dst_router.
    
    Depending on routing_mode, different functions are called to generate intermeaidate nodes.
    
    The general constraints are:
        1) The generated nodes need to be unique
        2) A intermediate group can not belong to the same group as src or dst.
    
    The flit is passed just for debugging.
    */
    
    bool flag = false;

    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }

    std::unordered_set<int> node_cache;
    int ii;
    int imdt_node = -1;

    int chosen_tier = 0; //only needed for multi-tiered routing.

    if (flag){
        cout << "no_of_nodes_to_generate: " << no_of_nodes_to_generate << endl;
        cout << "routing mode: " << routing_mode << endl;
    }    

    //routing modes: vanilla_ugal, two_hop, threshold,  not_applicable
    for(ii = 0; ii < no_of_nodes_to_generate; ii++){
        while( (imdt_node == -1) || ( node_cache.find(imdt_node) != node_cache.end() ) ){

            if (routing_mode == "vanilla" ){
                imdt_node = ugal_vlb_intermediate_node_vanilla(f, src_router, dst_router);
                if (flag){
                    cout << "intermediate node generator function returned: " << imdt_node << endl; 
                }
            }
            else{
                cout << "Error! Unsupported routing_mode: " << routing_mode << " ! Exiting." << endl;
                exit(-1);
            }
        }
        node_cache.insert(imdt_node);
        imdt_nodes[ii] = imdt_node;
        f->intm = imdt_node;
    }
    return chosen_tier; 
                        //helpful for stats collection in multi-tiered routing. 
                        //For other routings, the default value of 0 will be passed back.

}

int make_UGAL_L_path_choice(const Router *r, const Flit *f, int no_of_min_paths_to_consider, int no_of_VLB_paths_to_consider, std::vector< std::vector<int> > paths, int chosen_tier){
    /* 
    At this moment, we are just considering min path weight as 1
    and non-min path weight as 2.
        Update: After update, now it is being controlled by the global variable
        g_ugal_multiply_mode. Based on its value, the multipliers can be 1 vs 2
        or min_hop_count vs vlb_hop_count.
    
    The flit is passed for debugging. 

    chosen_tier is useful for stat generation in multi-tiered routing only.
    */
    
    bool flag = false;
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }
    
    int min_shortest_path_weight = 9999; //arbitrary large number
    int min_VLB_path_weight = 9999;
    
    int ii;
    int q_len;
    
    int selected_min_path_id = -1;  //dummy values. If they are not get changed then it means we have a problem.
    int selected_VLB_path_id = -1;    
    int chosen_path_id;

    int selected_min_path_hop_count = 0;
    int selected_VLB_path_hop_count = 0;

    //int chosen; // 0 for min, 1 for non-min     

    int min_multiplier, vlb_multiplier;


    //src_group and dst_group are only needed here for stat collection.
    // int src_group = ((f->src) / g_p ) / g_a; 
    // int dst_group = ((f->dest) / g_p ) / g_a; 
    
    //go through the min paths and select the one with the lowest Q length
    if (flag){
        cout << "min paths q len:" << endl;
    }
    for(ii = 0; ii< no_of_min_paths_to_consider; ii++){
        q_len = find_port_queue_len_to_node(r, paths[ii][0], paths[ii][1]);
        if (flag){
            cout << "path " << ii << " q_len: " << q_len << endl;
        }
        if (q_len < min_shortest_path_weight){
            selected_min_path_id = ii;
            min_shortest_path_weight = q_len;
            selected_min_path_hop_count = paths[ii].size()-1;
        }
    }
    
    if (flag){
        cout << "non-min paths q len:" << endl;
    }    
    //go through the non-min paths and select the one with the lowest Q length
    for(ii = no_of_min_paths_to_consider; ii < (no_of_min_paths_to_consider + no_of_VLB_paths_to_consider); ii++){
        q_len = find_port_queue_len_to_node(r, paths[ii][0], paths[ii][1]);
        if (flag){
            cout << "path " << ii << " q_len: " << q_len << endl;
        }
        if (q_len < min_VLB_path_weight){
            selected_VLB_path_id = ii;
            min_VLB_path_weight = q_len;
            selected_VLB_path_hop_count = paths[ii].size()-1;
        }
    }
    
    
    if (g_ugal_multiply_mode == "one_vs_two"){
        min_multiplier = 1;
        vlb_multiplier = 2;
    }else if(g_ugal_multiply_mode == "pathlen_based"){
        min_multiplier = selected_min_path_hop_count;
        vlb_multiplier = selected_VLB_path_hop_count;
    } else{
        cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
        exit(-1);
    }

    //make comparison
    if ( (min_shortest_path_weight * min_multiplier) <= (min_VLB_path_weight * vlb_multiplier ) ){
        chosen_path_id = selected_min_path_id;
        
        //chosen  = 0;

        if (flag){
            cout << "choosing MIN path. path id: " << chosen_path_id << " pathlen: " << selected_min_path_hop_count << endl;
        }        

    }
    else{
        chosen_path_id = selected_VLB_path_id;
        
        //chosen = 1;

        /*if ((selected_VLB_path_hop_count == 4) && (chosen_tier == 4)){
            cout << "flit " << f->id << " : ";
            for(int ii = 0; ii < paths[chosen_path_id].size(); ii++){
                cout << paths[chosen_path_id][ii] << "  ";
            }            
            cout << endl;
        }*/

        if (flag){
            cout << "choosing VLB path. path id: "  << chosen_path_id << " pathlen: " << selected_VLB_path_hop_count <<  " flit id:" << f->id << endl;
        }
    }

    return chosen_path_id;
}

int make_PAR_path_choice(const Router *r, const Flit *f, int no_of_min_paths_to_consider, int no_of_VLB_paths_to_consider, std::vector< std::vector<int> > paths, int chosen_tier){
    /* 
    At this moment, we are just considering min path weight as 1
    and non-min path weight as 2.
        Update: After update, now it is being controlled by the global variable
        g_ugal_multiply_mode. Based on its value, the multipliers can be 1 vs 2
        or min_hop_count vs vlb_hop_count.
    
    The flit is passed for debugging. 

    chosen_tier is useful for stat generation in multi-tiered routing only.
    */
    
    bool flag = false;
    if (f->id == FLIT_TO_TRACK){
        flag = true;
    }
    
    int min_shortest_path_weight = 9999; //arbitrary large number
    int min_VLB_path_weight = 9999;
    
    int ii;
    int q_len;
    
    int selected_min_path_id = -1;  //dummy values. If they are not get changed then it means we have a problem.
    int selected_VLB_path_id = -1;    
    int chosen_path_id;

    int selected_min_path_hop_count = 0;
    int selected_VLB_path_hop_count = 0;

    //int chosen; // 0 for min, 1 for non-min     

    int min_multiplier, vlb_multiplier;

    int min_port = -1;
    int nmin_port = -1;

    int wmin;
    int wnmin;

    int qavg;

    //src_group and dst_group are only needed here for stat collection.
    // int src_group = ((f->src) / g_p ) / g_a; 
    // int dst_group = ((f->dest) / g_p ) / g_a; 
    
    //go through the min paths and select the one with the lowest Q length
    if (flag){
        cout << "min paths q len:" << endl;
    }
    for(ii = 0; ii< no_of_min_paths_to_consider; ii++){
        q_len = find_port_queue_len_to_node(r, paths[ii][0], paths[ii][1]);

        if (flag){
            cout << "path " << ii << " q_len: " << q_len << endl;
        }
        if (q_len < min_shortest_path_weight){
            selected_min_path_id = ii;
            min_shortest_path_weight = q_len;
            selected_min_path_hop_count = paths[ii].size()-1;
            min_port = find_port_to_node(paths[ii][0], paths[ii][1]);
        }
    }
    
    if (flag){
        cout << "non-min paths q len:" << endl;
    }    
    //go through the non-min paths and select the one with the lowest Q length
    for(ii = no_of_min_paths_to_consider; ii < (no_of_min_paths_to_consider + no_of_VLB_paths_to_consider); ii++){
        q_len = find_port_queue_len_to_node(r, paths[ii][0], paths[ii][1]);

        if (flag){
            cout << "path " << ii << " q_len: " << q_len << endl;
        }
        if (q_len < min_VLB_path_weight){
            selected_VLB_path_id = ii;
            min_VLB_path_weight = q_len;
            selected_VLB_path_hop_count = paths[ii].size()-1;
            nmin_port = find_port_to_node(paths[ii][0], paths[ii][1]);
        }
    }
    
    assert(nmin_port != -1 && min_port != -1);

    if (g_ugal_multiply_mode == "one_vs_two"){
        min_multiplier = 1;
        vlb_multiplier = 2;
    }else if(g_ugal_multiply_mode == "pathlen_based"){
        min_multiplier = selected_min_path_hop_count;
        vlb_multiplier = selected_VLB_path_hop_count;
    } else{
        cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
        exit(-1);
    }

    if(min_port>=4 && min_port<=10)
    {
        wmin = (*r->local_window)[nmin_port-4].totalFlits();
    }
    else
    {
        wmin = (*r->global_window)[min_port-11].totalFlits();
    }

    if(nmin_port>=4 && nmin_port<=10)
    {
        wnmin = (*r->local_window)[nmin_port-4].totalFlits();
    }
    else
    {
        wnmin = (*r->global_window)[min_port-11].totalFlits();
    }

    //make comparison
    bool comparison;
    if(g_routing_function == "PAR"){
        comparison = ((min_shortest_path_weight) * (min_multiplier)) <= ((min_VLB_path_weight) * vlb_multiplier);
    }
    else if(g_routing_function == "PAR_W2L"){
        comparison = ((min_shortest_path_weight-wmin) * min_multiplier) <= ((min_VLB_path_weight-wnmin) * vlb_multiplier);
    }else if(g_routing_function == "PAR_threshold"){
        comparison = ((min_shortest_path_weight) * min_multiplier) <= ((min_VLB_path_weight) * vlb_multiplier + 3);
    }else if(g_routing_function == "PAR_W2L_qavg"){
        qavg = 0;
        if(nmin_port<=10)
        {
            for(int x= 0;x<(g_a-1);x++){
                qavg += r->GetUsedCredit(x+4);
            }
            if(min_port<=10){
                qavg -= min_shortest_path_weight;
                qavg /= ((g_a)-2);
            }
            else
            {
                qavg /= ((g_a)-1);
            }
        }
        else
        {
            for(int x= 0;x<(g_h);x++){
                qavg += r->GetUsedCredit(x+11);
            }
            if(min_port<=10){
                qavg /= g_h;
            }
            else
            {
                qavg -= min_shortest_path_weight;
                qavg /= (g_h-1);
            }
        }
        comparison = ((min_shortest_path_weight-wmin) * min_multiplier) <= ((qavg-wnmin) * vlb_multiplier);
    }else if(g_routing_function == "PAR_W2L_qavg_offset"){
        qavg = 0;
        if(nmin_port<=10)
        {
            for(int x= 0;x<(g_a-1);x++){
                qavg += r->GetUsedCredit(x+4);
            }
            if(min_port<=10){
                qavg -= min_shortest_path_weight;
                qavg /= ((g_a)-2);
            }
            else
            {
                qavg /= ((g_a)-1);
            }
        }
        else
        {
            for(int x= 0;x<(g_h);x++){
                qavg += r->GetUsedCredit(x+11);
            }
            if(min_port<=10){
                qavg /= g_h;
            }
            else
            {
                qavg -= min_shortest_path_weight;
                qavg /= (g_h-1);
            }
        }
        comparison = ((min_shortest_path_weight-wmin) * min_multiplier) <= ((qavg+1-wnmin) * vlb_multiplier);
    }else{
        cout << "Error! Unsupported routing function: " << g_routing_function << " . Exiting." << endl;
        exit(-1);
    }
    if (comparison){
        // PAR vlb implementation
        if(paths[selected_min_path_id] == paths[selected_VLB_path_id]){
            // use chosen = 1 so that par won't make second choice when intm node is in the same group
            //chosen = 1;

            chosen_path_id = selected_VLB_path_id;
        }else{
            chosen_path_id = selected_min_path_id;
        
            //chosen  = 0;
        }


        if (flag){
            cout << "choosing MIN path. path id: " << chosen_path_id << " pathlen: " << selected_min_path_hop_count << endl;
        }        

    }
    else{
        chosen_path_id = selected_VLB_path_id;
        
        //chosen = 1;

        if (flag){
            cout << "choosing VLB path. path id: "  << chosen_path_id << " pathlen: " << selected_VLB_path_hop_count <<  " flit id:" << f->id << endl;
        }
    }

    return chosen_path_id;
}

int make_UGAL_G_path_choice(const Router *r, const Flit *f, int no_of_min_paths_to_consider, int no_of_VLB_paths_to_consider, std::vector< std::vector<int> > paths, int chosen_tier){
    /*
    chosen_tier is only here for some legacy stat-collection code. Not required
    at all.
    */
    
    bool flag = false;

    int min_shortest_path_weight = 9999; //arbitrary large number
    int min_VLB_path_weight = 9999;
    
    int ii, jj;
    int q_len_sum;
    
    int selected_min_path_id = -1;  //dummy values. If they are not get changed then it means we have a problem.
    int selected_VLB_path_id = -1;    
    int chosen_path_id;

    int selected_min_path_hop_count = 0;
    int selected_VLB_path_hop_count = 0;

    // int chosen;

    //src_group and dst_group are only needed here for stat collection.
    // int src_group = ((f->src) / g_p ) / g_a; 
    // int dst_group = ((f->dest) / g_p ) / g_a; 


    //go through the min paths and select the one with the lowest Q length sum
    if (flag){
        cout << "min paths q len:" << endl;
    }
    for(ii = 0; ii< no_of_min_paths_to_consider; ii++){
        q_len_sum = 0;
        
        for(jj = 0; jj < static_cast<int>(paths[ii].size()) - 1; jj++){
            q_len_sum  += find_port_queue_len_to_node(all_routers[paths[ii][jj]], paths[ii][jj], paths[ii][jj+1]);
        }
        if (flag){
            cout << "path " << ii << " q_len_sum: " << q_len_sum << endl;
        }

        if (q_len_sum < min_shortest_path_weight){
            selected_min_path_id = ii;
            min_shortest_path_weight = q_len_sum;
            selected_min_path_hop_count = paths[ii].size()-1;
        }
    }

    //go through the vlb paths and select the one with the lowest Q length sum
    if (flag){
        cout << "non-min paths q len:" << endl;
    }    
    //go through the non-min paths and select the one with the lowest Q length
    for(ii = no_of_min_paths_to_consider; ii < (no_of_min_paths_to_consider + no_of_VLB_paths_to_consider); ii++){
        
        q_len_sum = 0;
        for(jj = 0; jj < static_cast<int>(paths[ii].size()) - 1; jj++){
            q_len_sum  += find_port_queue_len_to_node(all_routers[paths[ii][jj]], paths[ii][jj], paths[ii][jj+1]);
        }

        if (flag){
            cout << "path " << ii << " q_len_sum: " << q_len_sum << endl;
        }

        if (q_len_sum < min_VLB_path_weight){
            selected_VLB_path_id = ii;
            min_VLB_path_weight = q_len_sum;
            selected_VLB_path_hop_count = paths[ii].size()-1;
        }
    }
    


    //cout<< "" << r->GetBufferOccupancy(12)<<endl;
    //make comparison
    if ( min_shortest_path_weight  <= min_VLB_path_weight ){
        chosen_path_id = selected_min_path_id;
        
        // chosen  = 0;

        if (flag){
            cout << "choosing MIN path. path id: " << chosen_path_id << " pathlen: " << selected_min_path_hop_count << endl;
        }        

    }
    else{
        chosen_path_id = selected_VLB_path_id;
        
        // chosen = 1;

        if (flag){
            cout << "choosing VLB path. path id: "  << chosen_path_id << " pathlen: " << selected_VLB_path_hop_count<< endl;
        }
    }

    return chosen_path_id;

}

int find_port_queue_len_to_node(const Router *r, int current_router, int next_router){
    //first find the port connected to the next_router
    
    /*
    Issue: 
    Though unlikely, but theoretically it is possible for some arrangements that
    some nodes will have multiple links between them. In that case how do we 
    take Q len or select a node?
    Well, the situation is not unlike SlimFly b/w allocation scheme.
    So we can just do the same and take the average of the Q_lens.
    While forwarding a node, we can select a Q randomly.     
    */
    
    auto port_range = g_port_map[std::make_pair(current_router, next_router)];
    
    //then check its Q_length
    int port_id;
    
    int queue_length = 0;
    int count = 0;
        
    for (port_id = port_range.first; port_id <= port_range.second; port_id++) {
        //port_range is a closed range
        //if(r->GetUsedCredit(port_id)>256) cout<< "GetUsedCredit: " <<  r->GetUsedCredit(port_id) << endl;
        queue_length += r->GetUsedCredit(port_id);

        count += 1;
    }
    
    queue_length = queue_length / count; 
        /* 
        //        This can result in some loss of fraction. 
        //        A more perfect way is probably to have it as a float. May be later. 
        */                             
    
    return queue_length;
}

int dragonfly_port(int rID, int source, int dest){
    // the out_port 
    int out_port = -2;// at the destination router

    // the information of dest
    int dst_PE = dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = source;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);
    
    // the information of the current router
    int grp_ID = int(rID / g_a); 

    int src_imdt_router;
    int dst_imdt_router;

    // if the source and the destination is in the same group
    if (dst_grp_ID == src_grp_ID) {
        // the out_port is the port to the destination router
        if(rID == dst_router){
            //out_port = dst_PE % g_p;
        }
        else{
            out_port = g_port_map[std::make_pair(rID, dst_router)].first;
        }
    } else {// if the source and the destination is in different group
        // src_imdt_router & dst_imdt_router
        src_imdt_router = g_inter_group_links[src_grp_ID][dst_grp_ID][0].first;
        dst_imdt_router = g_inter_group_links[src_grp_ID][dst_grp_ID][0].second;
        // if the current router is in the source group
        if( grp_ID == src_grp_ID) {
            if(src_imdt_router == rID) {// if the current router is the src_imdt_router
                out_port = g_port_map[std::make_pair(rID, dst_imdt_router)].first;
            } else {
                out_port = g_port_map[std::make_pair(rID, src_imdt_router)].first;
            }
        } else {
            if(dst_router == rID) {// if the current router is the src_imdt_router
                //out_port = dst_PE % g_p;
            } else {
                out_port = g_port_map[std::make_pair(rID, dst_router)].first;
            }
        }
    }

    return out_port;
}

int dragonfly_port_by_router(int rID, int src_router, int dst_router){
    // the out_port 
    int out_port = -2;// at the destination router

    // the information of dest
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_grp_ID = int(src_router/g_a);
    
    // the information of the current router
    int grp_ID = int(rID / g_a); 

    int src_imdt_router;
    int dst_imdt_router;

    // if the source and the destination is in the same group
    if (dst_grp_ID == src_grp_ID) {
        // the out_port is the port to the destination router
        if(rID == dst_router){
            //out_port = dst_PE % g_p;
        }
        else{
            out_port = g_port_map[std::make_pair(rID, dst_router)].first;
        }
    } else {// if the source and the destination is in different group
        // src_imdt_router & dst_imdt_router
        src_imdt_router = g_inter_group_links[src_grp_ID][dst_grp_ID][0].first;
        dst_imdt_router = g_inter_group_links[src_grp_ID][dst_grp_ID][0].second;
        // if the current router is in the source group
        if( grp_ID == src_grp_ID) {
            if(src_imdt_router == rID) {// if the current router is the src_imdt_router
                out_port = g_port_map[std::make_pair(rID, dst_imdt_router)].first;
            } else {
                out_port = g_port_map[std::make_pair(rID, src_imdt_router)].first;
            }
        } else {
            if(dst_router == rID) {// if the current router is the src_imdt_router
                //out_port = dst_PE % g_p;
            } else {
                out_port = g_port_map[std::make_pair(rID, dst_router)].first;
            }
        }
    }

    return out_port;
}

int dragonfly_port_by_group(int src_router, int dst_grp_id){
    
    // inter-group traffic
    assert(src_router/g_a != dst_grp_id);
    // the out_port 
    int out_port = -2;// at the destination router

    // the information of dest
    int dst_grp_ID = dst_grp_id;

    // the information of src
    int src_grp_ID = int(src_router/g_a);

    int src_imdt_router;
    // int dst_imdt_router;

    // src_imdt_router & dst_imdt_router
    src_imdt_router = g_inter_group_links[src_grp_ID][dst_grp_ID][0].first;
    // dst_imdt_router = g_inter_group_links[src_grp_ID][dst_grp_ID][0].second;


    if(src_imdt_router == src_router) {// if the current router is the src_imdt_router
        out_port = -1;
    } else {
        out_port = g_port_map[std::make_pair(src_router, src_imdt_router)].first;
    }

    return out_port;
}

std::vector<int> get_global_neighbor_groups(int router_id) {
    int my_group    = router_id / g_a;      // 路由器所属组号
    int intra_index = router_id % g_a;      // 组内编号 [0..g_a-1]

    std::vector<int> groups;
    // 遍历该路由器负责的全局链路中间组号区间
    for (int g = intra_index * g_h; g < (intra_index + 1) * g_h; ++g) {
        if (g < my_group) {
            // 如果中间组号小于本组号，直接加入 g
            groups.push_back(g);
        } else {
            // 如果中间组号 >= 本组号，则跳过本组，实际连接 g+1
            groups.push_back(g + 1);
        }
    }

    return groups;
}

void find_donmin_path(int src_router, int dst_router, std::vector<std::pair<int,int>> &pathset_donmin){
    // inter-group traffic
    
    assert(src_router/g_a != dst_router/g_a);

    auto inter_groups = get_global_neighbor_groups(dst_router);
    pathset_donmin.clear();
    // std::cout << "Router " << dst_router << " connects to groups: ";
    // for(int g : inter_groups){
    //     std::cout << g << " ";
    // }
    // std::cout << std::endl;

    for (int inter_group : inter_groups) {
        if(src_router/g_a == inter_group){
            continue;
        }
        // 本地输出端口：src_router -> inter_group
        int local_port = dragonfly_port_by_group(src_router, inter_group);
        if(local_port==-1){
            continue;
        }

        // 下一个路由器
        int next_router = find_next_router(src_router, local_port);
        int imdt_router = inter_group * g_a;
        // 全局输出端口：next_router -> dst_router
        int global_port = dragonfly_port_by_router(next_router, next_router, imdt_router);
        // 按 (路由器 ID, 输出端口) 的格式追加到路径集合
        pathset_donmin.push_back({local_port, global_port});
        
    }

}

void cmin_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject )
{
    outputs->Clear( );

    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    if(rID == dst_router){
        //f->c_arrive = 1;
        //out_vc = RandomInt(gNumVCs-1);
        out_vc = f->c_vc;
        //out_vc = 1;
        out_port = f->c_port;
    }
    else if (f->c_hop_count == 0){   //source router traffic  using min routing to record

        out_port = dragonfly_port(rID, src_PE, dst_PE);
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->c_hop_count += 1;

        // save the previous router
        f->c_prev = rID;

    }
    else if (grp_ID != src_grp_ID && grp_ID != dst_grp_ID &&  f->c_direct == -1){   //source router traffic  using min routing to record

        out_port = dragonfly_port_by_router(rID, rID, dst_router);
        
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->c_hop_count;
        }
        else{
            prev_router = f->c_prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }
        
        //increase hop_count
        f->c_hop_count += 1;

        // no means
        f->c_direct = 2;

        // save the previous router
        f->c_prev = rID;
    
    }else{  
        //traffic from other routers, record the using routing algorithm choice 
        out_port = f->c_port;
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->c_hop_count;
        }
        else{
            prev_router = f->c_prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        //increase hop_count
        f->c_hop_count += 1;
        
        // save the previous router
        f->c_prev = rID;
    }

    outputs->AddRange( out_port, out_vc, out_vc );
}

void min_dragonflynew( const Router *r, const Flit *f, int in_channel, 
		       OutputSet *outputs, bool inject )
{
    if(inject) {
        outputs->Clear( );
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1,inject_vc, inject_vc);
        return;
    }
    outputs->Clear( );

    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    //int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    // int src_router = int(src_PE / g_p);
    //int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    //int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    if(rID == dst_router){

        out_vc = RandomInt(gNumVCs-1);
        //out_vc = 1;
        out_port = dst_PE % g_p;

    }
    else if (f->hop_count == 0){   //source router

        out_port = dragonfly_port(rID, src_PE, dst_PE);

        f->minimal = 1;
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;
    
    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        out_port = dragonfly_port(rID, src_PE, dst_PE);
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        //increase hop_count
        f->hop_count += 1;
        
        // save the previous router
        f->prev = rID;
    }

    // TODO:for fail_links, NEED TO USE OR DELETE?
    // if(r->IsFaultyOutput(out_port)){
    //     f->failed = true;
    // }

    outputs->AddRange( out_port, out_vc, out_vc );
}

// select the imdt node in vlb routing
int select_vlb_node(const Flit *f, int src_router, int dst_router, bool with_src_dst)
{
    int src_group;
    int dst_group; 
    int imdt_node;

    src_group = src_router / g_a;
    dst_group = dst_router / g_a;

    if (src_group == dst_group){
        // src_group == dst_group, that is to say,  src_router and dst_router are in the same group
        // so we need to select the imdt node in the group
        imdt_node = select_vlb_node_inside_group(src_router, dst_router, with_src_dst);
    }
    else{
        // Other cases need to be selected in the global routers
        imdt_node = select_vlb_node_all_group(src_router, dst_router, with_src_dst);
    }

    return imdt_node;
}

// select imdt_node when src_group == dst_group
int select_vlb_node_inside_group(int src_router, int dst_router, bool with_src_dst)
{
    int src_group = src_router / g_a;

    if (src_group != (dst_router / g_a)){
        cout << "Error in calling select_vlb_path_inside_group()" << endl;
        return -1; //error
    }
    int imdt_router = src_group * g_a + RandomInt(g_a - 1);

    // select the imdt router from other router
    if(!with_src_dst){
        while ((imdt_router == src_router) || (imdt_router == dst_router)){
            imdt_router = src_group * g_a + RandomInt(g_a - 1);
        } 
    }

    return imdt_router;
}

// select imdt_node from all groups
int select_vlb_node_all_group(int src_router, int dst_router, bool with_src_dst)
{
    int imdt_node, imdt_group;
    
    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;

    imdt_node = RandomInt(g_N - 1); //RandomInt gets a number in the range[0,max], inclusive.
    imdt_group = imdt_node / g_a;
    
    // select the imdt node from other group
    if(!with_src_dst){
        while((imdt_group == src_group) || (imdt_group == dst_group)){
            imdt_node = RandomInt(g_N - 1);
            imdt_group = imdt_node / g_a;
        }
    }

    return imdt_node;
}

void vlb_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){
    
    assert(gNumVCs==4);

    if(inject) {
        outputs->Clear( );
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
        return;
    }
        
    outputs -> Clear();
    
    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    //int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    bool with_src_dst = true;

    if(rID == dst_router){// flit from PEs
        out_vc = RandomInt(gNumVCs-1);
        //out_vc = 3;
        out_port = dst_PE % g_p;
    }
    else if (f->hop_count == 0){   //source router
        // select the imdt node
        int temp = select_vlb_node(f, src_router, dst_router, with_src_dst);
        // get the group ID of the imdt node
        int temp_group = temp / g_a;

        if(src_grp_ID == dst_grp_ID){
            if(temp == src_router || temp == dst_router)
            {   // when grp_ID == dst_grp_ID and temp == rID or temp == dst_router routing is min
                out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
                f->minimal = 1;
            }else{
                out_port = dragonfly_port_by_router(rID, src_router, temp);// vlb
                f->minimal = 0;
                f->intm = temp;
                f->ph = 0;
            }
        }else {
            if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
            // if the imdt node is in the same group as the current router or the destination router, min
                out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
                f->minimal = 1;
            }else{
                out_port = dragonfly_port_by_router(rID, src_router, temp); // vlb
                f->minimal = 0;
                f->intm = temp;
                f->ph = 0;
            }
        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;

        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else{
        
        if(rID == f->intm){
        // Transition to Phase 1
            f->ph = 1;
        }
        if(f->minimal == 1){
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }

        if(f->minimal == 0){
            //cout << f->minimal <<endl;
            assert( f->ph != -1);
            if(f->ph == 0)
            {   // src -> imdt ph == 0
                out_port = dragonfly_port_by_router(rID, src_router, f->intm);
            }
            else
            {   // imdt -> dst ph == 1 
                out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
            }
        }

        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        //increase hop_count
        f->hop_count += 1;
        
        // save the previous router
        f->prev = rID;
    }
    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
    
}

void UGAL_L_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){

    bool flag = false;

    if(inject) {

        outputs->Clear( ); 
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        return;
    }
    
    outputs -> Clear();
    
    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    //int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    bool with_src_dst = true;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(rID == dst_router){
        out_vc = RandomInt(gNumVCs-1);
        //out_vc = 3;
        out_port = dst_PE % g_p;
    }
    else if (f->hop_count == 0){   //source router

        // select the min or vlb routing in ugal
        int routing_min_nmin = -1;

        // the min routing port and the nmin routing port
        int min_port, nmin_port;

        // the min routing hop count and the nmin routing hop count
        int min_queue_size, nmin_queue_size;
        int min_hopcnt, nmin_hopcnt;
        int min_multiplier, vlb_multiplier;

        // set the min_ and nmin_multiplier
        if (g_ugal_multiply_mode == "one_vs_two"){
            min_multiplier = 1;
            vlb_multiplier = 2;
        }else if(g_ugal_multiply_mode == "pathlen_based"){
            min_multiplier = min_hopcnt;
            vlb_multiplier = nmin_hopcnt;
        } else{
            cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
            exit(-1);
        }

        // select the imdt node
        int temp = select_vlb_node(f, src_router, dst_router, with_src_dst);
        // get the group ID of the imdt node
        int temp_group = temp / g_a;
        
        if(src_grp_ID == dst_grp_ID){
            if(temp == src_router || temp == dst_router)
            {   
                f->minimal = 1;
            }
        }else {
            if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
                f->minimal = 1;
            }
        }

        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }else{
            min_port = dragonfly_port_by_router(rID, src_router, dst_router);
            nmin_port = dragonfly_port_by_router(rID, src_router, temp);
            min_queue_size = r->GetUsedCredit(min_port);
            nmin_queue_size = r->GetUsedCredit(nmin_port);
            //cout << "min_queue_size: "<< min_queue_size<<  ", nmin_queue_size: "<<nmin_queue_size<<endl;
            routing_min_nmin = (min_queue_size * min_multiplier) <= (nmin_queue_size * vlb_multiplier);
            if(routing_min_nmin == 1){ // min
                out_port = min_port;
                f->minimal = 1;
            }else{ // vlb
                out_port = nmin_port;
                f->intm = temp;
                f->ph = 0;
                f->minimal = 0;
            }
        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }
        else{
            assert(f->ph != -1 && f->minimal == 0);
            if(rID == f->intm){
                // Transition to Phase 1
                f->ph = 1;
            }
            if(f->ph == 0)
            {   // src -> imdt ph == 0
                out_port = dragonfly_port_by_router(rID, src_router, f->intm);
            }
            else
            {   // imdt -> dst ph == 1 
                out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
            }
        }
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
}

void UGAL_LE_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){

    bool flag = false;

    if(inject) {

        outputs->Clear( ); 
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        return;
    }
    
    outputs -> Clear();
    
    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    //int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    bool with_src_dst = true;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(rID == dst_router){
        out_vc = RandomInt(gNumVCs-1);
        //out_vc = 3;
        out_port = dst_PE % g_p;
    }
    else if (f->hop_count == 0){   //source router

        // select the min or vlb routing in ugal
        int routing_min_nmin = -1;

        // the min routing port and the nmin routing port
        int min_port, nmin_port;

        // the min routing hop count and the nmin routing hop count
        int min_queue_size, nmin_queue_size;
        int min_hopcnt, nmin_hopcnt;
        int min_multiplier, vlb_multiplier;

        // set the min_ and nmin_multiplier
        if (g_ugal_multiply_mode == "one_vs_two"){
            min_multiplier = 1;
            vlb_multiplier = 2;
        }else if(g_ugal_multiply_mode == "pathlen_based"){
            min_multiplier = min_hopcnt;
            vlb_multiplier = nmin_hopcnt;
        } else{
            cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
            exit(-1);
        }

        // select the imdt node
        int temp = select_vlb_node(f, src_router, dst_router, with_src_dst);
        // get the group ID of the imdt node
        int temp_group = temp / g_a;
        
        if(src_grp_ID == dst_grp_ID){
            if(temp == src_router || temp == dst_router)
            {   
                f->minimal = 1;
            }
        }else {
            if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
                f->minimal = 1;
            }
        }

        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }else{
            min_port = dragonfly_port_by_router(rID, src_router, dst_router);
            nmin_port = dragonfly_port_by_router(rID, src_router, temp);
            min_queue_size = r->GetUsedCredit(min_port);
            nmin_queue_size = r->GetUsedCredit(nmin_port);

            int min_next_router = find_next_router(rID, min_port);
            int global_out_port = dragonfly_port_by_router(min_next_router, src_router, dst_router);

            int vlb_latency = nmin_queue_size * vlb_multiplier;
            // int vlb_next_router = find_next_router(rID, nmin_port);
            // int vlb_global_out_port = dragonfly_port_by_router(vlb_next_router, src_router, temp);
            int vlb_grp_ID = temp / g_a;

            if(nmin_port >= (3*g_p -1) && nmin_port < (4*g_p -1)){
                
            }else{
                vlb_latency = (nmin_queue_size + nmin_queue_size * MAX((r->GetContentionFactor(vlb_grp_ID) - 1), 0))*vlb_multiplier;
            }

            //R has a global link connecting to GD
            if((min_port >= (3*g_p -1) && min_port < (4*g_p -1)) || global_out_port < g_p){
                //cout << "min_queue_size: "<< min_queue_size<<  ", nmin_queue_size: "<<nmin_queue_size<<endl;
                routing_min_nmin = (min_queue_size * min_multiplier) <= vlb_latency;
                if(routing_min_nmin == 1){ // min
                    out_port = min_port;
                    f->minimal = 1;
                }else{ // vlb
                    out_port = nmin_port;
                    f->intm = temp;
                    f->ph = 0;
                    f->minimal = 0;
                }
            }else{
            // use UGAL_LE to make the choice
                //cout << "min_queue_size: "<< min_queue_size<<  ", nmin_queue_size: "<<nmin_queue_size<<endl;
                assert(min_port >= (g_p) && min_port < (3*g_p -1));
                assert(global_out_port >= (3*g_p -1) && global_out_port < (4*g_p -1));

                routing_min_nmin = (min_queue_size * min_multiplier + min_queue_size * MAX(r->GetContentionFactor(dst_grp_ID) - 1, 0)) <= vlb_latency;
                if(routing_min_nmin == 1){ // min
                    out_port = min_port;
                    f->minimal = 1;
                }else{ // vlb
                    out_port = nmin_port;
                    f->intm = temp;
                    f->ph = 0;
                    f->minimal = 0;
                }
            }

        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }
        else{
            assert(f->ph != -1 && f->minimal == 0);
            if(rID == f->intm){
                // Transition to Phase 1
                f->ph = 1;
            }
            if(f->ph == 0)
            {   // src -> imdt ph == 0
                out_port = dragonfly_port_by_router(rID, src_router, f->intm);
            }
            else
            {   // imdt -> dst ph == 1 
                out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
            }
        }
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
}

void UGAL_LEW_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){

    bool flag = false;

    if(inject) {

        outputs->Clear( ); 
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        return;
    }
    
    outputs -> Clear();
    
    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    //int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    bool with_src_dst = true;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(rID == dst_router){
        out_vc = RandomInt(gNumVCs-1);
        //out_vc = 3;
        out_port = dst_PE % g_p;
    }
    else if (f->hop_count == 0){   //source router

        // select the min or vlb routing in ugal
        int routing_min_nmin = -1;

        // the min routing port and the nmin routing port
        int min_port, nmin_port;

        // the min routing hop count and the nmin routing hop count
        int min_queue_size, nmin_queue_size;
        int min_hopcnt, nmin_hopcnt;
        int min_multiplier, vlb_multiplier;

        // set the min_ and nmin_multiplier
        if (g_ugal_multiply_mode == "one_vs_two"){
            min_multiplier = 1;
            vlb_multiplier = 2;
        }else if(g_ugal_multiply_mode == "pathlen_based"){
            min_multiplier = min_hopcnt;
            vlb_multiplier = nmin_hopcnt;
        } else{
            cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
            exit(-1);
        }

        // select the imdt node
        int temp = select_vlb_node(f, src_router, dst_router, with_src_dst);
        // get the group ID of the imdt node
        int temp_group = temp / g_a;
        
        if(src_grp_ID == dst_grp_ID){
            if(temp == src_router || temp == dst_router)
            {   
                f->minimal = 1;
            }
        }else {
            if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
                f->minimal = 1;
            }
        }

        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }else{
            min_port = dragonfly_port_by_router(rID, src_router, dst_router);
            nmin_port = dragonfly_port_by_router(rID, src_router, temp);
            min_queue_size = r->GetUsedCredit(min_port);
            nmin_queue_size = r->GetUsedCredit(nmin_port);

            int min_next_router = find_next_router(rID, min_port);
            int global_out_port = dragonfly_port_by_router(min_next_router, src_router, dst_router);

            int vlb_latency = nmin_queue_size * vlb_multiplier;
            // int vlb_next_router = find_next_router(rID, nmin_port);
            // int vlb_global_out_port = dragonfly_port_by_router(vlb_next_router, src_router, temp);
            int vlb_grp_ID = temp / g_a;

            if(nmin_port >= (3*g_p -1) && nmin_port < (4*g_p -1)){
                
            }else{
                vlb_latency = (nmin_queue_size + nmin_queue_size * MAX((r->GetContentionFactor(vlb_grp_ID) - 1), 0))*vlb_multiplier;
            }

            //R has a global link connecting to GD
            if((min_port >= (3*g_p -1) && min_port < (4*g_p -1)) || global_out_port < g_p){
                //cout << "min_queue_size: "<< min_queue_size<<  ", nmin_queue_size: "<<nmin_queue_size<<endl;
                routing_min_nmin = (min_queue_size * min_multiplier) <= vlb_latency;
                if(routing_min_nmin == 1){ // min
                    out_port = min_port;
                    f->minimal = 1;
                }else{ // vlb
                    out_port = nmin_port;
                    f->intm = temp;
                    f->ph = 0;
                    f->minimal = 0;
                }
            }else{
            // use UGAL_LE to make the choice
                //cout << "min_queue_size: "<< min_queue_size<<  ", nmin_queue_size: "<<nmin_queue_size<<endl;
                assert(min_port >= (g_p) && min_port < (3*g_p -1));
                assert(global_out_port >= (3*g_p -1) && global_out_port < (4*g_p -1));

                routing_min_nmin = (min_queue_size * min_multiplier + min_queue_size * MAX(r->GetContentionFactor(dst_grp_ID) - 1, 0)) <= vlb_latency;
                if(routing_min_nmin == 1){ // min
                    out_port = min_port;
                    f->minimal = 1;
                }else{ // vlb
                    out_port = nmin_port;
                    f->intm = temp;
                    f->ph = 0;
                    f->minimal = 0;
                }
            }

        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }
        else{
            assert(f->ph != -1 && f->minimal == 0);
            if(rID == f->intm){
                // Transition to Phase 1
                f->ph = 1;
            }
            if(f->ph == 0)
            {   // src -> imdt ph == 0
                out_port = dragonfly_port_by_router(rID, src_router, f->intm);
            }
            else
            {   // imdt -> dst ph == 1 
                out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
            }
        }
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
}

int dragonflynew_hopcnt_min(int src_router, int dst_router)
{
    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;


    int hopcnt = 0;

    if(src_router == dst_router){
        hopcnt = 0;
    }
    else
    {   
        if(src_group == dst_group){
            hopcnt = 1;
        }else{
            int src_imdt_router = g_inter_group_links[src_group][dst_group][0].first;
            int dst_imdt_router = g_inter_group_links[src_group][dst_group][0].second;
            if(src_router == src_imdt_router && dst_router == dst_imdt_router){
                hopcnt = 1;
            }else if(src_router == src_imdt_router || dst_router == dst_imdt_router){
                hopcnt = 2;
            }else{
                hopcnt = 3;
            }
        }

    }

    return hopcnt;
}

int dragonflynew_hopcnt_nmin(int src_router, int dst_router, int imdt)
{
    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;
    int imdt_group = imdt/ g_a;

    // in this function, imdt != src_group and imdt != dst_group



    int hopcnt = 0;
    int hopcnt0 = 0;
    int hopcnt1 = 0;

    if(src_router == dst_router){
        hopcnt = 0;
    }
    else if(imdt != -1)// vlb routing 
    {   
        if(src_group == dst_group){// src_group and dst_group is in one group
            hopcnt = 2;
        }else{// in different groups
            int src_imdt_router_ph0 = g_inter_group_links[src_group][imdt_group][0].first;
            int dst_imdt_router_ph0 = g_inter_group_links[src_group][imdt_group][0].second;

            int src_imdt_router_ph1 = g_inter_group_links[imdt_group][dst_group][0].first;
            int dst_imdt_router_ph1 = g_inter_group_links[imdt_group][dst_group][0].second;
            if(src_router == src_imdt_router_ph0 && imdt == dst_imdt_router_ph0){
                hopcnt0 = 1;
            }else if(src_router == src_imdt_router_ph0 || imdt == dst_imdt_router_ph0){
                hopcnt0 = 2;
            }else{
                hopcnt0 = 3;
            }

            if(imdt == src_imdt_router_ph1 && dst_router == dst_imdt_router_ph1){
                hopcnt0 = 1;
            }else if(imdt == src_imdt_router_ph1 || dst_router == dst_imdt_router_ph1){
                hopcnt0 = 2;
            }else{
                hopcnt0 = 3;
            }
            hopcnt = hopcnt0 + hopcnt1;
        }

    }

    return hopcnt;
}

void UGAL_G_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){

    bool flag = false;

    if(inject) {

        outputs->Clear( ); 
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        return;
    }
    
    outputs -> Clear();
    
    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    // int grp_ID = int(rID / g_a); 

    // int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    bool with_src_dst = true;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(rID == dst_router){
        out_vc = RandomInt(gNumVCs-1);
        //out_vc = 3;
        out_port = dst_PE % g_p;
    }
    else if (f->hop_count == 0){   //source router

        // select the min or vlb routing in ugal
        int routing_min_nmin = -1;

        // the min routing port and the nmin routing port
        int min_port, nmin_port;

        // the min routing hop count and the nmin routing hop count
        // int min_queue_size, nmin_queue_size;
        // int min_hopcnt, nmin_hopcnt;
        // int min_multiplier, vlb_multiplier;

        // set the min_ and nmin_multiplier
        // if (g_ugal_multiply_mode == "one_vs_two"){
        //     min_multiplier = 1;
        //     vlb_multiplier = 2;
        // }else if(g_ugal_multiply_mode == "pathlen_based"){
        //     min_multiplier = min_hopcnt;
        //     vlb_multiplier = nmin_hopcnt;
        // } else{
        //     cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
        //     exit(-1);
        // }

        // select the imdt node
        int temp = select_vlb_node(f, src_router, dst_router, with_src_dst);
        // get the group ID of the imdt node
        int temp_group = temp / g_a;
        
        if(src_grp_ID == dst_grp_ID){
            if(temp == src_router || temp == dst_router)
            {   
                f->minimal = 1;
            }
        }else {
            if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
                f->minimal = 1;
            }
        }

        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }else
        {   
            min_port = dragonfly_port_by_router(rID, src_router, dst_router);
            nmin_port = dragonfly_port_by_router(rID, src_router, temp);
            routing_min_nmin = make_UGAL_G_choice(rID, src_router, dst_router, temp);
            if(routing_min_nmin == 1)
            { // min
                out_port = min_port;
                f->minimal = 1;
            }else
            { // vlb
                out_port = nmin_port;
                f->intm = temp;
                f->ph = 0;
                f->minimal = 0;
            }
        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else{  //neither src nor dst router. Packet in flight.
        //get current hop count 
        
        //get port to the next hop node
        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }
        else{
            assert(f->ph != -1 && f->minimal == 0);
            if(rID == f->intm){
                // Transition to Phase 1
                f->ph = 1;
            }
            if(f->ph == 0)
            {   // src -> imdt ph == 0
                out_port = dragonfly_port_by_router(rID, src_router, f->intm);
            }
            else
            {   // imdt -> dst ph == 1 
                out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
            }
        }
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
}

int make_UGAL_G_choice(int rID, int src_router, int dst_router, int imdt)
{
    std::vector<int> pathVector_min;
    std::vector<int> pathVector_nmin;

    int min_queue_size_sum = 0;
    int nmin_queue_size_sum = 0;

    // int min_port, nmin_port;
    // int src_group = src_router/g_a;
    // int dst_group = dst_router/g_a;

    dragonflynew_path_min(rID, src_router, dst_router, pathVector_min);
    dragonflynew_path_nmin(rID, src_router, dst_router, imdt, pathVector_nmin);

    for(int i = 0; i < static_cast<int>(pathVector_min.size()) - 1; i++){
        min_queue_size_sum  += find_port_queue_len_to_node(all_routers[pathVector_min[i]], pathVector_min[i], pathVector_min[i+1]);
    }
    for(int i = 0; i < static_cast<int>(pathVector_nmin.size()) - 1; i++){
        nmin_queue_size_sum  += find_port_queue_len_to_node(all_routers[pathVector_nmin[i]], pathVector_nmin[i], pathVector_nmin[i+1]);
    }

    if(min_queue_size_sum <= nmin_queue_size_sum )
    {
        return 1;//min
    }
    else
    {
        return 0;//nmin
    }
}

int dragonflynew_path_min(int rID, int src_router, int dst_router, std::vector<int> & pathVector){

    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;
    int link_to_select;
    std::pair<int,int> selected_global_link;

    //case 0: src and dst are in the same group.
    if(src_group == dst_group){
        pathVector = {src_router, dst_router};
    }
    //case 1: src and dst are in different groups
    else
    {
        if (g_inter_group_links[src_group][dst_group].size() == 0){
            cout << "no paths found between router pairs " << src_router << " and " << dst_router << endl; 
            return -1;
        }
        link_to_select = RandomInt(g_inter_group_links[src_group][dst_group].size() - 1); 
        selected_global_link = g_inter_group_links[src_group][dst_group][link_to_select];
        
        if ((src_router == selected_global_link.first) && (dst_router == selected_global_link.second)){
            pathVector = {src_router, dst_router};
        }
        else if (src_router == selected_global_link.first){
            pathVector = {src_router, selected_global_link.second, dst_router};
        }
        else if (dst_router == selected_global_link.second){
            pathVector = {src_router, selected_global_link.first, dst_router};
        }
        else{
            pathVector = {src_router, selected_global_link.first, selected_global_link.second, dst_router};
        }   
    }

    return 1;
}

int dragonflynew_path_nmin(int rID, int src_router, int dst_router, int imdt, std::vector<int> & pathVector){
    
    int src_group = src_router / g_a;
    int dst_group = dst_router / g_a;

    std::vector<int> first_half_pathVector;
    std::vector<int> second_half_pathVector;

    //case 0: src and dst are in the same group.
    if (src_group == dst_group){
        assert(imdt != src_router && imdt != dst_router);
        pathVector = {src_router, imdt, dst_router};
    }else{
        dragonflynew_path_min(rID, src_router, imdt, first_half_pathVector);
        dragonflynew_path_min(rID, imdt, dst_router, second_half_pathVector);

        //join the two vectors
        pathVector.reserve(first_half_pathVector.size() + second_half_pathVector.size());
        pathVector.insert(pathVector.end(), first_half_pathVector.begin(), first_half_pathVector.end());
        pathVector.insert(pathVector.end(), second_half_pathVector.begin() + 1, second_half_pathVector.end());
    }
    return 1;
}

void PAR_dragonflynew( const Router *r, const Flit *f, int in_channel, OutputSet *outputs, bool inject){

    bool flag = false;

    if(inject) {

        outputs->Clear( ); 
        int inject_vc= RandomInt(gNumVCs-2);
        outputs->AddRange(-1, inject_vc, inject_vc);
          
        return;
    }
    
    outputs -> Clear();
    
    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;

    bool with_src_dst = true;
    
    //Then check if it is the destination router. 
    //If yes, then find the port to the destination PE.
    if(rID == dst_router){
        out_vc = RandomInt(gNumVCs-2);
        //out_vc = 4;
        out_port = dst_PE % g_p;
    }
    else if (f->hop_count == 0){   //source router

        // select the min or vlb routing in ugal
        int routing_min_nmin = -1;

        // the min routing port and the nmin routing port
        int min_port, nmin_port;

        // the min routing hop count and the nmin routing hop count
        int min_queue_size, nmin_queue_size;
        int min_hopcnt, nmin_hopcnt;
        int min_multiplier, vlb_multiplier;

        // select the imdt node
        int temp = select_vlb_node(f, src_router, dst_router, with_src_dst);
        // get the group ID of the imdt node
        int temp_group = temp / g_a;
        f->intm = temp;
        
        // if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
        //     f->minimal = 1;
        // }

        if(src_grp_ID == dst_grp_ID){
            if(temp == src_router || temp == dst_router)
            {   
                f->minimal = 1;
            }
        }else {
            if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
                f->minimal = 1;
            }
        }

        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
            f->PAR_need_to_revaluate = true;// par
        }else{
            min_hopcnt = dragonflynew_hopcnt_min(src_router, dst_router);
            nmin_hopcnt = dragonflynew_hopcnt_nmin(src_router, dst_router, temp);
            min_port = dragonfly_port_by_router(rID, src_router, dst_router);
            nmin_port = dragonfly_port_by_router(rID, src_router, temp);
            min_queue_size = r->GetUsedCredit(min_port);
            nmin_queue_size = r->GetUsedCredit(nmin_port);

            // set the min_ and nmin_multiplier
            if (g_ugal_multiply_mode == "one_vs_two"){
                min_multiplier = 1;
                vlb_multiplier = 2;
            }else if(g_ugal_multiply_mode == "pathlen_based"){
                min_multiplier = min_hopcnt;
                vlb_multiplier = nmin_hopcnt;
            } else{
                cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
                exit(-1);
            }
            
            routing_min_nmin = make_PAR_choice(r, min_port, nmin_port, min_queue_size, nmin_queue_size, min_multiplier, vlb_multiplier);

            if(routing_min_nmin == 1){ // min
                out_port = min_port;
                f->minimal = 1;
                f->PAR_need_to_revaluate = true;// par
            }else{ // vlb
                out_port = nmin_port;
                f->ph = 0;
                f->minimal = 0;
            }
        }
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else if ((f->hop_count == 1) && (f->PAR_need_to_revaluate == true)){
        
        if((rID >= src_grp_ID*g_a) && (rID < (src_grp_ID+1)*g_a)){
            // still at source group, but need to revaluate the path
            f->minimal = -1;

            // select the min or vlb routing in ugal
            int routing_min_nmin = -1;

            // the min routing port and the nmin routing port
            int min_port, nmin_port;

            // the min routing hop count and the nmin routing hop count
            int min_queue_size, nmin_queue_size;
            int min_hopcnt, nmin_hopcnt;
            int min_multiplier, vlb_multiplier;

            // select the imdt node
            // int temp = select_vlb_node(f, rID, dst_router, with_src_dst);
            // get the group ID of the imdt node
            // int temp = select_vlb_node(f, rID, dst_router, with_src_dst);
            int temp_group = f->intm / g_a;
            //f->intm = temp;
            
            // if(temp_group == src_grp_ID || temp_group == dst_grp_ID){
            //     f->minimal = 1;
            // }

            if(src_grp_ID == dst_grp_ID){
                if(f->intm == rID || f->intm == dst_router)
                {   
                    f->minimal = 1;
                }
            }else {
                if(temp_group == grp_ID || temp_group == dst_grp_ID){
                    f->minimal = 1;
                }
            }

            if(f->minimal == 1)
            {
                out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
                //f->PAR_need_to_revaluate = true;// par
            }else{
                min_port = dragonfly_port_by_router(rID, rID, dst_router);
                //nmin_port = dragonfly_port_by_router(rID, rID, f->intm);
                nmin_port = dragonfly_port_by_router(rID, rID, f->intm);

                min_queue_size = r->GetUsedCredit(min_port);
                nmin_queue_size = r->GetUsedCredit(nmin_port);

                min_hopcnt = dragonflynew_hopcnt_min(rID, dst_router);
                nmin_hopcnt = dragonflynew_hopcnt_nmin(rID, dst_router, f->intm);

                // set the min_ and nmin_multiplier
                if (g_ugal_multiply_mode == "one_vs_two"){
                    min_multiplier = 1;
                    vlb_multiplier = 2;
                }else if(g_ugal_multiply_mode == "pathlen_based"){
                    min_multiplier = min_hopcnt;
                    vlb_multiplier = nmin_hopcnt;
                } else{
                    cout << "Erorr! Unsupported ugal_multiply_mode: " << g_ugal_multiply_mode << " . Exiting." << endl;
                    exit(-1);
                }
        
                routing_min_nmin = make_PAR_choice(r, min_port, nmin_port, min_queue_size, nmin_queue_size, min_multiplier, vlb_multiplier);

                if(routing_min_nmin == 1){ // min
                    out_port = min_port;
                    f->minimal = 1;
                    //f->PAR_need_to_revaluate = true;
                }else{ // vlb
                    out_port = nmin_port;
                    f->ph = 0;
                    f->minimal = 0;
                }
            }
            //assign vc 
            if (g_vc_allocation_mode == "incremental"){
                out_vc = f->hop_count;
            }
            else{
                prev_router = f->prev;
                next_router = find_next_router(rID, out_port);
                out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
            }

            if (flag){
                cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
            }
            
            //increase hop_count
            f->hop_count += 1;

            // save the previous router
            f->prev = rID;
            
        }else{//
            if(f->minimal == 1)
            {
                out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
            }
            else{
                assert(f->minimal == 0 && f->ph != -1);
                if(rID == f->intm){
                    // Transition to Phase 1
                    f->ph = 1;
                }
                if(f->ph == 0)
                {   // src -> imdt ph == 0
                    out_port = dragonfly_port_by_router(rID, src_router, f->intm);
                }
                else
                {   // imdt -> dst ph == 1 
                    out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
                }
            }
            
            //assign vc 
            if (g_vc_allocation_mode == "incremental"){
                out_vc = f->hop_count;
            }
            else{
                prev_router = f->prev;
                next_router = find_next_router(rID, out_port);
                out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
            }

            if (flag){
                cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
            }
            
            //increase hop_count
            f->hop_count += 1;

            // save the previous router
            f->prev = rID;
        }

    }else{  //neither src nor dst router. Packet in flight.

        if(f->minimal == 1)
        {
            out_port = dragonfly_port_by_router(rID, src_router, dst_router);// min
        }
        else{
            assert(f->minimal == 0 && f->ph != -1);
            if(rID == f->intm){
                // Transition to Phase 1
                f->ph = 1;
            }
            if(f->ph == 0)
            {   // src -> imdt ph == 0
                out_port = dragonfly_port_by_router(rID, src_router, f->intm);
            }
            else
            {   // imdt -> dst ph == 1 
                out_port = dragonfly_port_by_router(rID, f->intm, dst_router);
            }
        }
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag){
            cout << "port to next hop: " << out_port << " through vc: " << out_vc << endl; 
        }
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;
    }

    //finally, build the output set
    outputs->AddRange( out_port, out_vc, out_vc );
}

int make_PAR_choice(const Router *r, int min_port, int nmin_port, int min_queue_size, int nmin_queue_size, int min_multiplier, int vlb_multiplier ){
    int comparison = -1;
    int wmin;
    int wnmin;
    if(g_routing_function == "PAR"){
        
        comparison = ((min_queue_size) * (min_multiplier)) <= ((nmin_queue_size) * vlb_multiplier + 3 );

    }
    else if(g_routing_function == "PAR_W2L")
    {
        int offset1 = g_p;//4
        int offset2 = g_p + (g_a - 1);//11
        if(min_port >= offset1 && min_port < offset2)
        {
            wmin = (*r->local_window)[min_port-offset1].totalFlits();
        }
        else
        {
            wmin = (*r->global_window)[min_port-offset2].totalFlits();
        }

        if(nmin_port >= offset1 && nmin_port < offset2)
        {
            wnmin = (*r->local_window)[nmin_port-offset1].totalFlits();
        }
        else
        {
            wnmin = (*r->global_window)[nmin_port-offset2].totalFlits();
        }
        comparison = (MAX((min_queue_size-wmin),0) * min_multiplier) <= (MAX((nmin_queue_size-wnmin),0) * vlb_multiplier);}
    else if(g_routing_function == "PAR_W2L_offset")
    {
        int offset1 = g_p;//4
        int offset2 = g_p + (g_a - 1);//11
        if(min_port >= offset1 && min_port < offset2)
        {
            wmin = (*r->local_window)[min_port-offset1].totalFlits();
        }
        else
        {
            wmin = (*r->global_window)[min_port-offset2].totalFlits();
        }

        if(nmin_port >= offset1 && nmin_port < offset2)
        {
            wnmin = (*r->local_window)[nmin_port-offset1].totalFlits();
        }
        else
        {
            wnmin = (*r->global_window)[nmin_port-offset2].totalFlits();
        }
        comparison = (MAX((min_queue_size-wmin),0) * min_multiplier) <= ((MAX((nmin_queue_size-wnmin),0)+1) * vlb_multiplier);
    }else if(g_routing_function == "PAR_W2L_avg"){

        int offset1 = g_p;//4
        int offset2 = g_p + (g_a - 1);//11
        if(min_port >= offset1 && min_port < offset2)
        {
            wmin = (*r->local_window)[min_port-offset1].totalFlits();
        }
        else
        {
            wmin = (*r->global_window)[min_port-offset2].totalFlits();
        }

        // if(nmin_port >= offset1 && nmin_port < offset2)
        // {
        //     wnmin = (*r->local_window)[nmin_port-offset1].totalFlits();
        // }
        // else
        // {
        //     wnmin = (*r->global_window)[nmin_port-offset2].totalFlits();
        // }

        int qavg = 0;

        for(int x= g_h; x < ((2*g_h)+(g_a-1)); x++){
            if(x != min_port){
                if(nmin_port >= offset1 && nmin_port < offset2)
                {
                    wnmin = (*r->local_window)[nmin_port-offset1].totalFlits();
                }
                else
                {
                    wnmin = (*r->global_window)[nmin_port-offset2].totalFlits();
                }
                //cout << "r->GetUsedCredit(x) : " << r->GetUsedCredit(x) << ", wnmin : " << wnmin << endl;

                qavg += MAX((r->GetUsedCredit(x))-wnmin,0);
                //cout<< "port x : "<< x << ", r->GetUsedCredit(x): "<< r->GetUsedCredit(x) << ", wnmin: "<< wnmin <<", qavg: "<< qavg <<endl;
            }

            //qavg += (r->GetUsedCredit(x) - wnmin);
        }
        qavg /= (((g_h)+(g_a-1))-1);
        //cout << " min_queue_size - wmin : " << min_queue_size - wmin << ", qavg *2  : " << (qavg+1) *2 <<endl;
        comparison = (MAX((min_queue_size-wmin),0) * min_multiplier) <= (((qavg)) * vlb_multiplier);

    }else if(g_routing_function == "PAR_W2L_avg_offset"){

        int offset1 = g_p;//4
        int offset2 = g_p + (g_a - 1);//11
        assert(min_port >= offset1 && min_port < offset2 + g_p);
        assert(nmin_port >= offset1 && nmin_port < offset2 + g_p);

        if(min_port >= offset1 && min_port < offset2)
        {// local port
            wmin = (*r->local_window)[min_port-offset1].totalFlits();
        }
        else 
        {// global port
            wmin = (*r->global_window)[min_port-offset2].totalFlits();
        }

        int qavg = 0;

        for(int x= offset1; x < offset2+offset1; x++){
            if(x >= offset1 && x < offset2)
            {
                wnmin = (*r->local_window)[x-offset1].totalFlits();
            }
            else
            {
                wnmin = (*r->global_window)[x-offset2].totalFlits();
            }
            //cout << "r->GetUsedCredit(x) : " << r->GetUsedCredit(x) << ", wnmin : " << wnmin << endl;

            qavg += (r->GetUsedCredit(x))-wnmin;

        }
        qavg -= (min_queue_size-wmin);
        qavg /= (((g_h)+(g_a-1))-1);

        // int qavg = 0;
        // if(min_port >= offset1 && min_port < offset2)
        // {
        //     for(int x= offset1; x < offset2+offset1; x++){
        //         if(x >= offset1 && x < offset2)
        //         {
        //             wnmin = (*r->local_window)[x-offset1].totalFlits();
        //         }
        //         else
        //         {
        //             wnmin = (*r->global_window)[x-offset2].totalFlits();
        //         }
        //         //cout << "r->GetUsedCredit(x) : " << r->GetUsedCredit(x) << ", wnmin : " << wnmin << endl;

        //         qavg += (r->GetUsedCredit(x))-wnmin;
        //         //cout<< "port x : "<< x << ", r->GetUsedCredit(x): "<< r->GetUsedCredit(x) << ", wnmin: "<< wnmin <<", qavg: "<< qavg <<endl;
        //     }
        //     qavg /= (((g_h)+(g_a-1)));
        // }else{
        //     for(int x= offset1; x < offset2+offset1; x++){
        //         if(x >= offset1 && x < offset2)
        //         {
        //             wnmin = (*r->local_window)[x-offset1].totalFlits();
        //         }
        //         else
        //         {
        //             wnmin = (*r->global_window)[x-offset2].totalFlits();
        //         }
        //         //cout << "r->GetUsedCredit(x) : " << r->GetUsedCredit(x) << ", wnmin : " << wnmin << endl;

        //         qavg += (r->GetUsedCredit(x))-wnmin;
        //         //cout<< "port x : "<< x << ", r->GetUsedCredit(x): "<< r->GetUsedCredit(x) << ", wnmin: "<< wnmin <<", qavg: "<< qavg <<endl;
        //         //qavg += (r->GetUsedCredit(x) - wnmin);
        //     }
        //     qavg /= (((g_h)+(g_a-1))-1);
        // }
        
        comparison = ((min_queue_size-wmin) * min_multiplier) <= (((qavg)+2) * vlb_multiplier);

    }
    else if(g_routing_function == "PAR_threshold"){

        int threshold = g_packet_size * g_threshold;
        comparison = ((min_queue_size) * min_multiplier) <= ((nmin_queue_size) * vlb_multiplier + threshold);
    }
    else{
        cout << "Error! Unsupported routing function: " << g_routing_function << " . Exiting." << endl;
        exit(-1);
    }

    return comparison;
}

void PIAR_dragonflynew( const Router *r, const Flit *f, int in_channel, 
		       OutputSet *outputs, bool inject )
{   /*
    At the source router, divide global output ports into three categories：
    1. the ports to the destination group directly (min path, 1-3 hops)
    2. in the source router, its ports to the intermediate group (save the L, GL-LGL, 4-5 hops)
    3. in the other routers, its ports to the intermediate group (LGL-LGL, 5-6 hops)

    firstly choose the min path, then choose the GL-LGL path, finally choose the LGL-LGL path

    At the intermediate group, divide the paths into two categories:
    1. choose the ports to the destination group directly (intermediate router 
       connect to destination group or add 1 hop to destination group) 
       only if not congested ( *L* ) (4-5 hops)
    2. if 1. paths are congested, choose the ports to other routers in the intermediate group 
       if not congested. (*L-L*) (4hops -> 5 hops, 5 hops ->6 hops)
    */
    // For PIAR routing 0->global, 1->local
    std::vector<std::pair<int, int >> pathset_min;
    std::vector<std::pair<int, int >> pathset_nmin;

    std::vector<std::pair<int, int >> pathset_snmin;
    std::vector<std::pair<int, int >> pathset_onmin;

    if(inject) {
        outputs->Clear( );
        int inject_vc= RandomInt(gNumVCs-1);
        outputs->AddRange(-1, inject_vc, inject_vc);
        return;
    }
    outputs->Clear( );

    int prev_router;
    int next_router;

    // the information of dest
    int dst_PE = f->dest;
    int dst_router = int(dst_PE / g_p);
    int dst_grp_ID = int(dst_router/g_a);

    // the information of src
    int src_PE = f->src;
    int src_router = int(src_PE / g_p);
    int src_grp_ID = int(src_router/g_a);

    int rID = r->GetID();
    int grp_ID = int(rID / g_a); 

    //int debug = f->watch;
    int out_port = -1;
    int out_vc = 0;
    bool p_vs_vc = 0;
    bool flag = 0;

    // if (flag) {
    //     *gWatchOut << "1. for flit: " << f->id << ", dst_grp_ID :"<< dst_grp_ID << ", dst_router: "<< dst_router <<
    //     ", src_grp_ID:"<< src_grp_ID<< ", src_router: "<< src_router <<endl;
    // }

    if(rID == dst_router){

        out_vc = RandomInt(gNumVCs-1);
        f->c_vc = out_vc;
        //out_vc = 3;
        out_port = dst_PE % g_p;
        f->c_port = out_port;

        if (flag) {
            *gWatchOut << "5. arrive the dst_router, out_port: " << out_port << ", out_vc: "<< out_vc << endl;
        }
    }
    else if (f->hop_count == 0){   
        //source router
        out_port = make_PIAR_choice(r, f, rID, dst_router, pathset_min, pathset_nmin, pathset_snmin, pathset_onmin);
        assert(out_port != -1);
        
        //assign vc. first hop, so vc 0.
        out_vc = 0;

        if (flag) {
            *gWatchOut << "2. the first hop, out_port: " << out_port << ", out_vc: "<< out_vc << endl;
        }
        
        //increase hop_count
        f->hop_count += 1;

        // save the previous router
        f->prev = rID;

    }else if(grp_ID == src_grp_ID && f->hop_count == 1){

        if(src_grp_ID == dst_grp_ID){
            assert(f->minimal == 0);
            out_port = dragonfly_port_by_router(rID, rID, dst_router);
        }
        else{
            out_port = (f->out_ports).second;
            assert(out_port >= 3*g_p - 1 && out_port < 4*g_p-1);
        }
        
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag) {
            *gWatchOut << "3. the second hop, out_port: " << out_port << ", out_vc: "<< out_vc << endl;
        }

        //increase hop_count
        f->hop_count += 1;
        
        // save the previous router
        f->prev = rID;

        assert(out_vc >= 0 && out_vc < gNumVCs);
    
    }else if(grp_ID != src_grp_ID && grp_ID != dst_grp_ID &&  f->direct == -1){
        assert(f->temp != -1 && f->temp == rID);
        
        int temp_out_port = dragonfly_port_by_router(rID, rID, dst_router);
        // if(rID == 223){
        //   *gWatchOut <<"temp_out_port: "<< temp_out_port << endl;
        // }
        prev_router = f->prev;
        next_router = find_next_router(rID, temp_out_port);
        out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);

        if(temp_out_port>=(g_p*3-1) && temp_out_port<(g_p*4-1)){
            out_port = temp_out_port;
            f->direct = 1;
        }else{
            assert(int(next_router/g_a) == grp_ID );
            // if(rID == 223){
            //     *gWatchOut <<"r->GetCongest_l_i(out_vc, temp_out_port): "<< r->GetCongest_l_i(out_vc, temp_out_port) << ", f->id: "<< f->id << endl;
            // }
            if(r->GetCongest_l_i(out_vc, temp_out_port, p_vs_vc)){
                out_port = temp_out_port;
                f->direct = 1;
            }else{
                // If congested, prepare to select an alternative port
                std::vector<int> ports;
                bool found = false;
                // Populate the ports array, assuming local port range is from g_p to g_p+g_a-1
                for (int i = g_p; i < g_p + (g_a - 1); ++i) {
                    if (i != temp_out_port) {
                        ports.push_back(i);
                    }
                }
                while (!ports.empty() && !found) {
                    int index = RandomInt(ports.size() - 1); // random select
                    int random_port = ports[index];
                    if (r->GetCongest_l_r(out_vc, random_port, p_vs_vc)) {
                        out_port = random_port;
                        f->direct = 0;
                        found = true;
                    } else {
                        ports.erase(ports.begin() + index); // erase the selected port
                    }
                }
            }

            if(f->direct == -1){
                int x = g_p + RandomInt(g_a-2);
                out_port = x;
                
                if( x!=temp_out_port ){
                    f->direct = 0; 
                }else{
                    f->direct = 1;                       
                }
            }
        }
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag) {
            *gWatchOut << "4. in the imdt group, out_port: " << out_port << ", out_vc: "<< out_vc << endl;
        }

        //increase hop_count
        f->hop_count += 1;
        
        // save the previous router
        f->prev = rID;

        assert((out_port >= gK) && (out_port < 4*gK-1));
        assert(out_vc >= 0 && out_vc < gNumVCs);
    }

    else
    {

        out_port = dragonfly_port_by_router(rID, rID, dst_router);
        //assign vc 
        if (g_vc_allocation_mode == "incremental"){
            out_vc = f->hop_count;
        }
        else{
            prev_router = f->prev;
            next_router = find_next_router(rID, out_port);
            out_vc = allocate_vc(f, prev_router, rID, next_router, f->vc);
        }

        if (flag) {
            *gWatchOut << "x. other situation, out_port: " << out_port << ", out_vc: "<< out_vc << endl;
        }

        //increase hop_count
        f->hop_count += 1;
        
        // save the previous router
        f->prev = rID;

        assert(out_vc >= 0 && out_vc < gNumVCs);
    }

    outputs->AddRange( out_port, out_vc, out_vc );
}

int make_PIAR_choice(const Router *r, const Flit *f, int rID, int dst_router, std::vector<std::pair<int, int >> & pathset_min, std::vector<std::pair<int, int >> & pathset_nmin, 
                    std::vector<std::pair<int, int >> & pathset_snmin, std::vector<std::pair<int, int >> & pathset_onmin){
    
    // bool flag = 0;
    int src_grp_ID = rID / g_a;
    int dst_grp_ID = dst_router / g_a;
    int l_port = dragonfly_port_by_router(rID, rID, dst_router);// min
    // float rs = r->GetRScout();
    // if(rID == 2){
    //     *gWatchOut << "rs: " << rs << endl;
    // }
    int out_vc = 0;
    bool p_vs_vc = 0;
    /* 
    Generate Path Set 
    */
    // traffic intra-group
    if(src_grp_ID == dst_grp_ID){
        // the min path 
        pathset_min.push_back({l_port, -1});
        // if (flag) {
        //     cout << "Intra-group min path: {" << l_port << ", -1}" << endl;
        // }
        // the nmin path through other router in the same group
        for(int a = g_p; a < g_p+(g_a-1); a++){
            if(a != l_port){
                pathset_nmin.push_back({a, -1});
                // if (flag) {
                //     cout << "Intra-group nmin path: {" << a << ", -1}" << endl;
                // }
            }
        }
    //traffic inter-group
    }else { 
        if(l_port >= g_p+(g_a-1) && l_port < 2*g_p + (g_a-1)){
            // the min path through local router's global channel
            pathset_min.push_back({-1, l_port});
            // if (flag) {
            //     cout << "Inter-group min path (local global channel): {-1, " << l_port << "}" << endl;
            // }
            // the nmin path through other local router's global channel
            for(int a = g_p+(g_a-1); a<2*g_p+(g_a-1); a++){
                if(a != l_port){
                    pathset_snmin.push_back({-1, a});
                    // if (flag) {
                    //     cout << "Inter-group nmin path (local global channel): {-1, " << a << "}" << endl;
                    // }
                }
            }
            // the min path through other router's global channel
            for(int a = g_p; a < g_p+(g_a-1); a++){
                for(int b = g_p+(g_a-1); b<2*g_p+(g_a-1); b++){
                    pathset_onmin.push_back({a,b});
                    // if (flag) {
                    //     cout << "Inter-group onmin path (other global channel): {" << a << ", " << b << "}" << endl;
                    // }
                }
            }
        }else{
            assert(l_port >= g_p && l_port < g_p+(g_a-1));
            int temp_router = find_next_router(rID, l_port);
            int g_port = dragonfly_port_by_router(temp_router, temp_router, dst_router);// min
            // the min path
            pathset_min.push_back({l_port, g_port});
            // if (flag) {
            //     cout << "Inter-group min path: {" << l_port << ", " << g_port << "}" << endl;
            // }

            // the min path through local router's global channel
            for(int a = g_p+(g_a-1); a<2*g_p+(g_a-1); a++){
                assert(a != l_port);
                pathset_snmin.push_back({-1, a});
                // if (flag) {
                //     cout << "Inter-group snmin path (local global channel): {-1, " << a << "}" << endl;
                // }
            }
            
            // the min path through other router's global channel
            for(int a = g_p; a < g_p+(g_a-1); a++){
                for(int b = g_p+(g_a-1); b<2*g_p+(g_a-1); b++){
                    if(!(b == g_port && a == l_port)){
                        pathset_onmin.push_back({a,b});
                        // if (flag) {
                        //     cout << "Inter-group onmin path (other global channel): {" << a << ", " << b << "}" << endl;
                        // }
                    }
                }
            }
        }
    }

    // Specific steps for decision making
    if(src_grp_ID == dst_grp_ID){// traffic intra-group

        std::vector<std::pair<int, int>> min_paths = pathset_min;
        while (!min_paths.empty()) {
            int random_index = RandomInt(min_paths.size() - 1); // random select the min path
            auto random_path = min_paths[random_index];
            min_paths.erase(min_paths.begin() + random_index); // remove the selected path

            if (r->GetCongest_l(out_vc, random_path.first, p_vs_vc)) {
                f->minimal = 1;
                f->out_ports = random_path;
                return random_path.first;
            }
        }

        std::vector<std::pair<int, int>> nmin_paths = pathset_nmin;
        while (!nmin_paths.empty()) {
            int random_index = RandomInt(nmin_paths.size() - 1); // random select the nmin path
            auto random_path = nmin_paths[random_index];
            nmin_paths.erase(nmin_paths.begin() + random_index); // remove the selected path

            if (r->GetCongest_l_r(out_vc, random_path.first, p_vs_vc)) {
                f->minimal = 0;
                int temp_router = find_next_router(rID, random_path.first);
                f->temp = temp_router;
                f->out_ports = random_path;
                return random_path.first;
            }
        }

        // std::vector<std::pair<int, int>> combined_pathset = pathset_min;
        // combined_pathset.insert(combined_pathset.end(), pathset_nmin.begin(), pathset_nmin.end());
        // if (!combined_pathset.empty()) {
        //     int random_index = RandomInt(combined_pathset.size()-1);
        //     auto random_path = combined_pathset[random_index];
            
        //     // randomly find a path to route
        //     if (std::find(pathset_min.begin(), pathset_min.end(), random_path) != pathset_min.end()) {
        //         f->minimal = 1;// min routing 
        //     } else {
        //         f->minimal = 0;// vlb routing
        //         int temp_router = find_next_router(rID, random_path.first);
        //         f->temp = temp_router;
        //     }
            
        //     f->out_ports = random_path;

        //     return random_path.first;
        // }
        auto min_path = pathset_min[0];
        int congestion_min_value = r->GetCongestOverTh(out_vc, min_path.first, p_vs_vc);
        int random_index = RandomInt(pathset_nmin.size() - 1);
        auto random_path = pathset_nmin[random_index];
        int congestion_value;
        
        // Get the congestion value of the random path
        if (random_path.first == -1) {
            congestion_value = r->GetCongestOverTh(out_vc, random_path.second, p_vs_vc);
        } else {
            congestion_value = r->GetCongestOverTh(out_vc, random_path.first, p_vs_vc);  
        }
        
        // Compare the congestion values and select the path
        if (congestion_min_value < 2 * (congestion_value+1) ) {
            // The min_path is selected if the condition holds
            f->out_ports = min_path;
            f->minimal = 1;  // min routing
        } else {
            // Otherwise, choose the random path
            f->out_ports = random_path;
            f->minimal = 0;  // vlb routing
            int temp_router = find_next_router(rID, random_path.first);
            f->temp = temp_router;
        }
        return f->out_ports.first;
    }

    else{
        // min routing path
        std::vector<std::pair<int, int>> min_paths = pathset_min;
        while (!min_paths.empty()) {
            int random_index = RandomInt(min_paths.size() - 1);
            auto random_path = min_paths[random_index];
            min_paths.erase(min_paths.begin() + random_index); // remove the selected path

            if (random_path.first != -1) {
                // outgoing source group via L-G path
                int next_router = find_next_router(rID, random_path.first);
                int index = router_global_index(next_router, random_path.second);

                if (r->GetCongest_l(out_vc, random_path.first, p_vs_vc) && r->GetCongest_g(index)) {
                    f->minimal = 1;
                    f->out_ports = random_path;
                    return random_path.first;

                }
            } else {
                assert(random_path.first == -1);
                // outgoing source group via G path
                
                if (r->GetCongest_l(out_vc, random_path.second, p_vs_vc)) {
                    f->minimal = 1;
                    f->out_ports = random_path;
                    return random_path.second;
                }
            }
        }

        std::vector<std::pair<int, int>> snmin_paths = pathset_snmin;
        while (!snmin_paths.empty()) {
            int random_index = RandomInt(snmin_paths.size() - 1);
            auto random_path = snmin_paths[random_index];
            snmin_paths.erase(snmin_paths.begin() + random_index); // remove the selected path

            assert(random_path.second != -1);

            if (r->GetCongest_l_rs(out_vc, random_path.second, p_vs_vc)) {
                f->minimal = 0;
                int temp_router = find_next_router(rID, random_path.second);
                f->temp = temp_router;
                f->out_ports = random_path;
                return random_path.second;
            }
        }

        std::vector<std::pair<int, int>> onmin_paths = pathset_onmin;
        while (!onmin_paths.empty()) {
            int random_index = RandomInt(onmin_paths.size() - 1);
            auto random_path = onmin_paths[random_index];
            onmin_paths.erase(onmin_paths.begin() + random_index); // remove the selected path

            assert(random_path.first != -1 && random_path.second != -1);
            int next_router = find_next_router(rID, random_path.first);
            int index = router_global_index(next_router, random_path.second);

            if (r->GetCongest_l_r(out_vc, random_path.first, p_vs_vc) && r->GetCongest_g(index)) {
                f->minimal = 0;
                int temp_router1 = find_next_router(rID, random_path.first);
                int temp_router2 = find_next_router(temp_router1, random_path.second);
                f->temp = temp_router2;
                f->out_ports = random_path;
                return random_path.first;
            }
        }

        //= pathset_min
        std::vector<std::pair<int, int>> combined_pathset;
        combined_pathset.insert(combined_pathset.end(), pathset_snmin.begin(), pathset_snmin.end());
        combined_pathset.insert(combined_pathset.end(), pathset_onmin.begin(), pathset_onmin.end());

        auto min_path = pathset_min[0];
        int congestion_min_value;
        if (min_path.first == -1) {
            congestion_min_value = r->GetCongestOverTh(out_vc, min_path.second, p_vs_vc);
        } else {
            congestion_min_value = r->GetCongestOverTh(out_vc, min_path.first, p_vs_vc);  
        }

        int random_index = RandomInt(combined_pathset.size() - 1);
        auto random_path = combined_pathset[random_index];
        int congestion_value;
        
        // Get the congestion value of the random path
        if (random_path.first == -1) {
            congestion_value = r->GetCongestOverTh(out_vc, random_path.second, p_vs_vc);
        } else {
            congestion_value = r->GetCongestOverTh(out_vc, random_path.first, p_vs_vc);  
        }
               
        // 
        if (congestion_min_value < 2 * (congestion_value+1) ) {
            if(min_path.first != -1){
                f->minimal = 1;
                f->out_ports = min_path;
                return min_path.first;
            }
            else{
                f->minimal = 1;
                f->out_ports = min_path;
                return min_path.second;
            }

        } else {
            if (std::find(pathset_snmin.begin(), pathset_snmin.end(), random_path) != pathset_snmin.end()) {
                f->minimal = 0;
                int temp_router = find_next_router(rID, random_path.second);
                f->temp = temp_router;
                f->out_ports = random_path;
                return random_path.second;

            } else if (std::find(pathset_onmin.begin(), pathset_onmin.end(), random_path) != pathset_onmin.end()) {
                f->minimal = 0;
                int temp_router1 = find_next_router(rID, random_path.first);
                int temp_router2 = find_next_router(temp_router1, random_path.second);
                f->temp = temp_router2;
                f->out_ports = random_path;
                return random_path.first;

            }
        }

    }

    return -1; // no path found
} 