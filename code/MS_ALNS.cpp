#define _CRT_SECURE_NO_WARNINGS
#define printd(str) printf str

#include <boost/dynamic_bitset.hpp>
#include <iostream>
#include <string>
#include <limits>
#include <random>
#include <cmath>
#include <ctime>
#include <iostream>
#include <cfloat>
#include <boost/algorithm/string/classification.hpp> 
#include <boost/algorithm/string/split.hpp>
#include <fstream>
#include <istream>
#include <vector>
#include <cassert>
#include <cstdio>
#include <vector>
// #include <tchar.h>
#include <map>
#include <stack>
#include <queue>
#include <chrono>

const int MAX_REQ = 2700;

using namespace std;
using namespace boost;

double pheromoneNodes[MAX_REQ][MAX_REQ];
int permuReq[MAX_REQ], permuCar[MAX_REQ];
int num_reqs = 1;
bool canNotInsert[MAX_REQ];

ofstream file_log_sol, file_log_score;



// defne route
namespace Def {

	const std::string INST_LI_LIM_FORMAT = "ll";
	const std::string INST_BCP_FORMAT = "bc";
	const std::string INST_UMOVME_FORMAT = "um";
	const std::string INST_SB_FORMAT = "sb";
	const std::string INST_JSON_FORMAT = "js";

	const std::string PRINT_TABLE_FORMAT = "table";
	const std::string PRINT_HUMAN_FORMAT = "human";
	const std::string PRINT_IRACE_FORMAT = "irace";

	const std::string CONSTRUCTOR_GREEDY = "greedy";
	const std::string CONSTRUCTOR_TRIVIAL = "trivial";
	const std::string CONSTRUCTOR_MULTI_START = "multistart";


	const std::string AGES_ORIGINAL = "original";
	const std::string AGES_NEW = "new";
	const int AGES_ORIGINAL_TYPE = 1;
	const int AGES_NEW_TYPE = 2;

	const double VEHICLE_COST = 1e5;
	const int NO_NODE = -1;
	const size_t NO_ROUTE = std::numeric_limits<size_t>::max();;

	const int DELIVERY_NODE = 1;
	const int PICKUP_NODE = 2;
	const int DEPOT_NODE = 3;

	const double INF = std::numeric_limits<double>::infinity();
	const double EPSILON = 1e-5;

};

struct Timer {
	std::chrono::time_point<std::chrono::system_clock> start_, end_;
	bool stopped = false;

	void start() {
		this->stopped = false;
		this->start_ = std::chrono::system_clock::now();
	}

	void stop() {
		this->end_ = std::chrono::system_clock::now();
		this->stopped = true;
	}

	double elapsed_seconds() {
		if (not stopped) end_ = std::chrono::system_clock::now();
		std::chrono::duration<double> elsec = end_ - start_;
		return elsec.count();
	}
};


// define route
class Route {
public:
	std::vector<int> forward;
	std::vector<int> backward;
	std::vector<double> reach_time;
	std::vector<double> fts; //forward time slack
	std::vector<int>acc_cap;
	boost::dynamic_bitset<> node_set;
	int sz;
	double cost;

	Route(int n) {
		forward = std::vector<int>(n, Def::NO_NODE);
		backward = std::vector<int>(n, Def::NO_NODE);
		forward[0] = backward[0] = n - 1;
		backward[n - 1] = forward[n - 1] = 0;
		reach_time = std::vector<double>(n, 0.0);
		fts = std::vector<double>(n, 0.0);
		acc_cap = std::vector<int>(n, 0);
		node_set = boost::dynamic_bitset<>(n);
		node_set[0] = true;
		node_set[n - 1] = true;
		sz = 0;
		cost = 0;
	};

	void insert_node(int b, int i) {
		forward[i] = forward[b];
		backward[forward[i]] = i;
		backward[i] = b;
		forward[b] = i;
		sz += 1;
		node_set[i] = true;
	};

	void remove_node(int i) {
		forward[backward[i]] = forward[i];
		backward[forward[i]] = backward[i];
		forward[i] = backward[i] = Def::NO_NODE;
		acc_cap[i] = 0;
		reach_time[i] = 0.0;
		sz -= 1;
		node_set[i] = false;
	};

	bool has_node(int i) const {
		return (node_set[i]);
	};

	int size() const {
		return sz;
	}

	void print() const {
		int node = this->forward[0];
		printf("0");
		do {
			printf(" , %i", node);
			node = this->forward[node];
		} while (node != (int)forward.size() - 1);
		printf(" , %i\n", node);
	}

	int get_by_index(int index) {
		int node = 0;
		int count = 0;
		while (count < index) {
			node = this->forward[node];
			count++;
		}
		return node;
	}

};

// define solution
class Solution {
public:
	std::vector<Route> routes;
	boost::dynamic_bitset<> node_set;
	double cost;
	int n;

	Solution(int n_ = 0) {
		node_set = boost::dynamic_bitset<>(n_);
		cost = 0;
		n = n_;
	}

	size_t size() const {
		return routes.size();
	}

	void insert_route(Route nroute) {
		routes.push_back(nroute);
		node_set = node_set | nroute.node_set;
	}

	void update_route(int r, Route nroute) {
		//TODO
	}

	void remove_route(int r) {
		node_set = node_set ^ routes[r].node_set;
		routes.erase(routes.begin() + r);
	}

	void clear_routes() {
		for (size_t r = 0; r < routes.size(); r++) {
			if (routes[r].size() == 0) {
				remove_route(r);
				r--;
			}
		}
	}

	bool has_node(int i) const {
		return node_set[i];
	}

	void print() const {
		int i = 0;
		for (auto& r : routes) {
			printf("R%i: ", i++);
			r.print();
		}
	}

};

// Define para
struct Parameters {
	std::string inst_path = "./bar-n100-1.txt";
	std::string inst_format = Def::INST_LI_LIM_FORMAT;
	double max_time = 300;
	std::mt19937_64::result_type seed = 0;

	//matheuristic parameters
	std::string initial_constructor = Def::CONSTRUCTOR_GREEDY;
	bool use_spp = false;
	double ppsize = 0.83;
	double prob_eval = 0.57;
	size_t ges_max_iter = 4000;
	double ges_ppsize = 0.15;
	size_t ges_psize = 100;
	int alg_ages = Def::AGES_NEW_TYPE;

	int lns_min_q = 2;
	int lns_min_k = 1;
	int lns_max_k = 4;
	int lns_max_iter = 970;
	int lns_lsize = 1540;
	std::vector<int> lns_wrem = { 6,3,1 };
	double lns_max_mult = 0.20;
	bool lns_rollback = true;
	std::vector<double> lns_wshaw = { 9,4,1 };

	//IO parameters
	std::string print_type = Def::PRINT_HUMAN_FORMAT;
	bool write_solution = false;
	std::string solution_file = "./sol.txt";
	std::string log_filename = "./log.txt";
	bool save_log = false;
};


// define stuct node
struct Node {
	int id;
	double x, y;
	int demand;
	double etw, ltw, stw;
	int pair;
	int type;
};


// Define class data
class Data {
public:
	int nreq;
	int vmax;
	int vcap;
	int vcost;
	double vspeed;
	int nnod;
	int minv = 1;
	int nref = 0;
	int nconf = 0;
	int max_demand = 0;
	double max_time = 0;

	std::vector<Node> nodes;
	std::vector< std::vector<double> > times, costs;
	std::vector< boost::dynamic_bitset<> > conflicts;

	const static int READ_OK = 1;
	const static int READ_FAIL = 0;
	const static int WRITE_OK = 2;
	const static int WRITE_FAIL = 0;

	int read_from_stdin(const std::string& option);
	int read_from_file(const char* filename, const std::string& option);

	int initial_depot() const { return 0; }
	int final_depot() const { return nnod - 1; }

	static void pre_process(Data& data);
	static void compute_conflicts(Data& data);
	static Solution read_solution(const Data& data, std::istream& sf);
	static int write_solution(const Data& data, const Solution& s, const std::string filename);

private:
	int read_stream(std::istream& inst, const std::string& option = Def::INST_LI_LIM_FORMAT);
	void read_li_lim_data(std::istream& inst);
	void read_bcp_data(std::istream& inst);
	void read_umovme_data(std::istream& inst);
	void read_sb_data(std::istream& inst);

};

// Define Validator
namespace Validator {
	/*Validate the solution according to the PDPTW constraints. Return true when valid*/
	bool validate_solution(const Data& data, const Solution& s);
};

struct PairMovementTuple {
public:
	int back_u; /*Backward of node u*/
	int u;		/*Node u*/
	int for_u;	/*Forward of node u*/

	int back_v;	/*Backward of node v*/
	int v;		/*Node v*/
	int for_v;	/*Forward of node v*/

	size_t r1;		/*route 1 involved in the movement*/
	size_t r2;		/*route 2 involved in the movement*/

	bool lessr; /*true if the movement leads to fewer routes*/
	//int mr;		/*magnitude of the routes (square of the size of the routes)*/

	double cost;/*cost of the movement*/

	PairMovementTuple() {
		this->back_u = Def::NO_NODE;
		this->u = Def::NO_NODE;
		this->for_u = Def::NO_NODE;
		this->back_v = Def::NO_NODE;
		this->v = Def::NO_NODE;
		this->for_v = Def::NO_NODE;

		this->r1 = Def::NO_ROUTE;
		this->r2 = Def::NO_ROUTE;

		this->lessr = false;
		//this->mr = 0;

		this->cost = Def::INF;
	}

	PairMovementTuple(int bu, int u, int fu, int bv, int v, int fv, size_t r1, size_t r2, bool lessr, double cost) {
		this->back_u = bu;
		this->u = u;
		this->for_u = fu;
		this->back_v = bv;
		this->v = v;
		this->for_v = fv;

		this->r1 = r1;
		this->r2 = r2;

		this->lessr = lessr;
		//this->mr = mr;

		this->cost = cost;
	}

	friend bool operator<(const PairMovementTuple& tp1, const PairMovementTuple& tp2) {
		bool ret = false;
		if (tp1.lessr) {
			if (not tp2.lessr) ret = true;
			else if (tp1.cost < tp2.cost) ret = true;
		}
		else if (tp2.lessr)	ret = false;
		else if (tp1.cost < tp2.cost) ret = true;

		return ret;
	}

	friend bool operator>(const PairMovementTuple& tp1, const PairMovementTuple& tp2) {
		return (tp2 < tp1);
	}

	friend bool operator<=(const PairMovementTuple& tp1, const PairMovementTuple& tp2) {
		return not(tp1 > tp2);
	}

	friend bool operator>=(const PairMovementTuple& tp1, const PairMovementTuple& tp2) {
		return not(tp1 < tp2);
	}

	friend bool operator==(const PairMovementTuple& tp1, const PairMovementTuple& tp2) {
		return ((tp1 >= tp2) && (tp1 <= tp2));
	}

	friend bool operator!=(const PairMovementTuple& tp1, const PairMovementTuple& tp2) {
		return not(tp1 == tp2);
	}


};


namespace Perturb {
	void sampled_perturb(const Data& data, const size_t max_perturb, Solution& s, std::vector<size_t>& nr, size_t& ncount, double prob_eval, std::mt19937_64& rng, size_t forb_route = Def::NO_ROUTE);
	size_t sampled_reinsert(const Data& data, const double prob_eval, const double ptries, const int u, Solution& s, std::mt19937_64& rng, size_t forb_route = Def::NO_ROUTE);
	void original_perturb(const Data& data, const size_t psize, const double prob_shift, Solution& s, size_t& pcount, std::vector<size_t>& nr, std::mt19937_64& rng, size_t forb_route = Def::NO_ROUTE);
	void random_pd_shift(const Data& data, Solution& s, std::vector<size_t>& nr, std::mt19937_64& rng, size_t forb_route = Def::NO_ROUTE);
	void random_pd_swap(const Data& data, Solution& s, std::vector<size_t>& nr, std::mt19937_64& rng, size_t forb_route = Def::NO_ROUTE);
};


class Constructor {
public:
	Constructor(const Data& data_, std::mt19937_64& rng_) : data(data_), rng(rng_) {};
	Solution greedy_heuristic(int k = 1);
	Solution trivial_heuristic();

private:
	const Data& data;
	std::mt19937_64& rng;

	/*Check if inserting u after node i in route is a valid movement*/
	bool is_valid_insertion(const Route& route, int i, int u, double rtime_i);

	/*Cost type 1 to insert node u between i and j*/
	double c1(int i, int u, int j);

	/*Insert node u after node i in route, updating information accordingly*/
	Route insert_in_route(Route route, int i, int u);

	/*Get the PD pair that minimizes cost cost when inserting in route*/
	PairMovementTuple get_best_pd_pair(Route route, const std::vector<bool>& routed, int k = 1);

	/*Get the first node to insert in route*/
	int get_route_first_node(const std::vector<bool>& routed, int type = 1);
};

// Define result
class ResultInfo {
public:
	Solution si; // initial solution
	double initial_time; // time to create initial solution
	size_t ges_num_reduced; // number of times the GES heuristic was able to reduce #vehicles
	double ges_total_time; // total time spent by GES heuristic
	double lns_total_time; // total time spent by LNS
	size_t spp_num_improve; // number of times SPP was able to improve solution
	double spp_total_time; // total time spent by SPP
	size_t spp_pool_size; // size of the SPP pool of routes
	Solution sb; // best solution
	size_t iter; // number of algorithm iterations
	size_t nimp; // number of times (iterations) the best solution was improved
	double total_time; // total algorithm time

	ResultInfo() : si(0), sb(0) {
		initial_time = 0.0;
		ges_num_reduced = 0;
		ges_total_time = 0.0;
		lns_total_time = 0.0;
		spp_num_improve = 0;
		spp_total_time = 0.0;
		spp_pool_size = 0;
		iter = 0;
		nimp = 0;
		total_time = 0.0;
	}

	void print_table_format(const Data& data) {
		printf("%li;%.2f;%.2f;%i;%.2f;%li;%.2f;%.2f;%i;%.2f;%li;%li;%li;%.2f;%.2f;%li;%li;%.2f\n",
			this->si.size(),
			this->si.cost - Def::VEHICLE_COST * this->si.size(),
			this->si.cost,
			Validator::validate_solution(data, this->si),
			this->initial_time,
			this->sb.size(),
			this->sb.cost - Def::VEHICLE_COST * this->sb.size(),
			this->sb.cost,
			Validator::validate_solution(data, this->sb),
			this->total_time,
			this->iter,
			this->nimp,
			this->ges_num_reduced,
			this->ges_total_time,
			this->lns_total_time,
			this->spp_num_improve,
			this->spp_pool_size,
			this->spp_total_time
		);
	}

	std::string to_string(const Data& data) {
		char str[500];
		sprintf(str, "%li;%.2f;%.2f;%i;%.2f;%li;%.2f;%.2f;%i;%.2f;%li;%li;%li;%.2f;%.2f;%li;%li;%.2f\n",
			this->si.size(),
			this->si.cost - Def::VEHICLE_COST * this->si.size(),
			this->si.cost,
			Validator::validate_solution(data, this->si),
			this->initial_time,
			this->sb.size(),
			this->sb.cost - Def::VEHICLE_COST * this->sb.size(),
			this->sb.cost,
			Validator::validate_solution(data, this->sb),
			this->total_time,
			this->iter,
			this->nimp,
			this->ges_num_reduced,
			this->ges_total_time,
			this->lns_total_time,
			this->spp_num_improve,
			this->spp_pool_size,
			this->spp_total_time
		);

		return std::string(str);
	}

	void print_irace_format(const Data& data) {
		this->print_table_format(data);
		printf("%.2f\n", this->sb.cost);
	}

	void print_human_format(const Data& data) {
		printf("===== RESULTS =====\n"
			"-Initial Solution: %s\n\tVehicles: %li\n\tCost: %.2f\n\tFull cost: %.2f\n\tTime: %.2f\n"
			"----------\n"
			"-Final Solution: %s\n\tVehicles: %li\n\tCost: %.2f\n\tFull cost: %.2f\n\tTime: %.2f\n\tIterations: %li\n\tPool: %li\n\tSPP: %li\n"
			"----------\n",
			Validator::validate_solution(data, this->si) ? "valid" : "invalid",
			this->si.size(),
			this->si.cost - Def::VEHICLE_COST * this->si.size(),
			this->si.cost,
			this->initial_time,
			Validator::validate_solution(data, this->sb) ? "valid" : "invalid",
			this->sb.size(),
			this->sb.cost - Def::VEHICLE_COST * this->sb.size(),
			this->sb.cost,
			this->total_time,
			this->iter,
			this->spp_pool_size,
			this->spp_num_improve);
	}

};

namespace Operation {
	void insert_in_route(const Data& data, Route& route, int i, int u);
	void remove_pair_from_route(const Data& data, Route& route, int u);
	void calculate_route_fts(const Data& data, Route& route);
	void calculate_solution_fts(const Data& data, Solution& s);
	double c_in(const Data& data, int i, int u, int j);
	PairMovementTuple search_insertion_location(const Data& data, Route& route, int u, std::mt19937_64& rng, bool random = false);
	PairMovementTuple search_all_insertion_locations(const Data& data, Route& route, int u, int rindex, std::mt19937_64& rng, bool random = true);
	void remove_pairs_from_solution(const Data& data, const size_t q, const std::vector<int>& pairs, Solution& s);
	void remove_pairs_from_solution(const Data& data, const size_t q, const std::vector<int>& pairs, const std::vector<size_t>& nr, Solution& s);
	size_t get_node_route(const Solution& s, int u);
	void get_all_nodes_routes(const Data& data, const Solution& s, std::vector<size_t>& nr);
	void compute_route_values(const Data& data, Route& route);
	PairMovementTuple sampled_search_insertion_location(const Data& data, Route& route, int u, size_t& tries, std::mt19937_64& rng, double beta = 0.99, PairMovementTuple pm = PairMovementTuple());
	PairMovementTuple search_insertion_location_with_waiting(const Data& data, Route& route, int u, std::mt19937_64& rng, bool random = false);


};

class AGES {
private:
	const Data& data;
	size_t max_iter;
	//(p)erturbation parameters
	size_t psize;
	double pprob_eval, pptries;
	std::mt19937_64& rng;

	std::vector<PairMovementTuple> try_remove_pair(const Data& data, const Solution& s, const std::vector<int>& pen_count, int u, size_t ru, int kmax, bool random_insertion = true);

public:
	size_t pcount;
	AGES(const Data& data_, std::mt19937_64& _rng, const size_t _max_iter, const size_t _psize, const double _pprob_eval = 0.6, const double _pptries = 1.0) : data(data_), rng(_rng) {
		max_iter = _max_iter;
		psize = _psize;
		pprob_eval = _pprob_eval;
		pptries = _pptries;
		pcount = 0;
	};

	//TODO: make the type of method a parameter instead of two explicitly separated methods!
	void solve(Solution& sl, Timer& t, double max_time);
	void original_solve(Solution& sl, Timer& t, double max_time, double prob_shift = 0.5);

};


class LNS {
private:
	const Data& data;
	const Parameters& par;
	int min_q, max_q;
	int min_k, max_k;
	int lsize;
	int max_iter;
	std::mt19937_64& rng;
	size_t regret_heuristic(const size_t q, Solution& s, std::vector<int>& removed);
	void shaw_removal(const size_t q, Solution& s, std::vector<int>& removed);
	void random_removal(const size_t q, Solution& s, std::vector<int>& removed);
	void worst_removal(const size_t q, Solution& s, std::vector<int>& removed);



public:
	//below are indices for LNS related vectors
	static const int REM_SHAW_TYPE = 0;
	static const int REM_RANDOM_TYPE = 1;
	static const int REM_WORST_TYPE = 2;

	static const int WSHAW_ALPHA = 0;
	static const int WSHAW_BETA = 1;
	static const int WSHAW_GAMMA = 2;

	//some vectors for storing information about the LNS execution
	std::vector<size_t> removal_improve;
	std::vector<size_t> removal_called;
	std::vector<size_t> removal_reinsert;

	size_t total_iter;

	double total_weight;
	std::vector<double> weight_removal;

	LNS(const Data& data_, const Parameters& par_, std::mt19937_64& _rng, int _min_q, int _max_q, int _min_k, int _max_k, int _lsize, int _max_iter) : data(data_), par(par_), rng(_rng) {
		min_q = _min_q;
		max_q = _max_q;
		if (min_q > max_q) min_q = max_q;
		min_k = _min_k;
		max_k = _max_k;
		lsize = _lsize;
		max_iter = _max_iter;
		removal_improve = std::vector<size_t>(3, 0);
		removal_called = std::vector<size_t>(3, 0);
		removal_reinsert = std::vector<size_t>(3, 0);
		total_iter = 0;
		this->total_weight = 1;
		this->weight_removal = std::vector<double>(3, 0.0);
	};

	void solve(Timer& t, Solution& s);

};


class Algorithm {
private:
	const Data& data;
	const Parameters& par;

	bool extract_routes(const Solution& s, std::map< boost::dynamic_bitset<>, Route >& route_pool);

public:
	Algorithm(const Data& data_, const Parameters& par_) : data(data_), par(par_) {};
	ResultInfo solve();
};

void solver(const Data& data_, std::mt19937_64 rng);
PairMovementTuple findOpt(const Data& data, Route route, const std::vector<bool>& routed, int k, int u);
bool is_valid_insertion(const Data& data, const Route& route, int i, int u, double rtime_i);
double c1(const Data& data, int i, int u, int j) {
	return (data.costs[i][u] + data.costs[u][j] - data.costs[i][j]);
};

PairMovementTuple get_best_pd_pair(const Data& data, Route route, const std::vector<bool>& routed, int k);
int write_solution(const Data& data, const Solution& s);
bool build_route_with_roulette(const Data& data,
	Route& route,
	const std::vector<int>& group,
	std::mt19937_64& rng);
void vnd_local_search_pdpal(const Data& data, Solution& s,
	std::mt19937_64& rng,
	int theta_move,
	int theta_swap);
bool vnd_move_neighborhood(const Data& data, Solution& s,
	std::mt19937_64& rng, int theta_move);
bool vnd_swap_neighborhood(const Data& data, Solution& s,
	std::mt19937_64& rng, int theta_swap);

class ALNS {
private:
	const Data& data;
	const Parameters& par;
	std::mt19937_64& rng;

	// Tham số ALNS (có thể tinh chỉnh sau)
	int cL;         // số vòng lặp tối đa không cải thiện
	int c_w;        // sau bao nhiêu iter không cải thiện thì tăng w
	int c_gamma_max;// sau bao nhiêu iter không cải thiện thì tăng destroy limit
	double w_max;   // ngưỡng tệ nhất được chấp nhận (hệ số nhân)
	double w;       // ngưỡng chấp nhận hiện tại
	double w_step;  // bước tăng w
	double gamma_min; // phần trăm nhỏ nhất bị destroy
	double gamma_max; // phần trăm lớn nhất bị destroy hiện tại

	// Destroy operators
	static const int DEST_GREEDY_REQ = 0;
	static const int DEST_RANDOM_REQ = 1;
	static const int DEST_RANDOM_VEH = 2;
	static const int NUM_DEST = 3;

	// Repair operators mới
	static const int REPAIR_CHEAPEST = 0;
	static const int REPAIR_REQ_COMP_PAIR = 1;
	static const int REPAIR_REQ_COMP_TRIPLE = 2;
	static const int REPAIR_LOC_COMP_PAIR = 3;
	static const int REPAIR_LOC_COMP_TRIPLE = 4;
	static const int REPAIR_RANDOM = 5;
	static const int NUM_REPAIR = 6;

	// Thống kê để roulette selection
	std::vector<double> dest_score;
	std::vector<double> dest_prob;
	std::vector<size_t> dest_used;
	std::vector<size_t> dest_success;

	std::vector<double> rep_score;
	std::vector<double> rep_prob;
	std::vector<size_t> rep_used;
	std::vector<size_t> rep_success;

	// Ma trận compatibility (index theo node id, chỉ meaningful cho pickup nodes)
	std::vector< std::vector<double> > request_compat;   // từ (35) dùng tổng 4 terms
	std::vector< std::vector<double> > location_compat;  // dùng max của 4 terms

	int roulette_select(const std::vector<double>& prob_vec);

	// Destroy
	int destroy_greedy_requests(Solution& s, std::vector<int>& removed, int target_q);
	int destroy_random_requests(Solution& s, std::vector<int>& removed, int target_q);
	int destroy_random_vehicles(Solution& s, std::vector<int>& removed, int target_q);

	// Repair
	bool repair_cheapest_insertion(Solution& s, const std::vector<int>& removed, int q);
	bool repair_request_compat_pairs(Solution& s, const std::vector<int>& removed, int q);
	bool repair_request_compat_triples(Solution& s, const std::vector<int>& removed, int q);
	bool repair_location_compat_pairs(Solution& s, const std::vector<int>& removed, int q);
	bool repair_location_compat_triples(Solution& s, const std::vector<int>& removed, int q);
	bool repair_random(Solution& s, const std::vector<int>& removed, int q);

	void update_operator_scores(int d_idx, int r_idx, bool improved_best);


	// Helper: tính compatibility của 1 request với 1 route
	double vehicle_request_pair_compat(const Solution& s, size_t ridx, int pu);
	double vehicle_request_triple_compat(const Solution& s, size_t ridx, int pu);
	double vehicle_location_pair_compat(const Solution& s, size_t ridx, int pu);
	double vehicle_location_triple_compat(const Solution& s, size_t ridx, int pu);

public:
	ALNS(const Data& data_, const Parameters& par_, std::mt19937_64& _rng)
		: data(data_), par(par_), rng(_rng) {

		// Dùng lns_max_iter làm cL cho ALNS
		cL = 50;
		c_w = static_cast<int>(0.5 * cL);
		c_gamma_max = static_cast<int>(0.75 * cL);

		w_max = 1.5;
		w = 1.0;
		w_step = 0.05;

		gamma_min = 0.05;   // 5% request
		gamma_max = 0.4;    // 40% request (giống paper)

		dest_score.assign(NUM_DEST, 1.0);
		dest_prob.assign(NUM_DEST, 1.0 / NUM_DEST);
		dest_used.assign(NUM_DEST, 0);
		dest_success.assign(NUM_DEST, 0);

		rep_score.assign(NUM_REPAIR, 1.0);
		rep_prob.assign(NUM_REPAIR, 1.0 / NUM_REPAIR);
		rep_used.assign(NUM_REPAIR, 0);
		rep_success.assign(NUM_REPAIR, 0);

		// Tiền xử lý compatibility theo (35)
		//void precompute_compatibilities();
	}

	// Cải thiện 1 nghiệm s, update luôn best_global nếu tốt hơn
	Solution improve(Solution& s, Solution& best_global, Timer& t);

	// Tiền xử lý compatibility theo (35)
	void precompute_compatibilities();


};


int main(int argc, char* argv[])
{
	// string inst_path = argv[5];
	// string log_score = argv[3];
	// string log_sol = argv[4];
	// Data data;
	// Parameters par;

	// string inst_path = argv[5];
	// string log_score = argv[3];
	// string log_sol = argv[4];
	// file_log_score.open(log_score);
	// file_log_sol.open(log_sol);
	// par.seed = atoi(argv[1]);
	// par.max_time = atof(argv[2]);
    string inst_path = argv[1];
	Data data;
	Parameters par;
	cout << argv[1];

	string path_score(argv[2]), path_sol(argv[3]);
	double maxtime = atof(argv[4]);
	int seed = stoi(argv[5]);

	file_log_score.open(path_score);
	file_log_sol.open(path_sol);
	par.max_time = maxtime;
	par.seed = seed;

	// printf("Seed: %d\n", par.seed);
	// printf("Max time: %f\n", par.max_time);
	// printf("Log score: %s\n", path_score.c_str());
	// printf("Log sol: %s\n", path_sol.c_str());
	//par.save_log = true;
	//par.write_solution = true;
	// cout << "Seed: " << par.seed << endl;
	// cout << "Max time: " << par.max_time << endl;
	// cout << "Log score: " << log_score << endl;
	// cout << "Log sol: " << log_sol << endl;
	// cout << "Inst path: " << inst_path << endl;
	//par.save_log = true;
	//par.write_solution = true;
    cout << "\nSeed: " << par.seed << endl;
	cout << "Max Time: " << par.max_time << endl;

	printf("Reading instance from file '%s'.\n", inst_path.c_str());
	if (data.read_from_file(inst_path.c_str(), Def::INST_LI_LIM_FORMAT) == Data::READ_FAIL) {
		printf("Failed reading from the file '%s'.\n", inst_path.c_str());
		return EXIT_FAILURE;
	}

	cout.precision(16);

	printd(("Pre-processing.\n"));
	std::mt19937_64 rng(par.seed);
	// Data pre-processing
	Data::pre_process(data);
	Data::compute_conflicts(data);

	printd(("Pre-processing: %i tightenings | %i conflicts\n", data.nref, data.nconf));

	ResultInfo rinfo;
	Algorithm alg(data, par);
	rinfo = alg.solve();

	if (par.print_type == Def::PRINT_TABLE_FORMAT) {
		rinfo.print_table_format(data);
	}
	else if (par.print_type == Def::PRINT_IRACE_FORMAT) {
		rinfo.print_irace_format(data);
	}
	else {
		rinfo.print_human_format(data);
	}

	if (par.write_solution) {
		if (Data::write_solution(data, rinfo.sb, par.solution_file) == Data::WRITE_FAIL)
			printf("Failed writing solution to file %s\n", par.solution_file.c_str());
	}


	return 0;
}



int Data::read_from_stdin(const std::string& option) {
	return read_stream(cin, option);
}

int Data::read_from_file(const char* filename, const std::string& option) {
	ifstream file(filename);
	if (not file.is_open()) return READ_FAIL;

	return read_stream(file, option);
}

void Data::pre_process(Data& data) {
	data.nref = 0;
	for (int i = 1; i < data.nnod - 1; i++) {
		if (data.nodes[i].type != Def::PICKUP_NODE) continue; //only pickups
		int dev = data.nodes[i].pair;
		double oetw = data.nodes[i].etw;
		double oltw = data.nodes[i].ltw;
		double odetw = data.nodes[dev].etw;
		double odltw = data.nodes[dev].ltw;
		//ETW
		data.nodes[i].etw = std::max(data.nodes[i].etw, data.times[0][i] + data.nodes[0].etw);
		data.nodes[dev].etw = std::max(data.nodes[dev].etw, data.times[i][dev] + data.nodes[i].stw + data.nodes[i].etw);
		//LTW
		data.nodes[dev].ltw = std::min(data.nodes[dev].ltw, data.nodes[data.nnod - 1].ltw - (data.times[dev][data.nnod - 1] + data.nodes[dev].stw));
		data.nodes[i].ltw = std::min(data.nodes[i].ltw, data.nodes[dev].ltw - (data.times[i][dev] + data.nodes[i].stw));

		if (oetw != data.nodes[i].etw) data.nref++;
		if (oltw != data.nodes[i].ltw) data.nref++;
		if (odetw != data.nodes[dev].etw) data.nref++;
		if (odltw != data.nodes[dev].ltw) data.nref++;
	}
}

void Data::compute_conflicts(Data& data) {
	data.conflicts = vector< boost::dynamic_bitset<> >(data.nnod, boost::dynamic_bitset<>(data.nnod));;

	data.nconf = 0;
	for (int i = 1; i < data.nnod - 1; i++) {
		if (data.nodes[i].demand <= 0) continue;
		double ei = data.nodes[i].etw;
		double li = data.nodes[i].ltw;
		double si = data.nodes[i].stw;
		int pi = data.nodes[i].pair;
		double epi = data.nodes[pi].etw;
		double lpi = data.nodes[pi].ltw;
		double spi = data.nodes[pi].stw;

		for (int j = i + 1; j < data.nnod - 1; j++) {
			if (i == j || data.nodes[j].demand <= 0) continue;
			double ej = data.nodes[j].etw;
			double lj = data.nodes[j].ltw;
			double sj = data.nodes[j].stw;
			int pj = data.nodes[j].pair;
			double epj = data.nodes[pj].etw;
			double lpj = data.nodes[pj].ltw;
			double spj = data.nodes[pj].stw;

			double tij = data.times[i][j];
			double tji = data.times[j][i];
			double tipi = data.times[i][pi];
			double tjpj = data.times[j][pj];
			double tipj = data.times[i][pj];
			double tjpi = data.times[j][pi];
			double tpij = data.times[pi][j];
			double tpji = data.times[pj][i];
			double tpipj = data.times[pi][pj];
			double tpjpi = data.times[pj][pi];

			//Paths P1=(i,j,n+i,n+j) and P2=(i,j,n+j,n+i)
			bool vp1p2 = true;
			double T_i_j = ei + si + tij;
			double T_i_j_pi = std::max(T_i_j, ej) + sj + tjpi;
			double T_i_j_pj = std::max(T_i_j, ej) + sj + tjpj;
			double T_i_j_pi_pj = std::max(T_i_j_pi, epi) + spi + tpipj;
			double T_i_j_pj_pi = std::max(T_i_j_pj, epj) + spj + tpjpi;
			double T_i_j_pi_pj_dn = std::max(T_i_j_pi_pj, data.nodes[0].etw) + spj + data.times[pj][0];
			double T_i_j_pj_pi_dn = std::max(T_i_j_pj_pi, data.nodes[0].etw) + spi + data.times[pi][0];
			if (T_i_j > lj || (T_i_j_pi > lpi && T_i_j_pj > lpj) || (T_i_j_pi_pj > lpj && T_i_j_pj_pi > lpi) || (T_i_j_pi_pj_dn > data.nodes[0].ltw && T_i_j_pj_pi_dn > data.nodes[0].ltw))
				vp1p2 = false;

			//Paths P3=(j,i,n+i,n+j) and P4=(j,i,n+j,n+i)
			bool vp3p4 = true;
			double T_j_i = ej + sj + tji;
			double T_j_i_pi = std::max(T_j_i, ei) + si + tipi;
			double T_j_i_pj = std::max(T_j_i, ei) + si + tipj;
			double T_j_i_pi_pj = std::max(T_j_i_pi, epi) + spi + tpipj;
			double T_j_i_pj_pi = std::max(T_j_i_pj, epj) + spj + tpjpi;
			double T_j_i_pi_pj_dn = std::max(T_j_i_pi_pj, data.nodes[0].etw) + spj + data.times[pj][0];
			double T_j_i_pj_pi_dn = std::max(T_j_i_pj_pi, data.nodes[0].etw) + spi + data.times[pi][0];
			if (T_j_i > li || (T_j_i_pi > lpi && T_j_i_pj > lpj) || (T_j_i_pi_pj > lpj && T_j_i_pj_pi > lpi) || (T_j_i_pi_pj_dn > data.nodes[0].ltw && T_j_i_pj_pi_dn > data.nodes[0].ltw))
				vp3p4 = false;

			//Path P5=(i,n+i,j,n+j)
			bool vp5 = true;
			double T_i_pi = ei + si + tipi;
			double T_i_pi_j = std::max(T_i_pi, epi) + spi + tpij;
			double T_i_pi_j_pj = std::max(T_i_pi_j, ej) + sj + tjpj;
			double T_i_pi_j_pj_dn = std::max(T_i_pi_j_pj, data.nodes[0].etw) + spj + data.times[pj][0];
			if (T_i_pi_j > lj || T_i_pi_j_pj > lpj || T_i_pi_j_pj_dn > data.nodes[0].ltw)
				vp5 = false;

			//Path P6=(j,n+j,i,n+i)
			bool vp6 = true;
			double T_j_pj = ej + sj + tjpj;
			double T_j_pj_i = std::max(T_j_pj, epj) + spj + tpji;
			double T_j_pj_i_pi = std::max(T_j_pj_i, ei) + si + tipi;
			double T_j_pj_i_pi_dn = std::max(T_j_pj_i_pi, data.nodes[0].etw) + spi + data.times[pi][0];
			if (T_j_pj_i > li || T_j_pj_i_pi > lpi || T_j_pj_i_pi_dn > data.nodes[0].ltw)
				vp6 = false;

			if (not vp1p2 && not vp3p4 && not vp5 && not vp6 && not data.conflicts[i][j]) {
				//printf("Conflict %i x %i\n", i, j);
				data.conflicts[i][j] = true;
				data.conflicts[pi][j] = true;
				data.conflicts[j][pi] = true;
				data.conflicts[pi][pj] = true;
				data.conflicts[j][i] = true;
				data.conflicts[pj][i] = true;
				data.conflicts[i][pj] = true;
				data.conflicts[pj][pi] = true;
				data.nconf++;
			}
		}
	}
}



void Data::read_li_lim_data(std::istream& inst) {
	int vmax, vcap, vspeed; //num. vehicles, vehicles capacity and vehicle speed
	inst >> vmax >> vcap >> vspeed;

	this->vmax = vmax;
	this->vcap = vcap;
	this->vspeed = 1;
	this->nodes = vector<Node>();

	int id, p, d;
	int x, y, q, etw, ltw, st; //position (x,y), demand, time window [e,l], service time, pickup and delivery points
	int nreq = 0;
	while (inst >> id >> x >> y >> q >> etw >> ltw >> st >> p >> d) {
		int type = Def::DEPOT_NODE;
		if (d > 0) {
			p = d;
			type = Def::PICKUP_NODE;
		}
		else if (p > 0)
			type = Def::DELIVERY_NODE;

		max_demand = max(q, max_demand);
		Node n = { id, (double)x, (double)y, q, (double)etw, (double)ltw, (double)st, p, type };
		this->nodes.push_back(n);
		nreq++;
	}

	Node d0 = this->nodes[0];
	d0.id = nreq;
	this->nodes.push_back(d0);
	nreq++;
	this->nnod = nreq;
	this->nreq = (nreq - 2) / 2;
}

void Data::read_umovme_data(std::istream& inst) {
	int vmax, vcap; //num. vehicles, vehicles capacity
	double vspeed; //vehicle speed
	inst >> vmax >> vcap >> vspeed;

	this->vmax = vmax;
	this->vcap = vcap;
	this->vspeed = vspeed;
	this->nodes = vector<Node>();

	int id, p, d;
	double x, y, etw, ltw; //position (x,y), time window [e,l]
	int q, st; //demand, service time, pickup and delivery points
	int nreq = 0;
	while (inst >> id >> x >> y >> q >> etw >> ltw >> st >> p >> d) {
		int type = Def::DEPOT_NODE;
		if (d > 0) {
			p = d;
			type = Def::PICKUP_NODE;
		}
		else if (p > 0)
			type = Def::DELIVERY_NODE;

		max_demand = max(q, max_demand);
		Node n = { id, (double)x, (double)y, q, (double)etw, (double)ltw, (double)st, p, type };
		this->nodes.push_back(n);
		nreq++;
	}

	Node d0 = this->nodes[0];
	d0.id = nreq;
	this->nodes.push_back(d0);
	nreq++;
	this->nnod = nreq;
	this->nreq = (nreq - 2) / 2;
}
//read keywords from the stream (separated by spaces)
std::string read_keyword(std::istream& f) {
	std::string keyword;
	if (f >> keyword)
		return keyword;
	else {
		throw "EOF";
	}
}


void Data::read_sb_data(std::istream& inst) {
	char cline[1024];
	std::string dummy;
	std::string keyword;

	vcost = Def::VEHICLE_COST;

	do {
		keyword = read_keyword(inst);
		//printf("Read: %s\n", keyword.c_str());

		if (keyword[0] == '#') {
			//commentary just ignore it
			inst.getline(cline, 1024);
			continue;
		}
		else if (keyword == "EOF") {
			//end of file
			break;
		}
		else if (keyword[keyword.length() - 1] == ':') {
			keyword = keyword.substr(0, keyword.length() - 1);
		}

		if (keyword == "NAME") {
			getline(inst, dummy);
		}
		else if (keyword == "LOCATION") {
			getline(inst, dummy);
		}
		else if (keyword == "COMMENT") {
			getline(inst, dummy);
		}
		else if (keyword == "TYPE") {
			inst >> dummy;
			if (dummy != "PDPTW") {
				printf("Wrong type %s\n", dummy.c_str());
				exit(-1);
			}
		}
		else if (keyword == "SIZE") {
			inst >> this->nnod;
			this->nreq = (this->nnod - 1) / 2;
		}
		else if (keyword == "DISTRIBUTION") {
			getline(inst, dummy);
		}
		else if (keyword == "ROUTE-TIME") {
			inst >> dummy;
		}
		else if (keyword == "TIME-WINDOW") {
			inst >> dummy;
		}
		else if (keyword == "CAPACITY") {
			inst >> this->vcap;
		}
		else if (keyword == "DEPOT") {
			inst >> dummy;
		}
		else if (keyword == "NODES") {
			for (int i = 0; i < nnod; i++) {
				int id, q, etw, ltw, stw, p, d;
				double lat, lon;
				inst >> id >> lat >> lon >> q >> etw >> ltw >> stw >> p >> d;
				int type = Def::DEPOT_NODE;
				if (d > 0) {
					p = d;
					type = Def::PICKUP_NODE;
				}
				else if (p > 0)
					type = Def::DELIVERY_NODE;

				max_demand = max(q, max_demand);
				Node n = { id, lat, lon, q, (double)etw, (double)ltw, (double)stw, p, type };
				this->nodes.push_back(n);
			}
			Node d0 = this->nodes[0];
			d0.id = nreq;
			nodes.push_back(d0);
			nnod++;
		}
		else if (keyword == "EDGES") {
			times = vector< vector<double> >(nnod, vector<double>(nnod, 0.0));
			costs = vector< vector<double> >(nnod, vector<double>(nnod, 0.0));

			for (int i = 0; i < nnod - 1; i++) {
				for (int j = 0; j < nnod - 1; j++) {
					int t;
					inst >> t;
					times[i][j] = costs[i][j] = static_cast<double>(t);
					max_time = max(static_cast<double>(t), max_time);
					if (i == 0 && j != nnod - 1) {
						costs[i][j] += vcost;
					}
					if (i == 0) {
						costs[nnod - 1][j] = t;
						times[nnod - 1][j] = t;
					}
					if (j == 0) {
						costs[i][nnod - 1] = t;
						times[i][nnod - 1] = t;
					}
				}
			}


			costs[0][nnod - 1] = 0;
		}
		else {
			printf("Unknown keyword %s\n", keyword.c_str());
			exit(-1);
		}


	} while (true);
}

void Data::read_bcp_data(std::istream& inst) {
	int n, vcap, dummy;
	inst >> dummy >> n >> dummy >> vcap >> dummy;

	this->vmax = n; //there is no vehicle restriction in this instances
	this->vcap = vcap;
	this->vspeed = 1;

	this->nodes = vector<Node>();
	int id;
	double x, y;
	int st, q, etw, ltw;
	for (int i = 0; i < 2 * n + 2; i++) {
		inst >> id >> x >> y >> st >> q >> etw >> ltw;
		int pair = 0;
		int type = Def::DEPOT_NODE;
		if (q > 0) {
			pair = n + i;
			type = Def::PICKUP_NODE;
		}
		else if (q < 0) {
			pair = i - n;
			type = Def::DELIVERY_NODE;
		}
		max_demand = max(q, max_demand);
		Node nd = { id, x, y, q, (double)etw, (double)ltw, (double)st, pair, type };
		this->nodes.push_back(nd);
	}

	this->nnod = 2 * n + 2;
	this->nreq = n;
}

double euclidean_distance(double x1, double y1, double x2, double y2) {
	double ed = sqrt(pow(x2 - x1, 2) + pow(y2 - y1, 2));
	return ed;
}

int Data::read_stream(istream& inst, const std::string& option) {
	if (option == Def::INST_LI_LIM_FORMAT) read_li_lim_data(inst);
	else if (option == Def::INST_UMOVME_FORMAT) read_umovme_data(inst);
	else if (option == Def::INST_BCP_FORMAT)  read_bcp_data(inst);
	else {
		read_sb_data(inst);
		return READ_OK;
	}

	/*Build the distance matrix*/
	int msize = this->nnod;

	//allocate objects
	times = vector< vector<double> >(msize, vector<double>(msize, 0.0));
	costs = vector< vector<double> >(msize, vector<double>(msize, 0.0));

	this->vcost = Def::VEHICLE_COST;

	//compute values
	for (int i = 0; i < msize; i++) {
		for (int j = i; j < msize; j++) {
			double d = euclidean_distance(this->nodes[i].x, this->nodes[i].y, this->nodes[j].x, this->nodes[j].y);
			d = d / this->vspeed;
			this->costs[i][j] = d;
			this->costs[j][i] = d;
			this->times[i][j] = d;
			this->times[j][i] = d;

			max_time = max(d, max_time);

			if (i == 0 && j != msize - 1) {
				this->costs[i][j] += vcost;
			}
		}
	}
	costs[0][nnod - 1] = 0;

	return READ_OK;
}


Solution Data::read_solution(const Data& data, istream& sf) {
	string dummy;
	getline(sf, dummy); // name
	getline(sf, dummy); // authors
	getline(sf, dummy); // date
	getline(sf, dummy); // reference
	getline(sf, dummy); // Solution
	Solution s(data.nnod);
	string line;
	while (not sf.eof()) {
		getline(sf, line);
		vector<string> words;
		split(words, line, is_any_of(" "), token_compress_on);
		size_t i = 3; //first node
		Route route(data.nnod);
		int node = data.initial_depot();
		int dem = 0;
		double time = 0;
		while (i < words.size()) {
			int nd = atoi(words[i].c_str());
			if (nd == 0) break;
			route.insert_node(node, nd);
			route.cost += data.costs[node][nd];
			time += data.times[node][nd];
			route.reach_time[nd] = time;
			time = std::max(data.nodes[nd].etw, time) + data.nodes[nd].stw;
			dem += data.nodes[nd].demand;
			route.acc_cap[nd] = dem;
			node = nd;
			i++;
		}
		if (node != data.initial_depot()) {
			route.cost += data.costs[node][data.final_depot()];
			s.insert_route(route);
			s.cost += route.cost;
			route.reach_time[data.final_depot()] = time;
		}
	}

	return s;
}

/**
 * Returns the name of the final solution file in the SINTEF format and the directory where to save it.
 **/
void get_solution_SINTEF_names(const std::string filename, std::string& iname, std::string& dirname) {
	string inst_name = "";
	string dir_name = "";

	string temp = "";
	size_t idx = 0;

	while (idx < filename.size() && filename[idx] != '.') {
		temp += filename[idx];
		if (filename[idx] == '/') { // end of a folder part
			dir_name += temp;
			temp = "";
		}
		idx++;
	}

	iname = temp;
	dirname = dir_name;
}

int Data::write_solution(const Data& data, const Solution& s, const std::string filename) {
	string iname = "", dname = "";
	get_solution_SINTEF_names(filename, iname, dname);
	char full_sol_name[1000];
	sprintf(full_sol_name, "%s.%li_%.2f.txt", iname.c_str(), s.size(), s.cost - (s.size() * Def::VEHICLE_COST));
	string fname = dname + string(full_sol_name);

	ofstream file(fname);
	if (not file.is_open()) return WRITE_FAIL;

	file << "Instance name\t: " << iname << endl;
	file << "Authors\t\t: " << "Carlo Sartori, Luciana Buriol" << endl;
	std::time_t t = std::time(0);   // get time now
	std::tm* now = std::localtime(&t);
	file << "Date\t\t: " << (now->tm_year + 1900) << '-' << (now->tm_mon + 1) << '-' << now->tm_mday << endl;
	file << "Reference\t: " << "reference" << endl;
	file << "Solution" << endl;

	for (size_t i = 0; i < s.size(); i++) {
		file << "Route " << i + 1 << " :";
		const Route& route = s.routes[i];
		int node = route.forward[0];
		while (node != data.final_depot()) {
			file << " " << node;
			node = route.forward[node];
		}
		file << endl;
	}

	file.close();
	return WRITE_OK;
}


bool Validator::validate_solution(const Data& data, const Solution& s) {
	double total_dist = 0; //total solution distance
	vector<bool> visited(data.nnod, false); //check if a node was already visited
	visited[0] = true; visited[data.nnod - 1] = true;

	for (int r = 0; r < (int)s.routes.size(); r++) {
		/*For each route r in solution s*/
		Route route = s.routes[r];

		int node = 0; //first node is the depot (0)
		double rdist = 0; //total distance of route r
		double rtime = 0; //total time of route r
		int load = 0; //total load of vehicle in rotue r

		do {
			//update cost and time
			rdist += data.costs[node][route.forward[node]];
			rtime += data.times[node][route.forward[node]];
			//get next node in route
			node = route.forward[node];
			rtime = std::max(rtime, data.nodes[node].etw);

			if (node != data.initial_depot() && node != data.final_depot() && visited[node]) {
				printf("Node %i has already been visited!\n", node);
				return false;
			}

			//if node is delivery and the pickup pair has not been visited yet, the precedence constraint is violated
			if (data.nodes[node].type == Def::DELIVERY_NODE && visited[data.nodes[node].pair] == false) {
				printf("Pickup was not visited before delivery! %i\n", node);
				return false;
			}

			//if the max time window constraint is violated: reach time > LTW
			if (rtime > data.nodes[node].ltw) {
				printf("%i : Reached %i out of TW: %.4f < %.4f\n", r, node, data.nodes[node].ltw, rtime);
				return false;
			}

			//leave time of node: reach time + service
			rtime += data.nodes[node].stw;

			//update load
			load += data.nodes[node].demand;
			//if the load is smaller than the necessary to serve this delivery, the load constraint is violated
			if (load < 0) {
				printf("load is invalid: %i < %i\n", load, data.nodes[node].demand);
				return false;
			}
			else if (load > data.vcap) { //load is bigger than the maximum allowed
				printf("load invalid: %i\n", load);
				return false;
			}

			//set this node as visited
			visited[node] = true;
		} while (node != data.final_depot());

		//if the route cost calculated does not match the informed
		if (std::abs(route.cost - rdist) > Def::EPSILON) {
			printf("wrong route %i cost : %.4f != %.4f\n", r, route.cost, rdist);
			return false;
		}
		//update the total cost of the solution
		total_dist += rdist;
	}

	//if the solution cost does not match the informed
	if (std::abs((s.cost - total_dist)) > Def::EPSILON) {
		printf("wrong sol dist: %.4f != %.4f\n", s.cost, total_dist);
		return false;
	}

	for (int i = 0; i < data.nnod; i++) {
		if (not visited[i]) return false;
	}

	return true;
}


ResultInfo Algorithm::solve() {
	std::uniform_real_distribution<double> prob(0, 1);
	std::mt19937_64 rng(par.seed);
	Timer t;
	t.start();

	ResultInfo rinfo;

	Constructor con(data, rng);
	Solution s(data.nnod);
	Solution sols[16];
	double rho_min = 0.01, rho_max = 0.04;
	const int POOL_SIZE = 10; // có thể chỉnh
	Solution global_best(data.nnod);

	std::vector<Solution> pool;
	pool.reserve(POOL_SIZE);


	std::uniform_real_distribution<double> prob01(0.0, 1.0);
	std::uniform_real_distribution<double> prob_rho(rho_min, rho_max);

	// chuẩn bị danh sách các pickup node (mỗi pickup tương ứng 1 request)
	std::vector<int> pickup_nodes;
	pickup_nodes.reserve(data.nreq);
	for (int i = 1; i < data.nnod - 1; ++i) {
		if (data.nodes[i].type == Def::PICKUP_NODE) {
			pickup_nodes.push_back(i);
		}
	}

	if ((int)pickup_nodes.size() != data.nreq) {
		std::cerr << "Warning: pickup_nodes.size() != data.nreq, kiểm tra lại dữ liệu!\n";
	}

	int P = 10;
	int theta_move = 5, theta_swap = 5;
	bool first_sol = true;
	rinfo.initial_time = t.elapsed_seconds();

	while ((int)pool.size() < POOL_SIZE && t.elapsed_seconds() < par.max_time) 
	{
	
		Solution s(data.nnod);
		bool infeasible = false;
		while (t.elapsed_seconds() < par.max_time)
		{
			Solution new_s(data.nnod);
			s = new_s;
			infeasible = false;
			// --- 1) Random grouping: gán request vào các "xe" (nhóm) ---
			std::vector<std::vector<int>> vehicle_groups; // mỗi phần tử là list pickup node của 1 xe

			// random order các request
			auto reqs = pickup_nodes;
			std::shuffle(reqs.begin(), reqs.end(), rng);


			for (int u : reqs) {
				double p_assign = prob_rho(rng); // xác suất giữa rho_min và rho_max

				if (!vehicle_groups.empty() && prob01(rng) <= p_assign) {
					// gán vào 1 vehicle ngẫu nhiên
					std::uniform_int_distribution<int> rand_vid(0, (int)vehicle_groups.size() - 1);
					int vid = rand_vid(rng);
					vehicle_groups[vid].push_back(u);
				}
				else {
					// tạo xe mới chỉ chứa request này
					vehicle_groups.push_back(std::vector<int>(1, u));
				}
			}



			for (auto& group : vehicle_groups) {
				// xây route cho 1 xe
				Route route(data.nnod);

				// dùng hàm xây route theo roulette cost cao
				if (!build_route_with_roulette(data, route, group, rng)) {
					infeasible = true;
					break; // solution này fail, bỏ
				}


				// thêm route vào solution
				s.insert_route(route);
				s.cost += route.cost;
			}
			if (!infeasible) {
				// bỏ solution này, thử lại
				//continue;
				break;
			}
		}
		Operation::calculate_solution_fts(data, s);

		vnd_local_search_pdpal(data, s, rng, theta_move, theta_swap);
		Operation::calculate_solution_fts(data, s);

		printd(("Cost = %.2f | %li | %i\n", s.cost, s.size(), Validator::validate_solution(data, s)));
		//sols[i] = s;
		pool.push_back(s);
		if (first_sol) {
			// dùng nghiệm đầu tiên làm si (initial)
			rinfo.si = s;
			global_best = s;
			first_sol = false;
		}
		else if (s.cost + Def::EPSILON < global_best.cost) {
			global_best = s;
		}

	}

	//////Create Initial Solution
	//if (par.initial_constructor == Def::CONSTRUCTOR_GREEDY) { //greedy
	//	s = con.greedy_heuristic();
	//	Operation::calculate_solution_fts(data, s); //greedy constructor does not keep FTS updated
	//}
	//else { //trivial
	//	s = con.trivial_heuristic();
	//	Operation::calculate_solution_fts(data, s); //trivial constructor does not keep FTS updated
	//}
	if (pool.empty()) {
		// fallback: dùng greedy nếu vì lý do nào đó MS bị fail
		Solution s0(data.nnod);
		if (par.initial_constructor == Def::CONSTRUCTOR_GREEDY)
			s0 = con.greedy_heuristic();
		else
			s0 = con.trivial_heuristic();
		Operation::calculate_solution_fts(data, s0);
		rinfo.si = s0;
		rinfo.initial_time = t.elapsed_seconds();
		rinfo.sb = s0;
		rinfo.total_time = t.elapsed_seconds();
		rinfo.iter = 0;

		file_log_score << t.elapsed_seconds() - rinfo.initial_time << "\t"
			<< 0 << "\t" << s0.size() << "\t" << s0.cost << "\t"
			<< Validator::validate_solution(data, s0) << "\t" << s0.node_set.all() << "\n";
		file_log_sol << "#\n";
		write_solution(data, s0);
		return rinfo;
	}

	file_log_score << "Time\tIter\tVehicle\tCost\tValidate\tRequets" << endl;

	printd(("Cost = %.2f | %li | %i\n", global_best.cost, global_best.size(), Validator::validate_solution(data, global_best)));

	//save initial solution	
	Solution sb = global_best;

	size_t iter = 0, inop = 0;

	string logstr = "";
	string slicestr = "";
	string solstr = "";

	map< boost::dynamic_bitset<>, Route > route_pool;
	if (par.use_spp) extract_routes(global_best, route_pool);

	//size_t ages_pert_size;
	//if (par.alg_ages == Def::AGES_ORIGINAL_TYPE) {
	//	ages_pert_size = par.ges_psize;
	//}
	//else {
	//	ages_pert_size = static_cast<size_t>(par.ges_ppsize * data.nreq);
	//}

	//AGES ages(data, rng, par.ges_max_iter, std::max(ages_pert_size, (size_t)1), par.prob_eval);
	//LNS lns(data, par, rng, par.lns_min_q, std::max(static_cast<size_t>(par.lns_max_mult * data.nreq), (size_t)1), par.lns_min_k, par.lns_max_k, par.lns_lsize, par.lns_max_iter);


	double elap_sec = t.elapsed_seconds();
	double obest = global_best.cost;
	size_t perturb_count = 0;

	// === 2. MS-ALNS: lặp cho đến khi hết thời gian ===
	ALNS alns(data, par, rng);
	double last_logged_best = global_best.cost;

	alns.precompute_compatibilities();

	while (t.elapsed_seconds() < par.max_time) {
		// chọn 1 nghiệm trong pool bằng roulette theo fitness = 1 / cost
		std::vector<double> fitness(pool.size(), 0.0);
		double sum_fit = 0.0;
		for (size_t i = 0; i < pool.size(); ++i) {
			if (pool[i].cost > 0.0)
				fitness[i] = 1.0 / pool[i].cost;
			else
				fitness[i] = 1.0;
			sum_fit += fitness[i];
		}

		size_t chosen_idx = 0;
		if (sum_fit <= 0.0) {
			chosen_idx = rng() % pool.size();
		}
		else {
			std::uniform_real_distribution<double> U(0.0, sum_fit);
			double r = U(rng), acc = 0.0;
			for (size_t i = 0; i < pool.size(); ++i) {
				acc += fitness[i];
				if (r <= acc) {
					chosen_idx = i;
					break;
				}
			}
		}

		Solution s = pool[chosen_idx];
		Solution before = s;

		printd(("%li - Best Solution: %.2f\n", iter, global_best.cost));
		double tb_lns = t.elapsed_seconds(); //time before LNS

		// cải thiện nghiệm s bằng ALNS
		//Solution tmp_best = global_best;
		printd(("LNS\n"));
		alns.improve(s, global_best, t);

		printd(("Cost = %.2f | %li | %i\n", s.cost, s.size(), Validator::validate_solution(data, s)));
		rinfo.lns_total_time += (t.elapsed_seconds() - tb_lns);

		// cập nhật lại pool
		pool[chosen_idx] = s;

		// cập nhật best global
		//if (tmp_best.cost - global_best.cost > Def::EPSILON) {
		//	//global_best = s;
		//	rinfo.nimp++;
		//}

		// log 1 số thứ cho ResultInfo
		iter++;
		double elap = t.elapsed_seconds();
		rinfo.total_time = elap;
		rinfo.iter = iter;
		rinfo.sb = global_best;
		rinfo.spp_pool_size = route_pool.size();

		// optional: ghi log từng lần cải thiện best
 		if (global_best.cost + Def::EPSILON < last_logged_best) {
			file_log_score << elap - rinfo.initial_time << "\t" << iter << "\t"
				<< global_best.size() << "\t" << global_best.cost << "\t"
				<< Validator::validate_solution(data, global_best) << "\t"
				<< global_best.node_set.all() << "\n";
			file_log_sol << "#\n";
			write_solution(data, global_best);
			last_logged_best = global_best.cost;
			rinfo.nimp++;
		}
	}

	//while (elap_sec < par.max_time) {

	//	if ((elap_sec <= par.max_time)
	//		|| (par.save_log && (obest - sb.cost) >= Def::EPSILON)) {

	//		//update stored values 
	//		rinfo.total_time = elap_sec;
	//		rinfo.iter = iter;
	//		rinfo.spp_pool_size = route_pool.size();

	//		if ((par.save_log && (obest - sb.cost) >= Def::EPSILON)) {
	//			logstr += to_string(rinfo.nimp) + string(";") + rinfo.to_string(data);
	//			obest = sb.cost;
	//		}
	//	}

	//	double tb_ges = elap_sec; //time before GES
	//	printd(("%li - Best Solution: %.2f\n", iter, sb.cost));

	//	//log scores
	//	file_log_score << elap_sec - rinfo.initial_time << "\t" << iter << "\t" << sb.size() << "\t" << sb.cost << "\t" << Validator::validate_solution(data, sb) << "\t" << sb.node_set.all() << "\n";
	//	// log sol
	//	file_log_sol << "#\n";
	//	write_solution(data, sb);

	//	size_t prev_sol_size = s.size();
	//	printd(("GES\n"));
	//	if (par.alg_ages == Def::AGES_NEW_TYPE) {
	//		ages.solve(s, t, par.max_time);
	//	}
	//	else {
	//		ages.original_solve(s, t, par.max_time, par.prob_eval);
	//	}

	//	printd(("*Cost = %.2f | %li | %i | %i\n", s.cost, s.size(), Validator::validate_solution(data, s), s.node_set.all()));

	//	rinfo.ges_total_time += (t.elapsed_seconds() - tb_ges);
	//	if (prev_sol_size > s.size()) rinfo.ges_num_reduced++;

	//	double prev_cost = s.cost;
	//	double tb_lns = t.elapsed_seconds(); //time before LNS

	//	printd(("LNS\n"));
	//	lns.solve(t, s);
	//	printd(("Cost = %.2f | %li | %i\n", s.cost, s.size(), Validator::validate_solution(data, s)));

	//	rinfo.lns_total_time += (t.elapsed_seconds() - tb_lns);

	//	//double tb_spp = t.elapsed_seconds();
	//	//if (par.use_spp && tb_spp < par.max_time) {
	//	//	bool pool_modified = false;
	//	//	if solution has been modified
	//	//	if (std::abs(s.cost - prev_cost) > Def::EPSILON) {
	//	//		printd(("Adding %li routes to the pool\n", s.size()));
	//	//		pool_modified = extract_routes(s, route_pool);
	//	//	}

	//	//	if (pool_modified) {
	//	//		SPPModel spm;
	//	//		double prev_cost = s.cost;
	//	//		double cpx_value = spm.solve(data, route_pool, s, s.cost < sb.cost ? s : sb);
	//	//		printd(("CPLEX: %.2f | pool = %li | improve = %li\n", cpx_value, route_pool.size(), rinfo.spp_num_improve));
	//	//		if ((cpx_value - sb.cost) < -Def::EPSILON) {
	//	//			if ((cpx_value - prev_cost) < -Def::EPSILON) {
	//	//				rinfo.spp_num_improve++;
	//	//			}
	//	//			printd(("Improved: %f < %f\n", cpx_value, sb.cost));
	//	//		}
	//	//		rinfo.spp_total_time += t.elapsed_seconds() - tb_spp;
	//	//	}
	//	//}

	//	double tb_pert = t.elapsed_seconds();
	//	// if the cost has been improved
	//	if (sb.cost - s.cost >= Def::EPSILON && tb_pert < par.max_time) {
	//		inop = 0;
	//		sb = s;
	//		rinfo.sb = sb;
	//		rinfo.nimp++; //count an improvement
	//	}
	//	else if (tb_pert < par.max_time) { // otherwise perturb
	//		if (prob(rng) < (double)(iter - inop) / iter)
	//			s = sb;

	//		inop++;
	//		// perturb solution
	//		vector<size_t> nodes_routes(data.nnod, Def::NO_ROUTE);
	//		//TODO: this can probably be improved by keeping the information as we go
	//		Operation::get_all_nodes_routes(data, s, nodes_routes);
	//		if (par.alg_ages == Def::AGES_NEW_TYPE) {
	//			Perturb::sampled_perturb(data, par.ppsize * data.nreq, s, nodes_routes, perturb_count, par.prob_eval, rng);
	//		}
	//		else {
	//			Perturb::original_perturb(data, par.ppsize * data.nreq, par.prob_eval, s, perturb_count, nodes_routes, rng);
	//		}
	//	}

	//	iter++;
	//	elap_sec = t.elapsed_seconds();
	//}

	//TODO: is this still necessary?
	sb = global_best;
	//if (sb.cost - s.cost >= Def::EPSILON) {
	//	sb = s;
	//	rinfo.nimp++; //count an improvement
	//}

	rinfo.total_time = t.elapsed_seconds();
	rinfo.iter = iter;
	rinfo.sb = sb;
	rinfo.spp_pool_size = route_pool.size();

	//log scores
	file_log_score << elap_sec - rinfo.initial_time << "\t" << iter << "\t" << sb.size() << "\t" << sb.cost << "\t" << Validator::validate_solution(data, sb) << "\t" << sb.node_set.all() << "\n";
	// log sol
	file_log_sol << "#\n";
	write_solution(data, sb);

	if (par.save_log) {
		ofstream logfile;
		logfile.open(par.log_filename);
		if (not logfile.is_open()) {
			cout << "Error opening file " << par.log_filename << endl;
			exit(-1);
		}
		logfile << "improvements:\n";
		logfile << logstr;
		logfile << "\nsolutions:\n";
		solstr += rinfo.to_string(data);
		logfile << solstr;
		logfile.close();
	}

	return rinfo;
}


//extract routes from solution s and add them to the pool of routes
bool Algorithm::extract_routes(const Solution& s, map< boost::dynamic_bitset<>, Route >& route_pool) {
	bool mod = false;
	for (const Route& route : s.routes) {
		std::pair< std::map<boost::dynamic_bitset<>, Route>::iterator, bool> it = route_pool.insert(make_pair(route.node_set, route));
		if (not it.second && it.first->second.cost > route.cost) {
			it.first->second = route;
			mod = true;
		}
		else if (it.second) {
			mod = true;
		}
	}
	return mod;
}


void Operation::insert_in_route(const Data& data, Route& route, int i, int u) {
	/*set accumulated capacity for node u*/
	route.acc_cap[u] = route.acc_cap[i] + data.nodes[u].demand;

	double departure_time_i = 0.0;//time to leave node i
	if (i != data.initial_depot())
		departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw;

	route.reach_time[u] = departure_time_i + data.times[i][u]; //time to reach node u
	double departure_time_u = std::max(route.reach_time[u], data.nodes[u].etw) + data.nodes[u].stw; //time to leave node u

	int node = route.forward[i]; //future forward of node u
	double rtime_n = departure_time_u + data.times[u][node]; //time to reach node
	//update all reach time and capacity information
	do {
		route.reach_time[node] = rtime_n;
		route.acc_cap[node] += data.nodes[u].demand;

		double departure_time_n = std::max(rtime_n, data.nodes[node].etw) + data.nodes[node].stw;
		rtime_n = departure_time_n + data.times[node][route.forward[node]];
		node = route.forward[node];
	} while (node != route.forward[data.final_depot()]);

	//update route distance
	double add_cost = c_in(data, i, u, route.forward[i]);
	route.insert_node(i, u);
	route.cost += add_cost;
}

/*Remove node u and its delivery pair from route, updating information accordingly*/
void Operation::remove_pair_from_route(const Data& data, Route& route, int u) {
	int v = data.nodes[u].pair;
	int i = route.backward[u];
	double departure_time_i = 0.0;

	if (i != data.initial_depot())
		departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw;

	int node = route.forward[u];
	int add_cap = -data.nodes[u].demand;
	if (node == v) {
		node = route.forward[node];
		add_cap = 0;
	}
	double rtime_n = departure_time_i + data.times[i][node]; //time to reach node 

	//update all reach time and capacity information
	while (node != route.forward[data.final_depot()]) {
		if (node == v) {
			if (route.backward[node] == u) {
				rtime_n -= data.times[i][node];
				rtime_n += data.times[i][route.forward[node]];
			}
			else {
				rtime_n -= data.times[route.backward[node]][node];
				rtime_n += data.times[route.backward[node]][route.forward[node]];
			}
			add_cap = 0;
		}
		else {
			route.reach_time[node] = rtime_n;
			route.acc_cap[node] += add_cap;

			double departure_time_n = std::max(rtime_n, data.nodes[node].etw) + data.nodes[node].stw;
			rtime_n = departure_time_n + data.times[node][route.forward[node]];
		}
		node = route.forward[node];
	}

	//update route distance
	double add_cost = -c_in(data, route.backward[u], u, route.forward[u]);
	route.remove_node(u);
	add_cost += (-c_in(data, route.backward[v], v, route.forward[v]));
	route.remove_node(v);
	route.cost += add_cost;
}

void Operation::calculate_route_fts(const Data& data, Route& route) {
	int node = data.final_depot();
	double fts_n1 = data.nodes[node].ltw - std::max(route.reach_time[node], data.nodes[node].etw);
	route.fts[node] = fts_n1;
	node = route.backward[node];
	do {
		double start_serv_n = std::max(route.reach_time[node], data.nodes[node].etw);
		double fts_n = data.nodes[node].ltw - start_serv_n;
		fts_n = std::min(fts_n1, fts_n) + start_serv_n - route.reach_time[node];
		fts_n1 = fts_n;
		route.fts[node] = fts_n;
		node = route.backward[node];
	} while (node != data.initial_depot());
}

void Operation::calculate_solution_fts(const Data& data, Solution& s) {
	for (size_t r = 0; r < s.size(); r++) {
		calculate_route_fts(data, s.routes[r]);
	}
}

/*Cost to insert node u between i and j*/
double Operation::c_in(const Data& data, int i, int u, int j) {
	return (data.costs[i][u] + data.costs[u][j] - data.costs[i][j]);
}


PairMovementTuple Operation::search_insertion_location(const Data& data, Route& route, int u, std::mt19937_64& rng, bool random) {
	std::uniform_real_distribution<double> prob(0, 1);
	PairMovementTuple best_pair;
	best_pair.cost = Def::INF;

	int i = data.initial_depot(); //u will be inserted after i in route
	int n_sz = 0;
	do {
		int k = route.forward[i];
		double departure_time_i = 0.0; //time to leave node i (default is when i == 0)	
		if (i != data.initial_depot())
			departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

		double rtime_u = departure_time_i + data.times[i][u];
		double start_serv_u = std::max(rtime_u, data.nodes[u].etw);

		if (start_serv_u > data.nodes[u].ltw) //assuming triangular inequality, if i->u is invalid, any path i->j->u will also be invalid
			break;

		double departure_time_u = start_serv_u + data.nodes[u].stw;
		double new_rtime_k = departure_time_u + data.times[u][k];

		bool valid = true;
		if ((new_rtime_k - route.reach_time[k]) > route.fts[k]) {
			valid = false;
		}
		double icost = Operation::c_in(data, i, u, route.forward[i]);
		//checks if inserting u after i in route does not violate constraints
		if (valid && (random || icost <= best_pair.cost)) {
			route.insert_node(i, u);
			int v = data.nodes[u].pair; //the delivery pair of pickup node u
			int j = u; //v will be inserted after j in route

			double rtime_j = departure_time_i + data.times[i][j]; //time to reach node j (in this case, u)

			route.acc_cap[u] = route.acc_cap[i];
			/*try to insert node v after every node j untill the depot*/
			while (j != data.final_depot()) {
				/*If the vehicle is overloaded at node j, node v can't be inserted AFTER it (solution will be infeasible)'*/
				if (route.acc_cap[j] + data.nodes[u].demand > data.vcap)
					break;

				double departure_time_j = std::max(rtime_j, data.nodes[j].etw) + data.nodes[j].stw;
				double rtime_v = departure_time_j + data.times[j][v];
				double start_serv_v = std::max(rtime_v, data.nodes[v].etw);

				if (start_serv_v > data.nodes[v].ltw) { //assuming triangular inequality, if j->v is invalid, any path j->h->v will also be invalid
					break;
				}

				int m = route.forward[j];
				double departure_time_v = start_serv_v + data.nodes[v].stw;
				double new_rtime_m = departure_time_v + data.times[v][m];

				bool valid2 = true;
				if ((new_rtime_m - route.reach_time[m]) > (route.fts[m])) {
					valid2 = false;
				}

				/*Checks if inserting v after j in route 2 does not violate constraints*/
				if (valid2) {
					double ci = Operation::c_in(data, i, u, route.forward[u]) + Operation::c_in(data, j, v, route.forward[j]);
					n_sz++;
					if ((not random && ci < best_pair.cost) || (random && prob(rng) <= 1.0 / n_sz)) {
						//only set pair if solution gets better			
						best_pair.back_u = i; best_pair.u = u;
						best_pair.back_v = j; best_pair.v = v;
						best_pair.cost = ci;
					}
				}
				rtime_j = departure_time_j + data.times[j][route.forward[j]];
				j = route.forward[j];
			}
			route.remove_node(u);
		}
		i = route.forward[i];
	} while (i != data.final_depot());

	return best_pair;
}


PairMovementTuple Operation::search_insertion_location_with_waiting(const Data& data, Route& route, int u, std::mt19937_64& rng, bool random) {
	std::uniform_real_distribution<double> prob(0.0, 1.0);
	PairMovementTuple best_pair;
	best_pair.cost = Def::INF;

	const double phi_c = 1.0;  // trọng số travel cost
	const double phi_w = 0.2;  // trọng số waiting time

	int i = data.initial_depot(); // u sẽ được chèn sau i trong route
	int n_sz = 0;                 // cho cơ chế random (reservoir sampling)

	do {
		int k = route.forward[i];
		double departure_time_i = 0.0; // thời gian rời node i (0 nếu là depot đầu)

		if (i != data.initial_depot()) {
			departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw;
		}

		// thời gian đến u nếu chèn sau i
		double rtime_u = departure_time_i + data.times[i][u];
		double start_serv_u = std::max(rtime_u, data.nodes[u].etw);

		// nếu vượt ltw thì i->u đã invalid, theo giả định triangle thì i->j->u cũng invalid => break
		if (start_serv_u > data.nodes[u].ltw)
			break;

		double wait_u = std::max(0.0, data.nodes[u].etw - rtime_u); // waiting tại u
		double departure_time_u = start_serv_u + data.nodes[u].stw;

		// check fts ở node k sau khi chèn u trước
		double new_rtime_k = departure_time_u + data.times[u][k];
		bool valid = true;
		if ((new_rtime_k - route.reach_time[k]) > route.fts[k]) {
			valid = false;
		}

		double icost_travel = Operation::c_in(data, i, u, route.forward[i]);

		// nếu insert u sau i có thể khả thi và travel cost không quá tệ so với best hiện tại
		if (valid && (random || icost_travel <= best_pair.cost)) {
			route.insert_node(i, u);
			int v = data.nodes[u].pair; // node delivery tương ứng
			int j = u;                  // v sẽ được chèn sau j

			// thời gian đến j (ở đây j = u) sau khi rời i
			double rtime_j = departure_time_i + data.times[i][j];

			// cập nhật acc_cap tại u (y như hàm gốc)
			route.acc_cap[u] = route.acc_cap[i];

			// thử chèn v sau mọi node j cho đến depot cuối
			while (j != data.final_depot()) {
				// nếu tại j đã quá tải capacity thì không thể chèn v sau j
				if (route.acc_cap[j] + data.nodes[u].demand > data.vcap)
					break;

				double departure_time_j = std::max(rtime_j, data.nodes[j].etw) + data.nodes[j].stw;
				double rtime_v = departure_time_j + data.times[j][v];
				double start_serv_v = std::max(rtime_v, data.nodes[v].etw);

				// nếu v vượt ltw thì j->v invalid, triangle inequality => j->h->v cũng invalid => break
				if (start_serv_v > data.nodes[v].ltw) {
					break;
				}

				double wait_v = std::max(0.0, data.nodes[v].etw - rtime_v); // waiting tại v

				int m = route.forward[j];
				double departure_time_v = start_serv_v + data.nodes[v].stw;
				double new_rtime_m = departure_time_v + data.times[v][m];

				bool valid2 = true;
				if ((new_rtime_m - route.reach_time[m]) > route.fts[m]) {
					valid2 = false;
				}

				// nếu chèn v sau j vẫn không vi phạm fts
				if (valid2) {
					// travel cost tăng thêm khi chèn u, v (như hàm gốc)
					double travel_inc =
						Operation::c_in(data, i, u, route.forward[u]) +
						Operation::c_in(data, j, v, route.forward[j]);

					// tổng waiting (chỉ tính tại u và v – đơn giản, không recalc toàn route)
					double wait_inc = wait_u + wait_v;

					// cost ghép travel + waiting
					double ci = phi_c * travel_inc + phi_w * wait_inc;

					n_sz++;
					if ((!random && ci < best_pair.cost) ||
						(random && prob(rng) <= 1.0 / (double)n_sz)) {

						best_pair.back_u = i;
						best_pair.u = u;
						best_pair.back_v = j;
						best_pair.v = v;
						best_pair.cost = ci;
					}
				}

				// chuyển sang node tiếp theo j' trong route hiện tại
				rtime_j = departure_time_j + data.times[j][route.forward[j]];
				j = route.forward[j];
			}

			// bỏ u ra khỏi route để thử vị trí i khác
			route.remove_node(u);
		}

		i = route.forward[i];
	} while (i != data.final_depot());

	return best_pair;
}


PairMovementTuple Operation::search_all_insertion_locations(const Data& data, Route& route, int u, int rindex, std::mt19937_64& rng, bool random) {
	PairMovementTuple pmt;
	pmt = search_insertion_location(data, route, u, rng, random);
	pmt.r1 = rindex;
	pmt.r2 = rindex;
	return pmt;
}

size_t Operation::get_node_route(const Solution& s, int u) {
	for (size_t r = 0; r < s.size(); r++) {
		if (s.routes[r].has_node(u)) return r;
	}
	return Def::NO_ROUTE;
}

void Operation::get_all_nodes_routes(const Data& data, const Solution& s, std::vector<size_t>& nr) {
	for (size_t r = 0; r < s.size(); r++) {
		int node = s.routes[r].forward[data.initial_depot()];
		while (node != data.final_depot()) {
			nr[node] = r;
			node = s.routes[r].forward[node];
		}
	}
}

void Operation::compute_route_values(const Data& data, Route& route) {
	int u = data.initial_depot();
	double rtime = 0.0;
	int cap = 0;
	double cost = 0.0;
	while (u != data.final_depot()) {
		int fu = route.forward[u];
		route.reach_time[u] = rtime;
		route.acc_cap[u] = cap + data.nodes[u].demand;
		double serv_time_u = std::max(rtime, data.nodes[u].etw);
		double leave_time_u = serv_time_u + data.nodes[u].stw;
		rtime = leave_time_u + data.times[u][fu];
		cost += data.costs[u][fu];
		cap = route.acc_cap[u];
		u = fu;
	}

	route.reach_time[u] = rtime;
	route.acc_cap[u] = 0;
	route.cost = cost;
}

void Operation::remove_pairs_from_solution(const Data& data, const size_t q, const vector<int>& pairs, Solution& s) {
	vector<bool> rmod(s.size(), false);
	for (size_t i = 0; i < q; i++) {
		size_t r = get_node_route(s, pairs[i]);
		rmod[r] = true;
		int u = pairs[i];
		int v = data.nodes[u].pair;
		s.routes[r].remove_node(u);
		s.routes[r].remove_node(v);
	}

	for (size_t i = 0; i < rmod.size(); i++) {
		if (rmod[i]) {
			s.cost -= s.routes[i].cost;
			compute_route_values(data, s.routes[i]);
			calculate_route_fts(data, s.routes[i]);
			s.cost += s.routes[i].cost;
		}
	}
}

//case where routes of each node are known in advance
void Operation::remove_pairs_from_solution(const Data& data, const size_t q, const vector<int>& pairs, const vector<size_t>& nr, Solution& s) {
	for (size_t i = 0; i < q; i++) {
		size_t r = nr[pairs[i]];
		int u = pairs[i];
		int v = data.nodes[u].pair;
		s.routes[r].remove_node(u);
		s.routes[r].remove_node(v);
	}

	for (size_t i = 0; i < q; i++) {
		size_t r = nr[pairs[i]];
		s.cost -= s.routes[r].cost;
		compute_route_values(data, s.routes[r]);
		calculate_route_fts(data, s.routes[r]);
		s.cost += s.routes[r].cost;
	}
}

PairMovementTuple Operation::sampled_search_insertion_location(const Data& data, Route& route, int u, size_t& tries, std::mt19937_64& rng, double prob_eval, PairMovementTuple pm) {
	std::uniform_real_distribution<double> prob(0, 1);
	PairMovementTuple best_pair = pm;

	int i = data.initial_depot(); //u will be inserted after i in route
	do {
		int k = route.forward[i];
		double departure_time_i = 0.0; //time to leave node i (default is when i == 0)	
		if (i != data.initial_depot())
			departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

		double rtime_u = departure_time_i + data.times[i][u];
		double start_serv_u = std::max(rtime_u, data.nodes[u].etw);

		if (start_serv_u > data.nodes[u].ltw) //assuming triangular inequality, if i->u is invalid, any path i->j->u will also be invalid
			return best_pair;

		double departure_time_u = start_serv_u + data.nodes[u].stw;
		double new_rtime_k = departure_time_u + data.times[u][k];

		bool valid = true;
		if ((new_rtime_k - route.reach_time[k]) > route.fts[k]) {
			valid = false;
		}

		//checks if inserting u after i in route does not violate constraints
		if (valid) {
			route.insert_node(i, u);
			int v = data.nodes[u].pair; //the delivery pair of pickup node u
			int j = u; //v will be inserted after j in route

			double rtime_j = departure_time_i + data.times[i][j]; //time to reach node j (in this case, u)

			route.acc_cap[u] = route.acc_cap[i];
			/*try to insert node v after every node j untill the depot*/
			while (j != data.final_depot()) {
				/*If the vehicle is overloaded at node j, node v can't be inserted AFTER it (solution will be infeasible)'*/
				if (route.acc_cap[j] + data.nodes[u].demand > data.vcap)
					break;

				double departure_time_j = std::max(rtime_j, data.nodes[j].etw) + data.nodes[j].stw;
				double rtime_v = departure_time_j + data.times[j][v];
				double start_serv_v = std::max(rtime_v, data.nodes[v].etw);

				if (start_serv_v > data.nodes[v].ltw) { //assuming triangular inequality, if j->v is invalid, any path j->h->v will also be invalid
					break;
				}

				int m = route.forward[j];
				double departure_time_v = start_serv_v + data.nodes[v].stw;
				double new_rtime_m = departure_time_v + data.times[v][m];

				bool valid2 = true;
				if ((new_rtime_m - route.reach_time[m]) > (route.fts[m])) {
					valid2 = false;
				}

				/*Checks if inserting v after j in route 2 does not violate constraints*/
				if (valid2) {
					if (prob(rng) <= prob_eval) { //probabilistic acceptance
						tries++;
						double ci = Operation::c_in(data, i, u, route.forward[u]) + Operation::c_in(data, j, v, route.forward[j]);
						if (ci < best_pair.cost) {
							//only set pair if solution gets better			
							best_pair.back_u = i; best_pair.u = u;
							best_pair.back_v = j; best_pair.v = v;
							best_pair.cost = ci;
						}
					}
				}

				rtime_j = departure_time_j + data.times[j][route.forward[j]];
				j = route.forward[j];
			}
			route.remove_node(u);
		}
		i = route.forward[i];
	} while (i != data.final_depot());

	return best_pair;
}

void Perturb::sampled_perturb(const Data& data, const size_t max_perturb, Solution& s, std::vector<size_t>& nr, size_t& ncount, double prob_eval, std::mt19937_64& rng, size_t forb_route) {
	std::uniform_int_distribution<int> rand_req(1, data.nnod - 2);
	double ptries = 100;
	size_t perturb = 0;
	while (perturb < max_perturb) {
		int u = rand_req(rng);
		u = data.nodes[u].type == Def::PICKUP_NODE ? u : data.nodes[u].pair;
		size_t r = nr[u]; //route of node u 
		if (r != Def::NO_ROUTE && r != forb_route) {
			int bu = s.routes[r].backward[u];
			int bdu = s.routes[r].backward[data.nodes[u].pair];
			s.cost -= s.routes[r].cost;
			Operation::remove_pair_from_route(data, s.routes[r], u);
			Operation::calculate_route_fts(data, s.routes[r]);
			size_t newr = Perturb::sampled_reinsert(data, prob_eval, ptries, u, s, rng, forb_route);
			if (newr == Def::NO_ROUTE) {
				Operation::insert_in_route(data, s.routes[r], bu, u);
				Operation::insert_in_route(data, s.routes[r], bdu, data.nodes[u].pair);
				Operation::calculate_route_fts(data, s.routes[r]);
			}
			else {
				ncount++;
				nr[u] = newr; //update node route index
				nr[data.nodes[u].pair] = newr;
			}
			s.cost += s.routes[r].cost;
			perturb++;
		}
	}

	//TODO: check this update
	s.cost = 0;
	for (Route& route : s.routes) {
		s.cost += route.cost;
	}
}

size_t Perturb::sampled_reinsert(const Data& data, const double prob_eval, const double ptries, const int u, Solution& s, std::mt19937_64& rng, size_t forb_route) {
	PairMovementTuple pm;
	size_t first_route = rng() % s.size();
	size_t r = first_route;
	//size_t max_tries = ptries*(data.nnod*data.nnod);
	size_t tries = 0;
	do {
		if (r != forb_route) {
			int oback_u = pm.back_u;
			int oback_v = pm.back_v;
			pm = Operation::sampled_search_insertion_location(data, s.routes[r], u, tries, rng, prob_eval, pm);
			pm.r1 = ((oback_u == pm.back_u) && (oback_v == pm.back_v)) ? pm.r1 : r;
		}
		r = (r + 1) % s.size();
	} while (pm.back_u == Def::NO_NODE && r != first_route);

	if (pm.back_u == Def::NO_NODE) {
		return Def::NO_ROUTE;
	}

	s.cost -= s.routes[pm.r1].cost;
	Operation::insert_in_route(data, s.routes[pm.r1], pm.back_u, pm.u);
	Operation::insert_in_route(data, s.routes[pm.r1], pm.back_v, pm.v);
	Operation::calculate_route_fts(data, s.routes[pm.r1]);
	s.cost += s.routes[pm.r1].cost;

	return pm.r1;
}


void Perturb::random_pd_shift(const Data& data, Solution& s, std::vector<size_t>& nr, std::mt19937_64& rng, size_t forb_route) {
	std::uniform_int_distribution<int> rand_req(1, data.nnod - 2);
	PairMovementTuple pm;
	size_t first_route = rng() % s.size();
	size_t r = first_route;

	int u = rand_req(rng);
	while (nr[u] == forb_route || nr[u] == Def::NO_ROUTE) u = rand_req(rng);
	u = data.nodes[u].type == Def::PICKUP_NODE ? u : data.nodes[u].pair;

	size_t ru = nr[u]; //route of node u
	do {
		if (r != forb_route && r != ru) {
			int oback_u = pm.back_u;
			int oback_v = pm.back_v;
			pm = Operation::search_insertion_location(data, s.routes[r], u, rng, true);
			pm.r2 = ((oback_u == pm.back_u) && (oback_v == pm.back_v)) ? pm.r2 : r;
		}
		r = (r + 1) % s.size();
	} while (pm.back_u == Def::NO_NODE && r != first_route);

	if (pm.back_u == Def::NO_NODE) {
		return;
	}
	pm.r1 = ru;
	Route& route1 = s.routes[pm.r1];
	Route& route2 = s.routes[pm.r2];

	s.cost -= route1.cost + route2.cost;
	Operation::remove_pair_from_route(data, route1, pm.u);
	Operation::insert_in_route(data, route2, pm.back_u, pm.u);
	Operation::insert_in_route(data, route2, pm.back_v, pm.v);
	nr[pm.u] = pm.r2;
	nr[pm.v] = pm.r2;

	Operation::calculate_route_fts(data, route1);
	Operation::calculate_route_fts(data, route2);

	s.cost += route1.cost + route2.cost;
}


void Perturb::random_pd_swap(const Data& data, Solution& s, std::vector<size_t>& nr, std::mt19937_64& rng, size_t forb_route) {
	std::uniform_int_distribution<int> rand_req(1, data.nnod - 2);

	int u = rand_req(rng);
	while (nr[u] == forb_route || nr[u] == Def::NO_ROUTE) u = rand_req(rng);
	int x = rand_req(rng);
	while (nr[u] == nr[x] || nr[x] == forb_route || nr[x] == Def::NO_ROUTE) x = rand_req(rng);

	u = data.nodes[u].type == Def::PICKUP_NODE ? u : data.nodes[u].pair;
	x = data.nodes[x].type == Def::PICKUP_NODE ? x : data.nodes[x].pair;

	Route route1 = s.routes[nr[u]]; //route of node u
	Route route2 = s.routes[nr[x]];

	Operation::remove_pair_from_route(data, route1, u);
	Operation::calculate_route_fts(data, route1);
	//insert in route 1
	PairMovementTuple rand_pair_1 = Operation::search_insertion_location(data, route1, x, rng);
	if (rand_pair_1.u == Def::NO_NODE) return;

	Operation::remove_pair_from_route(data, route2, x);
	Operation::calculate_route_fts(data, route2);
	//insert int route 2
	PairMovementTuple rand_pair_2 = Operation::search_insertion_location(data, route2, u, rng);
	if (rand_pair_2.u == Def::NO_NODE) return;

	rand_pair_1.r1 = nr[u]; rand_pair_1.r2 = nr[x];
	rand_pair_2.r1 = nr[u]; rand_pair_2.r2 = nr[x];

	if (rand_pair_1.u != Def::NO_NODE && rand_pair_2.u != Def::NO_NODE) {
		Route& route1 = s.routes[rand_pair_1.r1];
		Route& route2 = s.routes[rand_pair_1.r2];

		s.cost -= route1.cost + route2.cost;

		Operation::remove_pair_from_route(data, route1, rand_pair_2.u);
		Operation::remove_pair_from_route(data, route2, rand_pair_1.u);

		Operation::insert_in_route(data, route1, rand_pair_1.back_u, rand_pair_1.u);
		Operation::insert_in_route(data, route1, rand_pair_1.back_v, rand_pair_1.v);
		Operation::insert_in_route(data, route2, rand_pair_2.back_u, rand_pair_2.u);
		Operation::insert_in_route(data, route2, rand_pair_2.back_v, rand_pair_2.v);

		nr[rand_pair_1.u] = rand_pair_1.r1;
		nr[rand_pair_1.v] = rand_pair_1.r1;
		nr[rand_pair_2.u] = rand_pair_2.r2;
		nr[rand_pair_2.v] = rand_pair_2.r2;

		Operation::calculate_route_fts(data, route1);
		Operation::calculate_route_fts(data, route2);

		s.cost += route1.cost + route2.cost;
	}

}


void Perturb::original_perturb(const Data& data, const size_t psize, const double prob_shift, Solution& s, size_t& pcount, vector<size_t>& nr, std::mt19937_64& rng, size_t forb_route) {
	if (s.size() <= 2) return; //all movements are based on two routes, can't move with only one route (note the other is virtually removed)

	std::uniform_real_distribution<double> prob(0, 1);
	size_t perturb = 0;
	double ocost = s.cost;
	//vector<size_t> nr(data.nnod, Def::NO_ROUTE);

	while (perturb < psize) {
		if (prob(rng) <= prob_shift) Perturb::random_pd_shift(data, s, nr, rng, forb_route);
		else Perturb::random_pd_swap(data, s, nr, rng, forb_route);

		if (std::abs(ocost - s.cost) > Def::EPSILON) {
			pcount++;
		}
		ocost = s.cost;
		perturb++;
	}
}


struct RelatePair {
	double cost;
	int u;

	RelatePair() {
		cost = Def::INF;
		u = Def::NO_NODE;
	}
};

//auxiliary stuff (it could be implemented as an overloaded operator in the above struct!)
bool comp_relate_pair(const RelatePair& rp1, const RelatePair& rp2) {
	return rp1.cost < rp2.cost;
}

double compute_max_reach_time(const Data& data, const Solution& s);
void compute_relatedness(const Data& data, const Parameters& par, const Solution& s, const std::vector<size_t>& nr, std::vector<RelatePair>& rvec, int u, double maxrt);

void LNS::solve(Timer& t, Solution& s) {
	std::uniform_real_distribution<double> prob(0, 1);
	std::uniform_int_distribution<size_t> rand_q(static_cast<size_t>(min_q), static_cast<size_t>(max_q));

	weight_removal[LNS::REM_SHAW_TYPE] = par.lns_wrem[LNS::REM_SHAW_TYPE];
	weight_removal[LNS::REM_RANDOM_TYPE] = par.lns_wrem[LNS::REM_RANDOM_TYPE] + par.lns_wrem[LNS::REM_SHAW_TYPE];
	weight_removal[LNS::REM_WORST_TYPE] = par.lns_wrem[LNS::REM_WORST_TYPE] + par.lns_wrem[LNS::REM_RANDOM_TYPE] + par.lns_wrem[LNS::REM_SHAW_TYPE];
	total_weight = par.lns_wrem[LNS::REM_WORST_TYPE] + par.lns_wrem[LNS::REM_RANDOM_TYPE] + par.lns_wrem[LNS::REM_SHAW_TYPE];

	vector<double> lhist(lsize, s.cost);
	Solution sbest = s;
	int iter = 0;
	int inop = 0;
	vector<int> removed(max_q, Def::NO_NODE);

	vector<int> pens(data.nnod, 0);

	while (inop < par.lns_max_iter && t.elapsed_seconds() < par.max_time) {
		size_t q = rand_q(rng);
		q = q > static_cast<size_t>(data.nreq) ? static_cast<size_t>(data.nreq) : q;
		int removal_type = 0;

		Solution sl = s;
		double p = prob(rng) * total_weight;
		if (p <= weight_removal[LNS::REM_SHAW_TYPE]) {
			shaw_removal(q, sl, removed);
			removal_type = LNS::REM_SHAW_TYPE;
		}
		else if (p <= weight_removal[LNS::REM_RANDOM_TYPE]) {
			random_removal(q, sl, removed);
			removal_type = LNS::REM_RANDOM_TYPE;
		}
		else if (p <= weight_removal[LNS::REM_WORST_TYPE]) {
			worst_removal(q, sl, removed);
			removal_type = LNS::REM_WORST_TYPE;
		}

		removal_called[removal_type] += 1;
		size_t num_rein = regret_heuristic(q, sl, removed);

		bool imp = false;
		if (num_rein == q) {
			//only gets here if all requests were reinserted
			removal_reinsert[removal_type] += 1;

			//and now the LAHC acceptance part
			int x = iter % lsize;
			if (sl.cost <= lhist[x] || sl.cost <= sbest.cost) {
				if (sl.cost - sbest.cost < -Def::EPSILON) {
					removal_improve[removal_type] += 1;
					sbest = sl;
					inop = 0;
					imp = true;
				}
				s = sl;
			}
			else {
				//reset solution to the best if not accepted (doing it or not does not change significantly the solution quality)
				s = sbest;
			}
			lhist[x] = min(lhist[x], s.cost);
		}

		if (imp) {
			printd(("%i - New Solution: %.2f | %i | %i | %.2f\n", iter, sbest.cost, Validator::validate_solution(data, sbest), imp, ((double)q / data.nreq) * 100.00));
		}

		iter++;
		inop++;
		total_iter++;
	}
	sbest.clear_routes();
	s = sbest;
}


size_t LNS::regret_heuristic(const size_t q, Solution& s, vector<int>& removed) {
	//generator of the k in k-regret heuristic
	std::uniform_int_distribution<size_t> rand_k(static_cast<size_t>(par.lns_min_k), static_cast<size_t>(par.lns_max_k));
	size_t k = par.lns_min_k == par.lns_max_k ? par.lns_min_k : rand_k(rng);
	k = (k >= s.size()) ? s.size() : k;

	dynamic_bitset<> added(removed.size()); //bitset to identify added requests
	vector< vector<PairMovementTuple> > moves(removed.size(), vector<PairMovementTuple>(s.size())); //movements available for each removed request
	vector< vector<PairMovementTuple> > moves_cache(removed.size(), vector<PairMovementTuple>(s.size())); //cache of already computed movements (used for speedup)
	dynamic_bitset<> route_modified(s.size()); //bit set indicating whether a route has been modified 
	route_modified.set(); //at first, all routes have been modified

	while (added.count() < q) {
		//for each removed request compute the best insertion in each route
		for (size_t i = 0; i < q; i++) { //for each ith-removed request 
			if (added[i]) continue;
			for (size_t r = 0; r < s.size(); r++) { //for each rth-route
				if (not route_modified[r]) { //if route r has not been modified its movement is the same
					moves[i][r] = moves_cache[i][r];
				}
				else {
					moves[i][r] = Operation::search_insertion_location(data, s.routes[r], removed[i], rng);
					moves[i][r].r1 = r;
					moves[i][r].r2 = r;
					moves_cache[i][r] = moves[i][r]; //update cache
				}
			}
			sort(moves[i].begin(), moves[i].end()); //sort moves of ith-request according to their cost
		}

		//reset because now all have been computed
		route_modified.reset();

		double max_reg = -Def::INF;
		size_t max_i = Def::NO_NODE;
		for (size_t i = 0; i < q; i++) { //for each removed request
			if (added[i]) continue;
			if (isinf(moves[i][0].cost)) { //if a request has NO insertion position now, it won't have in the future, we may stop earlier
				return 0;
			}

			//compute total regret for ith-request
			double reg = 0;
			for (size_t m = 1; m < k; m++) { //for each m <= k
				reg += (moves[i][m].cost - moves[i][0].cost);
				if (isinf(reg)) break;
			}

			//update maximum regret and index
			if (reg > max_reg) {
				max_i = i;
				max_reg = reg;
			}
		}

		if (max_i == (size_t)Def::NO_NODE) { //if no request could be inserted (does it even reach here with such state?)
			return 0;
		}

		//perform the insertion movement
		PairMovementTuple& pmt = moves[max_i][0];
		s.cost -= s.routes[pmt.r1].cost;
		Operation::insert_in_route(data, s.routes[pmt.r1], pmt.back_u, pmt.u);
		Operation::insert_in_route(data, s.routes[pmt.r1], pmt.back_v, pmt.v);
		Operation::calculate_route_fts(data, s.routes[pmt.r1]);
		s.cost += s.routes[pmt.r1].cost;

		//update bitsets accordingly
		route_modified[pmt.r1] = true;
		added[max_i] = true;
	}

	return added.count();
}

void LNS::worst_removal(const size_t q, Solution& s, vector<int>& removed) {
	std::uniform_real_distribution<double> prob(0, 1);
	vector<RelatePair> rvec(data.nreq + 1);
	size_t ridx = 0;

	vector<size_t> nr(data.nnod, Def::NO_ROUTE); //route of each node
	Operation::get_all_nodes_routes(data, s, nr);

	for (int i = 1; i < data.nnod - 1; i++) {
		if (data.nodes[i].type == Def::PICKUP_NODE) {
			int pi = i;
			int di = data.nodes[i].pair;
			int ri = nr[i];
			int fpi = s.routes[ri].forward[pi];
			int bpi = s.routes[ri].backward[pi];
			int fdi = s.routes[ri].forward[di];
			int bdi = s.routes[ri].backward[di];
			if (fpi == di)
				rvec[ridx].cost = -((data.times[bpi][pi] + data.times[pi][di] + data.times[di][fdi]) - data.times[bpi][fdi]);
			else
				rvec[ridx].cost = -(((data.times[bpi][pi] + data.times[pi][fpi]) - data.times[bpi][fpi]) + ((data.times[bdi][di] + data.times[di][fdi]) - data.times[bdi][fdi]));
			rvec[ridx].u = i;
			ridx++;
		}
	}

	const double p = 6;
	size_t idx = 0;
	dynamic_bitset<> rm(data.nnod, false);
	while (idx < q) {
		double y = prob(rng);
		size_t rk = pow(y, p) * (ridx - idx + 1);
		std::nth_element(rvec.begin(), rvec.begin() + rk, rvec.end(), comp_relate_pair);

		if (rvec[rk].u == Def::NO_NODE || rm[rvec[rk].u]) continue;
		removed[idx++] = rvec[rk].u;
		rm[rvec[rk].u] = true;
		rvec[rk].cost = Def::INF;
		rvec[rk].u = Def::NO_NODE;
	}

	Operation::remove_pairs_from_solution(data, q, removed, nr, s);
}

void LNS::random_removal(const size_t q, Solution& s, vector<int>& removed) {
	std::uniform_int_distribution<int> rand_req(1, data.nnod - 2);
	dynamic_bitset<> rm(data.nnod, false);
	size_t idx = 0;
	while (idx < q) {
		int ru = rand_req(rng);
		ru = data.nodes[ru].type == Def::PICKUP_NODE ? ru : data.nodes[ru].pair;
		if (not rm[ru]) {
			rm[ru] = true;
			removed[idx++] = ru;
		}
	}

	Operation::remove_pairs_from_solution(data, q, removed, s);
}

void LNS::shaw_removal(const size_t q, Solution& s, vector<int>& removed) {
	std::uniform_int_distribution<int> rand_req(1, data.nnod - 2);
	std::uniform_real_distribution<double> prob(0, 1);

	vector<size_t> nr(data.nnod, Def::NO_ROUTE); //route of each node
	Operation::get_all_nodes_routes(data, s, nr);

	vector< vector<RelatePair> > rmat(data.nnod);

	double p = 6;
	int u = rand_req(rng);
	u = data.nodes[u].type == Def::PICKUP_NODE ? u : data.nodes[u].pair;
	size_t idx = 0;
	removed[idx++] = u;

	//TODO: keep the max reach time updated in the solution structure for more efficiency
	double max_reach_time = compute_max_reach_time(data, s);
	compute_relatedness(data, par, s, nr, rmat[u], u, max_reach_time);

	dynamic_bitset<> rm(data.nnod, false);
	rm[u] = true;
	while (idx < q) {
		int ru = removed[rng() % idx];
		for (size_t i = 0; i < rmat[ru].size(); i++) {
			if (rmat[ru][i].u != Def::NO_NODE && rm[rmat[ru][i].u])
				rmat[ru][i].cost = Def::INF;
		}

		double y = prob(rng);
		size_t rk = pow(y, p) * (rmat[ru].size() - idx + 1);
		std::nth_element(rmat[ru].begin(), rmat[ru].begin() + rk, rmat[ru].end(), comp_relate_pair);

		if (isinf(rmat[ru][rk].cost)) continue; //if, for some reason, the selected movement is not valid (this should NEVER be triggered though)

		removed[idx++] = rmat[ru][rk].u;
		rm[rmat[ru][rk].u] = true;
		if (idx < q) {
			compute_relatedness(data, par, s, nr, rmat[rmat[ru][rk].u], rmat[ru][rk].u, max_reach_time);
		}
	}

	Operation::remove_pairs_from_solution(data, q, removed, nr, s);
}

double compute_max_reach_time(const Data& data, const Solution& s) {
	double maxrt = 0;
	for (size_t r = 0; r < s.size(); r++) {
		if ((s.routes[r].reach_time[data.final_depot()] - maxrt) > Def::EPSILON) maxrt = s.routes[r].reach_time[data.final_depot()];
	}
	return maxrt;
}

void compute_relatedness(const Data& data, const Parameters& par, const Solution& s, const vector<size_t>& nr, vector<RelatePair>& rvec, int u, double maxrt) {
	int i = u;

	double maxct = data.max_time; //the maximum cost for normalization
	int maxde = data.max_demand; //max demand also for normalization
	//TODO: do we really need to normalize? Some works seem to point otherwise (e.g., Parragh Matheuristic)

	double a = par.lns_wshaw[LNS::WSHAW_ALPHA], b = par.lns_wshaw[LNS::WSHAW_BETA], c = par.lns_wshaw[LNS::WSHAW_GAMMA];
	for (int j = 1; j < data.nnod - 1; j++) {
		if (i == j) continue;
		if (data.nodes[j].type == Def::DELIVERY_NODE) continue;
		int di = data.nodes[i].pair;
		int dj = data.nodes[j].pair;
		RelatePair rp;
		rp.cost =
			a * (data.times[i][j] / maxct + data.times[di][dj] / maxct)
			+ b * (std::abs(s.routes[nr[i]].reach_time[i] / maxrt - s.routes[nr[j]].reach_time[j] / maxrt)
				+ std::abs(s.routes[nr[di]].reach_time[di] / maxrt - s.routes[nr[dj]].reach_time[dj] / maxrt))
			+ c * (std::abs((double)data.nodes[i].demand / maxde - (double)data.nodes[j].demand / maxde));

		rp.u = j;
		rvec.push_back(rp);
	}
}


size_t random_route(const Solution& s, std::mt19937_64& rng);

void AGES::solve(Solution& sl, Timer& t, double max_time) {
	if (sl.size() < 2) return;

	std::uniform_real_distribution<double> prob(0, 1);
	size_t iter = 0;

	while (sl.size() > 1 && iter < max_iter && t.elapsed_seconds() < max_time && sl.size() >= 2) {
		printd(("%li - Size: %li\n", iter, sl.size()));
		Solution s = sl;
		vector<int> pen_count(data.nnod, 1); //penalty counter
		vector<size_t> nodes_routes(data.nnod, Def::NO_ROUTE);
		Operation::get_all_nodes_routes(data, sl, nodes_routes);
		size_t r = random_route(s, rng);
		Route& route = s.routes[r];

		stack<int> nlist; //list of un-assigned nodes		
		//remove all nodes from route keeping LIFO order
		int node = route.forward[data.initial_depot()];
		while (node != data.final_depot()) {
			if (data.nodes[node].type == Def::PICKUP_NODE) {
				nlist.push(node);
				s.node_set[node] = false;
				nodes_routes[node] = Def::NO_ROUTE;
			}
			node = route.forward[node];
		}

		size_t best_unassign = nlist.size();
		while (sl.size() > 1 && iter < max_iter && not nlist.empty() && t.elapsed_seconds() < max_time) {
			node = nlist.top(); nlist.pop();
			PairMovementTuple move;
			size_t r2 = rng() % s.size();
			size_t first_route = r2;

			do {
				if (r2 != r) {
					PairMovementTuple mv = Operation::search_all_insertion_locations(data, s.routes[r2], node, r2, rng, true);
					//get the first random movement that is valid! (this is still as random as it gets, and fast)
					if (mv.u != Def::NO_NODE) {
						move = mv;
						break;
					}
				}
				r2 = (r2 + 1) % s.size();
			} while (r2 != first_route);

			if (move.u != Def::NO_NODE) { //there is at least one movement
				//apply it to the route
				s.cost -= s.routes[move.r1].cost;
				Operation::insert_in_route(data, s.routes[move.r1], move.back_u, move.u);
				Operation::insert_in_route(data, s.routes[move.r1], move.back_v, move.v);
				s.node_set[move.u] = s.node_set[move.v] = true;
				s.cost += s.routes[move.r1].cost;
				Operation::calculate_route_fts(data, s.routes[move.r1]);
			}
			else { //it could not be inserted in any route
				pen_count[node] += 1;

				int kmax = 1;
				vector<PairMovementTuple> rms;
				rms = try_remove_pair(data, s, pen_count, node, r, kmax, true);

				if (rms[0].u == Def::NO_NODE) {
					//remove with kmax=2
					rms = try_remove_pair(data, s, pen_count, node, r, ++kmax, true);
				}

				if (rms[0].u != Def::NO_NODE) {
					int t = 0;
					s.cost -= s.routes[rms[t].r1].cost;
					Operation::remove_pair_from_route(data, s.routes[rms[t].r1], rms[t].u);
					s.node_set[rms[t].u] = s.node_set[data.nodes[rms[t].u].pair] = false;
					nlist.push(rms[t].u);
					nodes_routes[rms[t].u] = Def::NO_ROUTE;
					nodes_routes[data.nodes[rms[t].u].pair] = Def::NO_ROUTE;
					t++;

					if (kmax == 2) {
						Operation::remove_pair_from_route(data, s.routes[rms[t].r1], rms[t].u);
						s.node_set[rms[t].u] = s.node_set[data.nodes[rms[t].u].pair] = false;
						nlist.push(rms[t].u);
						nodes_routes[rms[t].u] = Def::NO_ROUTE;
						nodes_routes[data.nodes[rms[t].u].pair] = Def::NO_ROUTE;
						t++;
					}
					Operation::insert_in_route(data, s.routes[rms[t].r1], rms[t].back_u, rms[t].u);
					Operation::insert_in_route(data, s.routes[rms[t].r1], rms[t].back_v, rms[t].v);
					s.node_set[rms[t].u] = s.node_set[data.nodes[rms[t].u].pair] = true;
					nodes_routes[rms[t].u] = rms[t].r1;
					nodes_routes[data.nodes[rms[t].u].pair] = rms[t].r1;
					s.cost += s.routes[rms[t].r1].cost;
					Operation::calculate_route_fts(data, s.routes[rms[t].r1]);
				}
				else {
					nlist.push(node);
				}

				Perturb::sampled_perturb(data, psize, s, nodes_routes, pcount, pprob_eval, rng, r);
				iter++;
			}

			if (nlist.size() < best_unassign) {
				best_unassign = nlist.size();
				iter = 0;
			}
		}

		if (nlist.empty() && (s.cost - s.routes[r].cost) < sl.cost) {
			s.cost -= s.routes[r].cost;
			s.remove_route(r);
			sl = s;
			//iter=0;
			s.node_set.set();
			s.clear_routes();
		}
	}

	sl.node_set.set();
}

std::vector<PairMovementTuple> AGES::try_remove_pair(const Data& data, const Solution& s, const std::vector<int>& pen_count, int u, size_t ru, int kmax, bool random_insertion) {
	std::vector<PairMovementTuple> rms(kmax + 1);
	Solution sl = s;
	int pbest = std::numeric_limits<int>::max();
	size_t first_route = rng() % s.size();
	size_t r = first_route;

	do {
		//avoid selecting the old route of u, it is, in practice, deleted
		if (r == ru) {
			r = (r + 1) % s.size();
			continue;
		}
		int i = s.routes[r].forward[data.initial_depot()];
		int j = s.routes[r].forward[i];

		while (i != data.final_depot()) {
			int nd1 = i;
			int nd2 = Def::NO_NODE;

			if (data.nodes[nd1].type == Def::PICKUP_NODE && pen_count[nd1] < pbest) {
				boost::dynamic_bitset<> ns = s.routes[r].node_set;
				ns[nd1] = false;
				ns[data.nodes[nd1].pair] = false;
				if (kmax == 2 && data.nodes[j].type == Def::PICKUP_NODE && pen_count[nd1] + pen_count[j] < pbest) {
					nd2 = j;
					if (nd2 != Def::NO_NODE && data.nodes[nd2].type == Def::PICKUP_NODE) {
						ns[nd2] = false;
						ns[data.nodes[nd2].pair] = false;
					}
				}

				if ((kmax == 1 || (kmax == 2 && nd2 != Def::NO_NODE)) && (ns & data.conflicts[u]).none()) {
					Route rr = s.routes[r];
					PairMovementTuple move;
					Operation::remove_pair_from_route(data, rr, nd1);
					if (nd2 != Def::NO_NODE) Operation::remove_pair_from_route(data, rr, nd2);
					Operation::calculate_route_fts(data, rr);
					move = Operation::search_all_insertion_locations(data, rr, u, r, rng, random_insertion);
					if (move.u != Def::NO_NODE) {
						pbest = pen_count[nd1] + (kmax == 2 ? pen_count[nd2] : 0);
						PairMovementTuple pmt1, pmt2;
						pmt1.u = nd1; pmt1.r1 = r;
						pmt2.u = nd2; pmt2.r1 = r;
						int t = 0;
						rms[t++] = pmt1;
						if (kmax == 2) rms[t++] = pmt2;
						rms[t] = move;
						if (pbest == kmax) return rms; //kmax is the lowest value possible for pbest
					}
				}
			}

			if (kmax == 1)
				i = s.routes[r].forward[i];
			else {
				j = s.routes[r].forward[j];
				if (j == data.final_depot()) {
					i = s.routes[r].forward[i];
					j = s.routes[r].forward[i];
				}
			}

		}
		r = (r + 1) % s.size();
	} while (r != first_route);

	return rms;
}

size_t random_route(const Solution& s, std::mt19937_64& rng) {
	std::uniform_int_distribution<size_t> rand_route(0, s.size() - 1);
	return rand_route(rng);
}

void AGES::original_solve(Solution& sl, Timer& t, double max_time, double prob_shift) {
	std::uniform_real_distribution<double> prob(0, 1);
	size_t iter = 0;

	while (sl.size() > 1 && iter < max_iter && t.elapsed_seconds() < max_time) {
		printd(("%li - Size: %li\n", iter, sl.size()));
		vector<int> pen_count(data.nnod, 1); //penalty counter
		Solution s = sl;
		vector<size_t> nodes_routes(data.nnod, Def::NO_ROUTE);
		Operation::get_all_nodes_routes(data, sl, nodes_routes);
		size_t r = random_route(s, rng);
		Route& route = s.routes[r];

		stack<int> nlist; //list of un-assigned nodes
		//remove all nodes from route keeping LIFO order
		int node = route.forward[data.initial_depot()];
		while (node != data.final_depot()) {
			if (data.nodes[node].type == Def::PICKUP_NODE) {
				nlist.push(node);
				s.node_set[node] = false;
				nodes_routes[node] = Def::NO_ROUTE;
			}
			node = route.forward[node];
		}

		size_t best_unassign = nlist.size();
		while (sl.size() > 1 && iter < max_iter && not nlist.empty() && t.elapsed_seconds() < max_time) {
			node = nlist.top(); nlist.pop();
			PairMovementTuple move;
			size_t r2 = rng() % s.size();
			size_t first_route = r2;

			do {
				if (r2 != r) {
					PairMovementTuple mv = Operation::search_all_insertion_locations(data, s.routes[r2], node, r2, rng, true);
					//get the first random movement that is valid! (this is still as random as it gets, and fast)
					if (mv.u != Def::NO_NODE) {
						move = mv;
						break;
					}
				}
				r2 = (r2 + 1) % s.size();
			} while (r2 != first_route);

			if (move.u != Def::NO_NODE) { //there is at least one movement
				//apply it to the route
				s.cost -= s.routes[move.r1].cost;
				Operation::insert_in_route(data, s.routes[move.r1], move.back_u, move.u);
				Operation::insert_in_route(data, s.routes[move.r1], move.back_v, move.v);
				s.node_set[move.u] = s.node_set[move.v] = true;
				s.cost += s.routes[move.r1].cost;
				Operation::calculate_route_fts(data, s.routes[move.r1]);
			}
			else { //it could not be inserted in any route
				pen_count[node] += 1;

				int kmax = 1;
				vector<PairMovementTuple> rms;
				rms = try_remove_pair(data, s, pen_count, node, r, kmax, true);
				if (rms[0].u == Def::NO_NODE) {
					rms = try_remove_pair(data, s, pen_count, node, r, ++kmax, true);
				}

				if (rms[0].u != Def::NO_NODE) {
					int t = 0;
					s.cost -= s.routes[rms[t].r1].cost;
					Operation::remove_pair_from_route(data, s.routes[rms[t].r1], rms[t].u);
					s.node_set[rms[t].u] = s.node_set[data.nodes[rms[t].u].pair] = false;
					nlist.push(rms[t].u);
					nodes_routes[rms[t].u] = Def::NO_ROUTE;
					nodes_routes[data.nodes[rms[t].u].pair] = Def::NO_ROUTE;
					t++;

					if (kmax == 2) {
						Operation::remove_pair_from_route(data, s.routes[rms[t].r1], rms[t].u);
						s.node_set[rms[t].u] = s.node_set[data.nodes[rms[t].u].pair] = false;
						nlist.push(rms[t].u);
						nodes_routes[rms[t].u] = Def::NO_ROUTE;
						nodes_routes[data.nodes[rms[t].u].pair] = Def::NO_ROUTE;
						t++;
					}
					Operation::insert_in_route(data, s.routes[rms[t].r1], rms[t].back_u, rms[t].u);
					Operation::insert_in_route(data, s.routes[rms[t].r1], rms[t].back_v, rms[t].v);
					s.node_set[rms[t].u] = s.node_set[data.nodes[rms[t].u].pair] = true;
					nodes_routes[rms[t].u] = rms[t].r1;
					nodes_routes[data.nodes[rms[t].u].pair] = rms[t].r1;
					s.cost += s.routes[rms[t].r1].cost;
					Operation::calculate_route_fts(data, s.routes[rms[t].r1]);
				}
				else {
					nlist.push(node);
				}

				Perturb::original_perturb(data, psize, prob_shift, s, pcount, nodes_routes, rng, r);
				iter += psize;
			}

			if (nlist.size() < best_unassign) {
				best_unassign = nlist.size();
				iter = 0;
			}
		}

		if (nlist.empty()) {
			s.cost -= s.routes[r].cost;
			s.remove_route(r);
			sl = s;
			//iter=0;
			s.node_set.set();
			s.clear_routes();
		}
	}

	sl.node_set.set();
}


Solution Constructor::trivial_heuristic() {
	Solution s(data.nnod); //solution to be returned

	for (int i = 0; i < data.nnod; i++) {
		if (data.nodes[i].type != Def::PICKUP_NODE) continue;
		Route route(data.nnod);
		route = insert_in_route(route, data.initial_depot(), i);
		route = insert_in_route(route, i, data.nodes[i].pair);
		s.insert_route(route);
		s.cost += route.cost;
	}

	//return the constructed feasible solution
	return s;
}


/*Check if inserting u after node i in route is a valid movement*/
bool Constructor::is_valid_insertion(const Route& route, int i, int u, double rtime_i) {
	bool valid = false;
	double departure_time_i = 0.0; //default case is when i == 0

	if (i != data.initial_depot())
		departure_time_i = std::max(rtime_i, data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

	double rtime_u = departure_time_i + data.times[i][u]; //time to reach node u from i
	double start_serv_u = std::max(rtime_u, data.nodes[u].etw); //time for service to start at node u
	//If service start at node u before its latest time window, and if the vehicle is not overloaded
	if (start_serv_u <= data.nodes[u].ltw && route.acc_cap[i] + data.nodes[u].demand <= data.vcap) {
		double departure_time_u = start_serv_u + data.nodes[u].stw; //time to leave node u
		int node = route.forward[i]; //future forward of node u
		double rtime_n = departure_time_u + data.times[u][node]; //time to reach node

		valid = true;
		//Check each following time window so that there is no violation of it
		do {
			double departure_time_n = std::max(rtime_n, data.nodes[node].etw);

			if (departure_time_n > data.nodes[node].ltw) {
				valid = false;
				break;
			}
			else if (std::abs(departure_time_n - std::max(route.reach_time[node], data.nodes[node].etw)) <= Def::EPSILON) {
				//if the time to start service at node is the same as before, the rest of the route will have no modifications
				break;
			}

			departure_time_n += data.nodes[node].stw;
			rtime_n = departure_time_n + data.times[node][route.forward[node]];
			node = route.forward[node];
		} while (node != route.forward[data.final_depot()]);
	}

	return valid;
}


/*Cost type 1 to insert node u between i and j*/
double Constructor::c1(int i, int u, int j) {
	return (data.costs[i][u] + data.costs[u][j] - data.costs[i][j]);
}

/*Insert node u after node i in route, updating information accordingly*/
Route Constructor::insert_in_route(Route route, int i, int u) {
	/*set accumulated capacity for node u*/
	route.acc_cap[u] = route.acc_cap[i] + data.nodes[u].demand;

	double departure_time_i = 0.0;//time to leave node i
	if (i != data.initial_depot())
		departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw;

	route.reach_time[u] = departure_time_i + data.times[i][u];  //time to reach node u
	double departure_time_u = std::max(route.reach_time[u], data.nodes[u].etw) + data.nodes[u].stw; //time to leave node u

	int node = route.forward[i]; //future forward of node u
	double rtime_n = departure_time_u + data.times[u][node]; //time to reach node
	//update all reach time and capacity information
	do {
		route.reach_time[node] = rtime_n;
		route.acc_cap[node] += data.nodes[u].demand;

		double departure_time_n = std::max(rtime_n, data.nodes[node].etw) + data.nodes[node].stw;
		rtime_n = departure_time_n + data.times[node][route.forward[node]];
		node = route.forward[node];
	} while (node != route.forward[data.final_depot()]);

	//update route cost
	double add_dist = data.costs[i][u] + data.costs[u][route.forward[i]] - data.costs[i][route.forward[i]];
	route.insert_node(i, u);
	route.cost += add_dist;

	return route;
}


/*Get the PD pair that minimizes cost cost when inserting in route*/
PairMovementTuple Constructor::get_best_pd_pair(Route route, const std::vector<bool>& routed, int k) {
	PairMovementTuple bp; //best pair for insertion
	std::vector<PairMovementTuple> vb;

	for (int u = 1; u < data.nnod - 1; u++) { //u is the node trying to be inserted
		if (routed[u] == true || data.nodes[u].type == Def::DELIVERY_NODE)
			continue;

		int i = 0;// u will be inserted after i in route
		do {

			if (is_valid_insertion(route, i, u, route.reach_time[i])) { //if inserting u after i in route is a valid insertion
				//Route or_route = route; //keep original route
				route.insert_node(i, u); //insert node u in route
				int v = data.nodes[u].pair; //v is the delivery pair of node u
				int j = u; //v will be inserted after j in route
				double departure_time_i = 0.0; //time to leave node i (default is when i == 0)

				if (i != data.initial_depot())
					departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

				double rtime_j = departure_time_i + data.times[i][j]; //time to reach node j (in this case, u)
				/*try to insert node v after every node j untill the depot*/
				while (j != data.final_depot()) {
					/*If the vehicle is overloaded at node j, node v can't be inserted AFTER it (solution will be infeasible)'*/
					if (route.acc_cap[j] + data.nodes[u].demand > data.vcap)
						break;
					if (is_valid_insertion(route, j, v, rtime_j)) {
						PairMovementTuple mp(i, u, route.forward[u], j, v, route.forward[j], Def::NO_ROUTE, Def::NO_ROUTE, false, (c1(i, u, route.forward[u]) + c1(j, v, route.forward[j])));

						if ((int)vb.size() < k) vb.push_back(mp);
						else {
							int mini = -1;
							for (int p = 0; p < k; p++) {
								if (vb[p].cost > mp.cost)
									if ((mini >= 0 && vb[p].cost > vb[mini].cost) || (mini < 0)) mini = p;
							}

							if (mini >= 0) {
								vb[mini] = mp;
							}
						}
					}
					double departure_time_j = std::max(rtime_j, data.nodes[j].etw) + data.nodes[j].stw;
					rtime_j = departure_time_j + data.times[j][route.forward[j]];
					j = route.forward[j];
				}
				//Roll back route to its original state
				route.remove_node(u);
			}
			i = route.forward[i];
		} while (i != data.final_depot());
	}
	if (vb.size() >= 1) {
		std::uniform_int_distribution<size_t> chooser(0, vb.size() - 1);
		bp = vb[chooser(rng)];
	}

	return bp;
}


/*Get the first node to insert in route*/
int Constructor::get_route_first_node(const std::vector<bool>& routed, int type) {
	int n = -1;
	if (type == 1) {
		double d = Def::INF;
		double t = Def::INF;
		for (int i = 1; i < data.nnod - 1; i++) {
			if (data.nodes[i].type == Def::PICKUP_NODE
				&& routed[i] == false
				&& data.nodes[i].etw <= t) {
				if (std::abs(t - data.nodes[i].etw) <= Def::EPSILON) {
					if (d >= data.costs[0][i]) {
						n = i;
						d = data.costs[0][i];
					}
				}
				else {
					n = i;
					t = data.nodes[i].etw;
					d = data.costs[0][i];
				}
			}
		}
	}
	else {
		double cost = Def::INF;
		for (int i = 1; i < data.nnod - 1; i++) {
			if (data.nodes[i].type == Def::DELIVERY_NODE || routed[i]) continue;
			double icost = data.costs[data.initial_depot()][i] + data.costs[i][data.nodes[i].pair] + data.costs[data.nodes[i].pair][data.final_depot()];
			if (icost <= cost) {
				cost = icost;
				n = i;
			}
		}
	}

	return n;
}

Solution Constructor::greedy_heuristic(int k) {
	Solution s(data.nnod); //solution to be returned
	std::vector<bool> routed(data.nnod, false); //indicates wheter a node was already routed
	int req_attended = 0;	//indicates how many requests have been attended

	/*While there are requests to be attended and vehicles to do so*/
	while (req_attended < data.nreq) {
		Route route(data.nnod);
		int u = get_route_first_node(routed, 1);
		int back_u = 0;
		int back_v = u;
		//while there are PD pairs to be inserted in this route
		while (u != Def::NO_NODE) {
			req_attended++;
			//Insert PD pair in route
			route = insert_in_route(route, back_u, u); //pickup node
			route = insert_in_route(route, back_v, data.nodes[u].pair); //delivery node
			//mark it as routed
			routed[u] = true;
			routed[data.nodes[u].pair] = true;
			//Get another PD pair to insert
			PairMovementTuple best_pd = get_best_pd_pair(route, routed, k);
			back_u = best_pd.back_u;
			u = best_pd.u;
			//	printf("r.d = %.4f\n", route.cost);
			//route.print();
			back_v = best_pd.back_v;
		}
		//if no node could be inserted in this route, it is an error
		if (route.size() == 0)
			break;
		//insert the new route in solution	
		s.insert_route(route);
		s.cost += route.cost;
	}

	//if not all requests were attended, there is an error
	if (req_attended < data.nreq) {
		std::cout << "Could not find feasible solution" << std::endl;
		exit(-1);
	}

	//return the constructed feasible solution
	return s;
}


bool is_valid_insertion(const Data& data, const Route& route, int i, int u, double rtime_i) {
	bool valid = false;
	double departure_time_i = 0.0; //default case is when i == 0

	if (i != data.initial_depot())
		departure_time_i = std::max(rtime_i, data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

	double rtime_u = departure_time_i + data.times[i][u]; //time to reach node u from i
	double start_serv_u = std::max(rtime_u, data.nodes[u].etw); //time for service to start at node u
	//If service start at node u before its latest time window, and if the vehicle is not overloaded
	if (start_serv_u <= data.nodes[u].ltw && route.acc_cap[i] + data.nodes[u].demand <= data.vcap) {
		double departure_time_u = start_serv_u + data.nodes[u].stw; //time to leave node u
		int node = route.forward[i]; //future forward of node u
		double rtime_n = departure_time_u + data.times[u][node]; //time to reach node

		valid = true;
		//Check each following time window so that there is no violation of it
		do {
			double departure_time_n = std::max(rtime_n, data.nodes[node].etw);

			if (departure_time_n > data.nodes[node].ltw) {
				valid = false;
				break;
			}
			else if (std::abs(departure_time_n - std::max(route.reach_time[node], data.nodes[node].etw)) <= Def::EPSILON) {
				//if the time to start service at node is the same as before, the rest of the route will have no modifications
				break;
			}

			departure_time_n += data.nodes[node].stw;
			rtime_n = departure_time_n + data.times[node][route.forward[node]];
			node = route.forward[node];
		} while (node != route.forward[data.final_depot()]);
	}

	return valid;
}

PairMovementTuple findOpt(const Data& data, Route route, const std::vector<bool>& routed, int k, int u)
{
	PairMovementTuple bp; //best pair for insertion
	std::vector<PairMovementTuple> vb;

	int i = 0;// u will be inserted after i in route
	do {

		if (is_valid_insertion(data, route, i, u, route.reach_time[i])) { //if inserting u after i in route is a valid insertion
			//Route or_route = route; //keep original route
			route.insert_node(i, u); //insert node u in route
			int v = data.nodes[u].pair; //v is the delivery pair of node u
			int j = u; //v will be inserted after j in route
			double departure_time_i = 0.0; //time to leave node i (default is when i == 0)

			if (i != data.initial_depot())
				departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

			double rtime_j = departure_time_i + data.times[i][j]; //time to reach node j (in this case, u)
			/*try to insert node v after every node j untill the depot*/
			while (j != data.final_depot()) {
				/*If the vehicle is overloaded at node j, node v can't be inserted AFTER it (solution will be infeasible)'*/
				if (route.acc_cap[j] + data.nodes[u].demand > data.vcap)
					break;
				if (is_valid_insertion(data, route, j, v, rtime_j)) {
					PairMovementTuple mp(i, u, route.forward[u], j, v, route.forward[j], Def::NO_ROUTE, Def::NO_ROUTE, false, (c1(data, i, u, route.forward[u]) + c1(data, j, v, route.forward[j])));

					if ((int)vb.size() < k) vb.push_back(mp);
					else {
						int mini = -1;
						for (int p = 0; p < k; p++) {
							if (vb[p].cost > mp.cost)
								if ((mini >= 0 && vb[p].cost > vb[mini].cost) || (mini < 0)) mini = p;
						}

						if (mini >= 0) {
							vb[mini] = mp;
						}
					}
				}
				double departure_time_j = std::max(rtime_j, data.nodes[j].etw) + data.nodes[j].stw;
				rtime_j = departure_time_j + data.times[j][route.forward[j]];
				j = route.forward[j];
			}
			//Roll back route to its original state
			route.remove_node(u);
		}
		i = route.forward[i];
	} while (i != data.final_depot());
	if (vb.size() >= 1)  bp = vb[0];
	return bp;
}


PairMovementTuple get_best_pd_pair(const Data& data, Route route, const std::vector<bool>& routed, int k) {
	PairMovementTuple bp; //best pair for insertion
	std::vector<PairMovementTuple> vb;

	for (int u = 1; u < data.nnod - 1; u++) { //u is the node trying to be inserted
		if (routed[u] == true || data.nodes[u].type == Def::DELIVERY_NODE)
			continue;

		int i = 0;// u will be inserted after i in route
		do {

			if (is_valid_insertion(data, route, i, u, route.reach_time[i])) { //if inserting u after i in route is a valid insertion
				//Route or_route = route; //keep original route
				route.insert_node(i, u); //insert node u in route
				int v = data.nodes[u].pair; //v is the delivery pair of node u
				int j = u; //v will be inserted after j in route
				double departure_time_i = 0.0; //time to leave node i (default is when i == 0)

				if (i != data.initial_depot())
					departure_time_i = std::max(route.reach_time[i], data.nodes[i].etw) + data.nodes[i].stw; //time to leave node i

				double rtime_j = departure_time_i + data.times[i][j]; //time to reach node j (in this case, u)
				/*try to insert node v after every node j untill the depot*/
				while (j != data.final_depot()) {
					/*If the vehicle is overloaded at node j, node v can't be inserted AFTER it (solution will be infeasible)'*/
					if (route.acc_cap[j] + data.nodes[u].demand > data.vcap)
						break;
					if (is_valid_insertion(data, route, j, v, rtime_j)) {
						PairMovementTuple mp(i, u, route.forward[u], j, v, route.forward[j], Def::NO_ROUTE, Def::NO_ROUTE, false, (c1(data, i, u, route.forward[u]) + c1(data, j, v, route.forward[j])));

						if ((int)vb.size() < k) vb.push_back(mp);
						else {
							int mini = -1;
							for (int p = 0; p < k; p++) {
								if (vb[p].cost > mp.cost)
									if ((mini >= 0 && vb[p].cost > vb[mini].cost) || (mini < 0)) mini = p;
							}

							if (mini >= 0) {
								vb[mini] = mp;
							}
						}
					}
					double departure_time_j = std::max(rtime_j, data.nodes[j].etw) + data.nodes[j].stw;
					rtime_j = departure_time_j + data.times[j][route.forward[j]];
					j = route.forward[j];
				}
				//Roll back route to its original state
				route.remove_node(u);
			}
			i = route.forward[i];
		} while (i != data.final_depot());
	}
	if (vb.size() >= 1) {
		std::uniform_int_distribution<size_t> chooser(0, vb.size() - 1);
		bp = vb[0];
	}

	return bp;
}

int write_solution(const Data& data, const Solution& s) {

	for (size_t i = 0; i < s.size(); i++) {
		file_log_sol << "Route " << i + 1 << " :";
		const Route& route = s.routes[i];
		int node = route.forward[0];
		while (node != data.final_depot()) {
			file_log_sol << " " << node;
			node = route.forward[node];
		}
		file_log_sol << endl;
	}
	return 1;
}


bool build_route_with_roulette(const Data& data,
	Route& route,
	const std::vector<int>& group,
	std::mt19937_64& rng)
{
	// khởi tạo route: chỉ có depot đầu/cuối, tính FTS
	Operation::compute_route_values(data, route);
	Operation::calculate_route_fts(data, route);

	std::uniform_real_distribution<double> prob(0.0, 1.0);

	// pending = các request chưa chèn vào route
	std::vector<int> pending = group;

	while (!pending.empty()) {
		std::vector<PairMovementTuple> best_ins(pending.size());
		std::vector<double> weights(pending.size(), 0.0);

		double total_weight = 0.0;

		// 1) với MỖI request u: tìm insertion rẻ nhất trong route hiện tại
		for (size_t idx = 0; idx < pending.size(); ++idx) {
			int u = pending[idx];

			// tìm best insertion (ít cost nhất) cho u trên route hiện tại
			PairMovementTuple pmt =
				Operation::search_insertion_location(data, route, u, rng, false);

			// nếu không chèn được u vào bất kỳ vị trí nào, group này infeasible
			if (pmt.u == Def::NO_NODE) {
				return false;
			}

			best_ins[idx] = pmt;

			// cost tăng thêm khi chèn cặp (u, v) vào
			double c = pmt.cost; // đã tính từ c_in (chi phí chèn 2 node)

			// để chắc chắn weight dương
			if (c < 0.0) c = 0.0;
			// nếu tất cả c = 0, ta sẽ xử lý riêng bên dưới
			weights[idx] = c;
			total_weight += c;
		}

		// 2) roulette wheel selection giữa các request
		size_t chosen_idx = 0;

		if (total_weight <= 0.0) {
			// tất cả cost bằng nhau hoặc 0 -> chọn 1 request bất kỳ
			chosen_idx = rng() % pending.size();
		}
		else {
			double r = prob(rng) * total_weight;
			double acc = 0.0;
			for (size_t i = 0; i < weights.size(); ++i) {
				acc += weights[i];
				if (r <= acc) {
					chosen_idx = i;
					break;
				}
			}
		}

		PairMovementTuple chosen = best_ins[chosen_idx];

		// 3) chèn request đã chọn (pickup + delivery) vào route
		Operation::insert_in_route(data, route, chosen.back_u, chosen.u);
		Operation::insert_in_route(data, route, chosen.back_v, chosen.v);
		Operation::calculate_route_fts(data, route);

		// 4) xoá request này khỏi pending
		pending.erase(pending.begin() + chosen_idx);
	}

	return true; // xây route thành công, tất cả request trong group đã được chèn
}


// ====================== VND cho khởi tạo (move + swap) ======================

bool vnd_move_neighborhood(const Data& data, Solution& s,
	std::mt19937_64& rng, int theta_move) {
	if (s.size() <= 1) return false;

	int no_improve = 0;
	while (no_improve < theta_move) {
		// backup solution + route index để có thể rollback
		Solution s_backup = s;
		std::vector<size_t> nr(data.nnod, Def::NO_ROUTE);
		Operation::get_all_nodes_routes(data, s, nr);
		std::vector<size_t> nr_backup = nr;

		double old_cost = s.cost;
		// dùng shift như một move-neighborhood
		Perturb::random_pd_shift(data, s, nr, rng);

		if (s.cost < old_cost - Def::EPSILON) {
			// có cải thiện -> giữ, cập nhật FTS rồi thoát về VND chính
			Operation::calculate_solution_fts(data, s);
			s.clear_routes();
			return true;
		}
		else {
			// không cải thiện -> rollback
			s = s_backup;
			nr = nr_backup;
			no_improve++;
		}
	}
	return false; // không tìm được cải thiện trong theta_move lần
}

bool vnd_swap_neighborhood(const Data& data, Solution& s,
	std::mt19937_64& rng, int theta_swap) {
	if (s.size() <= 1) return false;

	int no_improve = 0;
	while (no_improve < theta_swap) {
		Solution s_backup = s;
		std::vector<size_t> nr(data.nnod, Def::NO_ROUTE);
		Operation::get_all_nodes_routes(data, s, nr);
		std::vector<size_t> nr_backup = nr;

		double old_cost = s.cost;
		// dùng swap như một swap-neighborhood
		Perturb::random_pd_swap(data, s, nr, rng);

		if (s.cost < old_cost - Def::EPSILON) {
			Operation::calculate_solution_fts(data, s);
			s.clear_routes();
			return true;
		}
		else {
			s = s_backup;
			nr = nr_backup;
			no_improve++;
		}
	}
	return false;
}

// VND tổng: move -> swap, nếu có improvement thì quay lại move
void vnd_local_search_pdpal(const Data& data, Solution& s,
	std::mt19937_64& rng,
	int theta_move,
	int theta_swap) {
	bool improved = true;
	while (improved) {
		improved = false;
		if (vnd_move_neighborhood(data, s, rng, theta_move)) {
			improved = true;
			continue; // tìm được sol tốt hơn -> quay lại move
		}
		if (vnd_swap_neighborhood(data, s, rng, theta_swap)) {
			improved = true; // sau khi swap xong sẽ quay lại vòng while, lại thử move trước
		}
	}
}


int ALNS::roulette_select(const std::vector<double>& prob_vec) {
	double sum = 0.0;
	for (double p : prob_vec) sum += p;
	if (sum <= 0.0) {
		std::uniform_int_distribution<int> uni(0, (int)prob_vec.size() - 1);
		return uni(rng);
	}
	std::uniform_real_distribution<double> U(0.0, sum);
	double r = U(rng);
	double acc = 0.0;
	for (int i = 0; i < (int)prob_vec.size(); ++i) {
		acc += prob_vec[i];
		if (r <= acc) return i;
	}
	return (int)prob_vec.size() - 1;
}


int ALNS::destroy_greedy_requests(Solution& s, std::vector<int>& removed, int target_q) {
	target_q = std::max(1, target_q);
	target_q = std::min(target_q, data.nreq); // không remove quá số request

	std::uniform_real_distribution<double> prob(0.0, 1.0);
	std::vector<RelatePair> rvec(data.nreq + 1);
	size_t ridx = 0;

	std::vector<size_t> nr(data.nnod, Def::NO_ROUTE); // route của từng node
	Operation::get_all_nodes_routes(data, s, nr);

	// ----- tính “saving” khi remove mỗi request -----
	for (int i = 1; i < data.nnod - 1; i++) {
		if (data.nodes[i].type == Def::PICKUP_NODE) {
			int pi = i;
			int di = data.nodes[i].pair;
			int ri = (int)nr[i];

			if (ri == (int)Def::NO_ROUTE) continue;

			int fpi = s.routes[ri].forward[pi];
			int bpi = s.routes[ri].backward[pi];
			int fdi = s.routes[ri].forward[di];
			int bdi = s.routes[ri].backward[di];

			// Nếu delivery ngay sau pickup -> dùng công thức (33)
			if (fpi == di) {
				rvec[ridx].cost = -(
					(data.costs[bpi][pi] + data.costs[pi][di] + data.costs[di][fdi])
					- data.costs[bpi][fdi]
					);
			}
			else {
				// Nếu giữa pickup và delivery có node khác -> dùng công thức (34)
				rvec[ridx].cost = -(
					((data.costs[bpi][pi] + data.costs[pi][fpi]) - data.costs[bpi][fpi]) +
					((data.costs[bdi][di] + data.costs[di][fdi]) - data.costs[bdi][fdi])
					);
			}

			rvec[ridx].u = i;
			ridx++;
		}
	}

	const double p = 6.0;
	size_t idx = 0;
	dynamic_bitset<> rm(data.nnod, false);

	while (idx < (size_t)target_q && idx < ridx) {
		double y = prob(rng);
		size_t rk = (size_t)std::floor(std::pow(y, p) * (double)(ridx - idx + 1));
		if (rk >= ridx) rk = ridx - 1;

		std::nth_element(rvec.begin(), rvec.begin() + rk, rvec.end(), comp_relate_pair);

		if (rvec[rk].u == Def::NO_NODE || rm[rvec[rk].u]) {
			rvec[rk].cost = Def::INF;
			continue;
		}

		removed[idx++] = rvec[rk].u;
		rm[rvec[rk].u] = true;
		rvec[rk].cost = Def::INF;
		rvec[rk].u = Def::NO_NODE;
	}

	size_t q_eff = idx;
	if (q_eff == 0) return 0;

	Operation::remove_pairs_from_solution(data, q_eff, removed, s);
	return (int)q_eff;
}



int ALNS::destroy_random_requests(Solution& s, std::vector<int>& removed, int target_q) {
	target_q = std::max(1, target_q);
	target_q = std::min(target_q, data.nreq);

	std::uniform_int_distribution<int> rand_req(1, data.nnod - 2);
	dynamic_bitset<> rm(data.nnod, false);
	size_t idx = 0;
	while (idx < (size_t)target_q) {
		int ru = rand_req(rng);
		ru = data.nodes[ru].type == Def::PICKUP_NODE ? ru : data.nodes[ru].pair;
		if (!rm[ru]) {
			rm[ru] = true;
			removed[idx++] = ru;
		}
	}

	Operation::remove_pairs_from_solution(data, idx, removed, s);
	return (int)idx;
}

int ALNS::destroy_random_vehicles(Solution& s, std::vector<int>& removed, int target_q) {
	target_q = std::max(1, target_q);
	if (s.size() == 0) return 0;

	std::vector<int> route_ids;
	for (size_t r = 0; r < s.size(); ++r) {
		if (s.routes[r].size() > 0) route_ids.push_back((int)r);
	}
	if (route_ids.empty()) return 0;

	std::shuffle(route_ids.begin(), route_ids.end(), rng);

	size_t idx = 0;
	for (int rid : route_ids) {
		Route& route = s.routes[rid];
		int node = route.forward[data.initial_depot()];
		while (node != data.final_depot() && idx < (size_t)target_q) {
			if (data.nodes[node].type == Def::PICKUP_NODE) {
				removed[idx++] = node;
			}
			node = route.forward[node];
		}
		if (idx >= (size_t)target_q) break;
	}

	if (idx == 0) return 0;
	Operation::remove_pairs_from_solution(data, idx, removed, s);
	//s.clear_routes();
	return (int)idx;
}

bool ALNS::repair_cheapest_insertion(Solution& s, const std::vector<int>& removed, int q) {
	if (q <= 0) return false;
	q = std::min(q, (int)removed.size());

	std::vector<int> pending(removed.begin(), removed.begin() + q);
	std::uniform_int_distribution<int> rand01(0, 2); // chọn trong top 3

	while (!pending.empty()) {
		struct Cand {
			int u;
			size_t r;
			PairMovementTuple pmt;
		};

		double global_best_cost = Def::INF;
		int best_u = Def::NO_NODE;
		std::vector<Cand> best_cands_for_best_u; // top <= 3 vehicles cho request tốt nhất

		// duyệt tất cả request còn lại
		for (int u : pending) {
			std::vector<Cand> cands_u;

			// tính cost chèn u vào từng route
			for (size_t r = 0; r < s.size(); ++r) {
				PairMovementTuple pmt = Operation::search_insertion_location_with_waiting(data, s.routes[r], u, rng, false);
				if (pmt.cost >= Def::INF) continue;

				Cand c;
				c.u = u;
				c.r = r;
				c.pmt = pmt;
				cands_u.push_back(c);
			}

			if (cands_u.empty()) continue;

			// sort theo cost tăng dần (không cần top full, chỉ cần top <= 3)
			std::sort(cands_u.begin(), cands_u.end(),
				[](const Cand& a, const Cand& b) { return a.pmt.cost < b.pmt.cost; });

			if (cands_u.size() > 3) cands_u.resize(3);

			// request này có best cost (xe tốt nhất) là:
			double best_cost_u = cands_u[0].pmt.cost;

			// nếu tốt hơn global best thì chọn request này làm ứng viên
			if (best_cost_u < global_best_cost) {
				global_best_cost = best_cost_u;
				best_u = u;
				best_cands_for_best_u = cands_u;
			}
		}

		if (best_u == Def::NO_NODE || best_cands_for_best_u.empty() || std::isinf(global_best_cost)) {
			return false; // không chèn được nữa
		}

		// random giữa top 3 vehicles cho request best_u
		int k = 0;
		if (best_cands_for_best_u.size() > 1) {
			int max_id = (int)best_cands_for_best_u.size() - 1;
			std::uniform_int_distribution<int> randk(0, max_id);
			k = randk(rng);
		}

		Cand chosen = best_cands_for_best_u[k];
		Route& route = s.routes[chosen.r];

		// thực hiện insertion
		s.cost -= route.cost;
		Operation::insert_in_route(data, route, chosen.pmt.back_u, chosen.pmt.u);
		Operation::insert_in_route(data, route, chosen.pmt.back_v, chosen.pmt.v);
		Operation::calculate_route_fts(data, route);
		s.cost += route.cost;

		// xóa request này khỏi pending
		pending.erase(std::remove(pending.begin(), pending.end(), best_u), pending.end());
	}

	return true;
}


void ALNS::update_operator_scores(int d_idx, int r_idx, bool improved_best) {
	dest_used[d_idx]++;
	rep_used[r_idx]++;

	if (improved_best) {
		dest_success[d_idx]++;
		rep_success[r_idx]++;
	}

	// đơn giản: xác suất ∝ (success + 1)
	for (int i = 0; i < NUM_DEST; ++i) {
		dest_prob[i] = (double)(dest_success[i] + 1);
	}
	for (int i = 0; i < NUM_REPAIR; ++i) {
		rep_prob[i] = (double)(rep_success[i] + 1);
	}
}

Solution ALNS::improve(Solution& s, Solution& best_global, Timer& t) {
	// 𝑐: số vòng lặp không cải thiện
	int c = 0;
	int iter = 0;

	// reset tham số như paper
	w = 1.0;
	gamma_max = 0.4;

	Solution s_best = s; // best local
	std::uniform_real_distribution<double> U(0.0, 1.0);

	while (c < cL && t.elapsed_seconds() < par.max_time) {
		iter++;
		c++;

		Solution s_old = s;
		Solution s_prime = s; // incumbent copy để destroy+repair

		// kích thước phá huỷ: gamma% số requests
		int total_req = data.nreq;
		double gamma = U(rng) * (gamma_max - gamma_min) + gamma_min;
		int target_q = std::max(1, (int)std::round(gamma * total_req));

		std::vector<int> removed(total_req + 5, Def::NO_NODE);

		// chọn destroy / repair operator bằng roulette
		int d_idx = roulette_select(dest_prob);
		//int r_idx = REPAIR_CHEAPEST; // hiện chỉ dùng cheapest insertion

		int q_eff = 0;
		if (d_idx == DEST_GREEDY_REQ)
			q_eff = destroy_greedy_requests(s_prime, removed, target_q);
		else if (d_idx == DEST_RANDOM_REQ)
			q_eff = destroy_random_requests(s_prime, removed, target_q);
		else
			q_eff = destroy_random_vehicles(s_prime, removed, target_q);

		//bool feasible = false;
		//if (q_eff > 0) {
		//	feasible = repair_cheapest_insertion(s_prime, removed, q_eff);
		//}
		int r_idx = roulette_select(rep_prob);

		bool feasible = false;
		if (q_eff > 0) {
			switch (r_idx) {
			case REPAIR_CHEAPEST:
				feasible = repair_cheapest_insertion(s_prime, removed, q_eff); break;
			case REPAIR_REQ_COMP_PAIR:
				feasible = repair_request_compat_pairs(s_prime, removed, q_eff); break;
			case REPAIR_REQ_COMP_TRIPLE:
				feasible = repair_request_compat_triples(s_prime, removed, q_eff); break;
			case REPAIR_LOC_COMP_PAIR:
				feasible = repair_location_compat_pairs(s_prime, removed, q_eff); break;
			case REPAIR_LOC_COMP_TRIPLE:
				feasible = repair_location_compat_triples(s_prime, removed, q_eff); break;
			case REPAIR_RANDOM:
				feasible = repair_random(s_prime, removed, q_eff); break;
			default:
				feasible = repair_cheapest_insertion(s_prime, removed, q_eff); break;
			}
		}

		s_prime.clear_routes();
		// Nếu repair thất bại -> coi như infeasible
		if (!feasible) {
			s_prime = s_old;
			// tăng c, xét điều chỉnh w, gamma_max rồi tiếp vòng while
		}
		else {
			// đánh giá nghiệm s'
			bool improved_best = false;

			if (s_prime.cost + Def::EPSILON < best_global.cost) {
				// tốt hơn best global
				best_global = s_prime;
				s_best = s_prime;
				s = s_prime;
				w = 1.0;
				c = 0;
				gamma_max = 0.4; // reset destroy limit
				improved_best = true;
			}
			else if (s_prime.cost + Def::EPSILON < s.cost) {
				// chỉ tốt hơn incumbent hiện tại
				s = s_prime;
				//s_best = (s_best.cost + Def::EPSILON < s.cost ? s_best : s);
				//c = 0;
			}
			else if (s_prime.cost <= s.cost * w) {
				// nghiệm tệ hơn nhưng nằm trong ngưỡng 𝑤 -> chấp nhận để escape local optimum
				s = s_prime;
			}
			else {
				// nghiệm quá tệ -> bỏ
				s_prime = s;
			}

			update_operator_scores(d_idx, r_idx, improved_best);
			if (improved_best)
			{
				printd(("%i - New Solution: %.2f | %i | %i | %.2f\n", iter, best_global.cost, Validator::validate_solution(data, best_global), improved_best, ((double)q_eff / data.nreq) * 100.00));
			}
		}

		// điều chỉnh 𝑤 nếu không cải thiện quá lâu
		if (c > c_w && w < w_max) {
			w += w_step;
			if (w > w_max) w = w_max;
		}

		// điều chỉnh destroy limit nếu vẫn không cải thiện lâu hơn nữa
		if (c > c_gamma_max) {
			gamma_max *= 2.0;
			if (gamma_max > 0.9) gamma_max = 0.9; // không phá quá 90%
		}
	}

	// đảm bảo trả về nghiệm tốt nhất tìm được trong ALNS
	/*if (s_best.cost + Def::EPSILON < s.cost) {
		s = s_best;
	}*/
	return s_best;
}


void ALNS::precompute_compatibilities() {
	request_compat.assign(data.nnod, std::vector<double>(data.nnod, 0.0));
	location_compat.assign(data.nnod, std::vector<double>(data.nnod, 0.0));

	auto comp_two_nodes = [&](int i, int j) {
		double ai = data.nodes[i].etw;
		double bi = data.nodes[i].ltw;
		double aj = data.nodes[j].etw;
		double bj = data.nodes[j].ltw;
		double cij = data.costs[i][j];
		double t1 = std::fabs(bi - aj - cij);
		double t2 = std::fabs(bj - ai - cij);
		return std::max(t1, t2);
		};

	for (int p1 = 1; p1 < data.nnod - 1; ++p1) {
		if (data.nodes[p1].type != Def::PICKUP_NODE) continue;
		int d1 = data.nodes[p1].pair;

		for (int p2 = p1 + 1; p2 < data.nnod - 1; ++p2) {
			if (data.nodes[p2].type != Def::PICKUP_NODE) continue;
			int d2 = data.nodes[p2].pair;

			// Bốn thành phần trong (35)
			double t_pp = comp_two_nodes(p1, p2);
			double t_pd = comp_two_nodes(p1, d2);
			double t_dp = comp_two_nodes(d1, p2);
			double t_dd = comp_two_nodes(d1, d2);

			// Request compatibility: tổng 4 terms (càng nhỏ càng tốt)
			double sum_terms = t_pp + t_pd + t_dp + t_dd;
			// Biến thành "điểm compatibility": lớn hơn -> tốt hơn
			double comp_req = 1.0 / (1.0 + sum_terms);

			// Location compatibility: max 4 terms
			double max_terms = std::max(std::max(t_pp, t_pd), std::max(t_dp, t_dd));
			double comp_loc = 1.0 / (1.0 + max_terms);

			request_compat[p1][p2] = comp_req;
			request_compat[p2][p1] = comp_req;
			location_compat[p1][p2] = comp_loc;
			location_compat[p2][p1] = comp_loc;
		}
	}
}


static void collect_route_pickups(const Data& data, const Route& route, std::vector<int>& pickups) {
	pickups.clear();
	int node = route.forward[data.initial_depot()];
	while (node != data.final_depot()) {
		if (data.nodes[node].type == Def::PICKUP_NODE) {
			pickups.push_back(node);
		}
		node = route.forward[node];
	}
}

double ALNS::vehicle_request_pair_compat(const Solution& s, size_t ridx, int pu) {
	const Route& route = s.routes[ridx];
	std::vector<int> picks;
	collect_route_pickups(data, route, picks);

	if (picks.empty()) return 0.0;

	double sum = 0.0;
	int cnt = 0;
	for (int q : picks) {
		if (q == pu) continue;
		sum += request_compat[pu][q];
		++cnt;
	}
	if (cnt == 0) return 0.0;
	return sum / cnt;
}


double ALNS::vehicle_request_triple_compat(const Solution& s, size_t ridx, int pu) {
	const Route& route = s.routes[ridx];
	std::vector<int> picks;
	collect_route_pickups(data, route, picks);

	if (picks.empty()) return 0.0;
	if (picks.size() == 1) {
		return request_compat[pu][picks[0]];
	}

	double sum = 0.0;
	int cnt = 0;
	for (size_t i = 0; i < picks.size(); ++i) {
		for (size_t j = i + 1; j < picks.size(); ++j) {
			int r1 = picks[i];
			int r2 = picks[j];

			// triple compat ~ trung bình compat của 3 cặp (pu,r1), (pu,r2), (r1,r2)
			double c12 = request_compat[pu][r1];
			double c13 = request_compat[pu][r2];
			double c23 = request_compat[r1][r2];
			double ctriple = (c12 + c13 + c23) / 3.0;
			sum += ctriple;
			++cnt;
		}
	}
	if (cnt == 0) return 0.0;
	return sum / cnt;
}


double ALNS::vehicle_location_pair_compat(const Solution& s, size_t ridx, int pu) {
	const Route& route = s.routes[ridx];
	std::vector<int> picks;
	collect_route_pickups(data, route, picks);

	if (picks.empty()) return 0.0;

	double sum = 0.0;
	int cnt = 0;
	for (int q : picks) {
		if (q == pu) continue;
		sum += location_compat[pu][q];
		++cnt;
	}
	if (cnt == 0) return 0.0;
	return sum / cnt;
}


double ALNS::vehicle_location_triple_compat(const Solution& s, size_t ridx, int pu) {
	const Route& route = s.routes[ridx];
	std::vector<int> picks;
	collect_route_pickups(data, route, picks);

	if (picks.empty()) return 0.0;
	if (picks.size() == 1) {
		return location_compat[pu][picks[0]];
	}

	double sum = 0.0;
	int cnt = 0;
	for (size_t i = 0; i < picks.size(); ++i) {
		for (size_t j = i + 1; j < picks.size(); ++j) {
			int r1 = picks[i];
			int r2 = picks[j];

			double c12 = location_compat[pu][r1];
			double c13 = location_compat[pu][r2];
			double c23 = location_compat[r1][r2];
			double ctriple = (c12 + c13 + c23) / 3.0;
			sum += ctriple;
			++cnt;
		}
	}
	if (cnt == 0) return 0.0;
	return sum / cnt;
}


bool ALNS::repair_request_compat_pairs(Solution& s, const std::vector<int>& removed, int q) {
	if (q <= 0) return true;

	std::vector<int> pending(removed.begin(), removed.begin() + q);
	std::shuffle(pending.begin(), pending.end(), rng);

	while (!pending.empty()) {
		int u = pending.back(); // pickup node của request
		pending.pop_back();

		struct Cand {
			size_t ridx;
			PairMovementTuple pmt;
			double compat;
		};
		std::vector<Cand> candidates;
		candidates.reserve(s.size());

		double sum_compat = 0.0;

		for (size_t r = 0; r < s.size(); ++r) {
			Route& route = s.routes[r];
			PairMovementTuple pmt = Operation::search_insertion_location(data, route, u, rng, false);
			if (pmt.cost >= Def::INF) continue; // không feasible

			double comp = vehicle_request_pair_compat(s, r, u);
			if (comp < 0.0) comp = 0.0;

			candidates.push_back({ r, pmt, comp });
			sum_compat += comp;
		}

		if (candidates.empty()) {
			return false; // không chèn được
		}

		// Chọn route bằng roulette theo compat; nếu toàn 0 thì lấy cost nhỏ nhất
		size_t chosen_idx = 0;
		if (sum_compat <= 0.0) {
			double best_cost = Def::INF;
			for (size_t i = 0; i < candidates.size(); ++i) {
				if (candidates[i].pmt.cost < best_cost) {
					best_cost = candidates[i].pmt.cost;
					chosen_idx = i;
				}
			}
		}
		else {
			std::uniform_real_distribution<double> U(0.0, sum_compat);
			double r = U(rng), acc = 0.0;
			for (size_t i = 0; i < candidates.size(); ++i) {
				acc += candidates[i].compat;
				if (r <= acc) {
					chosen_idx = i;
					break;
				}
			}
		}

		Cand best = candidates[chosen_idx];
		Route& route = s.routes[best.ridx];

		s.cost -= route.cost;
		Operation::insert_in_route(data, route, best.pmt.back_u, best.pmt.u);
		Operation::insert_in_route(data, route, best.pmt.back_v, best.pmt.v);
		Operation::calculate_route_fts(data, route);
		s.cost += route.cost;
	}

	return true;
}


bool ALNS::repair_request_compat_triples(Solution& s, const std::vector<int>& removed, int q) {
	if (q <= 0) return true;

	std::vector<int> pending(removed.begin(), removed.begin() + q);
	std::shuffle(pending.begin(), pending.end(), rng);

	while (!pending.empty()) {
		int u = pending.back();
		pending.pop_back();

		struct Cand {
			size_t ridx;
			PairMovementTuple pmt;
			double compat;
		};
		std::vector<Cand> candidates;
		candidates.reserve(s.size());

		double sum_compat = 0.0;

		for (size_t r = 0; r < s.size(); ++r) {
			Route& route = s.routes[r];
			PairMovementTuple pmt = Operation::search_insertion_location(data, route, u, rng, false);
			if (pmt.cost >= Def::INF) continue;

			double comp = vehicle_request_triple_compat(s, r, u);
			if (comp < 0.0) comp = 0.0;

			candidates.push_back({ r, pmt, comp });
			sum_compat += comp;
		}

		if (candidates.empty()) {
			return false;
		}

		size_t chosen_idx = 0;
		if (sum_compat <= 0.0) {
			double best_cost = Def::INF;
			for (size_t i = 0; i < candidates.size(); ++i) {
				if (candidates[i].pmt.cost < best_cost) {
					best_cost = candidates[i].pmt.cost;
					chosen_idx = i;
				}
			}
		}
		else {
			std::uniform_real_distribution<double> U(0.0, sum_compat);
			double r = U(rng), acc = 0.0;
			for (size_t i = 0; i < candidates.size(); ++i) {
				acc += candidates[i].compat;
				if (r <= acc) {
					chosen_idx = i;
					break;
				}
			}
		}

		Cand best = candidates[chosen_idx];
		Route& route = s.routes[best.ridx];

		s.cost -= route.cost;
		Operation::insert_in_route(data, route, best.pmt.back_u, best.pmt.u);
		Operation::insert_in_route(data, route, best.pmt.back_v, best.pmt.v);
		Operation::calculate_route_fts(data, route);
		s.cost += route.cost;
	}

	return true;
}

bool ALNS::repair_location_compat_pairs(Solution& s, const std::vector<int>& removed, int q) {
	if (q <= 0) return true;

	std::vector<int> pending(removed.begin(), removed.begin() + q);
	std::shuffle(pending.begin(), pending.end(), rng);

	while (!pending.empty()) {
		int u = pending.back();
		pending.pop_back();

		struct Cand {
			size_t ridx;
			PairMovementTuple pmt;
			double compat;
		};
		std::vector<Cand> candidates;
		double sum_compat = 0.0;

		for (size_t r = 0; r < s.size(); ++r) {
			Route& route = s.routes[r];
			PairMovementTuple pmt = Operation::search_insertion_location(data, route, u, rng, false);
			if (pmt.cost >= Def::INF) continue;

			double comp = vehicle_location_pair_compat(s, r, u);
			if (comp < 0.0) comp = 0.0;

			candidates.push_back({ r, pmt, comp });
			sum_compat += comp;
		}

		if (candidates.empty()) {
			return false;
		}

		size_t chosen_idx = 0;
		if (sum_compat <= 0.0) {
			double best_cost = Def::INF;
			for (size_t i = 0; i < candidates.size(); ++i) {
				if (candidates[i].pmt.cost < best_cost) {
					best_cost = candidates[i].pmt.cost;
					chosen_idx = i;
				}
			}
		}
		else {
			std::uniform_real_distribution<double> U(0.0, sum_compat);
			double r = U(rng), acc = 0.0;
			for (size_t i = 0; i < candidates.size(); ++i) {
				acc += candidates[i].compat;
				if (r <= acc) {
					chosen_idx = i;
					break;
				}
			}
		}

		Cand best = candidates[chosen_idx];
		Route& route = s.routes[best.ridx];

		s.cost -= route.cost;
		Operation::insert_in_route(data, route, best.pmt.back_u, best.pmt.u);
		Operation::insert_in_route(data, route, best.pmt.back_v, best.pmt.v);
		Operation::calculate_route_fts(data, route);
		s.cost += route.cost;
	}

	return true;
}

bool ALNS::repair_location_compat_triples(Solution& s, const std::vector<int>& removed, int q) {
	if (q <= 0) return true;

	std::vector<int> pending(removed.begin(), removed.begin() + q);
	std::shuffle(pending.begin(), pending.end(), rng);

	while (!pending.empty()) {
		int u = pending.back();
		pending.pop_back();

		struct Cand {
			size_t ridx;
			PairMovementTuple pmt;
			double compat;
		};
		std::vector<Cand> candidates;
		double sum_compat = 0.0;

		for (size_t r = 0; r < s.size(); ++r) {
			Route& route = s.routes[r];
			PairMovementTuple pmt = Operation::search_insertion_location(data, route, u, rng, false);
			if (pmt.cost >= Def::INF) continue;

			double comp = vehicle_location_triple_compat(s, r, u);
			if (comp < 0.0) comp = 0.0;

			candidates.push_back({ r, pmt, comp });
			sum_compat += comp;
		}

		if (candidates.empty()) {
			return false;
		}

		size_t chosen_idx = 0;
		if (sum_compat <= 0.0) {
			double best_cost = Def::INF;
			for (size_t i = 0; i < candidates.size(); ++i) {
				if (candidates[i].pmt.cost < best_cost) {
					best_cost = candidates[i].pmt.cost;
					chosen_idx = i;
				}
			}
		}
		else {
			std::uniform_real_distribution<double> U(0.0, sum_compat);
			double r = U(rng), acc = 0.0;
			for (size_t i = 0; i < candidates.size(); ++i) {
				acc += candidates[i].compat;
				if (r <= acc) {
					chosen_idx = i;
					break;
				}
			}
		}

		Cand best = candidates[chosen_idx];
		Route& route = s.routes[best.ridx];

		s.cost -= route.cost;
		Operation::insert_in_route(data, route, best.pmt.back_u, best.pmt.u);
		Operation::insert_in_route(data, route, best.pmt.back_v, best.pmt.v);
		Operation::calculate_route_fts(data, route);
		s.cost += route.cost;
	}

	return true;
}


bool ALNS::repair_random(Solution& s, const std::vector<int>& removed, int q) {
	if (q <= 0) return true;
	q = std::min(q, (int)removed.size());

	// copy danh sách request đã bị remove
	std::vector<int> pending(removed.begin(), removed.begin() + q);
	std::shuffle(pending.begin(), pending.end(), rng);

	while (!pending.empty()) {
		int u = pending.back();   // pickup node của request
		pending.pop_back();

		bool inserted = false;

		// Thứ tự route ngẫu nhiên
		std::vector<size_t> order;
		order.reserve(s.size());
		for (size_t r = 0; r < s.size(); ++r) {
			order.push_back(r);
		}
		std::shuffle(order.begin(), order.end(), rng);

		// 1) Cố gắng chèn u vào một route non-empty, theo thứ tự ngẫu nhiên
		for (size_t idx = 0; idx < order.size(); ++idx) {
			size_t r = order[idx];
			Route& route = s.routes[r];

			// route.size() == 0 nghĩa là chỉ có 2 depot -> empty vehicle
			if (route.size() <= 0) continue; // chỉ xét non-empty vehicle

			// random = true: chọn bất kỳ vị trí feasible đầu tiên
			PairMovementTuple pmt = Operation::search_insertion_location(data, route, u, rng, true);
			if (pmt.cost >= Def::INF || pmt.u == Def::NO_NODE) {
				continue; // không chèn được vào route này
			}

			// Chèn pickup + delivery vào route
			s.cost -= route.cost;
			Operation::insert_in_route(data, route, pmt.back_u, pmt.u);
			Operation::insert_in_route(data, route, pmt.back_v, pmt.v);
			Operation::calculate_route_fts(data, route);
			s.cost += route.cost;

			inserted = true;
			break;
		}

		// 2) Nếu không chèn được vào bất kỳ non-empty vehicle nào,
		//    tạo một empty vehicle và chèn request vào đó
		if (!inserted) {
			Route route(data.nnod); // route mới: chỉ có depot đầu & cuối

			// tìm vị trí chèn u vào route mới (cũng random trên các vị trí feasible)
			PairMovementTuple pmt = Operation::search_insertion_location(data, route, u, rng, true);
			if (pmt.cost >= Def::INF || pmt.u == Def::NO_NODE) {
				// Không chèn được ngay cả vào xe rỗng -> solution/instance có vấn đề
				return false;
			}

			Operation::insert_in_route(data, route, pmt.back_u, pmt.u);
			Operation::insert_in_route(data, route, pmt.back_v, pmt.v);
			Operation::calculate_route_fts(data, route);

			s.insert_route(route);
			s.cost += route.cost;

			inserted = true;
		}

		if (!inserted) {
			// lý thuyết không vào được đây, nhưng để an toàn
			return false;
		}
	}

	return true;
}
