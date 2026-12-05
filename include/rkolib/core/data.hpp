#pragma once

#include "rkolib/core/common.hpp"

namespace rkolib::core {

    //--------------------------------------------------------------------------
    // Struct: TSol
    // Description: Represents a solution within the Random-Key Optimization context
    //--------------------------------------------------------------------------
    struct TSol
    {
        std::vector<double> rk;                        // Random-key vector (decoder input)
        double ofv = std::numeric_limits<double>::infinity(); // Objective function value
        double best_time = 0.0;                        // Time to find this specific solution
        std::string nameMH;                            // Name of the metaheuristic/algorithm
        std::vector<double> objs;                       // Store the raw values of each objective
        // Construtor padrão para garantir inicialização limpa
        TSol() = default;
    };

    //--------------------------------------------------------------------------
    // Struct: TRunData
    // Description: Configuration variables for the search process
    //--------------------------------------------------------------------------
    struct TRunData
    {
        int strategy = 1;           // define the local search strategy (1 = first improvement; 2 = best improvement)
        int control = 0;            // define the control parameters (0 - offline; 1 - online)
        int MAXTIME = 1;            // define the maximum running time (stop condition, seconds)
        int MAXRUNS = 1;            // maximum number of runs of the method
        int debug = 0;              // define the run mode (0 - save results in files; 1 - print results on screen)
        float restart = 1.0f;       // fraction r of MAXTIME of each cycle (1.0 = single cycle)
        int sizePool = 10;          // size lambda of the elite pool solutions
        int poolUpdateMethod = 0;   // 0 = Cosine/Standard; 1 = NSGA-II (MO); 2 = Spatial Frontier (MO)
        float tauMinNM = 0.005f;    // minimum fraction of MAXTIME between Nelder-Mead calls
        float tauMaxNM = 0.20f;     // maximum fraction of MAXTIME without Nelder-Mead call
        unsigned int seed = 0;      // 0 = clock; non-zero = deterministic base seed
        int qtableLoad = 0;         // 1 = start each MH from its saved Q-Table (default 0)
        int qtableSave = 1;         // 1 = save the Q-Table of each MH at end of cycle (default 1)
    };

    //--------------------------------------------------------------------------
    // Struct: TQ
    // Description: Represents an entry in the Q-Learning quality matrix
    //--------------------------------------------------------------------------
    struct TQ
    {
        int S = 0;          // State ID
        double pVar = 0.0;  // Value associated with the state parameter
        double q = 0.0;     // Q-value (learned quality)
        int k = 0;          // Number of times this state was visited
        int kImp = 0;       // Number of times it led to improvement
    };

    //--------------------------------------------------------------------------
    // Struct: TState
    // Description: Represents a full State in the Markov Decision Process (MDP)
    //--------------------------------------------------------------------------
    struct TState
    {
        int label;                 // ID of the state
        std::vector<double> par;        // Vector of parameters defining the state
        double ci;                // Immediate cost/reward of state i
        int numN;                   // Visit counter
        
        std::vector<int> Ai;            // Available actions (indices) from this state
        std::vector<double> Qa;         // Q(s,a) values corresponding to actions Ai
        
        double sumQ;              // Sum of Q values (helper for probabilities)
        double maxQ; // Max Q value
        
        int minA;                  // Index of action with min Q
        int maxA;                  // Index of action with max Q
    };

    struct ConvergencePoint{
        double timestamp; // Exact Time of the solution found //
        std::string mh_name; // Name of the metaheuristic/algorithm //
        double ofv; // Objective function value //
    };

} // namespace rkolib::core