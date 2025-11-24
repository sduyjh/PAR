#include "GurobiPathOptimizer.h"
#include "UAV.h"
#include "UGV.h"
#include <cmath>
#include <algorithm>

GurobiPathOptimizer::GurobiPathOptimizer() 
    : env(nullptr), model(nullptr), 
      optimized_total_time(0.0), optimized_total_distance(0.0),
      optimized_total_energy(0.0), collisions_avoided(0) {
    InitializeGurobi();
}

GurobiPathOptimizer::~GurobiPathOptimizer() {
    CleanupGurobi();
}

void GurobiPathOptimizer::InitializeGurobi() {
    try {
        env = new GRBEnv();
        if (!DEBUG_PATH_OPT) {
            env->set(GRB_INT_PAR_OUTPUTFLAG, 0);
        }
    } catch (GRBException& e) {
        std::cerr << "[ERROR] Failed to initialize Gurobi: " << e.getMessage() << std::endl;
        env = nullptr;
    }
}

void GurobiPathOptimizer::CleanupGurobi() {
    if (model) {
        delete model;
        model = nullptr;
    }
    if (env) {
        delete env;
        env = nullptr;
    }
}

bool GurobiPathOptimizer::OptimizePaths(PatrollingInput* input, Solution* current_sol,
                                        std::vector<PathSegment>& optimized_paths,
                                        const OptimizationParams& params) {
    if (!env) {
        std::cerr << "[ERROR] Gurobi environment not initialized" << std::endl;
        return false;
    }
    
    try {
        // 创建新模型
        model = new GRBModel(*env);
        model->set(GRB_STR_PAR_MODELNAME, "PathOptimization");
        
        // 设置求解参数
        model->set(GRB_DBL_PAR_MIPGAP, params.gap_tolerance);
        model->set(GRB_INT_PAR_THREADS, 4);
        model->set(GRB_DBL_PAR_TIMELIMIT, 300.0); // 5分钟时限
        
        // 获取节点和车辆信息
        std::vector<Node> nodes = input->GetNodes();
        int num_nodes = nodes.size() + 1; // POI + depot
        int num_uavs = input->GetMa();
        int num_ugvs = input->GetMg();
        int num_vehicles = num_uavs + num_ugvs;
        
        if (DEBUG_PATH_OPT) {
            std::cout << "优化参数: " << std::endl;
            std::cout << "  节点数: " << num_nodes << std::endl;
            std::cout << "  UAV数: " << num_uavs << std::endl;
            std::cout << "  UGV数: " << num_ugvs << std::endl;
        }
        
        // 创建决策变量
        CreatePathVariables(num_nodes, num_vehicles);
        CreateTimeVariables(num_nodes, num_vehicles, params.time_horizon);
        CreateEnergyVariables(num_nodes, num_vehicles, 500000.0); // 最大能量500kJ
        CreateCollisionVariables(num_vehicles);
        
        // 添加约束
        AddFlowConservationConstraints(num_nodes, num_vehicles);
        AddTimeWindowConstraints(num_vehicles);
        AddEnergyConstraints(num_vehicles, 500000.0);
        AddCollisionAvoidanceConstraints(num_vehicles, params.collision_buffer);
        
        // 设置多目标函数
        SetMultiObjective(params);
        
        // 优化求解
        model->optimize();
        
        // 检查求解状态
        int status = model->get(GRB_INT_ATTR_STATUS);
        if (status == GRB_OPTIMAL || status == GRB_SUBOPTIMAL) {
            // 提取优化后的路径
            bool success = ExtractSolution(optimized_paths);
            
            if (DEBUG_PATH_OPT) {
                double obj_value = model->get(GRB_DBL_ATTR_OBJVAL);
                std::cout << "优化成功! 目标函数值: " << obj_value << std::endl;
            }
            
            delete model;
            model = nullptr;
            return success;
        } else {
            std::cerr << "[WARNING] 优化求解未找到可行解 (status=" << status << ")" << std::endl;
            delete model;
            model = nullptr;
            return false;
        }
        
    } catch (GRBException& e) {
        std::cerr << "[ERROR] Gurobi exception: " << e.getMessage() << std::endl;
        if (model) {
            delete model;
            model = nullptr;
        }
        return false;
    }
}

void GurobiPathOptimizer::CreatePathVariables(int num_nodes, int num_vehicles) {
    // 创建二进制变量 x[i,j,k]: 车辆k是否从节点i行驶到节点j
    for (int k = 0; k < num_vehicles; k++) {
        for (int i = 0; i < num_nodes; i++) {
            for (int j = 0; j < num_nodes; j++) {
                if (i != j) {
                    std::string var_name = "x_" + std::to_string(i) + "_" + 
                                          std::to_string(j) + "_" + std::to_string(k);
                    GRBVar var = model->addVar(0.0, 1.0, 0.0, GRB_BINARY, var_name);
                    x_vars[std::make_tuple(i, j, k)] = var;
                }
            }
        }
    }
    
    // 创建二进制变量 y[i,k]: 车辆k是否访问节点i
    for (int k = 0; k < num_vehicles; k++) {
        for (int i = 0; i < num_nodes; i++) {
            std::string var_name = "y_" + std::to_string(i) + "_" + std::to_string(k);
            GRBVar var = model->addVar(0.0, 1.0, 0.0, GRB_BINARY, var_name);
            y_vars[std::make_tuple(i, k)] = var;
        }
    }
}

void GurobiPathOptimizer::CreateTimeVariables(int num_nodes, int num_vehicles, double time_horizon) {
    // 创建连续变量 t[i,k]: 车辆k到达节点i的时间
    for (int k = 0; k < num_vehicles; k++) {
        for (int i = 0; i < num_nodes; i++) {
            std::string var_name = "t_" + std::to_string(i) + "_" + std::to_string(k);
            GRBVar var = model->addVar(0.0, time_horizon, 0.0, GRB_CONTINUOUS, var_name);
            t_vars[std::make_tuple(i, k)] = var;
        }
    }
}

void GurobiPathOptimizer::CreateEnergyVariables(int num_nodes, int num_vehicles, double max_energy) {
    // 创建连续变量 e[i,k]: 车辆k在节点i的剩余能量
    for (int k = 0; k < num_vehicles; k++) {
        for (int i = 0; i < num_nodes; i++) {
            std::string var_name = "e_" + std::to_string(i) + "_" + std::to_string(k);
            GRBVar var = model->addVar(0.0, max_energy, 0.0, GRB_CONTINUOUS, var_name);
            e_vars[std::make_tuple(i, k)] = var;
        }
    }
}

void GurobiPathOptimizer::CreateCollisionVariables(int num_vehicles) {
    // 创建二进制变量用于碰撞避免
    for (int k1 = 0; k1 < num_vehicles; k1++) {
        for (int k2 = k1 + 1; k2 < num_vehicles; k2++) {
            for (int t = 0; t < 100; t++) { // 离散化时间步
                std::string var_name = "c_" + std::to_string(k1) + "_" + 
                                      std::to_string(k2) + "_" + std::to_string(t);
                GRBVar var = model->addVar(0.0, 1.0, 0.0, GRB_BINARY, var_name);
                c_vars[std::make_tuple(k1, k2, t)] = var;
            }
        }
    }
}

// 其他方法实现见 GurobiPathOptimizer_part2.cpp
void GurobiPathOptimizer::GetOptimizationStats(double& total_time, double& total_distance,
                                               double& total_energy, int& num_collisions_avoided) {
    total_time = optimized_total_time;
    total_distance = optimized_total_distance;
    total_energy = optimized_total_energy;
    num_collisions_avoided = collisions_avoided;
}
