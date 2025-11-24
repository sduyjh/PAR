/*
 * GurobiPathOptimizer.h
 *
 * 描述: 基于Gurobi的路径规划优化器
 * 
 * 主要功能:
 * 1. 最小化UAV和UGV的总行驶时间
 * 2. 最短路径规划
 * 3. 避免碰撞约束
 * 4. 考虑充电站位置和电池容量
 * 5. 多目标优化(时间、距离、能耗)
 */

#pragma once

#include <vector>
#include <map>
#include <tuple>
#include <iostream>
// #include <boost/numeric/conversion/cast.hpp>  // Not needed
#include "gurobi_c++.h"
#include "PatrollingInput.h"
#include "Solution.h"
#include "Utilities.h"

#define DEBUG_PATH_OPT DEBUG || 0

// 路径段数据结构
struct PathSegment {
    int vehicle_id;        // 车辆ID (UAV或UGV)
    int vehicle_type;      // 0=UGV, 1=UAV
    int start_node;        // 起始节点
    int end_node;          // 结束节点
    double start_time;     // 开始时间
    double end_time;       // 结束时间
    double distance;       // 距离
    double energy_cost;    // 能耗
    
    PathSegment(int vid, int vtype, int s, int e, double st, double et, double d, double ec) 
        : vehicle_id(vid), vehicle_type(vtype), start_node(s), end_node(e),
          start_time(st), end_time(et), distance(d), energy_cost(ec) {}
};

// 充电事件
struct ChargingEvent {
    int vehicle_id;        // 车辆ID
    int charging_pad_id;   // 充电板ID
    double start_time;     // 充电开始时间
    double end_time;       // 充电结束时间
    double energy_charged; // 充电量
};

// 优化参数
struct OptimizationParams {
    double weight_time = 0.4;      // 时间权重
    double weight_distance = 0.3;  // 距离权重
    double weight_energy = 0.3;    // 能耗权重
    double collision_buffer = 5.0; // 碰撞缓冲距离(米)
    double time_horizon = 3600.0;  // 时间范围(秒)
    int max_iterations = 1000;     // 最大迭代次数
    double gap_tolerance = 0.01;   // MIPGap容忍度
};

class GurobiPathOptimizer {
public:
    GurobiPathOptimizer();
    ~GurobiPathOptimizer();
    
    // 主优化接口
    // 输入: 巡逻输入数据，当前解决方案
    // 输出: 优化后的路径段列表
    bool OptimizePaths(PatrollingInput* input, Solution* current_sol,
                       std::vector<PathSegment>& optimized_paths,
                       const OptimizationParams& params = OptimizationParams());
    
    // 单独优化UAV路径
    bool OptimizeUAVPaths(PatrollingInput* input, 
                         std::vector<int>& uav_ids,
                         std::vector<std::vector<int>>& task_assignments,
                         std::vector<PathSegment>& uav_paths);
    
    // 单独优化UGV路径
    bool OptimizeUGVPaths(PatrollingInput* input,
                         std::vector<int>& ugv_ids,
                         std::vector<std::vector<int>>& cluster_centers,
                         std::vector<PathSegment>& ugv_paths);
    
    // 协同路径优化(UAV-UGV配合)
    bool OptimizeCooperativePaths(PatrollingInput* input,
                                  std::vector<int>& uav_ids,
                                  std::vector<int>& ugv_ids,
                                  std::vector<PathSegment>& paths,
                                  std::vector<ChargingEvent>& charging_events);
    
    // 获取优化统计信息
    void GetOptimizationStats(double& total_time, double& total_distance,
                             double& total_energy, int& num_collisions_avoided);
    
private:
    // Gurobi环境和模型
    GRBEnv* env;
    GRBModel* model;
    
    // 决策变量
    std::map<std::tuple<int,int,int>, GRBVar> x_vars;  // x[i,j,k]: 车辆k从i到j
    std::map<std::tuple<int,int>, GRBVar> t_vars;      // t[i,k]: 车辆k到达节点i的时间
    std::map<std::tuple<int,int>, GRBVar> e_vars;      // e[i,k]: 车辆k在节点i的剩余能量
    std::map<std::tuple<int,int>, GRBVar> y_vars;      // y[i,k]: 车辆k是否访问节点i
    std::map<std::tuple<int,int,int>, GRBVar> c_vars;  // c[k1,k2,t]: 碰撞避免变量
    
    // 统计信息
    double optimized_total_time;
    double optimized_total_distance;
    double optimized_total_energy;
    int collisions_avoided;
    
    // 内部方法
    void InitializeGurobi();
    void CleanupGurobi();
    
    // 创建决策变量
    void CreatePathVariables(int num_nodes, int num_vehicles);
    void CreateTimeVariables(int num_nodes, int num_vehicles, double time_horizon);
    void CreateEnergyVariables(int num_nodes, int num_vehicles, double max_energy);
    void CreateCollisionVariables(int num_vehicles);
    
    // 添加约束
    void AddFlowConservationConstraints(int num_nodes, int num_vehicles);
    void AddTimeWindowConstraints(int num_vehicles);
    void AddEnergyConstraints(int num_vehicles, double max_energy);
    void AddCollisionAvoidanceConstraints(int num_vehicles, double buffer_distance);
    void AddTaskAssignmentConstraints(std::vector<std::vector<int>>& assignments);
    
    // 设置目标函数
    void SetMultiObjective(const OptimizationParams& params);
    
    // 提取解决方案
    bool ExtractSolution(std::vector<PathSegment>& paths);
    
    // 辅助方法
    double CalculateDistance(int node_i, int node_j, PatrollingInput* input);
    double CalculateEnergyConsumption(int vehicle_id, double distance, double speed);
    bool CheckCollision(const PathSegment& seg1, const PathSegment& seg2, double buffer);
};
