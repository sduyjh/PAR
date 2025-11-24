/*
 * Solver_GurobiOpt.h
 *
 * 描述: 集成Gurobi优化的高级求解器
 * 结合任务分配和路径规划优化
 * 
 * 主要功能:
 * 1. 使用GurobiTaskAllocator优化任务分配
 * 2. 使用GurobiPathOptimizer优化路径规划
 * 3. 考虑碰撞避免和能量约束
 * 4. 支持多目标优化
 */

#pragma once

#include "Solver.h"
#include "GurobiPathOptimizer.h"
#include "GurobiTaskAllocator.h"

#define DEBUG_GUROBI_SOLVER DEBUG || 0

class Solver_GurobiOpt : public Solver {
public:
    Solver_GurobiOpt();
    virtual ~Solver_GurobiOpt();
    
    // 主求解接口
    virtual void Solve(PatrollingInput* input, Solution* sol_final) override;
    
    // 设置优化参数
    void SetOptimizationWeights(double time_w, double distance_w, double energy_w) {
        time_weight = time_w;
        distance_weight = distance_w;
        energy_weight = energy_w;
    }
    
    // 启用/禁用特定优化
    void EnableTaskOptimization(bool enable) { optimize_tasks = enable; }
    void EnablePathOptimization(bool enable) { optimize_paths = enable; }
    void EnableCooperativeOptimization(bool enable) { optimize_cooperative = enable; }
    
private:
    // 优化器实例
    GurobiPathOptimizer* path_optimizer;
    GurobiTaskAllocator* task_allocator;
    
    // 优化参数
    double time_weight;
    double distance_weight;
    double energy_weight;
    
    // 优化选项
    bool optimize_tasks;
    bool optimize_paths;
    bool optimize_cooperative;
    
    // 内部方法
    bool OptimizeTaskAllocation(PatrollingInput* input, 
                                std::vector<std::vector<int>>& task_assignments);
    
    bool OptimizePaths(PatrollingInput* input, Solution* solution,
                      const std::vector<std::vector<int>>& task_assignments);
    
    bool OptimizeCooperative(PatrollingInput* input, Solution* solution);
    
    void ConvertToGurobiFormat(PatrollingInput* input,
                              std::vector<Task>& tasks,
                              std::vector<UAVCapability>& uavs);
};
