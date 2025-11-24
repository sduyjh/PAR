/*
 * GurobiTaskAllocator.h
 *
 * 描述: 基于Gurobi的多无人机任务分配优化器
 * 
 * 主要功能:
 * 1. 多UAV任务分配优化
 * 2. 任务负载均衡
 * 3. 考虑UAV能力差异
 * 4. 最小化任务完成时间
 * 5. 公平性约束
 */

#pragma once

#include <vector>
#include <map>
#include <set>
#include <iostream>
#include <algorithm>
#include "gurobi_c++.h"
#include "PatrollingInput.h"
#include "UAV.h"

#define DEBUG_TASK_ALLOC DEBUG || 0

// 任务信息结构
struct Task {
    int id;                   // 任务ID
    double x, y;              // 任务位置
    double priority;          // 优先级 (0-1)
    double workload;          // 工作量
    double deadline;          // 截止时间
    std::string type;         // 任务类型
    bool requires_hover;      // 是否需要悬停
    double hover_time;        // 悬停时间
    
    Task(int _id, double _x, double _y, double _priority = 0.5, 
         double _workload = 1.0, double _deadline = 3600.0)
        : id(_id), x(_x), y(_y), priority(_priority), 
          workload(_workload), deadline(_deadline),
          type("standard"), requires_hover(false), hover_time(0.0) {}
};

// UAV能力结构
struct UAVCapability {
    int id;                   // UAV ID
    double max_speed;         // 最大速度
    double max_range;         // 最大航程
    double battery_capacity;  // 电池容量
    double payload_capacity;  // 载荷能力
    std::set<std::string> capable_tasks; // 可执行的任务类型
    double efficiency_factor; // 效率因子
    
    UAVCapability(int _id) : id(_id), max_speed(15.0), max_range(10000.0),
                             battery_capacity(360000.0), payload_capacity(1.0),
                             efficiency_factor(1.0) {
        capable_tasks.insert("standard");
    }
};

// 分配结果
struct AllocationResult {
    std::map<int, std::vector<int>> uav_to_tasks;  // UAV到任务的映射
    std::map<int, int> task_to_uav;                // 任务到UAV的映射
    std::map<int, std::vector<double>> task_times; // 任务执行时间
    double total_completion_time;                   // 总完成时间
    double max_individual_time;                     // 最大单机时间
    double load_balance_score;                      // 负载均衡得分
    
    void PrintSummary() {
        std::cout << "=== 任务分配结果 ===" << std::endl;
        for (auto& pair : uav_to_tasks) {
            std::cout << "UAV " << pair.first << ": ";
            for (int task : pair.second) {
                std::cout << task << " ";
            }
            std::cout << std::endl;
        }
        std::cout << "总完成时间: " << total_completion_time << " 秒" << std::endl;
        std::cout << "最大单机时间: " << max_individual_time << " 秒" << std::endl;
        std::cout << "负载均衡得分: " << load_balance_score << std::endl;
    }
};

class GurobiTaskAllocator {
public:
    GurobiTaskAllocator();
    ~GurobiTaskAllocator();
    
    // 主要分配接口
    bool AllocateTasks(const std::vector<Task>& tasks,
                       const std::vector<UAVCapability>& uavs,
                       AllocationResult& result);
    
    // 带约束的分配
    bool AllocateWithConstraints(const std::vector<Task>& tasks,
                                 const std::vector<UAVCapability>& uavs,
                                 const std::map<int, std::set<int>>& forbidden_assignments,
                                 AllocationResult& result);
    
    // 动态重分配
    bool ReallocateTasks(const std::vector<Task>& new_tasks,
                        const AllocationResult& current_allocation,
                        const std::vector<UAVCapability>& uavs,
                        AllocationResult& new_result);
    
    // 公平性分配（最小化最大工作量）
    bool FairAllocation(const std::vector<Task>& tasks,
                       const std::vector<UAVCapability>& uavs,
                       AllocationResult& result);
    
    // 能量感知分配
    bool EnergyAwareAllocation(const std::vector<Task>& tasks,
                              const std::vector<UAVCapability>& uavs,
                              const std::vector<double>& current_battery_levels,
                              AllocationResult& result);
    
    // 设置优化参数
    void SetObjectiveWeights(double time_weight, double balance_weight, double energy_weight) {
        weight_time = time_weight;
        weight_balance = balance_weight;
        weight_energy = energy_weight;
    }
    
    // 设置求解参数
    void SetSolverParams(double time_limit, double mip_gap) {
        solver_time_limit = time_limit;
        solver_mip_gap = mip_gap;
    }
    
private:
    GRBEnv* env;
    GRBModel* model;
    
    // 决策变量
    std::map<std::pair<int, int>, GRBVar> x_vars; // x[i,j]: 任务i分配给UAVj
    std::map<std::pair<int, int>, GRBVar> y_vars; // y[i,j]: 任务i在UAVj的执行顺序
    std::map<int, GRBVar> t_vars;                 // t[j]: UAVj的完成时间
    std::map<std::pair<int, int>, GRBVar> s_vars; // s[i,j]: 任务i在UAVj上的开始时间
    GRBVar makespan;                              // 总完成时间
    
    // 参数
    double weight_time = 0.5;
    double weight_balance = 0.3;
    double weight_energy = 0.2;
    double solver_time_limit = 60.0;
    double solver_mip_gap = 0.01;
    
    // 内部方法
    void InitializeGurobi();
    void CleanupGurobi();
    
    // 模型构建
    void BuildBaseModel(const std::vector<Task>& tasks,
                       const std::vector<UAVCapability>& uavs);
    
    void CreateAllocationVariables(int num_tasks, int num_uavs);
    void CreateSequenceVariables(int num_tasks, int num_uavs);
    void CreateTimeVariables(int num_tasks, int num_uavs);
    
    // 约束添加
    void AddAssignmentConstraints(int num_tasks, int num_uavs);
    void AddCapabilityConstraints(const std::vector<Task>& tasks,
                                 const std::vector<UAVCapability>& uavs);
    void AddSequenceConstraints(int num_tasks, int num_uavs);
    void AddTimeConstraints(const std::vector<Task>& tasks,
                           const std::vector<UAVCapability>& uavs);
    void AddDeadlineConstraints(const std::vector<Task>& tasks);
    void AddBalanceConstraints(int num_tasks, int num_uavs);
    void AddEnergyConstraints(const std::vector<Task>& tasks,
                            const std::vector<UAVCapability>& uavs,
                            const std::vector<double>& battery_levels);
    
    // 目标函数
    void SetMinimizeMakespanObjective();
    void SetBalancedObjective();
    void SetMultiObjective();
    
    // 解提取
    bool ExtractAllocation(AllocationResult& result,
                          const std::vector<Task>& tasks,
                          const std::vector<UAVCapability>& uavs);
    
    // 辅助方法
    double CalculateTaskTime(const Task& task, const UAVCapability& uav);
    double CalculateTravelTime(double x1, double y1, double x2, double y2, double speed);
    double CalculateEnergyConsumption(const Task& task, const UAVCapability& uav);
    double CalculateLoadBalance(const AllocationResult& result);
};
