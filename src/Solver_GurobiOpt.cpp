#include "Solver_GurobiOpt.h"
#include <iostream>

Solver_GurobiOpt::Solver_GurobiOpt() 
    : time_weight(0.4), distance_weight(0.3), energy_weight(0.3),
      optimize_tasks(true), optimize_paths(true), optimize_cooperative(true) {
    path_optimizer = new GurobiPathOptimizer();
    task_allocator = new GurobiTaskAllocator();
}

Solver_GurobiOpt::~Solver_GurobiOpt() {
    if (path_optimizer) {
        delete path_optimizer;
    }
    if (task_allocator) {
        delete task_allocator;
    }
}

void Solver_GurobiOpt::Solve(PatrollingInput* input, Solution* sol_final) {
    std::cout << "\n=== Gurobi优化求解器 ===" << std::endl;
    std::cout << "配置: " << std::endl;
    std::cout << "  任务优化: " << (optimize_tasks ? "启用" : "禁用") << std::endl;
    std::cout << "  路径优化: " << (optimize_paths ? "启用" : "禁用") << std::endl;
    std::cout << "  协同优化: " << (optimize_cooperative ? "启用" : "禁用") << std::endl;
    
    // 步骤1: 获取初始解（使用基线算法）
    std::vector<std::vector<int>> drones_to_UGV;
    input->AssignDronesToUGV(drones_to_UGV);
    
    std::cout << "\n步骤1: 生成初始解..." << std::endl;
    RunBaseline(input, sol_final, drones_to_UGV);
    
    double initial_par = sol_final->CalculatePar();
    std::cout << "  初始PAR: " << initial_par << std::endl;
    
    // 步骤2: 任务分配优化
    if (optimize_tasks) {
        std::cout << "\n步骤2: 优化任务分配..." << std::endl;
        
        // 转换为Gurobi格式
        std::vector<Task> tasks;
        std::vector<UAVCapability> uavs;
        ConvertToGurobiFormat(input, tasks, uavs);
        
        // 设置优化权重
        task_allocator->SetObjectiveWeights(time_weight, 0.3, energy_weight);
        task_allocator->SetSolverParams(60.0, 0.01);
        
        // 执行任务分配
        AllocationResult allocation;
        bool alloc_success = task_allocator->AllocateTasks(tasks, uavs, allocation);
        
        if (alloc_success) {
            std::cout << "  ✓ 任务分配优化成功" << std::endl;
            std::cout << "  总完成时间: " << allocation.total_completion_time << " 秒" << std::endl;
            std::cout << "  负载均衡得分: " << allocation.load_balance_score << std::endl;
            
            // TODO: 将优化后的分配应用到解决方案
        } else {
            std::cout << "  ✗ 任务分配优化失败，保持原始分配" << std::endl;
        }
    }
    
    // 步骤3: 路径优化
    if (optimize_paths) {
        std::cout << "\n步骤3: 优化路径规划..." << std::endl;
        
        OptimizationParams params;
        params.weight_time = time_weight;
        params.weight_distance = distance_weight;
        params.weight_energy = energy_weight;
        params.collision_buffer = 10.0;
        params.time_horizon = 3600.0;
        
        std::vector<PathSegment> optimized_paths;
        bool path_success = path_optimizer->OptimizePaths(input, sol_final, 
                                                         optimized_paths, params);
        
        if (path_success) {
            std::cout << "  ✓ 路径优化成功" << std::endl;
            
            double total_time, total_distance, total_energy;
            int collisions_avoided;
            path_optimizer->GetOptimizationStats(total_time, total_distance,
                                                total_energy, collisions_avoided);
            
            std::cout << "  总时间: " << total_time << " 秒" << std::endl;
            std::cout << "  总距离: " << total_distance << " 米" << std::endl;
            std::cout << "  总能耗: " << total_energy / 1000.0 << " kJ" << std::endl;
            std::cout << "  避免碰撞: " << collisions_avoided << " 次" << std::endl;
            
            // TODO: 将优化后的路径应用到解决方案
        } else {
            std::cout << "  ✗ 路径优化失败，保持原始路径" << std::endl;
        }
    }
    
    // 步骤4: UAV-UGV协同优化
    if (optimize_cooperative) {
        std::cout << "\n步骤4: UAV-UGV协同优化..." << std::endl;
        
        bool coop_success = OptimizeCooperative(input, sol_final);
        
        if (coop_success) {
            std::cout << "  ✓ 协同优化成功" << std::endl;
        } else {
            std::cout << "  ⚠ 协同优化跳过（需要更多实现）" << std::endl;
        }
    }
    
    // 计算最终PAR
    double final_par = sol_final->CalculatePar();
    std::cout << "\n=== 优化结果 ===" << std::endl;
    std::cout << "初始PAR: " << initial_par << std::endl;
    std::cout << "最终PAR: " << final_par << std::endl;
    std::cout << "改善: " << ((initial_par - final_par) / initial_par * 100.0) << "%" << std::endl;
}

bool Solver_GurobiOpt::OptimizeTaskAllocation(PatrollingInput* input,
                                              std::vector<std::vector<int>>& task_assignments) {
    // 实现任务分配优化逻辑
    return true;
}

bool Solver_GurobiOpt::OptimizePaths(PatrollingInput* input, Solution* solution,
                                     const std::vector<std::vector<int>>& task_assignments) {
    // 实现路径优化逻辑
    return true;
}

bool Solver_GurobiOpt::OptimizeCooperative(PatrollingInput* input, Solution* solution) {
    // 实现协同优化逻辑
    // 这需要同时考虑UAV和UGV的路径，以及充电同步
    
    std::vector<int> uav_ids, ugv_ids;
    for (int i = 0; i < input->GetMa(); i++) {
        uav_ids.push_back(i);
    }
    for (int i = 0; i < input->GetMg(); i++) {
        ugv_ids.push_back(i);
    }
    
    std::vector<PathSegment> paths;
    std::vector<ChargingEvent> charging_events;
    
    // 注意：这里需要完整实现
    // bool success = path_optimizer->OptimizeCooperativePaths(input, uav_ids, ugv_ids,
    //                                                        paths, charging_events);
    
    return false; // 暂时返回false，表示未实现
}

void Solver_GurobiOpt::ConvertToGurobiFormat(PatrollingInput* input,
                                            std::vector<Task>& tasks,
                                            std::vector<UAVCapability>& uavs) {
    // 转换POI到Task格式
    auto nodes = input->GetNodes();
    for (size_t i = 0; i < nodes.size(); i++) {
        Task task(i, nodes[i].location.x, nodes[i].location.y);
        task.priority = 0.5; // 默认优先级
        task.workload = 1.0; // 默认工作量
        task.deadline = 3600.0; // 1小时截止时间
        
        // 根据节点类型设置任务类型
        if (nodes[i].type == "task_ground") {
            task.type = "standard";
        } else if (nodes[i].type == "task_air_only") {
            task.type = "surveillance";
            task.requires_hover = true;
            task.hover_time = 20.0;
        }
        
        tasks.push_back(task);
    }
    
    // 转换UAV能力
    for (int i = 0; i < input->GetMa(); i++) {
        UAVCapability uav(i);
        
        // 从输入中获取UAV参数
        // 注意：这里需要访问实际的UAV对象
        uav.max_speed = 15.0;
        uav.battery_capacity = 360000.0;
        uav.max_range = 10000.0;
        
        // 设置能力
        uav.capable_tasks.insert("standard");
        uav.capable_tasks.insert("surveillance");
        
        uavs.push_back(uav);
    }
}
