#include "TaskClustering.h"
#include <iostream>
#include <algorithm>
#include <queue>
#include <cmath>

// ===================== 任务分配器实现 =====================

TaskAllocator::TaskAllocator() {
    params_.distance_weight = 0.3;
    params_.workload_weight = 0.3;
    params_.priority_weight = 0.2;
    params_.energy_weight = 0.2;
    params_.enable_load_balancing = true;
    params_.max_workload_diff = 0.3;
}

double TaskAllocator::CalculateAllocationCost(const TaskPoint& task,
                                             const VehicleCapability& vehicle) {
    double cost = 0;
    
    // 距离成本
    double distance = sqrt(pow(task.x - vehicle.x, 2) + 
                          pow(task.y - vehicle.y, 2) + 
                          pow(task.z - vehicle.z, 2));
    cost += params_.distance_weight * distance;
    
    // 工作负载成本
    cost += params_.workload_weight * vehicle.GetWorkload() * 100;
    
    // 优先级成本（高优先级任务优先分配给高性能车辆）
    if (vehicle.type == 0) {  // UAV通常更快
        cost += params_.priority_weight * (1.0 - task.priority) * 100;
    } else {
        cost += params_.priority_weight * task.priority * 100;
    }
    
    // 能量成本
    double energy_ratio = vehicle.GetEnergyRatio();
    if (energy_ratio < 0.3) {  // 低电量惩罚
        cost += params_.energy_weight * (1.0 - energy_ratio) * 500;
    } else {
        cost += params_.energy_weight * (1.0 - energy_ratio) * 100;
    }
    
    // 任务类型匹配（某些任务可能更适合特定类型车辆）
    if (task.z > 50 && vehicle.type == 1) {  // 高空任务不适合UGV
        cost += 1000;
    }
    
    return cost;
}

TaskAllocator::AllocationResult TaskAllocator::GreedyAllocation(
    const std::vector<TaskPoint>& tasks,
    const std::vector<VehicleCapability>& vehicles) {
    
    AllocationResult result;
    result.total_cost = 0;
    result.max_completion_time = 0;
    result.feasible = true;
    
    // 初始化车辆工作负载
    result.vehicle_workloads.resize(vehicles.size(), 0);
    
    // 按优先级排序任务
    std::vector<int> task_indices(tasks.size());
    std::iota(task_indices.begin(), task_indices.end(), 0);
    std::sort(task_indices.begin(), task_indices.end(),
              [&tasks](int a, int b) {
                  return tasks[a].priority > tasks[b].priority;
              });
    
    // 贪婪分配
    for (int task_idx : task_indices) {
        const TaskPoint& task = tasks[task_idx];
        
        double min_cost = std::numeric_limits<double>::max();
        int best_vehicle = -1;
        
        for (size_t v = 0; v < vehicles.size(); v++) {
            const VehicleCapability& vehicle = vehicles[v];
            
            // 检查容量限制
            if (vehicle.assigned_tasks.size() >= vehicle.max_tasks) {
                continue;
            }
            
            // 计算分配成本
            double cost = CalculateAllocationCost(task, vehicle);
            
            if (cost < min_cost) {
                min_cost = cost;
                best_vehicle = v;
            }
        }
        
        if (best_vehicle >= 0) {
            // 分配任务
            result.vehicle_tasks[vehicles[best_vehicle].id].push_back(task.id);
            result.task_vehicle[task.id] = vehicles[best_vehicle].id;
            result.total_cost += min_cost;
            
            // 更新工作负载
            result.vehicle_workloads[best_vehicle] += task.duration;
            
            // 更新完成时间
            double completion_time = result.vehicle_workloads[best_vehicle];
            result.max_completion_time = std::max(result.max_completion_time, completion_time);
        } else {
            // 无法分配任务
            result.feasible = false;
            std::cerr << "[Allocator] 无法分配任务 #" << task.id << std::endl;
        }
    }
    
    // 计算负载方差
    double avg_workload = std::accumulate(result.vehicle_workloads.begin(), 
                                         result.vehicle_workloads.end(), 0.0) / 
                         result.vehicle_workloads.size();
    
    result.workload_variance = 0;
    for (double workload : result.vehicle_workloads) {
        result.workload_variance += pow(workload - avg_workload, 2);
    }
    result.workload_variance /= result.vehicle_workloads.size();
    
    return result;
}

void TaskAllocator::BalanceWorkload(AllocationResult& result,
                                   const std::vector<TaskPoint>& tasks,
                                   const std::vector<VehicleCapability>& vehicles) {
    
    if (!params_.enable_load_balancing) return;
    
    // 找到负载最高和最低的车辆
    int max_load_vehicle = -1;
    int min_load_vehicle = -1;
    double max_load = 0;
    double min_load = std::numeric_limits<double>::max();
    
    for (size_t i = 0; i < result.vehicle_workloads.size(); i++) {
        if (result.vehicle_workloads[i] > max_load) {
            max_load = result.vehicle_workloads[i];
            max_load_vehicle = i;
        }
        if (result.vehicle_workloads[i] < min_load) {
            min_load = result.vehicle_workloads[i];
            min_load_vehicle = i;
        }
    }
    
    // 检查是否需要均衡
    double load_diff = (max_load - min_load) / max_load;
    if (load_diff <= params_.max_workload_diff) {
        return;  // 负载已经均衡
    }
    
    // 尝试转移任务
    int max_vehicle_id = vehicles[max_load_vehicle].id;
    int min_vehicle_id = vehicles[min_load_vehicle].id;
    
    if (result.vehicle_tasks[max_vehicle_id].size() > 1) {
        // 找到可以转移的任务
        for (int task_id : result.vehicle_tasks[max_vehicle_id]) {
            // 找到任务详情
            const TaskPoint* task = nullptr;
            for (const auto& t : tasks) {
                if (t.id == task_id) {
                    task = &t;
                    break;
                }
            }
            
            if (!task) continue;
            
            // 检查转移后是否改善
            double new_max_load = max_load - task->duration;
            double new_min_load = min_load + task->duration;
            
            if (new_max_load > new_min_load) {
                // 执行转移
                auto& max_tasks = result.vehicle_tasks[max_vehicle_id];
                max_tasks.erase(std::remove(max_tasks.begin(), max_tasks.end(), task_id), 
                               max_tasks.end());
                
                result.vehicle_tasks[min_vehicle_id].push_back(task_id);
                result.task_vehicle[task_id] = min_vehicle_id;
                
                // 更新工作负载
                result.vehicle_workloads[max_load_vehicle] = new_max_load;
                result.vehicle_workloads[min_load_vehicle] = new_min_load;
                
                std::cout << "[Allocator] 负载均衡: 任务 #" << task_id 
                          << " 从车辆 #" << max_vehicle_id 
                          << " 转移到车辆 #" << min_vehicle_id << std::endl;
                
                break;  // 一次只转移一个任务
            }
        }
    }
}

bool TaskAllocator::CheckFeasibility(const AllocationResult& result,
                                    const std::vector<TaskPoint>& tasks,
                                    const std::vector<VehicleCapability>& vehicles) {
    // 检查所有任务是否都被分配
    for (const auto& task : tasks) {
        if (result.task_vehicle.count(task.id) == 0) {
            return false;
        }
    }
    
    // 检查车辆容量限制
    for (const auto& vehicle : vehicles) {
        if (result.vehicle_tasks.count(vehicle.id) > 0) {
            if (result.vehicle_tasks.at(vehicle.id).size() > vehicle.max_tasks) {
                return false;
            }
        }
    }
    
    // 检查能量限制
    for (size_t i = 0; i < vehicles.size(); i++) {
        const VehicleCapability& vehicle = vehicles[i];
        
        if (result.vehicle_tasks.count(vehicle.id) > 0) {
            double total_energy_needed = 0;
            
            for (int task_id : result.vehicle_tasks.at(vehicle.id)) {
                // 找到任务
                for (const auto& task : tasks) {
                    if (task.id == task_id) {
                        // 估算能量消耗
                        double distance = sqrt(pow(task.x - vehicle.x, 2) + 
                                            pow(task.y - vehicle.y, 2));
                        double energy_per_meter = 10;  // 简化：每米10焦耳
                        total_energy_needed += distance * energy_per_meter * 2;  // 往返
                        break;
                    }
                }
            }
            
            if (total_energy_needed > vehicle.current_energy) {
                return false;
            }
        }
    }
    
    return true;
}

TaskAllocator::AllocationResult TaskAllocator::AllocateTasks(
    const std::vector<TaskPoint>& tasks,
    const std::vector<VehicleCapability>& vehicles) {
    
    // 使用贪婪算法进行初始分配
    auto result = GreedyAllocation(tasks, vehicles);
    
    // 负载均衡
    if (params_.enable_load_balancing) {
        BalanceWorkload(result, tasks, vehicles);
    }
    
    // 检查可行性
    result.feasible = CheckFeasibility(result, tasks, vehicles);
    
    std::cout << "[Allocator] 分配完成: " 
              << tasks.size() << " 个任务分配给 " 
              << vehicles.size() << " 个车辆" << std::endl;
    std::cout << "  总成本: " << result.total_cost << std::endl;
    std::cout << "  最大完成时间: " << result.max_completion_time << std::endl;
    std::cout << "  负载方差: " << result.workload_variance << std::endl;
    std::cout << "  可行性: " << (result.feasible ? "是" : "否") << std::endl;
    
    return result;
}

TaskAllocator::AllocationResult TaskAllocator::ClusterBasedAllocation(
    const std::vector<TaskPoint>& tasks,
    const std::vector<VehicleCapability>& vehicles,
    const KMeansClustering::ClusteringResult& clustering) {
    
    AllocationResult result;
    result.total_cost = 0;
    result.feasible = true;
    
    // 将每个簇分配给最近的车辆
    for (const auto& center : clustering.centers) {
        // 找到簇中的任务
        std::vector<TaskPoint> cluster_tasks;
        for (size_t i = 0; i < tasks.size(); i++) {
            if (clustering.assignments[i] == center.id) {
                cluster_tasks.push_back(tasks[i]);
            }
        }
        
        if (cluster_tasks.empty()) continue;
        
        // 找到最适合的车辆
        double min_cost = std::numeric_limits<double>::max();
        int best_vehicle = -1;
        
        for (size_t v = 0; v < vehicles.size(); v++) {
            const VehicleCapability& vehicle = vehicles[v];
            
            // 计算车辆到簇中心的距离
            double distance = sqrt(pow(center.x - vehicle.x, 2) + 
                                 pow(center.y - vehicle.y, 2));
            
            // 考虑工作负载
            double current_load = 0;
            if (result.vehicle_tasks.count(vehicle.id) > 0) {
                current_load = result.vehicle_tasks[vehicle.id].size();
            }
            
            double cost = distance + current_load * 100;
            
            if (cost < min_cost) {
                min_cost = cost;
                best_vehicle = v;
            }
        }
        
        // 分配簇中的所有任务给选定的车辆
        if (best_vehicle >= 0) {
            int vehicle_id = vehicles[best_vehicle].id;
            
            for (const auto& task : cluster_tasks) {
                result.vehicle_tasks[vehicle_id].push_back(task.id);
                result.task_vehicle[task.id] = vehicle_id;
            }
            
            result.total_cost += min_cost;
            
            std::cout << "[Allocator] 簇 #" << center.id 
                      << " (" << cluster_tasks.size() << " 个任务) "
                      << "分配给车辆 #" << vehicle_id << std::endl;
        }
    }
    
    // 计算统计信息
    result.vehicle_workloads.resize(vehicles.size(), 0);
    for (const auto& v_tasks : result.vehicle_tasks) {
        for (size_t i = 0; i < vehicles.size(); i++) {
            if (vehicles[i].id == v_tasks.first) {
                result.vehicle_workloads[i] = v_tasks.second.size() * 60;  // 假设每个任务60秒
                result.max_completion_time = std::max(result.max_completion_time, 
                                                     result.vehicle_workloads[i]);
                break;
            }
        }
    }
    
    return result;
}

void TaskAllocator::IncrementalAllocation(AllocationResult& current_allocation,
                                         const TaskPoint& new_task,
                                         const std::vector<VehicleCapability>& vehicles) {
    
    double min_cost = std::numeric_limits<double>::max();
    int best_vehicle = -1;
    
    // 找到最佳车辆
    for (const auto& vehicle : vehicles) {
        double cost = CalculateAllocationCost(new_task, vehicle);
        
        // 考虑当前负载
        if (current_allocation.vehicle_tasks.count(vehicle.id) > 0) {
            cost += current_allocation.vehicle_tasks[vehicle.id].size() * 50;
        }
        
        if (cost < min_cost) {
            min_cost = cost;
            best_vehicle = vehicle.id;
        }
    }
    
    // 分配新任务
    if (best_vehicle >= 0) {
        current_allocation.vehicle_tasks[best_vehicle].push_back(new_task.id);
        current_allocation.task_vehicle[new_task.id] = best_vehicle;
        current_allocation.total_cost += min_cost;
        
        std::cout << "[Allocator] 新任务 #" << new_task.id 
                  << " 分配给车辆 #" << best_vehicle << std::endl;
    }
}

TaskAllocator::AllocationResult TaskAllocator::OptimizeAllocation(
    const AllocationResult& initial,
    const std::vector<TaskPoint>& tasks,
    const std::vector<VehicleCapability>& vehicles) {
    
    AllocationResult optimized = initial;
    bool improved = true;
    int iterations = 0;
    const int max_iterations = 50;
    
    while (improved && iterations < max_iterations) {
        improved = false;
        iterations++;
        
        // 尝试任务交换
        for (auto& v1_tasks : optimized.vehicle_tasks) {
            for (auto& v2_tasks : optimized.vehicle_tasks) {
                if (v1_tasks.first == v2_tasks.first) continue;
                
                // 尝试交换一对任务
                if (!v1_tasks.second.empty() && !v2_tasks.second.empty()) {
                    // 暂时交换
                    std::swap(v1_tasks.second[0], v2_tasks.second[0]);
                    
                    // 重新计算成本
                    double new_cost = 0;
                    for (const auto& v_t : optimized.vehicle_tasks) {
                        for (int task_id : v_t.second) {
                            // 简化：使用任务数量作为成本
                            new_cost += v_t.second.size();
                        }
                    }
                    
                    if (new_cost < optimized.total_cost) {
                        optimized.total_cost = new_cost;
                        improved = true;
                    } else {
                        // 撤销交换
                        std::swap(v1_tasks.second[0], v2_tasks.second[0]);
                    }
                }
            }
        }
    }
    
    std::cout << "[Allocator] 优化完成，迭代 " << iterations 
              << " 次，成本改进: " << initial.total_cost - optimized.total_cost << std::endl;
    
    return optimized;
}
