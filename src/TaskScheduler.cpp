#include "DynamicTaskManager.h"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <cmath>

// ===================== 任务调度器实现 =====================

TaskScheduler::TaskScheduler() {
}

TaskScheduler::~TaskScheduler() {
}

TaskScheduler::Schedule TaskScheduler::CreateSchedule(
    const std::vector<DynamicTask>& tasks,
    const std::map<int, VehicleState>& vehicles,
    SchedulingStrategy strategy) {
    
    Schedule schedule;
    schedule.makespan = 0;
    schedule.total_cost = 0;
    schedule.total_distance = 0;
    
    // 按策略排序任务
    std::vector<int> sorted_task_indices = SortTasksByStrategy(tasks, strategy);
    
    // 分配任务到车辆
    for (int task_idx : sorted_task_indices) {
        const DynamicTask& task = tasks[task_idx];
        
        // 选择最佳车辆
        int best_vehicle = SelectVehicleForTask(task, vehicles, schedule);
        
        if (best_vehicle >= 0) {
            // 分配任务
            schedule.vehicle_tasks[best_vehicle].push_back(task.id);
            
            // 计算开始和完成时间
            double start_time = 0;
            if (!schedule.task_completion_times.empty()) {
                // 找到该车辆上一个任务的完成时间
                for (const auto& pair : schedule.vehicle_tasks[best_vehicle]) {
                    if (schedule.task_completion_times.count(pair) > 0) {
                        start_time = std::max(start_time, schedule.task_completion_times[pair]);
                    }
                }
            }
            
            // 加上行驶时间
            const VehicleState& vehicle = vehicles.at(best_vehicle);
            Location last_location = vehicle.current_location;
            
            if (!schedule.vehicle_tasks[best_vehicle].empty()) {
                int last_task_id = schedule.vehicle_tasks[best_vehicle].back();
                // 找到上一个任务的位置
                for (const auto& t : tasks) {
                    if (t.id == last_task_id) {
                        last_location = t.location;
                        break;
                    }
                }
            }
            
            double travel_time = sqrt(pow(task.location.x - last_location.x, 2) +
                                     pow(task.location.y - last_location.y, 2)) / vehicle.speed;
            
            start_time += travel_time;
            schedule.task_start_times[task.id] = start_time;
            schedule.task_completion_times[task.id] = start_time + task.duration;
            
            // 更新总成本和距离
            schedule.total_distance += sqrt(pow(task.location.x - last_location.x, 2) +
                                          pow(task.location.y - last_location.y, 2));
            schedule.total_cost += CalculateTaskCost(task, best_vehicle, vehicle);
            
            // 更新makespan
            schedule.makespan = std::max(schedule.makespan, schedule.task_completion_times[task.id]);
        }
    }
    
    return schedule;
}

TaskScheduler::Schedule TaskScheduler::OptimizeSchedule(
    const Schedule& initial_schedule,
    const std::map<int, VehicleState>& vehicles) {
    
    Schedule optimized = initial_schedule;
    bool improved = true;
    int iterations = 0;
    const int max_iterations = 100;
    
    while (improved && iterations < max_iterations) {
        improved = false;
        iterations++;
        
        // 尝试任务交换
        for (auto& v1_tasks : optimized.vehicle_tasks) {
            for (auto& v2_tasks : optimized.vehicle_tasks) {
                if (v1_tasks.first == v2_tasks.first) continue;
                
                // 尝试交换每对任务
                for (size_t i = 0; i < v1_tasks.second.size(); i++) {
                    for (size_t j = 0; j < v2_tasks.second.size(); j++) {
                        // 交换
                        std::swap(v1_tasks.second[i], v2_tasks.second[j]);
                        
                        // 重新计算完成时间
                        UpdateCompletionTimes(optimized);
                        
                        // 检查是否改进
                        if (optimized.makespan < initial_schedule.makespan) {
                            improved = true;
                        } else {
                            // 撤销交换
                            std::swap(v1_tasks.second[i], v2_tasks.second[j]);
                        }
                    }
                }
            }
        }
        
        // 尝试任务重排序
        for (auto& vehicle_tasks : optimized.vehicle_tasks) {
            if (vehicle_tasks.second.size() > 1) {
                // 尝试不同的排序
                std::sort(vehicle_tasks.second.begin(), vehicle_tasks.second.end());
                UpdateCompletionTimes(optimized);
                
                if (optimized.makespan < initial_schedule.makespan) {
                    improved = true;
                }
            }
        }
    }
    
    std::cout << "[Scheduler] 优化完成，迭代次数: " << iterations 
              << ", Makespan改进: " << initial_schedule.makespan - optimized.makespan 
              << "秒" << std::endl;
    
    return optimized;
}

double TaskScheduler::EvaluateSchedule(const Schedule& schedule,
                                      const std::vector<DynamicTask>& tasks) {
    double score = 0;
    
    // 完成时间评分（越短越好）
    double makespan_score = 1000.0 / (1.0 + schedule.makespan);
    
    // 成本评分（越低越好）
    double cost_score = 1000.0 / (1.0 + schedule.total_cost);
    
    // 距离评分（越短越好）
    double distance_score = 1000.0 / (1.0 + schedule.total_distance);
    
    // 任务完成率评分
    int completed_tasks = 0;
    for (const auto& task : tasks) {
        if (schedule.task_completion_times.count(task.id) > 0) {
            // 检查是否在截止时间前完成
            if (schedule.task_completion_times.at(task.id) <= task.deadline) {
                completed_tasks++;
            }
        }
    }
    double completion_score = (static_cast<double>(completed_tasks) / tasks.size()) * 1000.0;
    
    // 负载均衡评分
    std::vector<double> vehicle_loads;
    for (const auto& v_tasks : schedule.vehicle_tasks) {
        double load = 0;
        for (int task_id : v_tasks.second) {
            if (schedule.task_completion_times.count(task_id) > 0) {
                load += schedule.task_completion_times.at(task_id) - 
                       schedule.task_start_times.at(task_id);
            }
        }
        vehicle_loads.push_back(load);
    }
    
    double avg_load = std::accumulate(vehicle_loads.begin(), vehicle_loads.end(), 0.0) / 
                     vehicle_loads.size();
    double load_variance = 0;
    for (double load : vehicle_loads) {
        load_variance += pow(load - avg_load, 2);
    }
    double balance_score = 1000.0 / (1.0 + sqrt(load_variance));
    
    // 综合评分
    score = makespan_score * 0.3 + cost_score * 0.2 + distance_score * 0.2 + 
           completion_score * 0.2 + balance_score * 0.1;
    
    return score;
}

void TaskScheduler::AdjustScheduleForNewTask(Schedule& schedule, const DynamicTask& new_task,
                                            const std::map<int, VehicleState>& vehicles) {
    // 找到最佳插入位置
    int best_vehicle = -1;
    size_t best_position = 0;
    double best_increase = std::numeric_limits<double>::max();
    
    for (const auto& vehicle : vehicles) {
        int vid = vehicle.first;
        
        // 获取该车辆的任务列表
        std::vector<int> task_list;
        if (schedule.vehicle_tasks.count(vid) > 0) {
            task_list = schedule.vehicle_tasks[vid];
        }
        
        // 尝试在每个位置插入
        for (size_t pos = 0; pos <= task_list.size(); pos++) {
            // 计算插入后的成本增加
            double cost_increase = 0;
            
            // 计算到新任务的距离
            Location prev_location = vehicle.second.current_location;
            if (pos > 0 && pos - 1 < task_list.size()) {
                // 找到前一个任务的位置
                int prev_task_id = task_list[pos - 1];
                // 这里简化处理，实际应该从任务列表中找到位置
                prev_location.x = prev_task_id * 10; // 简化
                prev_location.y = prev_task_id * 10;
            }
            
            double dist_to_new = sqrt(pow(new_task.location.x - prev_location.x, 2) +
                                    pow(new_task.location.y - prev_location.y, 2));
            cost_increase += dist_to_new / vehicle.second.speed;
            
            if (cost_increase < best_increase) {
                best_increase = cost_increase;
                best_vehicle = vid;
                best_position = pos;
            }
        }
    }
    
    // 插入任务到最佳位置
    if (best_vehicle >= 0) {
        if (schedule.vehicle_tasks.count(best_vehicle) == 0) {
            schedule.vehicle_tasks[best_vehicle] = {};
        }
        
        schedule.vehicle_tasks[best_vehicle].insert(
            schedule.vehicle_tasks[best_vehicle].begin() + best_position,
            new_task.id
        );
        
        // 更新时间
        UpdateCompletionTimes(schedule);
        
        std::cout << "[Scheduler] 新任务 #" << new_task.id 
                  << " 插入到车辆 #" << best_vehicle 
                  << " 的位置 " << best_position << std::endl;
    }
}

void TaskScheduler::RemoveTaskFromSchedule(Schedule& schedule, int task_id) {
    // 从所有车辆的任务列表中移除
    for (auto& v_tasks : schedule.vehicle_tasks) {
        auto it = std::find(v_tasks.second.begin(), v_tasks.second.end(), task_id);
        if (it != v_tasks.second.end()) {
            v_tasks.second.erase(it);
            std::cout << "[Scheduler] 任务 #" << task_id 
                      << " 从车辆 #" << v_tasks.first << " 移除" << std::endl;
            break;
        }
    }
    
    // 移除时间记录
    schedule.task_start_times.erase(task_id);
    schedule.task_completion_times.erase(task_id);
    
    // 重新计算时间
    UpdateCompletionTimes(schedule);
}

void TaskScheduler::BalanceWorkload(Schedule& schedule,
                                   const std::map<int, VehicleState>& vehicles) {
    // 计算每个车辆的工作负载
    std::map<int, double> workloads;
    
    for (const auto& v_tasks : schedule.vehicle_tasks) {
        double load = 0;
        for (int task_id : v_tasks.second) {
            if (schedule.task_completion_times.count(task_id) > 0 &&
                schedule.task_start_times.count(task_id) > 0) {
                load += schedule.task_completion_times[task_id] - 
                       schedule.task_start_times[task_id];
            }
        }
        workloads[v_tasks.first] = load;
    }
    
    // 找到最忙和最闲的车辆
    int busiest_vehicle = -1;
    int idlest_vehicle = -1;
    double max_load = 0;
    double min_load = std::numeric_limits<double>::max();
    
    for (const auto& load : workloads) {
        if (load.second > max_load) {
            max_load = load.second;
            busiest_vehicle = load.first;
        }
        if (load.second < min_load) {
            min_load = load.second;
            idlest_vehicle = load.first;
        }
    }
    
    // 尝试从最忙的车辆转移任务到最闲的车辆
    if (busiest_vehicle >= 0 && idlest_vehicle >= 0 && busiest_vehicle != idlest_vehicle) {
        if (schedule.vehicle_tasks[busiest_vehicle].size() > 1) {
            // 转移最后一个任务
            int task_to_move = schedule.vehicle_tasks[busiest_vehicle].back();
            schedule.vehicle_tasks[busiest_vehicle].pop_back();
            schedule.vehicle_tasks[idlest_vehicle].push_back(task_to_move);
            
            // 重新计算时间
            UpdateCompletionTimes(schedule);
            
            std::cout << "[Scheduler] 负载均衡：任务 #" << task_to_move 
                      << " 从车辆 #" << busiest_vehicle 
                      << " 转移到车辆 #" << idlest_vehicle << std::endl;
        }
    }
}

// 内部方法实现
std::vector<int> TaskScheduler::SortTasksByStrategy(const std::vector<DynamicTask>& tasks,
                                                   SchedulingStrategy strategy) {
    std::vector<int> indices(tasks.size());
    std::iota(indices.begin(), indices.end(), 0);
    
    switch (strategy) {
        case SchedulingStrategy::FIFO:
            // 按发现时间排序
            std::sort(indices.begin(), indices.end(),
                     [&tasks](int a, int b) {
                         return tasks[a].discovery_time < tasks[b].discovery_time;
                     });
            break;
            
        case SchedulingStrategy::PRIORITY_BASED:
            // 按优先级排序
            std::sort(indices.begin(), indices.end(),
                     [&tasks](int a, int b) {
                         return tasks[a].priority > tasks[b].priority;
                     });
            break;
            
        case SchedulingStrategy::DEADLINE_DRIVEN:
            // 按截止时间排序
            std::sort(indices.begin(), indices.end(),
                     [&tasks](int a, int b) {
                         return tasks[a].deadline < tasks[b].deadline;
                     });
            break;
            
        case SchedulingStrategy::DISTANCE_BASED:
            // 按距离原点排序（简化）
            std::sort(indices.begin(), indices.end(),
                     [&tasks](int a, int b) {
                         double dist_a = sqrt(pow(tasks[a].location.x, 2) + 
                                            pow(tasks[a].location.y, 2));
                         double dist_b = sqrt(pow(tasks[b].location.x, 2) + 
                                            pow(tasks[b].location.y, 2));
                         return dist_a < dist_b;
                     });
            break;
            
        case SchedulingStrategy::ENERGY_AWARE:
            // 按能耗排序（简化：用距离代替）
            std::sort(indices.begin(), indices.end(),
                     [&tasks](int a, int b) {
                         double energy_a = sqrt(pow(tasks[a].location.x, 2) + 
                                              pow(tasks[a].location.y, 2)) * 0.1;
                         double energy_b = sqrt(pow(tasks[b].location.x, 2) + 
                                              pow(tasks[b].location.y, 2)) * 0.1;
                         return energy_a < energy_b;
                     });
            break;
            
        case SchedulingStrategy::HYBRID:
        default:
            // 混合策略：综合考虑优先级和截止时间
            std::sort(indices.begin(), indices.end(),
                     [&tasks](int a, int b) {
                         double score_a = static_cast<double>(tasks[a].priority) * 100 - 
                                        tasks[a].deadline;
                         double score_b = static_cast<double>(tasks[b].priority) * 100 - 
                                        tasks[b].deadline;
                         return score_a > score_b;
                     });
            break;
    }
    
    return indices;
}

int TaskScheduler::SelectVehicleForTask(const DynamicTask& task,
                                       const std::map<int, VehicleState>& vehicles,
                                       const Schedule& current_schedule) {
    int best_vehicle = -1;
    double best_cost = std::numeric_limits<double>::max();
    
    for (const auto& vehicle : vehicles) {
        // 检查车辆是否可用
        if (!vehicle.second.IsAvailable()) continue;
        
        // 计算成本
        double cost = CalculateTaskCost(task, vehicle.first, vehicle.second);
        
        // 考虑当前负载
        if (current_schedule.vehicle_tasks.count(vehicle.first) > 0) {
            cost += current_schedule.vehicle_tasks.at(vehicle.first).size() * 50;
        }
        
        if (cost < best_cost) {
            best_cost = cost;
            best_vehicle = vehicle.first;
        }
    }
    
    return best_vehicle;
}

double TaskScheduler::CalculateTaskCost(const DynamicTask& task, int vehicle_id,
                                       const VehicleState& vehicle) {
    // 距离成本
    double distance = sqrt(pow(task.location.x - vehicle.current_location.x, 2) +
                         pow(task.location.y - vehicle.current_location.y, 2));
    double distance_cost = distance / vehicle.speed;
    
    // 能量成本
    double energy_cost = (1.0 - vehicle.GetSOC()) * 100;
    
    // 优先级调整
    double priority_factor = 1.0 / static_cast<double>(task.priority);
    
    // 截止时间紧急度
    double urgency = task.deadline > 0 ? 1000.0 / task.deadline : 0;
    
    return (distance_cost + energy_cost) * priority_factor + urgency;
}

void TaskScheduler::UpdateCompletionTimes(Schedule& schedule) {
    // 清空旧的时间记录
    schedule.task_start_times.clear();
    schedule.task_completion_times.clear();
    schedule.makespan = 0;
    
    // 重新计算每个车辆的任务时间
    for (const auto& v_tasks : schedule.vehicle_tasks) {
        double current_time = 0;
        Location current_location = {0, 0}; // 起始位置
        
        for (int task_id : v_tasks.second) {
            // 这里应该从任务列表获取任务信息，简化处理
            double travel_time = 10; // 简化：固定行驶时间
            double task_duration = 60; // 简化：固定任务时长
            
            current_time += travel_time;
            schedule.task_start_times[task_id] = current_time;
            current_time += task_duration;
            schedule.task_completion_times[task_id] = current_time;
            
            schedule.makespan = std::max(schedule.makespan, current_time);
        }
    }
}
