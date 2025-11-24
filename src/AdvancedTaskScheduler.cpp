#include "AdvancedTaskScheduler.h"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <random>
#include <cmath>

// ===================== 资源管理器实现 =====================

ResourceManager::ResourceManager() {
}

ResourceManager::~ResourceManager() {
}

void ResourceManager::AddResource(int id, const std::string& type, int quantity) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    Resource resource;
    resource.id = id;
    resource.type = type;
    resource.total_quantity = quantity;
    resource.available_quantity = quantity;
    
    resources_[id] = resource;
    
    std::cout << "[ResourceManager] 添加资源 #" << id 
              << " 类型: " << type 
              << " 数量: " << quantity << std::endl;
}

bool ResourceManager::AllocateResource(int resource_id, int vehicle_id, int quantity) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (resources_.count(resource_id) == 0) {
        std::cerr << "[ResourceManager] 资源 #" << resource_id << " 不存在" << std::endl;
        return false;
    }
    
    Resource& resource = resources_[resource_id];
    std::lock_guard<std::mutex> res_lock(resource.resource_mutex);
    
    if (resource.available_quantity >= quantity) {
        resource.available_quantity -= quantity;
        resource.allocated_to.insert(vehicle_id);
        
        std::cout << "[ResourceManager] 分配资源 #" << resource_id 
                  << " 给车辆 #" << vehicle_id 
                  << " 数量: " << quantity << std::endl;
        return true;
    }
    
    return false;
}

void ResourceManager::ReleaseResource(int resource_id, int vehicle_id, int quantity) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (resources_.count(resource_id) == 0) return;
    
    Resource& resource = resources_[resource_id];
    std::lock_guard<std::mutex> res_lock(resource.resource_mutex);
    
    resource.available_quantity = std::min(resource.available_quantity + quantity,
                                          resource.total_quantity);
    resource.allocated_to.erase(vehicle_id);
    
    std::cout << "[ResourceManager] 释放资源 #" << resource_id 
              << " 从车辆 #" << vehicle_id 
              << " 数量: " << quantity << std::endl;
}

bool ResourceManager::CheckResourceAvailability(int resource_id, int quantity) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (resources_.count(resource_id) == 0) return false;
    
    return resources_[resource_id].available_quantity >= quantity;
}

bool ResourceManager::AllocateMultipleResources(
    const std::vector<std::pair<int, int>>& requests, int vehicle_id) {
    
    // 先检查所有资源是否可用
    for (const auto& request : requests) {
        if (!CheckResourceAvailability(request.first, request.second)) {
            return false;
        }
    }
    
    // 分配所有资源
    for (const auto& request : requests) {
        AllocateResource(request.first, vehicle_id, request.second);
    }
    
    return true;
}

void ResourceManager::ReleaseAllResources(int vehicle_id) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    for (auto& pair : resources_) {
        Resource& resource = pair.second;
        if (resource.allocated_to.count(vehicle_id) > 0) {
            // 简化处理：假设释放所有分配的资源
            resource.allocated_to.erase(vehicle_id);
        }
    }
}

int ResourceManager::GetAvailableQuantity(int resource_id) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (resources_.count(resource_id) > 0) {
        return resources_[resource_id].available_quantity;
    }
    
    return 0;
}

double ResourceManager::GetResourceUtilization() {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (resources_.empty()) return 0;
    
    double total_utilization = 0;
    
    for (const auto& pair : resources_) {
        const Resource& resource = pair.second;
        double used = resource.total_quantity - resource.available_quantity;
        total_utilization += used / resource.total_quantity;
    }
    
    return total_utilization / resources_.size();
}

void ResourceManager::OptimizeResourceAllocation() {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    // 简单的资源优化：尝试平衡资源使用
    std::cout << "[ResourceManager] 优化资源分配..." << std::endl;
    
    // 这里可以实现更复杂的优化算法
    // 例如：重新分配资源以最大化利用率或最小化冲突
}

// ===================== FIFO策略实现 =====================

std::vector<ScheduledTask> FIFOStrategy::Schedule(
    const std::vector<ScheduledTask>& tasks,
    const std::map<int, double>& vehicle_availability) {
    
    std::vector<ScheduledTask> scheduled_tasks = tasks;
    
    // 按到达时间排序（这里用ID代替）
    std::sort(scheduled_tasks.begin(), scheduled_tasks.end(),
              [](const ScheduledTask& a, const ScheduledTask& b) {
                  return a.id < b.id;
              });
    
    // 分配到最早可用的车辆
    for (auto& task : scheduled_tasks) {
        double earliest_time = std::numeric_limits<double>::max();
        int best_vehicle = -1;
        
        for (const auto& pair : vehicle_availability) {
            if (pair.second < earliest_time) {
                earliest_time = pair.second;
                best_vehicle = pair.first;
            }
        }
        
        if (best_vehicle >= 0) {
            task.vehicle_id = best_vehicle;
            task.start_time = earliest_time;
            task.end_time = task.start_time + task.duration;
        }
    }
    
    return scheduled_tasks;
}

void FIFOStrategy::AdjustSchedule(
    std::vector<ScheduledTask>& scheduled_tasks,
    const ScheduledTask& new_task) {
    
    // FIFO: 简单地添加到队列末尾
    scheduled_tasks.push_back(new_task);
}

double FIFOStrategy::EvaluateSchedule(const std::vector<ScheduledTask>& schedule) {
    if (schedule.empty()) return 0;
    
    // 计算平均等待时间
    double total_waiting = 0;
    for (const auto& task : schedule) {
        total_waiting += task.start_time;
    }
    
    return total_waiting / schedule.size();
}

// ===================== 优先级策略实现 =====================

PriorityStrategy::PriorityStrategy(bool dynamic, double aging)
    : dynamic_priority_(dynamic), aging_factor_(aging) {
}

std::vector<ScheduledTask> PriorityStrategy::Schedule(
    const std::vector<ScheduledTask>& tasks,
    const std::map<int, double>& vehicle_availability) {
    
    std::vector<ScheduledTask> scheduled_tasks = tasks;
    
    // 按优先级排序（高优先级先）
    std::sort(scheduled_tasks.begin(), scheduled_tasks.end(),
              [](const ScheduledTask& a, const ScheduledTask& b) {
                  return a.priority > b.priority;
              });
    
    // 分配任务
    std::map<int, double> vehicle_finish_time = vehicle_availability;
    
    for (auto& task : scheduled_tasks) {
        double earliest_time = std::numeric_limits<double>::max();
        int best_vehicle = -1;
        
        for (const auto& pair : vehicle_finish_time) {
            if (pair.second < earliest_time) {
                earliest_time = pair.second;
                best_vehicle = pair.first;
            }
        }
        
        if (best_vehicle >= 0) {
            task.vehicle_id = best_vehicle;
            task.start_time = earliest_time;
            task.end_time = task.start_time + task.duration;
            vehicle_finish_time[best_vehicle] = task.end_time;
        }
    }
    
    return scheduled_tasks;
}

void PriorityStrategy::AdjustSchedule(
    std::vector<ScheduledTask>& scheduled_tasks,
    const ScheduledTask& new_task) {
    
    // 找到合适的插入位置（保持优先级顺序）
    auto it = std::find_if(scheduled_tasks.begin(), scheduled_tasks.end(),
                          [&new_task](const ScheduledTask& task) {
                              return task.priority < new_task.priority;
                          });
    
    scheduled_tasks.insert(it, new_task);
    
    // 如果启用动态优先级，更新所有任务
    if (dynamic_priority_) {
        UpdatePriorities(scheduled_tasks, 0);
    }
}

double PriorityStrategy::EvaluateSchedule(const std::vector<ScheduledTask>& schedule) {
    if (schedule.empty()) return 0;
    
    // 计算加权周转时间
    double weighted_turnaround = 0;
    double total_priority = 0;
    
    for (const auto& task : schedule) {
        double turnaround = task.end_time - task.start_time;
        weighted_turnaround += turnaround * task.priority;
        total_priority += task.priority;
    }
    
    return total_priority > 0 ? weighted_turnaround / total_priority : 0;
}

void PriorityStrategy::UpdatePriorities(std::vector<ScheduledTask>& tasks, double current_time) {
    // 实现优先级老化
    for (auto& task : tasks) {
        if (task.status == ScheduledTask::WAITING) {
            double wait_time = current_time - task.start_time;
            task.priority += aging_factor_ * wait_time;
            task.priority = std::min(1.0, task.priority);  // 限制最大优先级
        }
    }
}

// ===================== 负载均衡策略实现 =====================

LoadBalancedStrategy::LoadBalancedStrategy(double threshold)
    : imbalance_threshold_(threshold) {
}

std::vector<ScheduledTask> LoadBalancedStrategy::Schedule(
    const std::vector<ScheduledTask>& tasks,
    const std::map<int, double>& vehicle_availability) {
    
    std::vector<ScheduledTask> scheduled_tasks = tasks;
    
    // 统计每个车辆的负载
    std::map<int, double> vehicle_load;
    for (const auto& pair : vehicle_availability) {
        vehicle_load[pair.first] = 0;
    }
    
    // 按任务大小排序（大任务先分配）
    std::sort(scheduled_tasks.begin(), scheduled_tasks.end(),
              [](const ScheduledTask& a, const ScheduledTask& b) {
                  return a.duration > b.duration;
              });
    
    // 分配任务到负载最小的车辆
    for (auto& task : scheduled_tasks) {
        int min_load_vehicle = -1;
        double min_load = std::numeric_limits<double>::max();
        
        for (const auto& pair : vehicle_load) {
            if (pair.second < min_load) {
                min_load = pair.second;
                min_load_vehicle = pair.first;
            }
        }
        
        if (min_load_vehicle >= 0) {
            task.vehicle_id = min_load_vehicle;
            task.start_time = vehicle_load[min_load_vehicle];
            task.end_time = task.start_time + task.duration;
            vehicle_load[min_load_vehicle] = task.end_time;
        }
    }
    
    // 负载均衡优化
    BalanceLoad(scheduled_tasks);
    
    return scheduled_tasks;
}

void LoadBalancedStrategy::AdjustSchedule(
    std::vector<ScheduledTask>& scheduled_tasks,
    const ScheduledTask& new_task) {
    
    // 计算当前负载
    std::map<int, double> vehicle_load;
    
    for (const auto& task : scheduled_tasks) {
        vehicle_load[task.vehicle_id] += task.duration;
    }
    
    // 分配新任务到负载最小的车辆
    int min_load_vehicle = -1;
    double min_load = std::numeric_limits<double>::max();
    
    for (const auto& pair : vehicle_load) {
        if (pair.second < min_load) {
            min_load = pair.second;
            min_load_vehicle = pair.first;
        }
    }
    
    ScheduledTask adjusted_task = new_task;
    adjusted_task.vehicle_id = min_load_vehicle;
    scheduled_tasks.push_back(adjusted_task);
    
    // 检查是否需要重新均衡
    double imbalance = CalculateLoadImbalance(scheduled_tasks);
    if (imbalance > imbalance_threshold_) {
        BalanceLoad(scheduled_tasks);
    }
}

double LoadBalancedStrategy::EvaluateSchedule(const std::vector<ScheduledTask>& schedule) {
    // 负载均衡度评分
    double imbalance = CalculateLoadImbalance(schedule);
    return 1.0 / (1.0 + imbalance);
}

void LoadBalancedStrategy::BalanceLoad(std::vector<ScheduledTask>& tasks) {
    std::map<int, double> vehicle_load;
    std::map<int, std::vector<int>> vehicle_tasks;
    
    // 统计负载
    for (size_t i = 0; i < tasks.size(); i++) {
        vehicle_load[tasks[i].vehicle_id] += tasks[i].duration;
        vehicle_tasks[tasks[i].vehicle_id].push_back(i);
    }
    
    if (vehicle_load.size() < 2) return;
    
    // 找到最高和最低负载的车辆
    int max_load_vehicle = -1, min_load_vehicle = -1;
    double max_load = 0, min_load = std::numeric_limits<double>::max();
    
    for (const auto& pair : vehicle_load) {
        if (pair.second > max_load) {
            max_load = pair.second;
            max_load_vehicle = pair.first;
        }
        if (pair.second < min_load) {
            min_load = pair.second;
            min_load_vehicle = pair.first;
        }
    }
    
    // 尝试转移任务
    if ((max_load - min_load) / max_load > imbalance_threshold_) {
        // 找到可以转移的任务
        for (int task_idx : vehicle_tasks[max_load_vehicle]) {
            if (tasks[task_idx].duration <= (max_load - min_load) / 2) {
                tasks[task_idx].vehicle_id = min_load_vehicle;
                
                std::cout << "[LoadBalance] 任务 #" << tasks[task_idx].id 
                          << " 从车辆 #" << max_load_vehicle 
                          << " 转移到车辆 #" << min_load_vehicle << std::endl;
                break;
            }
        }
    }
}

double LoadBalancedStrategy::CalculateLoadImbalance(const std::vector<ScheduledTask>& tasks) {
    std::map<int, double> vehicle_load;
    
    for (const auto& task : tasks) {
        vehicle_load[task.vehicle_id] += task.duration;
    }
    
    if (vehicle_load.size() < 2) return 0;
    
    // 计算标准差
    double mean = 0;
    for (const auto& pair : vehicle_load) {
        mean += pair.second;
    }
    mean /= vehicle_load.size();
    
    double variance = 0;
    for (const auto& pair : vehicle_load) {
        variance += pow(pair.second - mean, 2);
    }
    variance /= vehicle_load.size();
    
    return sqrt(variance) / mean;  // 变异系数
}

// ===================== 高级调度器实现 =====================

AdvancedTaskScheduler::AdvancedTaskScheduler() 
    : scheduler_running_(false), current_simulation_time_(0) {
}

AdvancedTaskScheduler::~AdvancedTaskScheduler() {
    StopScheduler();
}

void AdvancedTaskScheduler::Initialize(const SchedulingConfig& config) {
    config_ = config;
    
    // 根据配置创建调度策略
    switch (config.strategy_type) {
        case SchedulingStrategy::FIFO:
            strategy_ = std::make_unique<FIFOStrategy>();
            break;
        case SchedulingStrategy::PRIORITY:
            strategy_ = std::make_unique<PriorityStrategy>(true, 0.01);
            break;
        case SchedulingStrategy::LOAD_BALANCED:
            strategy_ = std::make_unique<LoadBalancedStrategy>(0.2);
            break;
        default:
            strategy_ = std::make_unique<LoadBalancedStrategy>(0.2);
            break;
    }
    
    std::cout << "[Scheduler] 初始化完成，策略: " << config.strategy_type << std::endl;
}

void AdvancedTaskScheduler::SetStrategy(SchedulingStrategy::Type type) {
    config_.strategy_type = type;
    Initialize(config_);
}

void AdvancedTaskScheduler::AddVehicle(const VehicleState& vehicle) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    vehicles_[vehicle.id] = vehicle;
    
    std::cout << "[Scheduler] 添加车辆 #" << vehicle.id 
              << " 类型: " << (vehicle.type == 0 ? "UAV" : "UGV") << std::endl;
}

void AdvancedTaskScheduler::UpdateVehicleState(int vehicle_id, const VehicleState& state) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    if (vehicles_.count(vehicle_id) > 0) {
        vehicles_[vehicle_id] = state;
    }
}

void AdvancedTaskScheduler::AddTask(const ScheduledTask& task) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    task_pool_.push_back(task);
    
    std::cout << "[Scheduler] 添加任务 #" << task.id 
              << " 优先级: " << task.priority 
              << " 持续时间: " << task.duration << "秒" << std::endl;
}

void AdvancedTaskScheduler::AddTasks(const std::vector<ScheduledTask>& tasks) {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    task_pool_.insert(task_pool_.end(), tasks.begin(), tasks.end());
    
    std::cout << "[Scheduler] 批量添加 " << tasks.size() << " 个任务" << std::endl;
}

AdvancedTaskScheduler::SchedulingResult AdvancedTaskScheduler::ScheduleTasks() {
    std::lock_guard<std::mutex> lock(scheduler_mutex_);
    
    SchedulingResult result;
    result.feasible = true;
    
    // 获取车辆可用时间
    std::map<int, double> vehicle_availability;
    for (const auto& pair : vehicles_) {
        vehicle_availability[pair.first] = pair.second.next_available_time;
    }
    
    // 调度任务
    result.scheduled_tasks = strategy_->Schedule(task_pool_, vehicle_availability);
    
    // 构建车辆调度表
    for (const auto& task : result.scheduled_tasks) {
        result.vehicle_schedules[task.vehicle_id].push_back(task.id);
    }
    
    // 计算统计信息
    result.makespan = 0;
    result.avg_waiting_time = 0;
    result.avg_turnaround_time = 0;
    
    for (const auto& task : result.scheduled_tasks) {
        result.makespan = std::max(result.makespan, task.end_time);
        result.avg_waiting_time += task.start_time;
        result.avg_turnaround_time += (task.end_time - task.start_time);
        
        if (task.status == ScheduledTask::COMPLETED) {
            result.completed_tasks++;
        } else if (task.status == ScheduledTask::FAILED) {
            result.failed_tasks++;
        }
    }
    
    if (!result.scheduled_tasks.empty()) {
        result.avg_waiting_time /= result.scheduled_tasks.size();
        result.avg_turnaround_time /= result.scheduled_tasks.size();
    }
    
    // 计算资源利用率
    result.resource_utilization = resource_manager_.GetResourceUtilization();
    
    // 计算负载均衡因子
    LoadBalancedStrategy lb_strategy;
    result.load_balance_factor = 1.0 - lb_strategy.CalculateLoadImbalance(result.scheduled_tasks);
    
    std::cout << "[Scheduler] 调度完成: " 
              << result.scheduled_tasks.size() << " 个任务" 
              << ", Makespan: " << result.makespan << "秒" << std::endl;
    
    return result;
}
