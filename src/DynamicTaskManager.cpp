#include "DynamicTaskManager.h"
#include <iostream>
#include <algorithm>
#include <random>
#include <cmath>

// ===================== 动态任务管理器实现 =====================

DynamicTaskManager::DynamicTaskManager() 
    : input_(nullptr), current_solution_(nullptr),
      last_replanning_time_(0), needs_replanning_(false),
      task_discovery_enabled_(false), discovery_range_(500.0),
      rolling_replanning_active_(false), rolling_horizon_(600),
      rolling_update_interval_(60), gurobi_path_optimizer_(nullptr),
      gurobi_task_allocator_(nullptr) {
    
    // 初始化统计信息
    statistics_.total_tasks_added = 0;
    statistics_.total_tasks_completed = 0;
    statistics_.total_tasks_failed = 0;
    statistics_.total_replannings = 0;
    statistics_.avg_task_completion_time = 0;
    statistics_.avg_response_time = 0;
    statistics_.system_utilization = 0;
    statistics_.active_vehicles = 0;
}

DynamicTaskManager::~DynamicTaskManager() {
    StopRollingReplanning();
}

void DynamicTaskManager::Initialize(PatrollingInput* input, Solution* initial_solution) {
    input_ = input;
    current_solution_ = initial_solution;
    
    // 初始化车辆状态
    for (int i = 0; i < input_->getNumDrones(); i++) {
        VehicleState state;
        state.id = i;
        state.type = 0; // UAV
        state.current_location.x = 0;
        state.current_location.y = 0;
        state.speed = 15.0; // m/s
        state.max_energy = input_->getDrones()[i].battery_duration * 100; // 简化能量模型
        state.energy = state.max_energy;
        state.task_status = TaskStatus::PENDING;
        vehicles_[i] = state;
    }
    
    for (int i = 0; i < input_->getNumVehicles(); i++) {
        VehicleState state;
        state.id = 100 + i; // UGV ID从100开始
        state.type = 1; // UGV
        state.current_location.x = 0;
        state.current_location.y = 0;
        state.speed = 5.0; // m/s
        state.max_energy = input_->getVehicles()[i].GetEffectiveCapacity();
        state.energy = state.max_energy;
        state.task_status = TaskStatus::PENDING;
        vehicles_[100 + i] = state;
    }
}

void DynamicTaskManager::SetReplanningTrigger(const ReplanningTrigger& trigger) {
    replanning_trigger_ = trigger;
}

// 任务管理
int DynamicTaskManager::AddTask(const DynamicTask& task) {
    std::lock_guard<std::mutex> lock(tasks_mutex_);
    
    int task_id = tasks_.empty() ? 0 : tasks_.rbegin()->first + 1;
    DynamicTask new_task = task;
    new_task.id = task_id;
    new_task.status = TaskStatus::PENDING;
    
    tasks_[task_id] = new_task;
    statistics_.total_tasks_added++;
    
    // 检查是否需要重规划
    if (tasks_.size() % replanning_trigger_.new_task_threshold == 0) {
        needs_replanning_ = true;
    }
    
    std::cout << "[TaskManager] 添加新任务 #" << task_id 
              << " 类型: " << static_cast<int>(task.type)
              << " 优先级: " << static_cast<int>(task.priority) << std::endl;
    
    return task_id;
}

bool DynamicTaskManager::RemoveTask(int task_id) {
    std::lock_guard<std::mutex> lock(tasks_mutex_);
    
    auto it = tasks_.find(task_id);
    if (it != tasks_.end()) {
        // 如果任务已分配，需要更新车辆状态
        if (it->second.assigned_vehicle >= 0) {
            std::lock_guard<std::mutex> vlock(vehicles_mutex_);
            auto vit = vehicles_.find(it->second.assigned_vehicle);
            if (vit != vehicles_.end()) {
                auto& queue = vit->second.task_queue;
                queue.erase(std::remove(queue.begin(), queue.end(), task_id), queue.end());
                if (vit->second.current_task_id == task_id) {
                    vit->second.current_task_id = -1;
                    vit->second.task_status = TaskStatus::PENDING;
                }
            }
        }
        
        tasks_.erase(it);
        return true;
    }
    return false;
}

bool DynamicTaskManager::UpdateTaskStatus(int task_id, TaskStatus new_status) {
    std::lock_guard<std::mutex> lock(tasks_mutex_);
    
    auto it = tasks_.find(task_id);
    if (it != tasks_.end()) {
        TaskStatus old_status = it->second.status;
        it->second.status = new_status;
        
        // 更新统计信息
        if (new_status == TaskStatus::COMPLETED && old_status != TaskStatus::COMPLETED) {
            statistics_.total_tasks_completed++;
        } else if (new_status == TaskStatus::FAILED && old_status != TaskStatus::FAILED) {
            statistics_.total_tasks_failed++;
        }
        
        return true;
    }
    return false;
}

std::vector<DynamicTask> DynamicTaskManager::GetPendingTasks() const {
    std::lock_guard<std::mutex> lock(tasks_mutex_);
    
    std::vector<DynamicTask> pending;
    for (const auto& pair : tasks_) {
        if (pair.second.status == TaskStatus::PENDING) {
            pending.push_back(pair.second);
        }
    }
    
    // 按优先级排序
    std::sort(pending.begin(), pending.end(),
              [](const DynamicTask& a, const DynamicTask& b) {
                  return a.priority > b.priority;
              });
    
    return pending;
}

// 车辆管理
void DynamicTaskManager::UpdateVehicleState(int vehicle_id, const VehicleState& state) {
    std::lock_guard<std::mutex> lock(vehicles_mutex_);
    vehicles_[vehicle_id] = state;
    
    // 检查能量状态
    if (state.NeedsCharging()) {
        // 添加充电任务
        DynamicTask charging_task;
        charging_task.type = TaskType::CHARGING;
        charging_task.priority = TaskPriority::HIGH;
        charging_task.location.x = 0; // 充电站位置
        charging_task.location.y = 0;
        charging_task.duration = 600; // 10分钟充电
        charging_task.deadline = state.energy / 50 + 300; // 基于剩余能量估算
        
        AddTask(charging_task);
    }
}

std::vector<int> DynamicTaskManager::GetAvailableVehicles() const {
    std::lock_guard<std::mutex> lock(vehicles_mutex_);
    
    std::vector<int> available;
    for (const auto& pair : vehicles_) {
        if (pair.second.IsAvailable() && !pair.second.NeedsCharging()) {
            available.push_back(pair.first);
        }
    }
    return available;
}

bool DynamicTaskManager::AssignTaskToVehicle(int task_id, int vehicle_id) {
    std::lock_guard<std::mutex> tlock(tasks_mutex_);
    std::lock_guard<std::mutex> vlock(vehicles_mutex_);
    
    auto task_it = tasks_.find(task_id);
    auto vehicle_it = vehicles_.find(vehicle_id);
    
    if (task_it != tasks_.end() && vehicle_it != vehicles_.end()) {
        // 更新任务状态
        task_it->second.assigned_vehicle = vehicle_id;
        task_it->second.status = TaskStatus::ASSIGNED;
        
        // 更新车辆状态
        vehicle_it->second.task_queue.push_back(task_id);
        if (vehicle_it->second.current_task_id == -1) {
            vehicle_it->second.current_task_id = task_id;
            vehicle_it->second.task_status = TaskStatus::ASSIGNED;
            vehicle_it->second.target_location = task_it->second.location;
        }
        
        std::cout << "[TaskManager] 任务 #" << task_id 
                  << " 分配给车辆 #" << vehicle_id << std::endl;
        
        return true;
    }
    return false;
}

// 任务发现
void DynamicTaskManager::EnableTaskDiscovery(bool enable) {
    task_discovery_enabled_ = enable;
}

void DynamicTaskManager::SetDiscoveryRange(double range) {
    discovery_range_ = range;
}

std::vector<DynamicTask> DynamicTaskManager::DiscoverNearbyTasks(const Location& pos, double range) {
    std::vector<DynamicTask> discovered;
    
    // 模拟发现新任务（实际应用中可能来自传感器数据）
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dist_pos(-range, range);
    
    int num_discoveries = std::uniform_int_distribution<>(0, 3)(gen);
    
    for (int i = 0; i < num_discoveries; i++) {
        DynamicTask task;
        task.type = TaskType::DISCOVERED;
        task.location.x = pos.x + dist_pos(gen);
        task.location.y = pos.y + dist_pos(gen);
        task.priority = TaskPriority::NORMAL;
        task.duration = 60; // 1分钟任务
        task.deadline = last_replanning_time_ + 600; // 10分钟内完成
        task.discovery_time = last_replanning_time_;
        
        discovered.push_back(task);
    }
    
    return discovered;
}

// 动态重规划
bool DynamicTaskManager::NeedsReplanning(double current_time) {
    // 检查各种触发条件
    if (needs_replanning_) return true;
    
    // 周期性重规划
    if (replanning_trigger_.enable_periodic &&
        current_time - last_replanning_time_ > replanning_trigger_.periodic_interval) {
        return true;
    }
    
    // 紧急任务触发
    std::lock_guard<std::mutex> lock(tasks_mutex_);
    for (const auto& task : tasks_) {
        if (task.second.status == TaskStatus::PENDING && task.second.IsUrgent()) {
            return true;
        }
    }
    
    // 能量危机触发
    std::lock_guard<std::mutex> vlock(vehicles_mutex_);
    for (const auto& vehicle : vehicles_) {
        if (vehicle.second.GetSOC() < replanning_trigger_.energy_threshold) {
            return true;
        }
    }
    
    return false;
}

Solution* DynamicTaskManager::PerformReplanning(double current_time) {
    std::cout << "[Replanning] 开始执行重规划..." << std::endl;
    
    // 获取待处理任务
    auto pending_tasks = GetPendingTasks();
    auto available_vehicles = GetAvailableVehicles();
    
    if (pending_tasks.empty() || available_vehicles.empty()) {
        std::cout << "[Replanning] 无任务或无可用车辆" << std::endl;
        return current_solution_;
    }
    
    // 使用Gurobi优化器进行重规划
    if (gurobi_task_allocator_ && gurobi_path_optimizer_) {
        OptimizeWithGurobi(current_time);
    } else {
        // 简单的贪心分配
        for (const auto& task : pending_tasks) {
            if (!available_vehicles.empty()) {
                int best_vehicle = SelectBestVehicle(task);
                if (best_vehicle >= 0) {
                    AssignTaskToVehicle(task.id, best_vehicle);
                }
            }
        }
    }
    
    // 更新统计信息
    statistics_.total_replannings++;
    last_replanning_time_ = current_time;
    needs_replanning_ = false;
    
    // 调用回调函数
    if (replanning_callback_) {
        replanning_callback_(current_solution_);
    }
    
    std::cout << "[Replanning] 重规划完成" << std::endl;
    return current_solution_;
}

// 滚动重规划
void DynamicTaskManager::StartRollingReplanning(double horizon, double update_interval) {
    if (rolling_replanning_active_) return;
    
    rolling_horizon_ = horizon;
    rolling_update_interval_ = update_interval;
    rolling_replanning_active_ = true;
    
    rolling_replanning_thread_ = std::thread(&DynamicTaskManager::RollingReplanningLoop, this);
    
    std::cout << "[Rolling] 启动滚动重规划，时间窗: " << horizon 
              << "秒，更新间隔: " << update_interval << "秒" << std::endl;
}

void DynamicTaskManager::StopRollingReplanning() {
    if (!rolling_replanning_active_) return;
    
    rolling_replanning_active_ = false;
    if (rolling_replanning_thread_.joinable()) {
        rolling_replanning_thread_.join();
    }
    
    std::cout << "[Rolling] 停止滚动重规划" << std::endl;
}

void DynamicTaskManager::RollingReplanningLoop() {
    while (rolling_replanning_active_) {
        double current_time = last_replanning_time_ + rolling_update_interval_;
        
        // 模拟任务发现
        SimulateTaskDiscovery(current_time);
        
        // 检查是否需要重规划
        if (NeedsReplanning(current_time)) {
            PerformReplanning(current_time);
        }
        
        // 更新统计信息
        UpdateStatistics();
        
        // 等待下一个更新周期
        std::this_thread::sleep_for(std::chrono::seconds(static_cast<int>(rolling_update_interval_)));
    }
}

// Gurobi优化
void DynamicTaskManager::SetGurobiOptimizer(GurobiPathOptimizer* path_opt, 
                                           GurobiTaskAllocator* task_alloc) {
    gurobi_path_optimizer_ = path_opt;
    gurobi_task_allocator_ = task_alloc;
}

bool DynamicTaskManager::OptimizeWithGurobi(double current_time) {
    if (!gurobi_task_allocator_ || !gurobi_path_optimizer_) return false;
    
    std::cout << "[Gurobi] 使用Gurobi进行优化..." << std::endl;
    
    // 准备任务数据
    std::vector<DynamicTask> pending_tasks = GetPendingTasks();
    std::vector<Task> gurobi_tasks;
    
    for (const auto& task : pending_tasks) {
        Task t;
        t.location = task.location;
        t.priority = static_cast<double>(task.priority);
        t.deadline = task.deadline;
        t.duration = task.duration;
        gurobi_tasks.push_back(t);
    }
    
    // 准备车辆数据
    std::vector<int> available = GetAvailableVehicles();
    std::vector<UAV> uavs;
    
    for (int vid : available) {
        auto state = GetVehicleState(vid);
        if (state.type == 0) { // UAV
            UAV uav;
            uav.id = vid;
            uav.battery_capacity = state.max_energy;
            uav.current_battery = state.energy;
            uav.speed = state.speed;
            uavs.push_back(uav);
        }
    }
    
    // 执行任务分配优化
    if (!gurobi_tasks.empty() && !uavs.empty()) {
        auto allocations = gurobi_task_allocator_->AllocateTasks(gurobi_tasks, uavs);
        
        // 应用分配结果
        for (const auto& alloc : allocations) {
            int task_idx = alloc.first;
            int uav_idx = alloc.second;
            
            if (task_idx < pending_tasks.size() && uav_idx < available.size()) {
                AssignTaskToVehicle(pending_tasks[task_idx].id, available[uav_idx]);
            }
        }
        
        std::cout << "[Gurobi] 优化完成，分配了 " << allocations.size() << " 个任务" << std::endl;
        return true;
    }
    
    return false;
}

// 内部方法
int DynamicTaskManager::SelectBestVehicle(const DynamicTask& task) {
    std::lock_guard<std::mutex> lock(vehicles_mutex_);
    
    int best_vehicle = -1;
    double best_score = std::numeric_limits<double>::max();
    
    for (const auto& vehicle : vehicles_) {
        if (!vehicle.second.IsAvailable() || vehicle.second.NeedsCharging()) continue;
        
        // 计算评分（距离 + 工作负载）
        double dist = sqrt(pow(task.location.x - vehicle.second.current_location.x, 2) +
                          pow(task.location.y - vehicle.second.current_location.y, 2));
        double workload = vehicle.second.task_queue.size() * 100;
        double energy_penalty = (1.0 - vehicle.second.GetSOC()) * 500;
        
        double score = dist + workload + energy_penalty;
        
        // 优先级加权
        score /= static_cast<double>(task.priority);
        
        if (score < best_score) {
            best_score = score;
            best_vehicle = vehicle.first;
        }
    }
    
    return best_vehicle;
}

void DynamicTaskManager::UpdateStatistics() {
    std::lock_guard<std::mutex> vlock(vehicles_mutex_);
    
    int active = 0;
    for (const auto& vehicle : vehicles_) {
        if (vehicle.second.task_status == TaskStatus::IN_PROGRESS) {
            active++;
        }
    }
    
    statistics_.active_vehicles = active;
    statistics_.system_utilization = vehicles_.empty() ? 0 : 
                                    static_cast<double>(active) / vehicles_.size();
}

void DynamicTaskManager::SimulateTaskDiscovery(double current_time) {
    if (!task_discovery_enabled_) return;
    
    std::lock_guard<std::mutex> lock(vehicles_mutex_);
    
    for (const auto& vehicle : vehicles_) {
        if (vehicle.second.task_status == TaskStatus::IN_PROGRESS) {
            auto discovered = DiscoverNearbyTasks(vehicle.second.current_location, discovery_range_);
            
            for (const auto& task : discovered) {
                // 检查是否已经发现过
                if (discovered_tasks_.find(task.id) == discovered_tasks_.end()) {
                    int task_id = AddTask(task);
                    discovered_tasks_.insert(task_id);
                    
                    std::cout << "[Discovery] 车辆 #" << vehicle.first 
                              << " 发现新任务，距离: " 
                              << sqrt(pow(task.location.x - vehicle.second.current_location.x, 2) +
                                     pow(task.location.y - vehicle.second.current_location.y, 2))
                              << "米" << std::endl;
                }
            }
        }
    }
}

VehicleState DynamicTaskManager::GetVehicleState(int vehicle_id) const {
    std::lock_guard<std::mutex> lock(vehicles_mutex_);
    
    auto it = vehicles_.find(vehicle_id);
    return (it != vehicles_.end()) ? it->second : VehicleState();
}
