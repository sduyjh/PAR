#include "AdvancedTaskScheduler.h"
#include <iostream>
#include <algorithm>
#include <future>

// ===================== 并行调度器实现 =====================

ParallelScheduler::ParallelScheduler(int num_threads) 
    : num_threads_(num_threads), stop_workers_(false) {
    
    // 启动工作线程
    for (int i = 0; i < num_threads_; i++) {
        worker_threads_.emplace_back(&ParallelScheduler::WorkerThread, this, i);
    }
    
    std::cout << "[ParallelScheduler] 启动 " << num_threads_ << " 个工作线程" << std::endl;
}

ParallelScheduler::~ParallelScheduler() {
    // 停止所有工作线程
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stop_workers_ = true;
    }
    queue_cv_.notify_all();
    
    // 等待线程结束
    for (auto& thread : worker_threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }
}

void ParallelScheduler::WorkerThread(int thread_id) {
    std::cout << "[Worker " << thread_id << "] 启动" << std::endl;
    
    while (true) {
        ScheduledTask task;
        
        // 获取任务
        {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            queue_cv_.wait(lock, [this] { return !task_queue_.empty() || stop_workers_; });
            
            if (stop_workers_ && task_queue_.empty()) {
                break;
            }
            
            if (!task_queue_.empty()) {
                task = task_queue_.front();
                task_queue_.pop();
            }
        }
        
        // 处理任务（这里模拟处理）
        if (task.id >= 0) {
            std::cout << "[Worker " << thread_id << "] 处理任务 #" << task.id << std::endl;
            
            // 模拟任务处理
            task.status = ScheduledTask::EXECUTING;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            task.status = ScheduledTask::COMPLETED;
        }
    }
    
    std::cout << "[Worker " << thread_id << "] 停止" << std::endl;
}

std::vector<ScheduledTask> ParallelScheduler::ParallelSchedule(
    const std::vector<ScheduledTask>& tasks, int num_vehicles) {
    
    std::cout << "[ParallelScheduler] 并行调度 " << tasks.size() 
              << " 个任务到 " << num_vehicles << " 个车辆" << std::endl;
    
    // 任务分区
    auto partitions = PartitionTasks(tasks, num_threads_);
    
    // 并行调度每个分区
    std::vector<std::future<std::vector<ScheduledTask>>> futures;
    
    for (const auto& partition : partitions) {
        futures.push_back(std::async(std::launch::async, [partition, num_vehicles]() {
            // 每个分区独立调度
            std::vector<ScheduledTask> scheduled = partition;
            
            // 简单的负载均衡分配
            for (size_t i = 0; i < scheduled.size(); i++) {
                scheduled[i].vehicle_id = i % num_vehicles;
                scheduled[i].start_time = i * 10;
                scheduled[i].end_time = scheduled[i].start_time + scheduled[i].duration;
            }
            
            return scheduled;
        }));
    }
    
    // 合并结果
    std::vector<ScheduledTask> result;
    for (auto& future : futures) {
        auto partition_result = future.get();
        result.insert(result.end(), partition_result.begin(), partition_result.end());
    }
    
    std::cout << "[ParallelScheduler] 并行调度完成" << std::endl;
    
    return result;
}

std::vector<std::vector<ScheduledTask>> ParallelScheduler::PartitionTasks(
    const std::vector<ScheduledTask>& tasks, int num_partitions) {
    
    std::vector<std::vector<ScheduledTask>> partitions(num_partitions);
    
    // 轮转分配任务到分区
    for (size_t i = 0; i < tasks.size(); i++) {
        partitions[i % num_partitions].push_back(tasks[i]);
    }
    
    std::cout << "[ParallelScheduler] 任务分为 " << num_partitions << " 个分区" << std::endl;
    for (int i = 0; i < num_partitions; i++) {
        std::cout << "  分区 " << i << ": " << partitions[i].size() << " 个任务" << std::endl;
    }
    
    return partitions;
}

void ParallelScheduler::ParallelOptimize(std::vector<ScheduledTask>& tasks) {
    if (tasks.empty()) return;
    
    std::cout << "[ParallelScheduler] 并行优化 " << tasks.size() << " 个任务" << std::endl;
    
    // 分区优化
    auto partitions = PartitionTasks(tasks, num_threads_);
    std::vector<std::future<std::vector<ScheduledTask>>> futures;
    
    for (auto& partition : partitions) {
        futures.push_back(std::async(std::launch::async, [partition]() {
            std::vector<ScheduledTask> optimized = partition;
            
            // 每个分区内部优化（简单的冒泡排序）
            for (size_t i = 0; i < optimized.size(); i++) {
                for (size_t j = i + 1; j < optimized.size(); j++) {
                    if (optimized[j].priority > optimized[i].priority) {
                        std::swap(optimized[i], optimized[j]);
                    }
                }
            }
            
            return optimized;
        }));
    }
    
    // 合并优化结果
    tasks.clear();
    for (auto& future : futures) {
        auto optimized_partition = future.get();
        tasks.insert(tasks.end(), optimized_partition.begin(), optimized_partition.end());
    }
    
    std::cout << "[ParallelScheduler] 并行优化完成" << std::endl;
}

// ===================== 冲突检测器实现 =====================

ConflictDetector::ConflictDetector() 
    : safety_time_buffer_(5.0), safety_distance_(50.0) {
}

std::vector<ConflictDetector::Conflict> ConflictDetector::DetectConflicts(
    const std::vector<ScheduledTask>& tasks) {
    
    std::vector<Conflict> conflicts;
    
    // 检测所有任务对之间的冲突
    for (size_t i = 0; i < tasks.size(); i++) {
        for (size_t j = i + 1; j < tasks.size(); j++) {
            // 资源冲突
            if (HasResourceConflict(tasks[i], tasks[j])) {
                Conflict conflict;
                conflict.type = RESOURCE_CONFLICT;
                conflict.involved_tasks = {tasks[i].id, tasks[j].id};
                conflict.involved_vehicles = {tasks[i].vehicle_id, tasks[j].vehicle_id};
                conflict.description = "任务 #" + std::to_string(tasks[i].id) + 
                                      " 和 #" + std::to_string(tasks[j].id) + 
                                      " 存在资源冲突";
                conflict.severity = 0.8;
                conflicts.push_back(conflict);
            }
            
            // 时间冲突
            if (HasTimeConflict(tasks[i], tasks[j])) {
                Conflict conflict;
                conflict.type = TIME_CONFLICT;
                conflict.involved_tasks = {tasks[i].id, tasks[j].id};
                conflict.involved_vehicles = {tasks[i].vehicle_id, tasks[j].vehicle_id};
                conflict.conflict_time = std::max(tasks[i].start_time, tasks[j].start_time);
                conflict.description = "任务时间冲突";
                conflict.severity = 0.6;
                conflicts.push_back(conflict);
            }
            
            // 位置冲突
            if (HasLocationConflict(tasks[i], tasks[j])) {
                Conflict conflict;
                conflict.type = LOCATION_CONFLICT;
                conflict.involved_tasks = {tasks[i].id, tasks[j].id};
                conflict.involved_vehicles = {tasks[i].vehicle_id, tasks[j].vehicle_id};
                conflict.description = "任务位置冲突";
                conflict.severity = 0.7;
                conflicts.push_back(conflict);
            }
        }
    }
    
    // 检测能量冲突
    std::map<int, double> vehicle_energy_usage;
    for (const auto& task : tasks) {
        vehicle_energy_usage[task.vehicle_id] += task.energy_required;
    }
    
    // 这里简化处理，假设每个车辆有1000单位能量
    const double max_energy = 1000.0;
    for (const auto& pair : vehicle_energy_usage) {
        if (pair.second > max_energy) {
            Conflict conflict;
            conflict.type = ENERGY_CONFLICT;
            conflict.involved_vehicles = {pair.first};
            conflict.description = "车辆 #" + std::to_string(pair.first) + 
                                 " 能量不足";
            conflict.severity = 0.9;
            conflicts.push_back(conflict);
        }
    }
    
    std::cout << "[ConflictDetector] 检测到 " << conflicts.size() << " 个冲突" << std::endl;
    
    return conflicts;
}

bool ConflictDetector::HasResourceConflict(const ScheduledTask& task1, 
                                          const ScheduledTask& task2) {
    // 简化：同一车辆同一时间只能执行一个任务
    if (task1.vehicle_id == task2.vehicle_id) {
        // 检查时间重叠
        bool overlap = !(task1.end_time <= task2.start_time || 
                        task2.end_time <= task1.start_time);
        return overlap;
    }
    
    return false;
}

bool ConflictDetector::HasTimeConflict(const ScheduledTask& task1, 
                                      const ScheduledTask& task2) {
    if (task1.vehicle_id == task2.vehicle_id) {
        // 检查时间间隔是否足够
        double time_gap = std::abs(task1.end_time - task2.start_time);
        if (time_gap < safety_time_buffer_) {
            return true;
        }
        
        time_gap = std::abs(task2.end_time - task1.start_time);
        if (time_gap < safety_time_buffer_) {
            return true;
        }
    }
    
    return false;
}

bool ConflictDetector::HasLocationConflict(const ScheduledTask& task1, 
                                          const ScheduledTask& task2) {
    // 检查两个任务是否在同一时间太接近
    if (task1.vehicle_id != task2.vehicle_id) {
        // 检查时间重叠
        bool time_overlap = !(task1.end_time <= task2.start_time || 
                             task2.end_time <= task1.start_time);
        
        if (time_overlap) {
            // 计算距离
            double distance = sqrt(pow(task1.location.x - task2.location.x, 2) +
                                 pow(task1.location.y - task2.location.y, 2));
            
            if (distance < safety_distance_) {
                return true;
            }
        }
    }
    
    return false;
}

std::vector<ScheduledTask> ConflictDetector::ResolveConflicts(
    const std::vector<ScheduledTask>& tasks,
    const std::vector<Conflict>& conflicts) {
    
    std::vector<ScheduledTask> resolved_tasks = tasks;
    
    std::cout << "[ConflictDetector] 解决 " << conflicts.size() << " 个冲突" << std::endl;
    
    // 按严重程度排序处理冲突
    std::vector<Conflict> sorted_conflicts = conflicts;
    std::sort(sorted_conflicts.begin(), sorted_conflicts.end(),
              [](const Conflict& a, const Conflict& b) {
                  return a.severity > b.severity;
              });
    
    for (const auto& conflict : sorted_conflicts) {
        switch (conflict.type) {
            case RESOURCE_CONFLICT:
            case TIME_CONFLICT:
                // 延迟其中一个任务
                if (!conflict.involved_tasks.empty()) {
                    for (auto& task : resolved_tasks) {
                        if (task.id == conflict.involved_tasks[1]) {
                            task.start_time += safety_time_buffer_;
                            task.end_time += safety_time_buffer_;
                            std::cout << "  延迟任务 #" << task.id 
                                      << " " << safety_time_buffer_ << "秒" << std::endl;
                            break;
                        }
                    }
                }
                break;
                
            case LOCATION_CONFLICT:
                // 改变其中一个任务的车辆分配
                if (!conflict.involved_tasks.empty() && !conflict.involved_vehicles.empty()) {
                    for (auto& task : resolved_tasks) {
                        if (task.id == conflict.involved_tasks[1]) {
                            // 找到另一个可用车辆
                            int new_vehicle = (task.vehicle_id + 1) % 3; // 简化处理
                            task.vehicle_id = new_vehicle;
                            std::cout << "  重新分配任务 #" << task.id 
                                      << " 到车辆 #" << new_vehicle << std::endl;
                            break;
                        }
                    }
                }
                break;
                
            case ENERGY_CONFLICT:
                // 减少该车辆的任务
                if (!conflict.involved_vehicles.empty()) {
                    int vehicle_id = conflict.involved_vehicles[0];
                    
                    // 找到优先级最低的任务并重新分配
                    int min_priority_task_idx = -1;
                    double min_priority = 1.0;
                    
                    for (size_t i = 0; i < resolved_tasks.size(); i++) {
                        if (resolved_tasks[i].vehicle_id == vehicle_id &&
                            resolved_tasks[i].priority < min_priority) {
                            min_priority = resolved_tasks[i].priority;
                            min_priority_task_idx = i;
                        }
                    }
                    
                    if (min_priority_task_idx >= 0) {
                        int new_vehicle = (vehicle_id + 1) % 3; // 简化处理
                        resolved_tasks[min_priority_task_idx].vehicle_id = new_vehicle;
                        std::cout << "  由于能量限制，重新分配任务 #" 
                                  << resolved_tasks[min_priority_task_idx].id << std::endl;
                    }
                }
                break;
                
            default:
                break;
        }
    }
    
    return resolved_tasks;
}

void ConflictDetector::SetSafetyBuffer(double time_buffer, double distance_buffer) {
    safety_time_buffer_ = time_buffer;
    safety_distance_ = distance_buffer;
    
    std::cout << "[ConflictDetector] 设置安全缓冲: 时间=" << time_buffer 
              << "秒, 距离=" << distance_buffer << "米" << std::endl;
}
