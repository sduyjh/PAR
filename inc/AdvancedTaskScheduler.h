/*
 * AdvancedTaskScheduler.h
 * 
 * 描述: 高级任务调度系统
 * 包含多机协同调度、资源管理、冲突避免和负载均衡功能
 */

#ifndef ADVANCED_TASK_SCHEDULER_H
#define ADVANCED_TASK_SCHEDULER_H

#include <vector>
#include <map>
#include <queue>
#include <set>
#include <memory>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <functional>
#include <chrono>
#include "PatrollingInput.h"
#include "Solution.h"

// ===================== 任务定义 =====================

struct ScheduledTask {
    int id;
    int vehicle_id;          // 分配的车辆ID
    double start_time;       // 开始时间
    double end_time;         // 结束时间
    double priority;         // 优先级
    Location location;       // 任务位置
    double duration;         // 任务持续时间
    double energy_required;  // 所需能量
    int dependencies_count;  // 依赖任务数
    std::vector<int> dependent_tasks; // 依赖的任务ID列表
    
    enum Status {
        WAITING = 0,
        READY,
        EXECUTING,
        COMPLETED,
        FAILED,
        CANCELLED
    } status;
    
    ScheduledTask() : id(-1), vehicle_id(-1), start_time(0), end_time(0),
                     priority(0), duration(60), energy_required(100),
                     dependencies_count(0), status(WAITING) {}
};

// ===================== 资源管理 =====================

class ResourceManager {
public:
    struct Resource {
        int id;
        std::string type;        // 资源类型
        int total_quantity;      // 总量
        int available_quantity;  // 可用量
        std::set<int> allocated_to; // 分配给的车辆ID
        std::mutex resource_mutex;
    };
    
private:
    std::map<int, Resource> resources_;
    std::mutex manager_mutex_;
    
public:
    ResourceManager();
    ~ResourceManager();
    
    // 资源管理
    void AddResource(int id, const std::string& type, int quantity);
    bool AllocateResource(int resource_id, int vehicle_id, int quantity);
    void ReleaseResource(int resource_id, int vehicle_id, int quantity);
    bool CheckResourceAvailability(int resource_id, int quantity);
    
    // 批量操作
    bool AllocateMultipleResources(const std::vector<std::pair<int, int>>& requests, int vehicle_id);
    void ReleaseAllResources(int vehicle_id);
    
    // 查询
    int GetAvailableQuantity(int resource_id);
    std::vector<int> GetAllocatedVehicles(int resource_id);
    
    // 资源优化
    void OptimizeResourceAllocation();
    double GetResourceUtilization();
};

// ===================== 调度策略 =====================

class SchedulingStrategy {
public:
    enum Type {
        FIFO = 0,              // 先进先出
        SJF,                   // 最短作业优先
        PRIORITY,              // 优先级调度
        ROUND_ROBIN,           // 轮转调度
        EDF,                   // 最早截止时间优先
        MULTILEVEL_QUEUE,      // 多级队列
        DYNAMIC_PRIORITY,      // 动态优先级
        ENERGY_AWARE,          // 能量感知
        LOAD_BALANCED,         // 负载均衡
        HYBRID                 // 混合策略
    };
    
    virtual ~SchedulingStrategy() = default;
    
    // 核心调度方法
    virtual std::vector<ScheduledTask> Schedule(
        const std::vector<ScheduledTask>& tasks,
        const std::map<int, double>& vehicle_availability) = 0;
    
    // 动态调整
    virtual void AdjustSchedule(
        std::vector<ScheduledTask>& scheduled_tasks,
        const ScheduledTask& new_task) = 0;
    
    // 评估函数
    virtual double EvaluateSchedule(const std::vector<ScheduledTask>& schedule) = 0;
};

// 具体策略实现
class FIFOStrategy : public SchedulingStrategy {
public:
    std::vector<ScheduledTask> Schedule(
        const std::vector<ScheduledTask>& tasks,
        const std::map<int, double>& vehicle_availability) override;
    
    void AdjustSchedule(
        std::vector<ScheduledTask>& scheduled_tasks,
        const ScheduledTask& new_task) override;
    
    double EvaluateSchedule(const std::vector<ScheduledTask>& schedule) override;
};

class PriorityStrategy : public SchedulingStrategy {
private:
    bool dynamic_priority_;
    double aging_factor_;
    
public:
    PriorityStrategy(bool dynamic = false, double aging = 0.01);
    
    std::vector<ScheduledTask> Schedule(
        const std::vector<ScheduledTask>& tasks,
        const std::map<int, double>& vehicle_availability) override;
    
    void AdjustSchedule(
        std::vector<ScheduledTask>& scheduled_tasks,
        const ScheduledTask& new_task) override;
    
    double EvaluateSchedule(const std::vector<ScheduledTask>& schedule) override;
    
    // 动态优先级调整
    void UpdatePriorities(std::vector<ScheduledTask>& tasks, double current_time);
};

class LoadBalancedStrategy : public SchedulingStrategy {
private:
    double imbalance_threshold_;
    
public:
    LoadBalancedStrategy(double threshold = 0.2);
    
    std::vector<ScheduledTask> Schedule(
        const std::vector<ScheduledTask>& tasks,
        const std::map<int, double>& vehicle_availability) override;
    
    void AdjustSchedule(
        std::vector<ScheduledTask>& scheduled_tasks,
        const ScheduledTask& new_task) override;
    
    double EvaluateSchedule(const std::vector<ScheduledTask>& schedule) override;
    
    // 负载均衡操作
    void BalanceLoad(std::vector<ScheduledTask>& tasks);
    double CalculateLoadImbalance(const std::vector<ScheduledTask>& tasks);
};

// ===================== 高级调度器 =====================

class AdvancedTaskScheduler {
public:
    struct SchedulingConfig {
        SchedulingStrategy::Type strategy_type;
        bool enable_preemption;        // 允许抢占
        bool enable_migration;         // 允许任务迁移
        bool enable_parallel;          // 并行调度
        double time_quantum;           // 时间片（轮转调度）
        int max_queue_size;            // 最大队列大小
        double optimization_interval;  // 优化间隔
        
        SchedulingConfig() : strategy_type(SchedulingStrategy::HYBRID),
                           enable_preemption(false),
                           enable_migration(true),
                           enable_parallel(true),
                           time_quantum(10.0),
                           max_queue_size(100),
                           optimization_interval(30.0) {}
    };
    
    struct VehicleState {
        int id;
        int type;                    // 0: UAV, 1: UGV
        double current_time;         // 当前时间
        double next_available_time;  // 下次可用时间
        Location current_location;
        double energy_level;
        double max_energy;
        double speed;
        int current_task_id;         // 当前执行的任务
        std::queue<int> task_queue;  // 任务队列
        double total_idle_time;      // 总空闲时间
        double total_work_time;      // 总工作时间
        
        double GetUtilization() const {
            double total = total_idle_time + total_work_time;
            return total > 0 ? total_work_time / total : 0;
        }
    };
    
    struct SchedulingResult {
        std::vector<ScheduledTask> scheduled_tasks;
        std::map<int, std::vector<int>> vehicle_schedules; // 车辆->任务列表
        double makespan;                // 总完成时间
        double avg_waiting_time;        // 平均等待时间
        double avg_turnaround_time;     // 平均周转时间
        double resource_utilization;    // 资源利用率
        double load_balance_factor;     // 负载均衡因子
        int completed_tasks;            // 完成任务数
        int failed_tasks;               // 失败任务数
        bool feasible;                  // 是否可行
    };
    
private:
    SchedulingConfig config_;
    std::unique_ptr<SchedulingStrategy> strategy_;
    ResourceManager resource_manager_;
    
    std::vector<ScheduledTask> task_pool_;           // 任务池
    std::map<int, VehicleState> vehicles_;          // 车辆状态
    std::priority_queue<ScheduledTask> ready_queue_; // 就绪队列
    
    std::thread scheduler_thread_;
    std::atomic<bool> scheduler_running_;
    std::mutex scheduler_mutex_;
    std::condition_variable scheduler_cv_;
    
    double current_simulation_time_;
    
    // 内部方法
    void SchedulerThread();
    void ProcessReadyTasks();
    void UpdateVehicleStates(double delta_time);
    void CheckTaskCompletions();
    void HandleTaskDependencies(int completed_task_id);
    bool CheckResourceConflicts(const ScheduledTask& task);
    void OptimizeSchedule();
    
public:
    AdvancedTaskScheduler();
    ~AdvancedTaskScheduler();
    
    // 初始化
    void Initialize(const SchedulingConfig& config);
    void SetStrategy(SchedulingStrategy::Type type);
    
    // 车辆管理
    void AddVehicle(const VehicleState& vehicle);
    void UpdateVehicleState(int vehicle_id, const VehicleState& state);
    void RemoveVehicle(int vehicle_id);
    
    // 任务管理
    void AddTask(const ScheduledTask& task);
    void AddTasks(const std::vector<ScheduledTask>& tasks);
    void CancelTask(int task_id);
    void UpdateTaskPriority(int task_id, double priority);
    
    // 调度操作
    SchedulingResult ScheduleTasks();
    SchedulingResult ScheduleWithDependencies(
        const std::vector<ScheduledTask>& tasks,
        const std::map<int, std::vector<int>>& dependencies);
    
    // 动态调度
    void StartScheduler();
    void StopScheduler();
    void PauseScheduler();
    void ResumeScheduler();
    
    // 优化
    void OptimizeCurrentSchedule();
    void RebalanceLoad();
    void MigrateTask(int task_id, int from_vehicle, int to_vehicle);
    
    // 查询
    SchedulingResult GetCurrentSchedule();
    VehicleState GetVehicleState(int vehicle_id);
    ScheduledTask GetTaskStatus(int task_id);
    
    // 性能分析
    struct PerformanceMetrics {
        double cpu_utilization;
        double memory_usage;
        double avg_response_time;
        double throughput;
        double efficiency;
        int context_switches;
        int task_migrations;
    };
    
    PerformanceMetrics GetPerformanceMetrics();
    void PrintSchedule(const SchedulingResult& result);
};

// ===================== 并行调度器 =====================

class ParallelScheduler {
private:
    int num_threads_;
    std::vector<std::thread> worker_threads_;
    std::queue<ScheduledTask> task_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    std::atomic<bool> stop_workers_;
    
    // 工作线程函数
    void WorkerThread(int thread_id);
    
public:
    ParallelScheduler(int num_threads = 4);
    ~ParallelScheduler();
    
    // 并行调度
    std::vector<ScheduledTask> ParallelSchedule(
        const std::vector<ScheduledTask>& tasks,
        int num_vehicles);
    
    // 任务分区
    std::vector<std::vector<ScheduledTask>> PartitionTasks(
        const std::vector<ScheduledTask>& tasks,
        int num_partitions);
    
    // 并行优化
    void ParallelOptimize(std::vector<ScheduledTask>& tasks);
};

// ===================== 冲突检测器 =====================

class ConflictDetector {
public:
    enum ConflictType {
        RESOURCE_CONFLICT = 0,   // 资源冲突
        TIME_CONFLICT,           // 时间冲突
        LOCATION_CONFLICT,       // 位置冲突
        ENERGY_CONFLICT,         // 能量冲突
        DEPENDENCY_CONFLICT      // 依赖冲突
    };
    
    struct Conflict {
        ConflictType type;
        std::vector<int> involved_tasks;
        std::vector<int> involved_vehicles;
        double conflict_time;
        std::string description;
        double severity;  // 0-1
    };
    
private:
    double safety_time_buffer_;
    double safety_distance_;
    
public:
    ConflictDetector();
    
    // 冲突检测
    std::vector<Conflict> DetectConflicts(const std::vector<ScheduledTask>& tasks);
    bool HasResourceConflict(const ScheduledTask& task1, const ScheduledTask& task2);
    bool HasTimeConflict(const ScheduledTask& task1, const ScheduledTask& task2);
    bool HasLocationConflict(const ScheduledTask& task1, const ScheduledTask& task2);
    
    // 冲突解决
    std::vector<ScheduledTask> ResolveConflicts(
        const std::vector<ScheduledTask>& tasks,
        const std::vector<Conflict>& conflicts);
    
    void SetSafetyBuffer(double time_buffer, double distance_buffer);
};

// ===================== 调度优化器 =====================

class ScheduleOptimizer {
public:
    struct OptimizationConfig {
        bool use_genetic_algorithm;
        bool use_simulated_annealing;
        bool use_local_search;
        int max_iterations;
        double convergence_threshold;
        double time_limit;
        
        OptimizationConfig() : use_genetic_algorithm(false),
                              use_simulated_annealing(true),
                              use_local_search(true),
                              max_iterations(1000),
                              convergence_threshold(0.001),
                              time_limit(10.0) {}
    };
    
private:
    OptimizationConfig config_;
    
    // 优化算法
    std::vector<ScheduledTask> GeneticAlgorithm(
        const std::vector<ScheduledTask>& initial);
    
    std::vector<ScheduledTask> SimulatedAnnealing(
        const std::vector<ScheduledTask>& initial);
    
    std::vector<ScheduledTask> LocalSearch(
        const std::vector<ScheduledTask>& initial);
    
    // 评估函数
    double EvaluateSolution(const std::vector<ScheduledTask>& solution);
    
    // 邻域操作
    std::vector<ScheduledTask> SwapTasks(
        const std::vector<ScheduledTask>& solution, int i, int j);
    
    std::vector<ScheduledTask> MoveTask(
        const std::vector<ScheduledTask>& solution, int task_idx, int new_vehicle);
    
public:
    ScheduleOptimizer();
    
    void SetConfig(const OptimizationConfig& config) { config_ = config; }
    
    // 优化调度
    std::vector<ScheduledTask> Optimize(const std::vector<ScheduledTask>& initial_schedule);
    
    // 多目标优化
    std::vector<ScheduledTask> MultiObjectiveOptimize(
        const std::vector<ScheduledTask>& initial,
        const std::vector<std::function<double(const std::vector<ScheduledTask>&)>>& objectives,
        const std::vector<double>& weights);
    
    // 增量优化
    void IncrementalOptimize(std::vector<ScheduledTask>& schedule,
                            const ScheduledTask& new_task);
};

#endif // ADVANCED_TASK_SCHEDULER_H
