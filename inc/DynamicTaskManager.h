/*
 * DynamicTaskManager.h
 * 
 * 描述: 动态任务管理与重规划系统
 * 
 * 主要功能:
 * 1. 任务点动态发现与更新
 * 2. 滚动重规划算法
 * 3. 实时路径调整
 * 4. 任务优先级管理
 * 5. 冲突检测与解决
 */

#pragma once

#include <vector>
#include <map>
#include <queue>
#include <set>
#include <mutex>
#include <thread>
#include <atomic>
#include <functional>
#include "Utilities.h"
#include "Solution.h"
#include "PatrollingInput.h"
#include "GurobiPathOptimizer.h"
#include "GurobiTaskAllocator.h"

// 任务类型
enum class TaskType {
    PATROL,         // 巡逻任务
    INSPECTION,     // 检查任务
    DELIVERY,       // 投递任务
    EMERGENCY,      // 紧急任务
    CHARGING,       // 充电任务
    DISCOVERED      // 新发现任务
};

// 任务状态
enum class TaskStatus {
    PENDING,        // 待处理
    ASSIGNED,       // 已分配
    IN_PROGRESS,    // 执行中
    COMPLETED,      // 已完成
    FAILED,         // 失败
    CANCELLED       // 已取消
};

// 任务优先级
enum class TaskPriority {
    LOW = 1,
    NORMAL = 2,
    HIGH = 3,
    URGENT = 4,
    CRITICAL = 5
};

// 动态任务点
struct DynamicTask {
    int id;                     // 任务ID
    TaskType type;              // 任务类型
    TaskStatus status;          // 任务状态
    TaskPriority priority;      // 优先级
    Location location;          // 位置
    double discovery_time;      // 发现时间
    double deadline;            // 截止时间
    double duration;            // 执行时长
    double reward;              // 任务奖励
    int assigned_vehicle;       // 分配的车辆ID (-1表示未分配)
    std::vector<int> capable_vehicles; // 能执行此任务的车辆
    std::map<std::string, double> attributes; // 附加属性
    
    DynamicTask() : id(-1), type(TaskType::PATROL), status(TaskStatus::PENDING),
                   priority(TaskPriority::NORMAL), discovery_time(0), deadline(0),
                   duration(0), reward(0), assigned_vehicle(-1) {}
    
    bool IsUrgent() const { return priority >= TaskPriority::URGENT; }
    bool IsExpired(double current_time) const { return current_time > deadline; }
    double GetUrgency(double current_time) const {
        return (deadline - current_time > 0) ? 
               static_cast<double>(priority) / (deadline - current_time) : 999.0;
    }
};

// 车辆状态
struct VehicleState {
    int id;                     // 车辆ID
    int type;                   // 0=UAV, 1=UGV
    Location current_location;  // 当前位置
    Location target_location;   // 目标位置
    double speed;               // 当前速度
    double energy;              // 剩余能量
    double max_energy;          // 最大能量
    TaskStatus task_status;     // 任务状态
    int current_task_id;        // 当前任务ID
    std::vector<int> task_queue; // 任务队列
    std::vector<Location> planned_path; // 规划路径
    double estimated_arrival;    // 预计到达时间
    
    VehicleState() : id(-1), type(0), speed(0), energy(0), max_energy(0),
                    task_status(TaskStatus::PENDING), current_task_id(-1),
                    estimated_arrival(0) {}
    
    bool IsAvailable() const { 
        return task_status == TaskStatus::PENDING || task_status == TaskStatus::COMPLETED;
    }
    double GetSOC() const { return energy / max_energy; }
    bool NeedsCharging() const { return GetSOC() < 0.3; }
};

// 环境变化事件
struct EnvironmentEvent {
    enum Type {
        NEW_TASK,           // 新任务
        TASK_CANCELLED,     // 任务取消
        OBSTACLE_DETECTED,  // 障碍物检测
        VEHICLE_FAILURE,    // 车辆故障
        WEATHER_CHANGE,     // 天气变化
        PRIORITY_UPDATE     // 优先级更新
    };
    
    Type type;
    double timestamp;
    int entity_id;          // 相关实体ID
    Location location;      // 事件位置
    std::map<std::string, double> parameters;
    
    EnvironmentEvent() : type(NEW_TASK), timestamp(0), entity_id(-1) {}
};

// 重规划触发条件
struct ReplanningTrigger {
    double time_threshold;      // 时间阈值
    double distance_threshold;  // 距离阈值
    int new_task_threshold;     // 新任务数阈值
    double energy_threshold;    // 能量阈值
    bool enable_periodic;       // 启用周期性重规划
    double periodic_interval;   // 周期间隔
    
    ReplanningTrigger() : time_threshold(60), distance_threshold(100),
                          new_task_threshold(3), energy_threshold(0.2),
                          enable_periodic(true), periodic_interval(300) {}
};

// 动态任务管理器
class DynamicTaskManager {
public:
    DynamicTaskManager();
    ~DynamicTaskManager();
    
    // 初始化
    void Initialize(PatrollingInput* input, Solution* initial_solution);
    void SetReplanningTrigger(const ReplanningTrigger& trigger);
    
    // 任务管理
    int AddTask(const DynamicTask& task);
    bool RemoveTask(int task_id);
    bool UpdateTaskStatus(int task_id, TaskStatus new_status);
    bool UpdateTaskPriority(int task_id, TaskPriority new_priority);
    DynamicTask* GetTask(int task_id);
    std::vector<DynamicTask> GetPendingTasks() const;
    std::vector<DynamicTask> GetTasksByPriority(TaskPriority min_priority) const;
    
    // 车辆管理
    void UpdateVehicleState(int vehicle_id, const VehicleState& state);
    VehicleState GetVehicleState(int vehicle_id) const;
    std::vector<int> GetAvailableVehicles() const;
    bool AssignTaskToVehicle(int task_id, int vehicle_id);
    
    // 任务发现
    void EnableTaskDiscovery(bool enable);
    void SetDiscoveryRange(double range);
    std::vector<DynamicTask> DiscoverNearbyTasks(const Location& pos, double range);
    void SimulateTaskDiscovery(double current_time);
    
    // 动态重规划
    bool NeedsReplanning(double current_time);
    void TriggerReplanning(const std::string& reason);
    Solution* PerformReplanning(double current_time);
    void SetReplanningCallback(std::function<void(const Solution*)> callback);
    
    // 滚动重规划
    void StartRollingReplanning(double horizon, double update_interval);
    void StopRollingReplanning();
    bool IsRollingReplanningActive() const;
    
    // 路径更新
    bool UpdateVehiclePath(int vehicle_id, const std::vector<Location>& new_path);
    std::vector<Location> OptimizePathWithNewTasks(int vehicle_id, 
                                                   const std::vector<int>& new_tasks);
    void AvoidPathCollisions(int vehicle_id, double current_time);
    
    // 环境事件处理
    void HandleEnvironmentEvent(const EnvironmentEvent& event);
    void RegisterEventHandler(EnvironmentEvent::Type type,
                            std::function<void(const EnvironmentEvent&)> handler);
    
    // 统计与监控
    struct Statistics {
        int total_tasks_added;
        int total_tasks_completed;
        int total_tasks_failed;
        int total_replannings;
        double avg_task_completion_time;
        double avg_response_time;
        double system_utilization;
        int active_vehicles;
    };
    
    Statistics GetStatistics() const;
    void PrintStatus() const;
    
    // 优化接口
    void SetGurobiOptimizer(GurobiPathOptimizer* path_opt, GurobiTaskAllocator* task_alloc);
    bool OptimizeWithGurobi(double current_time);
    
private:
    // 内部数据结构
    std::map<int, DynamicTask> tasks_;
    std::map<int, VehicleState> vehicles_;
    std::queue<EnvironmentEvent> event_queue_;
    
    // 规划相关
    PatrollingInput* input_;
    Solution* current_solution_;
    ReplanningTrigger replanning_trigger_;
    double last_replanning_time_;
    std::atomic<bool> needs_replanning_;
    
    // 任务发现
    bool task_discovery_enabled_;
    double discovery_range_;
    std::set<int> discovered_tasks_;
    
    // 滚动重规划
    std::atomic<bool> rolling_replanning_active_;
    std::thread rolling_replanning_thread_;
    double rolling_horizon_;
    double rolling_update_interval_;
    
    // 优化器
    GurobiPathOptimizer* gurobi_path_optimizer_;
    GurobiTaskAllocator* gurobi_task_allocator_;
    
    // 回调函数
    std::function<void(const Solution*)> replanning_callback_;
    std::map<EnvironmentEvent::Type, std::function<void(const EnvironmentEvent&)>> event_handlers_;
    
    // 线程安全
    mutable std::mutex tasks_mutex_;
    mutable std::mutex vehicles_mutex_;
    mutable std::mutex events_mutex_;
    
    // 统计信息
    Statistics statistics_;
    
    // 内部方法
    void ProcessEventQueue();
    void UpdateStatistics();
    double CalculateTaskUrgency(const DynamicTask& task, double current_time);
    int SelectBestVehicle(const DynamicTask& task);
    void ResolveConflicts();
    std::vector<int> PrioritizeTasks(const std::vector<int>& task_ids);
    void RollingReplanningLoop();
    double EstimateArrivalTime(int vehicle_id, const Location& target);
    bool CheckPathFeasibility(int vehicle_id, const std::vector<Location>& path);
    void UpdateTaskDeadlines(double current_time);
    void CleanupCompletedTasks();
};

// 冲突检测器
class ConflictDetector {
public:
    ConflictDetector();
    ~ConflictDetector();
    
    // 冲突类型
    enum ConflictType {
        PATH_COLLISION,     // 路径碰撞
        TASK_OVERLAP,       // 任务重叠
        RESOURCE_CONFLICT,  // 资源冲突
        TIME_CONFLICT,      // 时间冲突
        ENERGY_SHORTAGE     // 能量不足
    };
    
    struct Conflict {
        ConflictType type;
        std::vector<int> involved_vehicles;
        std::vector<int> involved_tasks;
        Location conflict_location;
        double conflict_time;
        double severity;    // 0-1, 1最严重
        std::string description;
    };
    
    // 冲突检测
    std::vector<Conflict> DetectConflicts(const std::map<int, VehicleState>& vehicles,
                                         const std::map<int, DynamicTask>& tasks);
    
    // 冲突解决
    struct Resolution {
        std::vector<std::pair<int, std::vector<Location>>> path_adjustments;
        std::vector<std::pair<int, int>> task_reassignments;
        std::vector<int> delayed_tasks;
        double cost;
    };
    
    Resolution ResolveConflicts(const std::vector<Conflict>& conflicts,
                               std::map<int, VehicleState>& vehicles,
                               std::map<int, DynamicTask>& tasks);
    
    // 碰撞预测
    double PredictCollisionTime(const VehicleState& v1, const VehicleState& v2);
    bool WillCollide(const std::vector<Location>& path1, double start_time1,
                     const std::vector<Location>& path2, double start_time2,
                     double safety_distance);
    
    // 设置参数
    void SetSafetyDistance(double distance) { safety_distance_ = distance; }
    void SetTimeHorizon(double horizon) { time_horizon_ = horizon; }
    
private:
    double safety_distance_;    // 安全距离
    double time_horizon_;        // 预测时间范围
    
    // 内部方法
    bool CheckPathIntersection(const std::vector<Location>& path1,
                              const std::vector<Location>& path2,
                              double& intersection_time);
    double CalculateConflictSeverity(const Conflict& conflict);
    std::vector<Location> AdjustPathToAvoidConflict(const std::vector<Location>& original,
                                                    const Conflict& conflict);
};

// 任务调度器
class TaskScheduler {
public:
    TaskScheduler();
    ~TaskScheduler();
    
    // 调度策略
    enum SchedulingStrategy {
        FIFO,               // 先进先出
        PRIORITY_BASED,     // 基于优先级
        DEADLINE_DRIVEN,    // 截止时间驱动
        DISTANCE_BASED,     // 基于距离
        ENERGY_AWARE,       // 考虑能量
        HYBRID              // 混合策略
    };
    
    // 调度结果
    struct Schedule {
        std::map<int, std::vector<int>> vehicle_tasks;  // vehicle_id -> task_ids
        std::map<int, double> task_start_times;         // task_id -> start_time
        std::map<int, double> task_completion_times;    // task_id -> completion_time
        double makespan;                                // 总完成时间
        double total_cost;                              // 总成本
        double total_distance;                          // 总距离
    };
    
    // 调度方法
    Schedule CreateSchedule(const std::vector<DynamicTask>& tasks,
                          const std::map<int, VehicleState>& vehicles,
                          SchedulingStrategy strategy);
    
    // 优化调度
    Schedule OptimizeSchedule(const Schedule& initial_schedule,
                             const std::map<int, VehicleState>& vehicles);
    
    // 调度评估
    double EvaluateSchedule(const Schedule& schedule,
                           const std::vector<DynamicTask>& tasks);
    
    // 动态调整
    void AdjustScheduleForNewTask(Schedule& schedule, const DynamicTask& new_task,
                                 const std::map<int, VehicleState>& vehicles);
    
    void RemoveTaskFromSchedule(Schedule& schedule, int task_id);
    
    // 负载均衡
    void BalanceWorkload(Schedule& schedule,
                        const std::map<int, VehicleState>& vehicles);
    
private:
    // 内部方法
    std::vector<int> SortTasksByStrategy(const std::vector<DynamicTask>& tasks,
                                        SchedulingStrategy strategy);
    
    int SelectVehicleForTask(const DynamicTask& task,
                            const std::map<int, VehicleState>& vehicles,
                            const Schedule& current_schedule);
    
    double CalculateTaskCost(const DynamicTask& task, int vehicle_id,
                            const VehicleState& vehicle);
    
    void UpdateCompletionTimes(Schedule& schedule);
};
