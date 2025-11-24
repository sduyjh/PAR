/*
 * TaskClustering.h
 * 
 * 描述: 任务点聚类与分配系统
 * 包含K-means聚类、任务分组、负载均衡分配等功能
 */

#ifndef TASK_CLUSTERING_H
#define TASK_CLUSTERING_H

#include <vector>
#include <map>
#include <set>
#include <memory>
#include <algorithm>
#include <random>
#include <limits>
#include <functional>
#include "PatrollingInput.h"

// ===================== 任务点定义 =====================

struct TaskPoint {
    int id;
    double x, y, z;           // 位置坐标
    double priority;          // 优先级 (0-1)
    double duration;          // 任务持续时间
    double deadline;          // 截止时间
    int assigned_vehicle;     // 分配的车辆ID
    int cluster_id;          // 所属簇ID
    
    TaskPoint() : id(-1), x(0), y(0), z(0), priority(0.5), 
                 duration(60), deadline(3600), 
                 assigned_vehicle(-1), cluster_id(-1) {}
    
    double distanceTo(const TaskPoint& other) const {
        return sqrt(pow(x - other.x, 2) + pow(y - other.y, 2) + pow(z - other.z, 2));
    }
    
    double distance2D(const TaskPoint& other) const {
        return sqrt(pow(x - other.x, 2) + pow(y - other.y, 2));
    }
};

// ===================== 聚类中心 =====================

struct ClusterCenter {
    int id;
    double x, y, z;
    std::vector<int> member_ids;  // 成员任务点ID
    double total_workload;         // 总工作负载
    double avg_priority;           // 平均优先级
    
    ClusterCenter() : id(-1), x(0), y(0), z(0), 
                      total_workload(0), avg_priority(0) {}
    
    void UpdateCenter(const std::vector<TaskPoint>& points);
    double DistanceTo(const TaskPoint& point) const;
};

// ===================== K-means聚类器 =====================

class KMeansClustering {
public:
    struct ClusteringParams {
        int k;                    // 簇数量
        int max_iterations;       // 最大迭代次数
        double convergence_threshold;  // 收敛阈值
        bool use_kmeans_plus;     // 使用K-means++初始化
        int random_seed;          // 随机种子
        
        ClusteringParams() : k(3), max_iterations(100), 
                            convergence_threshold(0.01),
                            use_kmeans_plus(true), 
                            random_seed(42) {}
    };
    
    struct ClusteringResult {
        std::vector<ClusterCenter> centers;
        std::vector<int> assignments;  // 每个点的簇分配
        double total_distance;          // 总距离
        double silhouette_score;        // 轮廓系数
        int iterations;                 // 实际迭代次数
        bool converged;                 // 是否收敛
    };
    
private:
    ClusteringParams params_;
    std::mt19937 random_gen_;
    
    // K-means++初始化
    std::vector<ClusterCenter> InitializeCentersPlusPlus(
        const std::vector<TaskPoint>& points, int k);
    
    // 随机初始化
    std::vector<ClusterCenter> InitializeCentersRandom(
        const std::vector<TaskPoint>& points, int k);
    
    // 分配点到最近的中心
    std::vector<int> AssignPointsToCenters(
        const std::vector<TaskPoint>& points,
        const std::vector<ClusterCenter>& centers);
    
    // 更新聚类中心
    void UpdateCenters(std::vector<ClusterCenter>& centers,
                      const std::vector<TaskPoint>& points,
                      const std::vector<int>& assignments);
    
    // 计算总距离
    double CalculateTotalDistance(const std::vector<TaskPoint>& points,
                                 const std::vector<ClusterCenter>& centers,
                                 const std::vector<int>& assignments);
    
    // 计算轮廓系数
    double CalculateSilhouetteScore(const std::vector<TaskPoint>& points,
                                   const std::vector<int>& assignments,
                                   int k);
    
public:
    KMeansClustering();
    
    // 设置参数
    void SetParams(const ClusteringParams& params) { params_ = params; }
    
    // 执行聚类
    ClusteringResult Cluster(const std::vector<TaskPoint>& points);
    
    // 自动确定最佳K值（肘部法则）
    int FindOptimalK(const std::vector<TaskPoint>& points,
                    int min_k = 2, int max_k = 10);
    
    // 执行多次聚类选择最佳结果
    ClusteringResult ClusterMultipleTimes(const std::vector<TaskPoint>& points,
                                         int num_runs = 10);
    
    // 增量聚类（添加新点）
    void IncrementalUpdate(ClusteringResult& result,
                          const TaskPoint& new_point);
    
    // 动态调整簇数量
    ClusteringResult AdaptiveClustering(const std::vector<TaskPoint>& points,
                                       double max_cluster_size = 100.0);
};

// ===================== 层次聚类 =====================

class HierarchicalClustering {
public:
    enum class LinkageType {
        SINGLE = 0,    // 最短距离
        COMPLETE,      // 最长距离
        AVERAGE,       // 平均距离
        WARD           // Ward最小方差
    };
    
    struct DendrogramNode {
        int id;
        std::vector<int> members;
        double height;  // 合并高度
        std::shared_ptr<DendrogramNode> left;
        std::shared_ptr<DendrogramNode> right;
    };
    
private:
    LinkageType linkage_type_;
    
    // 计算簇间距离
    double CalculateDistance(const std::vector<int>& cluster1,
                            const std::vector<int>& cluster2,
                            const std::vector<TaskPoint>& points);
    
    // 构建树状图
    std::shared_ptr<DendrogramNode> BuildDendrogram(
        const std::vector<TaskPoint>& points);
    
public:
    HierarchicalClustering(LinkageType type = LinkageType::AVERAGE);
    
    // 执行聚类
    std::vector<std::vector<int>> Cluster(const std::vector<TaskPoint>& points,
                                         int num_clusters);
    
    // 根据距离阈值聚类
    std::vector<std::vector<int>> ClusterByDistance(
        const std::vector<TaskPoint>& points,
        double distance_threshold);
};

// ===================== 任务分配器 =====================

class TaskAllocator {
public:
    struct AllocationParams {
        double distance_weight;      // 距离权重
        double workload_weight;      // 工作负载权重
        double priority_weight;      // 优先级权重
        double energy_weight;        // 能量权重
        bool enable_load_balancing;  // 启用负载均衡
        double max_workload_diff;    // 最大负载差异
        
        AllocationParams() : distance_weight(0.3), workload_weight(0.3),
                           priority_weight(0.2), energy_weight(0.2),
                           enable_load_balancing(true), 
                           max_workload_diff(0.3) {}
    };
    
    struct VehicleCapability {
        int id;
        int type;              // 0:UAV, 1:UGV
        double speed;          // 速度
        double max_range;      // 最大航程
        double energy_capacity; // 能量容量
        double current_energy;  // 当前能量
        double x, y, z;        // 当前位置
        int max_tasks;         // 最大任务数
        std::vector<int> assigned_tasks;  // 已分配任务
        
        double GetWorkload() const {
            return assigned_tasks.size();
        }
        
        double GetEnergyRatio() const {
            return current_energy / energy_capacity;
        }
    };
    
    struct AllocationResult {
        std::map<int, std::vector<int>> vehicle_tasks;  // 车辆->任务映射
        std::map<int, int> task_vehicle;                // 任务->车辆映射
        double total_cost;                               // 总成本
        double max_completion_time;                      // 最大完成时间
        std::vector<double> vehicle_workloads;           // 各车辆工作负载
        double workload_variance;                        // 负载方差
        bool feasible;                                   // 是否可行
    };
    
private:
    AllocationParams params_;
    
    // 计算分配成本
    double CalculateAllocationCost(const TaskPoint& task,
                                  const VehicleCapability& vehicle);
    
    // 贪婪分配
    AllocationResult GreedyAllocation(const std::vector<TaskPoint>& tasks,
                                     const std::vector<VehicleCapability>& vehicles);
    
    // 匈牙利算法分配
    AllocationResult HungarianAllocation(const std::vector<TaskPoint>& tasks,
                                        const std::vector<VehicleCapability>& vehicles);
    
    // 负载均衡
    void BalanceWorkload(AllocationResult& result,
                        const std::vector<TaskPoint>& tasks,
                        const std::vector<VehicleCapability>& vehicles);
    
    // 检查可行性
    bool CheckFeasibility(const AllocationResult& result,
                         const std::vector<TaskPoint>& tasks,
                         const std::vector<VehicleCapability>& vehicles);
    
public:
    TaskAllocator();
    
    // 设置参数
    void SetParams(const AllocationParams& params) { params_ = params; }
    
    // 分配任务到车辆
    AllocationResult AllocateTasks(const std::vector<TaskPoint>& tasks,
                                  const std::vector<VehicleCapability>& vehicles);
    
    // 基于聚类的分配
    AllocationResult ClusterBasedAllocation(
        const std::vector<TaskPoint>& tasks,
        const std::vector<VehicleCapability>& vehicles,
        const KMeansClustering::ClusteringResult& clustering);
    
    // 增量分配（新任务）
    void IncrementalAllocation(AllocationResult& current_allocation,
                              const TaskPoint& new_task,
                              const std::vector<VehicleCapability>& vehicles);
    
    // 重新分配（车辆故障等）
    AllocationResult Reallocate(const AllocationResult& current,
                               const std::vector<TaskPoint>& tasks,
                               const std::vector<VehicleCapability>& available_vehicles);
    
    // 优化分配（局部搜索）
    AllocationResult OptimizeAllocation(const AllocationResult& initial,
                                       const std::vector<TaskPoint>& tasks,
                                       const std::vector<VehicleCapability>& vehicles);
};

// ===================== 集成任务管理器 =====================

class IntegratedTaskManager {
public:
    struct TaskAllocationPlan {
        KMeansClustering::ClusteringResult clustering;
        TaskAllocator::AllocationResult allocation;
        std::vector<std::vector<int>> task_sequences;  // 每个车辆的任务序列
        std::map<int, std::vector<Location>> paths;   // 每个车辆的路径
        double total_distance;
        double total_time;
        double efficiency_score;
    };
    
private:
    KMeansClustering kmeans_;
    HierarchicalClustering hierarchical_;
    TaskAllocator allocator_;
    
    // 任务点数据
    std::vector<TaskPoint> task_points_;
    std::vector<TaskAllocator::VehicleCapability> vehicles_;
    
    // 当前计划
    TaskAllocationPlan current_plan_;
    
    // 优化任务序列（TSP）
    std::vector<int> OptimizeTaskSequence(const std::vector<int>& task_ids,
                                         const std::vector<TaskPoint>& tasks,
                                         const Location& start_pos);
    
    // 计算路径
    std::vector<Location> CalculatePath(const std::vector<int>& task_sequence,
                                       const std::vector<TaskPoint>& tasks,
                                       const Location& start_pos);
    
    // 评估计划
    double EvaluatePlan(const TaskAllocationPlan& plan);
    
public:
    IntegratedTaskManager();
    
    // 初始化
    void Initialize(const std::vector<TaskPoint>& tasks,
                   const std::vector<TaskAllocator::VehicleCapability>& vehicles);
    
    // 添加任务点
    void AddTaskPoint(const TaskPoint& task);
    void AddTaskPoints(const std::vector<TaskPoint>& tasks);
    
    // 更新车辆信息
    void UpdateVehicle(const TaskAllocator::VehicleCapability& vehicle);
    
    // 创建分配计划
    TaskAllocationPlan CreateAllocationPlan();
    
    // 使用不同策略创建计划
    TaskAllocationPlan CreatePlanWithKMeans(int k = -1);  // k=-1自动确定
    TaskAllocationPlan CreatePlanWithHierarchical(int num_clusters);
    
    // 动态更新计划
    void UpdatePlan(const TaskPoint& new_task);
    void UpdatePlan(const std::vector<TaskPoint>& new_tasks);
    
    // 处理车辆故障
    TaskAllocationPlan HandleVehicleFailure(int failed_vehicle_id);
    
    // 优化当前计划
    TaskAllocationPlan OptimizeCurrentPlan();
    
    // 获取统计信息
    struct Statistics {
        int total_tasks;
        int assigned_tasks;
        int num_clusters;
        double avg_cluster_size;
        double workload_balance;
        double avg_task_distance;
        double total_path_length;
        double predicted_completion_time;
    };
    
    Statistics GetStatistics() const;
    
    // 导出计划
    void ExportPlan(const std::string& filename);
    
    // 获取当前计划
    const TaskAllocationPlan& GetCurrentPlan() const { return current_plan_; }
};

// ===================== 工具函数 =====================

namespace TaskClusteringUtils {
    // 计算任务点的凸包
    std::vector<TaskPoint> ComputeConvexHull(const std::vector<TaskPoint>& points);
    
    // 计算任务密度
    double CalculateTaskDensity(const std::vector<TaskPoint>& points,
                               double radius = 100.0);
    
    // 查找孤立任务
    std::vector<int> FindIsolatedTasks(const std::vector<TaskPoint>& points,
                                      double isolation_threshold = 200.0);
    
    // 任务点可视化（输出到文件）
    void VisualizeTaskClusters(const std::vector<TaskPoint>& points,
                              const std::vector<int>& cluster_ids,
                              const std::string& filename);
    
    // 计算覆盖率
    double CalculateCoverageRate(const std::vector<TaskPoint>& assigned_tasks,
                                const std::vector<TaskPoint>& all_tasks);
}

#endif // TASK_CLUSTERING_H
