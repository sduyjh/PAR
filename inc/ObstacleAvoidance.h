/*
 * ObstacleAvoidance.h
 * 
 * 描述: 障碍物检测与避障系统
 * 包含静态和动态障碍物检测、路径避障、安全评估等功能
 */

#ifndef OBSTACLE_AVOIDANCE_H
#define OBSTACLE_AVOIDANCE_H

#include <vector>
#include <map>
#include <set>
#include <queue>
#include <memory>
#include <thread>
#include <mutex>
#include <atomic>
#include <functional>
#include <cmath>

// 前向声明
class PatrollingInput;
class Solution;

// 基础结构
struct Point2D {
    double x, y;
    
    Point2D(double x_ = 0, double y_ = 0) : x(x_), y(y_) {}
    
    double distanceTo(const Point2D& other) const {
        return sqrt(pow(x - other.x, 2) + pow(y - other.y, 2));
    }
    
    bool operator==(const Point2D& other) const {
        return abs(x - other.x) < 1e-6 && abs(y - other.y) < 1e-6;
    }
    
    bool operator<(const Point2D& other) const {
        if (abs(x - other.x) > 1e-6) return x < other.x;
        return y < other.y;
    }
};

struct Point3D : public Point2D {
    double z;
    
    Point3D(double x_ = 0, double y_ = 0, double z_ = 0) : Point2D(x_, y_), z(z_) {}
};

// ===================== 障碍物定义 =====================

// 障碍物类型
enum class ObstacleType {
    STATIC = 0,      // 静态障碍物（建筑物、山体等）
    DYNAMIC,         // 动态障碍物（其他车辆、行人等）
    TEMPORARY,       // 临时障碍物（施工区域等）
    NO_FLY_ZONE,     // 禁飞区
    RESTRICTED,      // 限制区域
    WEATHER          // 天气障碍（风暴等）
};

// 障碍物形状
enum class ObstacleShape {
    CIRCLE = 0,      // 圆形
    RECTANGLE,       // 矩形
    POLYGON,         // 多边形
    ELLIPSE          // 椭圆
};

// 障碍物
class Obstacle {
public:
    int id;
    ObstacleType type;
    ObstacleShape shape;
    Point3D center;           // 中心点
    std::vector<Point3D> vertices;  // 顶点（多边形）
    double radius;            // 半径（圆形）
    double width, height;     // 宽高（矩形）
    double velocity_x, velocity_y;  // 速度（动态障碍物）
    double start_time, end_time;    // 生效时间
    double threat_level;      // 威胁等级 0-1
    
    Obstacle();
    
    // 检查点是否在障碍物内
    bool ContainsPoint(const Point2D& point, double safety_margin = 0) const;
    
    // 预测未来位置（动态障碍物）
    Point3D PredictPosition(double time) const;
    
    // 获取边界框
    void GetBoundingBox(Point2D& min_pt, Point2D& max_pt) const;
    
    // 计算到点的最短距离
    double DistanceToPoint(const Point2D& point) const;
};

// ===================== 障碍物检测器 =====================

class ObstacleDetector {
private:
    std::vector<Obstacle> static_obstacles_;
    std::vector<Obstacle> dynamic_obstacles_;
    std::map<int, std::vector<Obstacle>> predicted_obstacles_;  // 预测的障碍物位置
    
    double detection_range_;     // 检测范围
    double prediction_horizon_;  // 预测时间范围
    double update_interval_;     // 更新间隔
    
    std::mutex obstacles_mutex_;
    std::atomic<bool> detection_enabled_;
    
public:
    ObstacleDetector();
    ~ObstacleDetector();
    
    // 初始化
    void Initialize(double detection_range = 1000.0, 
                   double prediction_horizon = 60.0);
    
    // 添加障碍物
    void AddStaticObstacle(const Obstacle& obstacle);
    void AddDynamicObstacle(const Obstacle& obstacle);
    void RemoveObstacle(int obstacle_id);
    
    // 检测障碍物
    std::vector<Obstacle> DetectObstacles(const Point2D& position, 
                                         double range = -1) const;
    
    // 预测动态障碍物
    void PredictDynamicObstacles(double time_horizon);
    
    // 检查路径是否有碰撞
    bool CheckPathCollision(const std::vector<Point2D>& path,
                           double vehicle_radius,
                           double start_time = 0,
                           double speed = 10.0) const;
    
    // 获取威胁评估
    double AssessThreatLevel(const Point2D& position, 
                            double heading,
                            double speed) const;
    
    // 启用/禁用检测
    void EnableDetection(bool enable) { detection_enabled_ = enable; }
    
    // 清除所有障碍物
    void ClearObstacles();
    
    // 从文件加载障碍物
    bool LoadObstaclesFromFile(const std::string& filename);
};

// ===================== A* 路径搜索 =====================

class AStarPathFinder {
public:
    struct Node {
        Point2D position;
        double g_cost;  // 起点到当前点的成本
        double h_cost;  // 当前点到终点的启发式成本
        double f_cost;  // 总成本 g + h
        Node* parent;
        
        Node(const Point2D& pos) : position(pos), g_cost(0), h_cost(0), 
                                   f_cost(0), parent(nullptr) {}
        
        bool operator>(const Node& other) const {
            return f_cost > other.f_cost;
        }
    };
    
private:
    double grid_resolution_;     // 网格分辨率
    Point2D map_min_, map_max_;  // 地图边界
    std::vector<std::vector<bool>> obstacle_map_;  // 障碍物地图
    
    // 将坐标转换为网格索引
    std::pair<int, int> PointToGrid(const Point2D& point) const;
    Point2D GridToPoint(int i, int j) const;
    
    // 获取邻居节点
    std::vector<Point2D> GetNeighbors(const Point2D& point) const;
    
    // 启发式函数
    double Heuristic(const Point2D& a, const Point2D& b) const;
    
public:
    AStarPathFinder();
    
    // 初始化地图
    void InitializeMap(const Point2D& min_bound, const Point2D& max_bound,
                      double resolution = 5.0);
    
    // 更新障碍物地图
    void UpdateObstacleMap(const std::vector<Obstacle>& obstacles,
                          double safety_margin = 10.0);
    
    // 搜索路径
    std::vector<Point2D> FindPath(const Point2D& start, const Point2D& goal,
                                  const std::vector<Obstacle>& obstacles,
                                  double vehicle_radius = 5.0);
    
    // 平滑路径
    std::vector<Point2D> SmoothPath(const std::vector<Point2D>& path);
    
    // 检查直线路径
    bool IsPathClear(const Point2D& start, const Point2D& end,
                     const std::vector<Obstacle>& obstacles,
                     double vehicle_radius) const;
};

// ===================== 避障控制器 =====================

class ObstacleAvoidanceController {
public:
    enum class AvoidanceStrategy {
        STOP_AND_WAIT = 0,   // 停止等待
        DETOUR_LEFT,         // 左绕行
        DETOUR_RIGHT,        // 右绕行
        ALTITUDE_CHANGE,     // 改变高度（仅UAV）
        SPEED_ADJUSTMENT,    // 调整速度
        EMERGENCY_STOP       // 紧急停止
    };
    
    struct AvoidanceAction {
        AvoidanceStrategy strategy;
        std::vector<Point2D> alternative_path;
        double speed_factor;      // 速度调整系数
        double altitude_change;   // 高度变化
        double wait_time;         // 等待时间
        double safety_score;      // 安全评分
    };
    
private:
    ObstacleDetector* detector_;
    AStarPathFinder* path_finder_;
    
    double safety_distance_;      // 安全距离
    double emergency_distance_;   // 紧急距离
    double max_deviation_;        // 最大偏离距离
    
    std::map<int, std::vector<Point2D>> vehicle_paths_;  // 车辆路径
    std::map<int, AvoidanceAction> active_avoidance_;    // 正在执行的避障
    
    std::mutex controller_mutex_;
    
    // 计算避障策略
    AvoidanceAction ComputeAvoidanceAction(const Point2D& current_pos,
                                          const Point2D& target_pos,
                                          const std::vector<Obstacle>& obstacles,
                                          int vehicle_type);
    
    // 生成绕行路径
    std::vector<Point2D> GenerateDetourPath(const Point2D& start,
                                           const Point2D& goal,
                                           const Obstacle& obstacle,
                                           bool detour_left);
    
public:
    ObstacleAvoidanceController();
    ~ObstacleAvoidanceController();
    
    // 初始化
    void Initialize(ObstacleDetector* detector, AStarPathFinder* finder);
    
    // 设置参数
    void SetSafetyDistance(double distance) { safety_distance_ = distance; }
    void SetEmergencyDistance(double distance) { emergency_distance_ = distance; }
    void SetMaxDeviation(double deviation) { max_deviation_ = deviation; }
    
    // 更新车辆路径
    void UpdateVehiclePath(int vehicle_id, const std::vector<Point2D>& path);
    
    // 检查并执行避障
    AvoidanceAction CheckAndAvoid(int vehicle_id,
                                 const Point2D& current_pos,
                                 const Point2D& target_pos,
                                 double current_speed,
                                 int vehicle_type = 0);  // 0:UAV, 1:UGV
    
    // 获取安全路径
    std::vector<Point2D> GetSafePath(const Point2D& start,
                                    const Point2D& goal,
                                    int vehicle_type = 0);
    
    // 紧急停止
    void EmergencyStop(int vehicle_id);
    
    // 恢复正常
    void ResumeNormal(int vehicle_id);
    
    // 获取避障状态
    bool IsAvoiding(int vehicle_id) const;
    AvoidanceAction GetAvoidanceStatus(int vehicle_id) const;
};

// ===================== 动态避障管理器 =====================

class DynamicObstacleManager {
private:
    ObstacleDetector detector_;
    AStarPathFinder path_finder_;
    ObstacleAvoidanceController controller_;
    
    std::thread monitoring_thread_;
    std::atomic<bool> monitoring_active_;
    double monitoring_interval_;
    
    // 环境更新回调
    std::function<void(const std::vector<Obstacle>&)> environment_update_callback_;
    
    // 监控线程函数
    void MonitoringThread();
    
public:
    DynamicObstacleManager();
    ~DynamicObstacleManager();
    
    // 初始化系统
    void Initialize(const Point2D& map_min, const Point2D& map_max);
    
    // 启动/停止监控
    void StartMonitoring(double interval = 1.0);
    void StopMonitoring();
    
    // 添加障碍物
    void AddObstacle(const Obstacle& obstacle);
    void AddObstacles(const std::vector<Obstacle>& obstacles);
    
    // 处理动态变化
    void HandleDynamicChange(int vehicle_id,
                            const Point2D& current_pos,
                            const Point2D& target_pos);
    
    // 获取避障路径
    std::vector<Point2D> GetAvoidancePath(int vehicle_id,
                                         const Point2D& start,
                                         const Point2D& goal,
                                         int vehicle_type = 0);
    
    // 设置环境更新回调
    void SetEnvironmentUpdateCallback(
        std::function<void(const std::vector<Obstacle>&)> callback) {
        environment_update_callback_ = callback;
    }
    
    // 获取组件
    ObstacleDetector* GetDetector() { return &detector_; }
    AStarPathFinder* GetPathFinder() { return &path_finder_; }
    ObstacleAvoidanceController* GetController() { return &controller_; }
    
    // 获取统计信息
    struct Statistics {
        int total_obstacles;
        int static_obstacles;
        int dynamic_obstacles;
        int active_avoidances;
        int successful_avoidances;
        int path_replanning_count;
        double avg_deviation_distance;
    };
    
    Statistics GetStatistics() const;
};

#endif // OBSTACLE_AVOIDANCE_H
