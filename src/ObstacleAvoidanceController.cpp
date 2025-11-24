#include "ObstacleAvoidance.h"
#include <iostream>
#include <chrono>

// ===================== 避障控制器实现 =====================

ObstacleAvoidanceController::ObstacleAvoidanceController()
    : detector_(nullptr), path_finder_(nullptr),
      safety_distance_(30.0), emergency_distance_(15.0),
      max_deviation_(200.0) {
}

ObstacleAvoidanceController::~ObstacleAvoidanceController() {
}

void ObstacleAvoidanceController::Initialize(ObstacleDetector* detector, 
                                            AStarPathFinder* finder) {
    detector_ = detector;
    path_finder_ = finder;
}

void ObstacleAvoidanceController::UpdateVehiclePath(int vehicle_id, 
                                                   const std::vector<Point2D>& path) {
    std::lock_guard<std::mutex> lock(controller_mutex_);
    vehicle_paths_[vehicle_id] = path;
}

ObstacleAvoidanceController::AvoidanceAction 
ObstacleAvoidanceController::CheckAndAvoid(int vehicle_id,
                                          const Point2D& current_pos,
                                          const Point2D& target_pos,
                                          double current_speed,
                                          int vehicle_type) {
    if (!detector_ || !path_finder_) {
        std::cerr << "[Controller] 未初始化" << std::endl;
        return {};
    }
    
    // 检测附近障碍物
    auto obstacles = detector_->DetectObstacles(current_pos, safety_distance_ * 3);
    
    if (obstacles.empty()) {
        // 无障碍物，恢复正常
        if (active_avoidance_.count(vehicle_id) > 0) {
            ResumeNormal(vehicle_id);
        }
        
        AvoidanceAction action;
        action.strategy = AvoidanceStrategy::SPEED_ADJUSTMENT;
        action.speed_factor = 1.0;
        action.safety_score = 1.0;
        return action;
    }
    
    // 计算避障动作
    return ComputeAvoidanceAction(current_pos, target_pos, obstacles, vehicle_type);
}

ObstacleAvoidanceController::AvoidanceAction 
ObstacleAvoidanceController::ComputeAvoidanceAction(const Point2D& current_pos,
                                                   const Point2D& target_pos,
                                                   const std::vector<Obstacle>& obstacles,
                                                   int vehicle_type) {
    AvoidanceAction best_action;
    best_action.safety_score = 0;
    
    // 找到最近的障碍物
    double min_distance = std::numeric_limits<double>::max();
    const Obstacle* nearest_obstacle = nullptr;
    
    for (const auto& obstacle : obstacles) {
        double dist = obstacle.DistanceToPoint(current_pos);
        if (dist < min_distance) {
            min_distance = dist;
            nearest_obstacle = &obstacle;
        }
    }
    
    if (!nearest_obstacle) {
        best_action.strategy = AvoidanceStrategy::SPEED_ADJUSTMENT;
        best_action.speed_factor = 1.0;
        best_action.safety_score = 1.0;
        return best_action;
    }
    
    // 根据距离选择策略
    if (min_distance < emergency_distance_) {
        // 紧急情况
        best_action.strategy = AvoidanceStrategy::EMERGENCY_STOP;
        best_action.speed_factor = 0;
        best_action.wait_time = 5.0;
        best_action.safety_score = 0.1;
        
        std::cout << "[Controller] 紧急停止! 距离障碍物: " << min_distance << "米" << std::endl;
        
    } else if (min_distance < safety_distance_) {
        // 需要立即避让
        
        // 尝试使用A*找到避障路径
        auto avoid_path = path_finder_->FindPath(current_pos, target_pos, obstacles, 10.0);
        
        if (!avoid_path.empty()) {
            best_action.strategy = AvoidanceStrategy::DETOUR_LEFT;
            best_action.alternative_path = path_finder_->SmoothPath(avoid_path);
            best_action.speed_factor = 0.7;
            best_action.safety_score = 0.7;
            
            std::cout << "[Controller] 执行绕行，新路径长度: " 
                      << best_action.alternative_path.size() << std::endl;
        } else {
            // 无法绕行，停止等待
            best_action.strategy = AvoidanceStrategy::STOP_AND_WAIT;
            best_action.speed_factor = 0;
            best_action.wait_time = 10.0;
            best_action.safety_score = 0.3;
            
            std::cout << "[Controller] 无法绕行，停止等待" << std::endl;
        }
        
    } else {
        // 安全距离内，调整速度
        best_action.strategy = AvoidanceStrategy::SPEED_ADJUSTMENT;
        best_action.speed_factor = min_distance / safety_distance_;
        best_action.safety_score = 0.8;
        
        // UAV可以改变高度
        if (vehicle_type == 0) {
            best_action.strategy = AvoidanceStrategy::ALTITUDE_CHANGE;
            best_action.altitude_change = 20.0; // 上升20米
            best_action.safety_score = 0.9;
        }
    }
    
    // 记录正在执行的避障
    if (best_action.strategy != AvoidanceStrategy::SPEED_ADJUSTMENT) {
        std::lock_guard<std::mutex> lock(controller_mutex_);
        active_avoidance_[nearest_obstacle->id] = best_action;
    }
    
    return best_action;
}

std::vector<Point2D> ObstacleAvoidanceController::GenerateDetourPath(
    const Point2D& start, const Point2D& goal, 
    const Obstacle& obstacle, bool detour_left) {
    
    std::vector<Point2D> detour_path;
    
    // 计算绕行方向
    double dx = goal.x - start.x;
    double dy = goal.y - start.y;
    double distance = sqrt(dx * dx + dy * dy);
    
    if (distance < 0.001) return {start};
    
    // 归一化方向向量
    dx /= distance;
    dy /= distance;
    
    // 垂直方向（左或右）
    double perpendicular_x = detour_left ? -dy : dy;
    double perpendicular_y = detour_left ? dx : -dx;
    
    // 计算绕行点
    double detour_distance = obstacle.radius + safety_distance_;
    Point2D detour_point(
        obstacle.center.x + perpendicular_x * detour_distance,
        obstacle.center.y + perpendicular_y * detour_distance
    );
    
    // 构建绕行路径
    detour_path.push_back(start);
    detour_path.push_back(detour_point);
    detour_path.push_back(goal);
    
    return detour_path;
}

std::vector<Point2D> ObstacleAvoidanceController::GetSafePath(
    const Point2D& start, const Point2D& goal, int vehicle_type) {
    
    if (!detector_ || !path_finder_) {
        return {start, goal};
    }
    
    // 获取所有障碍物
    auto obstacles = detector_->DetectObstacles(start, 
        start.distanceTo(goal) + safety_distance_);
    
    if (obstacles.empty()) {
        return {start, goal};
    }
    
    // 使用A*搜索安全路径
    double vehicle_radius = (vehicle_type == 0) ? 5.0 : 10.0;  // UAV/UGV半径
    auto path = path_finder_->FindPath(start, goal, obstacles, vehicle_radius);
    
    if (path.empty()) {
        std::cerr << "[Controller] 未找到安全路径" << std::endl;
        return {start, goal};
    }
    
    // 平滑路径
    return path_finder_->SmoothPath(path);
}

void ObstacleAvoidanceController::EmergencyStop(int vehicle_id) {
    std::lock_guard<std::mutex> lock(controller_mutex_);
    
    AvoidanceAction stop_action;
    stop_action.strategy = AvoidanceStrategy::EMERGENCY_STOP;
    stop_action.speed_factor = 0;
    stop_action.wait_time = std::numeric_limits<double>::max();
    stop_action.safety_score = 0;
    
    active_avoidance_[vehicle_id] = stop_action;
    
    std::cout << "[Controller] 车辆 #" << vehicle_id << " 紧急停止" << std::endl;
}

void ObstacleAvoidanceController::ResumeNormal(int vehicle_id) {
    std::lock_guard<std::mutex> lock(controller_mutex_);
    active_avoidance_.erase(vehicle_id);
    
    std::cout << "[Controller] 车辆 #" << vehicle_id << " 恢复正常" << std::endl;
}

bool ObstacleAvoidanceController::IsAvoiding(int vehicle_id) const {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(controller_mutex_));
    return active_avoidance_.count(vehicle_id) > 0;
}

ObstacleAvoidanceController::AvoidanceAction 
ObstacleAvoidanceController::GetAvoidanceStatus(int vehicle_id) const {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(controller_mutex_));
    
    if (active_avoidance_.count(vehicle_id) > 0) {
        return active_avoidance_.at(vehicle_id);
    }
    
    AvoidanceAction normal;
    normal.strategy = AvoidanceStrategy::SPEED_ADJUSTMENT;
    normal.speed_factor = 1.0;
    normal.safety_score = 1.0;
    return normal;
}

// ===================== 动态避障管理器实现 =====================

DynamicObstacleManager::DynamicObstacleManager() 
    : monitoring_active_(false), monitoring_interval_(1.0) {
}

DynamicObstacleManager::~DynamicObstacleManager() {
    StopMonitoring();
}

void DynamicObstacleManager::Initialize(const Point2D& map_min, const Point2D& map_max) {
    // 初始化检测器
    detector_.Initialize(1000.0, 60.0);
    
    // 初始化路径搜索
    path_finder_.InitializeMap(map_min, map_max, 5.0);
    
    // 初始化控制器
    controller_.Initialize(&detector_, &path_finder_);
    
    std::cout << "[Manager] 动态避障系统初始化完成" << std::endl;
}

void DynamicObstacleManager::StartMonitoring(double interval) {
    if (monitoring_active_) return;
    
    monitoring_interval_ = interval;
    monitoring_active_ = true;
    
    monitoring_thread_ = std::thread(&DynamicObstacleManager::MonitoringThread, this);
    
    std::cout << "[Manager] 开始监控，间隔: " << interval << "秒" << std::endl;
}

void DynamicObstacleManager::StopMonitoring() {
    if (!monitoring_active_) return;
    
    monitoring_active_ = false;
    
    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }
    
    std::cout << "[Manager] 停止监控" << std::endl;
}

void DynamicObstacleManager::MonitoringThread() {
    while (monitoring_active_) {
        // 预测动态障碍物
        detector_.PredictDynamicObstacles(30.0);
        
        // 如果有回调，通知环境更新
        if (environment_update_callback_) {
            auto obstacles = detector_.DetectObstacles(Point2D(0, 0), 10000);
            environment_update_callback_(obstacles);
        }
        
        // 等待下一次更新
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(monitoring_interval_ * 1000)));
    }
}

void DynamicObstacleManager::AddObstacle(const Obstacle& obstacle) {
    if (obstacle.type == ObstacleType::DYNAMIC) {
        detector_.AddDynamicObstacle(obstacle);
    } else {
        detector_.AddStaticObstacle(obstacle);
    }
}

void DynamicObstacleManager::AddObstacles(const std::vector<Obstacle>& obstacles) {
    for (const auto& obstacle : obstacles) {
        AddObstacle(obstacle);
    }
}

void DynamicObstacleManager::HandleDynamicChange(int vehicle_id,
                                                const Point2D& current_pos,
                                                const Point2D& target_pos) {
    // 检测障碍物
    auto obstacles = detector_.DetectObstacles(current_pos, 200);
    
    if (obstacles.empty()) return;
    
    // 检查当前路径是否安全
    std::vector<Point2D> current_path = {current_pos, target_pos};
    
    if (detector_.CheckPathCollision(current_path, 10.0)) {
        std::cout << "[Manager] 车辆 #" << vehicle_id 
                  << " 路径存在碰撞风险，需要重新规划" << std::endl;
        
        // 获取新的安全路径
        auto safe_path = GetAvoidancePath(vehicle_id, current_pos, target_pos);
        
        // 更新路径
        controller_.UpdateVehiclePath(vehicle_id, safe_path);
    }
}

std::vector<Point2D> DynamicObstacleManager::GetAvoidancePath(int vehicle_id,
                                                             const Point2D& start,
                                                             const Point2D& goal,
                                                             int vehicle_type) {
    return controller_.GetSafePath(start, goal, vehicle_type);
}

DynamicObstacleManager::Statistics DynamicObstacleManager::GetStatistics() const {
    Statistics stats;
    
    auto all_obstacles = detector_.DetectObstacles(Point2D(0, 0), 10000);
    
    stats.total_obstacles = all_obstacles.size();
    stats.static_obstacles = 0;
    stats.dynamic_obstacles = 0;
    
    for (const auto& obs : all_obstacles) {
        if (obs.type == ObstacleType::DYNAMIC) {
            stats.dynamic_obstacles++;
        } else {
            stats.static_obstacles++;
        }
    }
    
    // 这些值需要从控制器获取更详细的统计
    stats.active_avoidances = 0;
    stats.successful_avoidances = 0;
    stats.path_replanning_count = 0;
    stats.avg_deviation_distance = 0;
    
    return stats;
}
