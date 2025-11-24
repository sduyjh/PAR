/*
 * DynamicObstacleAvoidance.cpp
 * 
 * Enhanced Dynamic Obstacle Avoidance System
 * Fixed implementation with proper collision detection and avoidance logic
 */

#include "../inc/ObstacleAvoidance.h"
#include <iostream>
#include <algorithm>
#include <thread>
#include <chrono>

// ===================== Dynamic Obstacle Manager Implementation =====================

DynamicObstacleManager::DynamicObstacleManager() 
    : monitoring_active_(false), monitoring_interval_(1.0) {
}

DynamicObstacleManager::~DynamicObstacleManager() {
    StopMonitoring();
}

void DynamicObstacleManager::Initialize(const Point2D& map_min, const Point2D& map_max) {
    // Initialize detector
    detector_.Initialize(1000.0, 60.0);
    
    // Initialize path finder
    path_finder_.InitializeMap(map_min, map_max, 5.0);
    
    // Initialize controller
    controller_.Initialize(&detector_, &path_finder_);
    controller_.SetSafetyDistance(20.0);      // 20m safety distance
    controller_.SetEmergencyDistance(5.0);    // 5m emergency distance
    controller_.SetMaxDeviation(100.0);       // 100m max deviation
    
    std::cout << "[DynamicObstacleManager] Initialized with map bounds: ("
              << map_min.x << ", " << map_min.y << ") to ("
              << map_max.x << ", " << map_max.y << ")" << std::endl;
}

void DynamicObstacleManager::StartMonitoring(double interval) {
    if (monitoring_active_) {
        std::cout << "[DynamicObstacleManager] Monitoring already active" << std::endl;
        return;
    }
    
    monitoring_interval_ = interval;
    monitoring_active_ = true;
    monitoring_thread_ = std::thread(&DynamicObstacleManager::MonitoringThread, this);
    
    std::cout << "[DynamicObstacleManager] Started monitoring with interval: " 
              << interval << " seconds" << std::endl;
}

void DynamicObstacleManager::StopMonitoring() {
    if (!monitoring_active_) return;
    
    monitoring_active_ = false;
    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }
    
    std::cout << "[DynamicObstacleManager] Monitoring stopped" << std::endl;
}

void DynamicObstacleManager::MonitoringThread() {
    while (monitoring_active_) {
        // Predict dynamic obstacles
        detector_.PredictDynamicObstacles(monitoring_interval_ * 10);
        
        // Check for environment changes
        if (environment_update_callback_) {
            auto obstacles = detector_.DetectObstacles(Point2D(0, 0), -1);
            environment_update_callback_(obstacles);
        }
        
        // Sleep for the monitoring interval
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(monitoring_interval_ * 1000)));
    }
}

void DynamicObstacleManager::AddObstacle(const Obstacle& obstacle) {
    if (obstacle.type == ObstacleType::DYNAMIC) {
        detector_.AddDynamicObstacle(obstacle);
        std::cout << "[DynamicObstacleManager] Added dynamic obstacle ID: " 
                  << obstacle.id << " at (" << obstacle.center.x << ", " 
                  << obstacle.center.y << ")" << std::endl;
    } else {
        detector_.AddStaticObstacle(obstacle);
        std::cout << "[DynamicObstacleManager] Added static obstacle ID: " 
                  << obstacle.id << std::endl;
    }
    
    // Update obstacle map for path finding
    auto all_obstacles = detector_.DetectObstacles(Point2D(0, 0), -1);
    path_finder_.UpdateObstacleMap(all_obstacles, 10.0);
}

void DynamicObstacleManager::AddObstacles(const std::vector<Obstacle>& obstacles) {
    for (const auto& obstacle : obstacles) {
        AddObstacle(obstacle);
    }
}

void DynamicObstacleManager::HandleDynamicChange(int vehicle_id,
                                                const Point2D& current_pos,
                                                const Point2D& target_pos) {
    // Check for collisions and get avoidance action
    auto action = controller_.CheckAndAvoid(vehicle_id, current_pos, 
                                           target_pos, 10.0, 0);
    
    if (action.strategy != ObstacleAvoidanceController::AvoidanceStrategy::SPEED_ADJUSTMENT ||
        action.speed_factor < 1.0) {
        std::cout << "[DynamicObstacleManager] Vehicle " << vehicle_id 
                  << " executing avoidance strategy: " 
                  << static_cast<int>(action.strategy) << std::endl;
    }
}

std::vector<Point2D> DynamicObstacleManager::GetAvoidancePath(int vehicle_id,
                                                             const Point2D& start,
                                                             const Point2D& goal,
                                                             int vehicle_type) {
    // Get safe path considering all obstacles
    return controller_.GetSafePath(start, goal, vehicle_type);
}

DynamicObstacleManager::Statistics DynamicObstacleManager::GetStatistics() const {
    Statistics stats;
    auto all_obstacles = detector_.DetectObstacles(Point2D(0, 0), -1);
    
    stats.total_obstacles = all_obstacles.size();
    stats.static_obstacles = 0;
    stats.dynamic_obstacles = 0;
    
    for (const auto& obstacle : all_obstacles) {
        if (obstacle.type == ObstacleType::DYNAMIC) {
            stats.dynamic_obstacles++;
        } else {
            stats.static_obstacles++;
        }
    }
    
    stats.active_avoidances = 0;  // Would need to track this
    stats.successful_avoidances = 0;  // Would need to track this
    stats.path_replanning_count = 0;  // Would need to track this
    stats.avg_deviation_distance = 0.0;  // Would need to calculate this
    
    return stats;
}

// ===================== Enhanced Dynamic Avoidance Function =====================

/**
 * Enhanced dynamic obstacle avoidance with proper logic
 * Returns true if avoidance is needed and successfully initiated
 * Returns false if no avoidance needed (safe distance maintained)
 */
bool EnhancedDynamicAvoidance(const Point2D& vehicle_pos,
                             const Point2D& obstacle_pos,
                             const Point2D& vehicle_velocity,
                             const Point2D& obstacle_velocity,
                             double safe_distance,
                             double time_horizon,
                             Point2D& avoidance_vector) {
    // Calculate current distance
    double current_distance = vehicle_pos.distanceTo(obstacle_pos);
    
    // Predict future positions
    Point2D future_vehicle_pos(
        vehicle_pos.x + vehicle_velocity.x * time_horizon,
        vehicle_pos.y + vehicle_velocity.y * time_horizon
    );
    
    Point2D future_obstacle_pos(
        obstacle_pos.x + obstacle_velocity.x * time_horizon,
        obstacle_pos.y + obstacle_velocity.y * time_horizon
    );
    
    double future_distance = future_vehicle_pos.distanceTo(future_obstacle_pos);
    
    // Check if collision is imminent
    bool collision_risk = (current_distance < safe_distance * 1.5) || 
                         (future_distance < safe_distance);
    
    if (collision_risk) {
        // Calculate avoidance vector
        double dx = vehicle_pos.x - obstacle_pos.x;
        double dy = vehicle_pos.y - obstacle_pos.y;
        double dist = std::sqrt(dx*dx + dy*dy);
        
        if (dist < 0.001) dist = 0.001;  // Prevent division by zero
        
        // Normalize and scale avoidance vector
        double scale = (safe_distance - dist) / dist;
        if (scale < 0) scale = 0;
        if (scale > 2) scale = 2;  // Limit maximum avoidance
        
        avoidance_vector.x = dx / dist * scale * 10.0;  // 10m/s max avoidance speed
        avoidance_vector.y = dy / dist * scale * 10.0;
        
        std::cout << "[DynamicAvoidance] Collision risk detected! "
                  << "Current distance: " << current_distance 
                  << "m, Future distance: " << future_distance << "m" << std::endl;
        std::cout << "[DynamicAvoidance] Avoidance vector: (" 
                  << avoidance_vector.x << ", " << avoidance_vector.y << ")" << std::endl;
        
        return true;  // Avoidance needed and initiated
    }
    
    // No avoidance needed - safe distance maintained
    avoidance_vector.x = 0;
    avoidance_vector.y = 0;
    return false;
}

/**
 * Simple dynamic avoidance for backward compatibility
 * Fixed logic: returns true when successfully avoiding (distance < safe_distance)
 */
bool SimpleDynamicAvoidance(const Point2D& uav_pos,
                           const Point2D& obstacle_pos,
                           double safe_distance) {
    double distance = uav_pos.distanceTo(obstacle_pos);
    
    if (distance < safe_distance) {
        // Too close - need to avoid
        std::cout << "[DynamicAvoidance] Avoiding obstacle! Distance: " 
                  << distance << "m < Safety: " << safe_distance << "m" << std::endl;
        return true;  // Successfully initiated avoidance
    }
    
    // Safe distance - no avoidance needed
    return false;
}
