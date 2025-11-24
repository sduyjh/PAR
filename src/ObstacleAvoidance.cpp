#include "ObstacleAvoidance.h"
#include <iostream>
#include <algorithm>
#include <fstream>
#include <sstream>

// ===================== 障碍物实现 =====================

Obstacle::Obstacle() : id(-1), type(ObstacleType::STATIC), 
                      shape(ObstacleShape::CIRCLE), radius(10),
                      width(20), height(20), velocity_x(0), velocity_y(0),
                      start_time(0), end_time(std::numeric_limits<double>::max()),
                      threat_level(0.5) {
}

bool Obstacle::ContainsPoint(const Point2D& point, double safety_margin) const {
    double margin = safety_margin;
    
    switch (shape) {
        case ObstacleShape::CIRCLE:
            return center.distanceTo(point) <= (radius + margin);
            
        case ObstacleShape::RECTANGLE: {
            double half_w = (width + margin * 2) / 2;
            double half_h = (height + margin * 2) / 2;
            return abs(point.x - center.x) <= half_w && 
                   abs(point.y - center.y) <= half_h;
        }
        
        case ObstacleShape::POLYGON: {
            // 射线法判断点是否在多边形内
            if (vertices.size() < 3) return false;
            
            int crossings = 0;
            for (size_t i = 0; i < vertices.size(); i++) {
                size_t j = (i + 1) % vertices.size();
                if ((vertices[i].y <= point.y && vertices[j].y > point.y) ||
                    (vertices[i].y > point.y && vertices[j].y <= point.y)) {
                    double x_intersection = vertices[i].x + 
                        (point.y - vertices[i].y) / (vertices[j].y - vertices[i].y) * 
                        (vertices[j].x - vertices[i].x);
                    if (point.x < x_intersection) {
                        crossings++;
                    }
                }
            }
            return (crossings % 2) == 1;
        }
        
        case ObstacleShape::ELLIPSE: {
            // 简化为圆形处理
            double max_radius = std::max(width, height) / 2 + margin;
            return center.distanceTo(point) <= max_radius;
        }
        
        default:
            return false;
    }
}

Point3D Obstacle::PredictPosition(double time) const {
    if (type == ObstacleType::DYNAMIC) {
        return Point3D(center.x + velocity_x * time,
                      center.y + velocity_y * time,
                      center.z);
    }
    return center;
}

void Obstacle::GetBoundingBox(Point2D& min_pt, Point2D& max_pt) const {
    switch (shape) {
        case ObstacleShape::CIRCLE:
            min_pt = Point2D(center.x - radius, center.y - radius);
            max_pt = Point2D(center.x + radius, center.y + radius);
            break;
            
        case ObstacleShape::RECTANGLE:
            min_pt = Point2D(center.x - width/2, center.y - height/2);
            max_pt = Point2D(center.x + width/2, center.y + height/2);
            break;
            
        case ObstacleShape::POLYGON:
            if (!vertices.empty()) {
                min_pt = Point2D(vertices[0].x, vertices[0].y);
                max_pt = min_pt;
                for (const auto& v : vertices) {
                    min_pt.x = std::min(min_pt.x, v.x);
                    min_pt.y = std::min(min_pt.y, v.y);
                    max_pt.x = std::max(max_pt.x, v.x);
                    max_pt.y = std::max(max_pt.y, v.y);
                }
            }
            break;
            
        default:
            min_pt = Point2D(center.x - width/2, center.y - height/2);
            max_pt = Point2D(center.x + width/2, center.y + height/2);
    }
}

double Obstacle::DistanceToPoint(const Point2D& point) const {
    switch (shape) {
        case ObstacleShape::CIRCLE:
            return std::max(0.0, center.distanceTo(point) - radius);
            
        case ObstacleShape::RECTANGLE: {
            // 计算到矩形的最短距离
            double dx = std::max(0.0, std::max(center.x - width/2 - point.x, 
                                              point.x - (center.x + width/2)));
            double dy = std::max(0.0, std::max(center.y - height/2 - point.y, 
                                              point.y - (center.y + height/2)));
            return sqrt(dx * dx + dy * dy);
        }
        
        default:
            return center.distanceTo(point);
    }
}

// ===================== 障碍物检测器实现 =====================

ObstacleDetector::ObstacleDetector() 
    : detection_range_(1000.0), prediction_horizon_(60.0),
      update_interval_(1.0), detection_enabled_(true) {
}

ObstacleDetector::~ObstacleDetector() {
    detection_enabled_ = false;
}

void ObstacleDetector::Initialize(double detection_range, double prediction_horizon) {
    detection_range_ = detection_range;
    prediction_horizon_ = prediction_horizon;
}

void ObstacleDetector::AddStaticObstacle(const Obstacle& obstacle) {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);
    static_obstacles_.push_back(obstacle);
    std::cout << "[Detector] 添加静态障碍物 #" << obstacle.id 
              << " 位置: (" << obstacle.center.x << ", " << obstacle.center.y << ")" << std::endl;
}

void ObstacleDetector::AddDynamicObstacle(const Obstacle& obstacle) {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);
    dynamic_obstacles_.push_back(obstacle);
    std::cout << "[Detector] 添加动态障碍物 #" << obstacle.id 
              << " 速度: (" << obstacle.velocity_x << ", " << obstacle.velocity_y << ")" << std::endl;
}

void ObstacleDetector::RemoveObstacle(int obstacle_id) {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);
    
    auto it = std::remove_if(static_obstacles_.begin(), static_obstacles_.end(),
                            [obstacle_id](const Obstacle& o) { return o.id == obstacle_id; });
    static_obstacles_.erase(it, static_obstacles_.end());
    
    it = std::remove_if(dynamic_obstacles_.begin(), dynamic_obstacles_.end(),
                        [obstacle_id](const Obstacle& o) { return o.id == obstacle_id; });
    dynamic_obstacles_.erase(it, dynamic_obstacles_.end());
}

std::vector<Obstacle> ObstacleDetector::DetectObstacles(const Point2D& position, double range) const {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(obstacles_mutex_));
    
    double detection_range = (range > 0) ? range : detection_range_;
    std::vector<Obstacle> detected;
    
    // 检测静态障碍物
    for (const auto& obstacle : static_obstacles_) {
        if (obstacle.center.distanceTo(position) <= detection_range) {
            detected.push_back(obstacle);
        }
    }
    
    // 检测动态障碍物
    for (const auto& obstacle : dynamic_obstacles_) {
        if (obstacle.center.distanceTo(position) <= detection_range) {
            detected.push_back(obstacle);
        }
    }
    
    return detected;
}

void ObstacleDetector::PredictDynamicObstacles(double time_horizon) {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);
    predicted_obstacles_.clear();
    
    double time_step = 1.0;  // 1秒步长
    
    for (double t = 0; t <= time_horizon; t += time_step) {
        std::vector<Obstacle> predicted;
        
        for (auto& obstacle : dynamic_obstacles_) {
            Obstacle pred_obstacle = obstacle;
            pred_obstacle.center = obstacle.PredictPosition(t);
            predicted.push_back(pred_obstacle);
        }
        
        predicted_obstacles_[static_cast<int>(t)] = predicted;
    }
}

bool ObstacleDetector::CheckPathCollision(const std::vector<Point2D>& path,
                                         double vehicle_radius,
                                         double start_time,
                                         double speed) const {
    if (path.empty()) return false;
    
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(obstacles_mutex_));
    
    double current_time = start_time;
    double total_distance = 0;
    
    for (size_t i = 0; i < path.size(); i++) {
        // 检查静态障碍物
        for (const auto& obstacle : static_obstacles_) {
            if (obstacle.ContainsPoint(path[i], vehicle_radius)) {
                return true;
            }
        }
        
        // 计算到达此点的时间
        if (i > 0) {
            double segment_dist = path[i].distanceTo(path[i-1]);
            total_distance += segment_dist;
            current_time = start_time + total_distance / speed;
        }
        
        // 检查动态障碍物
        for (const auto& obstacle : dynamic_obstacles_) {
            Point3D predicted_pos = obstacle.PredictPosition(current_time);
            if (predicted_pos.distanceTo(path[i]) <= vehicle_radius + obstacle.radius) {
                return true;
            }
        }
    }
    
    return false;
}

double ObstacleDetector::AssessThreatLevel(const Point2D& position, 
                                          double heading, double speed) const {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(obstacles_mutex_));
    
    double max_threat = 0;
    double look_ahead_time = 10.0;  // 预测10秒
    
    // 预测车辆未来位置
    Point2D future_pos(position.x + speed * look_ahead_time * cos(heading),
                      position.y + speed * look_ahead_time * sin(heading));
    
    // 评估所有障碍物的威胁
    for (const auto& obstacle : static_obstacles_) {
        double distance = obstacle.DistanceToPoint(position);
        double threat = obstacle.threat_level / (1 + distance / 100);
        max_threat = std::max(max_threat, threat);
    }
    
    for (const auto& obstacle : dynamic_obstacles_) {
        Point3D pred_pos = obstacle.PredictPosition(look_ahead_time);
        double distance = pred_pos.distanceTo(future_pos);
        double threat = obstacle.threat_level / (1 + distance / 100);
        
        // 考虑相对速度
        double rel_speed = sqrt(pow(obstacle.velocity_x, 2) + pow(obstacle.velocity_y, 2));
        threat *= (1 + rel_speed / 50);
        
        max_threat = std::max(max_threat, threat);
    }
    
    return std::min(1.0, max_threat);
}

void ObstacleDetector::ClearObstacles() {
    std::lock_guard<std::mutex> lock(obstacles_mutex_);
    static_obstacles_.clear();
    dynamic_obstacles_.clear();
    predicted_obstacles_.clear();
}

bool ObstacleDetector::LoadObstaclesFromFile(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "[Detector] 无法打开障碍物文件: " << filename << std::endl;
        return false;
    }
    
    std::string line;
    int loaded_count = 0;
    
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;
        
        std::istringstream iss(line);
        std::string type_str, shape_str;
        Obstacle obstacle;
        
        iss >> obstacle.id >> type_str >> shape_str
            >> obstacle.center.x >> obstacle.center.y >> obstacle.center.z;
        
        // 解析类型
        if (type_str == "static") obstacle.type = ObstacleType::STATIC;
        else if (type_str == "dynamic") obstacle.type = ObstacleType::DYNAMIC;
        else if (type_str == "temporary") obstacle.type = ObstacleType::TEMPORARY;
        else continue;
        
        // 解析形状
        if (shape_str == "circle") {
            obstacle.shape = ObstacleShape::CIRCLE;
            iss >> obstacle.radius;
        } else if (shape_str == "rectangle") {
            obstacle.shape = ObstacleShape::RECTANGLE;
            iss >> obstacle.width >> obstacle.height;
        }
        
        // 如果是动态障碍物，读取速度
        if (obstacle.type == ObstacleType::DYNAMIC) {
            iss >> obstacle.velocity_x >> obstacle.velocity_y;
        }
        
        // 添加障碍物
        if (obstacle.type == ObstacleType::DYNAMIC) {
            AddDynamicObstacle(obstacle);
        } else {
            AddStaticObstacle(obstacle);
        }
        
        loaded_count++;
    }
    
    file.close();
    std::cout << "[Detector] 从文件加载了 " << loaded_count << " 个障碍物" << std::endl;
    return true;
}
