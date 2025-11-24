#include "ObstacleAvoidance.h"
#include <iostream>
#include <queue>
#include <unordered_set>
#include <unordered_map>

// ===================== A* 路径搜索实现 =====================

AStarPathFinder::AStarPathFinder() : grid_resolution_(5.0) {
}

void AStarPathFinder::InitializeMap(const Point2D& min_bound, const Point2D& max_bound,
                                   double resolution) {
    map_min_ = min_bound;
    map_max_ = max_bound;
    grid_resolution_ = resolution;
    
    int width = static_cast<int>((map_max_.x - map_min_.x) / grid_resolution_) + 1;
    int height = static_cast<int>((map_max_.y - map_min_.y) / grid_resolution_) + 1;
    
    obstacle_map_.resize(height, std::vector<bool>(width, false));
    
    std::cout << "[A*] 地图初始化: " << width << "x" << height 
              << " 网格, 分辨率: " << grid_resolution_ << "米" << std::endl;
}

std::pair<int, int> AStarPathFinder::PointToGrid(const Point2D& point) const {
    int i = static_cast<int>((point.y - map_min_.y) / grid_resolution_);
    int j = static_cast<int>((point.x - map_min_.x) / grid_resolution_);
    
    // 边界检查
    i = std::max(0, std::min(i, static_cast<int>(obstacle_map_.size()) - 1));
    j = std::max(0, std::min(j, static_cast<int>(obstacle_map_[0].size()) - 1));
    
    return {i, j};
}

Point2D AStarPathFinder::GridToPoint(int i, int j) const {
    double x = map_min_.x + j * grid_resolution_;
    double y = map_min_.y + i * grid_resolution_;
    return Point2D(x, y);
}

void AStarPathFinder::UpdateObstacleMap(const std::vector<Obstacle>& obstacles,
                                       double safety_margin) {
    // 清空障碍物地图
    for (auto& row : obstacle_map_) {
        std::fill(row.begin(), row.end(), false);
    }
    
    // 标记障碍物占据的网格
    for (const auto& obstacle : obstacles) {
        Point2D min_pt, max_pt;
        obstacle.GetBoundingBox(min_pt, max_pt);
        
        // 扩展边界框以包含安全边距
        min_pt.x -= safety_margin;
        min_pt.y -= safety_margin;
        max_pt.x += safety_margin;
        max_pt.y += safety_margin;
        
        auto [min_i, min_j] = PointToGrid(min_pt);
        auto [max_i, max_j] = PointToGrid(max_pt);
        
        for (int i = min_i; i <= max_i; i++) {
            for (int j = min_j; j <= max_j; j++) {
                if (i >= 0 && i < obstacle_map_.size() &&
                    j >= 0 && j < obstacle_map_[0].size()) {
                    
                    Point2D grid_point = GridToPoint(i, j);
                    if (obstacle.ContainsPoint(grid_point, safety_margin)) {
                        obstacle_map_[i][j] = true;
                    }
                }
            }
        }
    }
}

std::vector<Point2D> AStarPathFinder::GetNeighbors(const Point2D& point) const {
    std::vector<Point2D> neighbors;
    auto [i, j] = PointToGrid(point);
    
    // 8方向邻居
    int di[] = {-1, -1, -1, 0, 0, 1, 1, 1};
    int dj[] = {-1, 0, 1, -1, 1, -1, 0, 1};
    
    for (int k = 0; k < 8; k++) {
        int ni = i + di[k];
        int nj = j + dj[k];
        
        if (ni >= 0 && ni < obstacle_map_.size() &&
            nj >= 0 && nj < obstacle_map_[0].size() &&
            !obstacle_map_[ni][nj]) {
            
            neighbors.push_back(GridToPoint(ni, nj));
        }
    }
    
    return neighbors;
}

double AStarPathFinder::Heuristic(const Point2D& a, const Point2D& b) const {
    // 使用欧几里得距离作为启发式
    return a.distanceTo(b);
}

std::vector<Point2D> AStarPathFinder::FindPath(const Point2D& start, const Point2D& goal,
                                              const std::vector<Obstacle>& obstacles,
                                              double vehicle_radius) {
    // 更新障碍物地图
    UpdateObstacleMap(obstacles, vehicle_radius);
    
    // 检查起点和终点是否可达
    auto [start_i, start_j] = PointToGrid(start);
    auto [goal_i, goal_j] = PointToGrid(goal);
    
    if (obstacle_map_[start_i][start_j] || obstacle_map_[goal_i][goal_j]) {
        std::cerr << "[A*] 起点或终点被障碍物占据" << std::endl;
        return {};
    }
    
    // A*搜索
    struct NodeCompare {
        bool operator()(const Node* a, const Node* b) const {
            return a->f_cost > b->f_cost;
        }
    };
    
    std::priority_queue<Node*, std::vector<Node*>, NodeCompare> open_set;
    std::unordered_map<std::string, Node*> all_nodes;
    std::unordered_set<std::string> closed_set;
    
    // 创建起始节点
    Node* start_node = new Node(start);
    start_node->g_cost = 0;
    start_node->h_cost = Heuristic(start, goal);
    start_node->f_cost = start_node->h_cost;
    
    std::string start_key = std::to_string(start_i) + "," + std::to_string(start_j);
    all_nodes[start_key] = start_node;
    open_set.push(start_node);
    
    Node* goal_node = nullptr;
    
    while (!open_set.empty()) {
        Node* current = open_set.top();
        open_set.pop();
        
        auto [curr_i, curr_j] = PointToGrid(current->position);
        std::string current_key = std::to_string(curr_i) + "," + std::to_string(curr_j);
        
        if (closed_set.count(current_key) > 0) {
            continue;
        }
        closed_set.insert(current_key);
        
        // 检查是否到达目标
        if (current->position.distanceTo(goal) < grid_resolution_) {
            goal_node = current;
            break;
        }
        
        // 探索邻居
        for (const Point2D& neighbor_pos : GetNeighbors(current->position)) {
            auto [n_i, n_j] = PointToGrid(neighbor_pos);
            std::string neighbor_key = std::to_string(n_i) + "," + std::to_string(n_j);
            
            if (closed_set.count(neighbor_key) > 0) {
                continue;
            }
            
            double tentative_g = current->g_cost + current->position.distanceTo(neighbor_pos);
            
            Node* neighbor = nullptr;
            if (all_nodes.count(neighbor_key) > 0) {
                neighbor = all_nodes[neighbor_key];
                if (tentative_g >= neighbor->g_cost) {
                    continue;
                }
            } else {
                neighbor = new Node(neighbor_pos);
                all_nodes[neighbor_key] = neighbor;
            }
            
            neighbor->parent = current;
            neighbor->g_cost = tentative_g;
            neighbor->h_cost = Heuristic(neighbor_pos, goal);
            neighbor->f_cost = neighbor->g_cost + neighbor->h_cost;
            
            open_set.push(neighbor);
        }
    }
    
    // 重建路径
    std::vector<Point2D> path;
    
    if (goal_node != nullptr) {
        Node* current = goal_node;
        while (current != nullptr) {
            path.push_back(current->position);
            current = current->parent;
        }
        std::reverse(path.begin(), path.end());
        
        std::cout << "[A*] 找到路径，长度: " << path.size() << " 个节点" << std::endl;
    } else {
        std::cout << "[A*] 未找到可行路径" << std::endl;
    }
    
    // 清理内存
    for (auto& pair : all_nodes) {
        delete pair.second;
    }
    
    return path;
}

std::vector<Point2D> AStarPathFinder::SmoothPath(const std::vector<Point2D>& path) {
    if (path.size() <= 2) return path;
    
    std::vector<Point2D> smoothed;
    smoothed.push_back(path[0]);
    
    size_t i = 0;
    while (i < path.size() - 1) {
        size_t j = path.size() - 1;
        
        // 找到最远的可直达点
        while (j > i + 1) {
            bool clear = true;
            
            // 检查从i到j的直线是否清晰
            int num_checks = static_cast<int>(path[i].distanceTo(path[j]) / grid_resolution_);
            for (int k = 1; k < num_checks; k++) {
                double t = static_cast<double>(k) / num_checks;
                Point2D check_point(
                    path[i].x + t * (path[j].x - path[i].x),
                    path[i].y + t * (path[j].y - path[i].y)
                );
                
                auto [ci, cj] = PointToGrid(check_point);
                if (obstacle_map_[ci][cj]) {
                    clear = false;
                    break;
                }
            }
            
            if (clear) {
                smoothed.push_back(path[j]);
                i = j;
                break;
            }
            
            j--;
        }
        
        if (j == i + 1) {
            smoothed.push_back(path[i + 1]);
            i++;
        }
    }
    
    std::cout << "[A*] 路径平滑: " << path.size() << " -> " << smoothed.size() << " 个节点" << std::endl;
    return smoothed;
}

bool AStarPathFinder::IsPathClear(const Point2D& start, const Point2D& end,
                                 const std::vector<Obstacle>& obstacles,
                                 double vehicle_radius) const {
    double distance = start.distanceTo(end);
    int num_checks = static_cast<int>(distance / grid_resolution_) + 1;
    
    for (int i = 0; i <= num_checks; i++) {
        double t = static_cast<double>(i) / num_checks;
        Point2D check_point(
            start.x + t * (end.x - start.x),
            start.y + t * (end.y - start.y)
        );
        
        for (const auto& obstacle : obstacles) {
            if (obstacle.ContainsPoint(check_point, vehicle_radius)) {
                return false;
            }
        }
    }
    
    return true;
}
