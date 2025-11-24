#include "DynamicTaskManager.h"
#include <iostream>
#include <algorithm>
#include <cmath>

// ===================== 冲突检测器实现 =====================

ConflictDetector::ConflictDetector() 
    : safety_distance_(50.0), time_horizon_(600.0) {
}

ConflictDetector::~ConflictDetector() {
}

std::vector<ConflictDetector::Conflict> ConflictDetector::DetectConflicts(
    const std::map<int, VehicleState>& vehicles,
    const std::map<int, DynamicTask>& tasks) {
    
    std::vector<Conflict> conflicts;
    
    // 检测路径碰撞
    for (auto it1 = vehicles.begin(); it1 != vehicles.end(); ++it1) {
        auto it2 = it1;
        ++it2;
        for (; it2 != vehicles.end(); ++it2) {
            // 预测碰撞时间
            double collision_time = PredictCollisionTime(it1->second, it2->second);
            
            if (collision_time > 0 && collision_time < time_horizon_) {
                Conflict conflict;
                conflict.type = ConflictType::PATH_COLLISION;
                conflict.involved_vehicles = {it1->first, it2->first};
                conflict.conflict_time = collision_time;
                conflict.severity = 1.0 - collision_time / time_horizon_; // 越近越严重
                conflict.description = "车辆 #" + std::to_string(it1->first) + 
                                     " 和 #" + std::to_string(it2->first) + 
                                     " 将在 " + std::to_string(collision_time) + "秒后碰撞";
                conflicts.push_back(conflict);
            }
        }
    }
    
    // 检测任务重叠
    std::map<int, std::vector<int>> task_assignments;
    for (const auto& task : tasks) {
        if (task.second.assigned_vehicle >= 0) {
            task_assignments[task.first].push_back(task.second.assigned_vehicle);
        }
    }
    
    for (const auto& assignment : task_assignments) {
        if (assignment.second.size() > 1) {
            Conflict conflict;
            conflict.type = ConflictType::TASK_OVERLAP;
            conflict.involved_vehicles = assignment.second;
            conflict.involved_tasks = {assignment.first};
            conflict.severity = 0.8;
            conflict.description = "任务 #" + std::to_string(assignment.first) + 
                                 " 被多个车辆认领";
            conflicts.push_back(conflict);
        }
    }
    
    // 检测能量不足
    for (const auto& vehicle : vehicles) {
        if (vehicle.second.GetSOC() < 0.1) {
            Conflict conflict;
            conflict.type = ConflictType::ENERGY_SHORTAGE;
            conflict.involved_vehicles = {vehicle.first};
            conflict.severity = 0.9;
            conflict.description = "车辆 #" + std::to_string(vehicle.first) + 
                                 " 能量严重不足 (SOC: " + 
                                 std::to_string(vehicle.second.GetSOC() * 100) + "%)";
            conflicts.push_back(conflict);
        }
    }
    
    return conflicts;
}

ConflictDetector::Resolution ConflictDetector::ResolveConflicts(
    const std::vector<Conflict>& conflicts,
    std::map<int, VehicleState>& vehicles,
    std::map<int, DynamicTask>& tasks) {
    
    Resolution resolution;
    resolution.cost = 0;
    
    // 按严重程度排序处理
    std::vector<Conflict> sorted_conflicts = conflicts;
    std::sort(sorted_conflicts.begin(), sorted_conflicts.end(),
              [](const Conflict& a, const Conflict& b) {
                  return a.severity > b.severity;
              });
    
    for (const auto& conflict : sorted_conflicts) {
        switch (conflict.type) {
            case ConflictType::PATH_COLLISION: {
                // 调整路径避免碰撞
                if (conflict.involved_vehicles.size() >= 2) {
                    int v1 = conflict.involved_vehicles[0];
                    int v2 = conflict.involved_vehicles[1];
                    
                    // 让优先级低的车辆等待或绕行
                    auto& vehicle1 = vehicles[v1];
                    auto adjusted_path = AdjustPathToAvoidConflict(vehicle1.planned_path, conflict);
                    
                    resolution.path_adjustments.push_back({v1, adjusted_path});
                    resolution.cost += 100; // 路径调整成本
                }
                break;
            }
            
            case ConflictType::TASK_OVERLAP: {
                // 重新分配任务
                if (!conflict.involved_tasks.empty()) {
                    int task_id = conflict.involved_tasks[0];
                    
                    // 选择最合适的车辆
                    int best_vehicle = -1;
                    double best_score = std::numeric_limits<double>::max();
                    
                    for (int vid : conflict.involved_vehicles) {
                        auto& vehicle = vehicles[vid];
                        double score = vehicle.task_queue.size() * 100 + 
                                     (1.0 - vehicle.GetSOC()) * 200;
                        if (score < best_score) {
                            best_score = score;
                            best_vehicle = vid;
                        }
                    }
                    
                    if (best_vehicle >= 0) {
                        resolution.task_reassignments.push_back({task_id, best_vehicle});
                        resolution.cost += 50;
                    }
                }
                break;
            }
            
            case ConflictType::ENERGY_SHORTAGE: {
                // 紧急充电或取消任务
                if (!conflict.involved_vehicles.empty()) {
                    int vid = conflict.involved_vehicles[0];
                    auto& vehicle = vehicles[vid];
                    
                    // 取消非紧急任务
                    for (int task_id : vehicle.task_queue) {
                        auto task_it = tasks.find(task_id);
                        if (task_it != tasks.end() && 
                            task_it->second.priority < TaskPriority::HIGH) {
                            resolution.delayed_tasks.push_back(task_id);
                        }
                    }
                    
                    resolution.cost += 200; // 能量不足成本高
                }
                break;
            }
            
            default:
                break;
        }
    }
    
    return resolution;
}

double ConflictDetector::PredictCollisionTime(const VehicleState& v1, const VehicleState& v2) {
    // 简化的碰撞预测
    double distance = sqrt(pow(v1.current_location.x - v2.current_location.x, 2) +
                          pow(v1.current_location.y - v2.current_location.y, 2));
    
    if (distance < safety_distance_) {
        return 0; // 已经在碰撞范围内
    }
    
    // 检查是否在相向运动
    double dx1 = v1.target_location.x - v1.current_location.x;
    double dy1 = v1.target_location.y - v1.current_location.y;
    double dx2 = v2.target_location.x - v2.current_location.x;
    double dy2 = v2.target_location.y - v2.current_location.y;
    
    // 计算相对速度
    double relative_speed = sqrt(pow(dx1 - dx2, 2) + pow(dy1 - dy2, 2)) / distance;
    
    if (relative_speed > 0) {
        return (distance - safety_distance_) / relative_speed;
    }
    
    return -1; // 不会碰撞
}

bool ConflictDetector::WillCollide(const std::vector<Location>& path1, double start_time1,
                                   const std::vector<Location>& path2, double start_time2,
                                   double safety_dist) {
    // 检查两条路径是否会发生碰撞
    double time_step = 1.0; // 1秒步长
    double max_time = std::max(path1.size() * 10.0, path2.size() * 10.0);
    
    for (double t = 0; t < max_time; t += time_step) {
        // 插值获取当前位置
        double t1 = t - start_time1;
        double t2 = t - start_time2;
        
        if (t1 >= 0 && t2 >= 0) {
            // 简化：假设匀速运动
            size_t idx1 = std::min(static_cast<size_t>(t1 / 10.0), path1.size() - 1);
            size_t idx2 = std::min(static_cast<size_t>(t2 / 10.0), path2.size() - 1);
            
            double dist = sqrt(pow(path1[idx1].x - path2[idx2].x, 2) +
                             pow(path1[idx1].y - path2[idx2].y, 2));
            
            if (dist < safety_dist) {
                return true;
            }
        }
    }
    
    return false;
}

bool ConflictDetector::CheckPathIntersection(const std::vector<Location>& path1,
                                            const std::vector<Location>& path2,
                                            double& intersection_time) {
    // 检查路径交叉点
    for (size_t i = 0; i < path1.size() - 1; i++) {
        for (size_t j = 0; j < path2.size() - 1; j++) {
            // 线段相交检测
            Location p1 = path1[i];
            Location p2 = path1[i + 1];
            Location p3 = path2[j];
            Location p4 = path2[j + 1];
            
            double denominator = (p1.x - p2.x) * (p3.y - p4.y) - 
                               (p1.y - p2.y) * (p3.x - p4.x);
            
            if (abs(denominator) > 0.001) { // 不平行
                double t = ((p1.x - p3.x) * (p3.y - p4.y) - 
                           (p1.y - p3.y) * (p3.x - p4.x)) / denominator;
                double u = -((p1.x - p2.x) * (p1.y - p3.y) - 
                            (p1.y - p2.y) * (p1.x - p3.x)) / denominator;
                
                if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {
                    intersection_time = i * 10.0 + t * 10.0; // 假设每段10秒
                    return true;
                }
            }
        }
    }
    
    return false;
}

double ConflictDetector::CalculateConflictSeverity(const Conflict& conflict) {
    double severity = 0.5; // 基础严重度
    
    switch (conflict.type) {
        case ConflictType::PATH_COLLISION:
            severity = 1.0; // 碰撞最严重
            break;
        case ConflictType::ENERGY_SHORTAGE:
            severity = 0.9; // 能量不足很严重
            break;
        case ConflictType::TASK_OVERLAP:
            severity = 0.6; // 任务重叠中等
            break;
        case ConflictType::TIME_CONFLICT:
            severity = 0.4; // 时间冲突较轻
            break;
        case ConflictType::RESOURCE_CONFLICT:
            severity = 0.5;
            break;
    }
    
    // 根据涉及的车辆数量调整
    severity += conflict.involved_vehicles.size() * 0.1;
    
    return std::min(1.0, severity);
}

std::vector<Location> ConflictDetector::AdjustPathToAvoidConflict(
    const std::vector<Location>& original,
    const Conflict& conflict) {
    
    std::vector<Location> adjusted = original;
    
    if (adjusted.empty()) return adjusted;
    
    // 简单的避让策略：偏移路径
    double offset_x = 30.0; // 30米偏移
    double offset_y = 30.0;
    
    // 在冲突点附近添加绕行点
    size_t conflict_idx = adjusted.size() / 2; // 假设中间位置
    
    if (conflict_idx < adjusted.size()) {
        // 插入绕行点
        Location detour;
        detour.x = adjusted[conflict_idx].x + offset_x;
        detour.y = adjusted[conflict_idx].y + offset_y;
        adjusted.insert(adjusted.begin() + conflict_idx, detour);
    }
    
    return adjusted;
}
