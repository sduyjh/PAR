#include "EnergyModel.h"
#include <algorithm>
#include <sstream>

// ===================== 电量监控器实现 =====================

EnergyMonitor::EnergyMonitor() 
    : total_energy_consumed(0), total_charging_time(0), last_update_time(0) {
}

EnergyMonitor::~EnergyMonitor() {
}

void EnergyMonitor::RegisterUAV(int id, UAVEnergyModel* model) {
    uav_models[id] = model;
}

void EnergyMonitor::RegisterUGV(int id, UGVEnergyModel* model) {
    ugv_models[id] = model;
}

void EnergyMonitor::UpdateStatus(double current_time) {
    double dt = current_time - last_update_time;
    last_update_time = current_time;
    
    // 检查电池水平
    CheckBatteryLevels();
    
    // 生成警报
    GenerateAlerts();
}

std::vector<int> EnergyMonitor::GetLowBatteryUAVs() const {
    std::vector<int> low_battery_uavs;
    
    for (const auto& pair : uav_models) {
        if (pair.second->GetBatteryStatus().GetSOC() < 0.3) {
            low_battery_uavs.push_back(pair.first);
        }
    }
    
    return low_battery_uavs;
}

std::vector<int> EnergyMonitor::GetCriticalBatteryUAVs() const {
    std::vector<int> critical_uavs;
    
    for (const auto& pair : uav_models) {
        if (pair.second->GetBatteryStatus().GetSOC() < 0.15) {
            critical_uavs.push_back(pair.first);
        }
    }
    
    return critical_uavs;
}

std::vector<EnergyMonitor::ChargingDecision> EnergyMonitor::GenerateChargingPlan() {
    std::vector<ChargingDecision> decisions;
    
    // 收集需要充电的车辆
    std::vector<std::pair<int, double>> charging_needs;
    
    // UAVs
    for (const auto& pair : uav_models) {
        double soc = pair.second->GetBatteryStatus().GetSOC();
        if (soc < 0.4) { // 40%以下考虑充电
            double priority = CalculateChargingPriority(pair.first, soc);
            charging_needs.push_back({pair.first, priority});
        }
    }
    
    // UGVs
    for (const auto& pair : ugv_models) {
        double soc = pair.second->GetBatteryStatus().GetSOC();
        if (soc < 0.3) { // 30%以下考虑充电
            double priority = CalculateChargingPriority(pair.first + 1000, soc); // UGV ID偏移
            charging_needs.push_back({pair.first + 1000, priority});
        }
    }
    
    // 按优先级排序
    std::sort(charging_needs.begin(), charging_needs.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    // 生成充电决策
    int station_id = 0;
    for (const auto& need : charging_needs) {
        ChargingDecision decision;
        decision.vehicle_id = need.first;
        decision.charging_station_id = station_id++ % 3; // 假设3个充电站
        decision.estimated_arrival_time = 60.0 * (station_id / 3); // 错开到达时间
        decision.priority = need.second;
        
        // 根据优先级选择充电模式
        if (need.second > 0.8) {
            decision.recommended_mode = ChargingMode::FAST_CHARGE;
            decision.required_charging_time = 600; // 10分钟快充
        } else if (need.second > 0.5) {
            decision.recommended_mode = ChargingMode::NORMAL_CHARGE;
            decision.required_charging_time = 1200; // 20分钟普通充电
        } else {
            decision.recommended_mode = ChargingMode::TRICKLE_CHARGE;
            decision.required_charging_time = 1800; // 30分钟涓流充电
        }
        
        decisions.push_back(decision);
    }
    
    return decisions;
}

std::vector<EnergyMonitor::PathAdjustment> EnergyMonitor::SuggestPathAdjustments() {
    std::vector<PathAdjustment> adjustments;
    
    // 检查每个UAV的能量状态
    for (const auto& pair : uav_models) {
        double soc = pair.second->GetBatteryStatus().GetSOC();
        
        if (soc < 0.25) { // 电量低于25%
            PathAdjustment adj;
            adj.vehicle_id = pair.first;
            
            // 找到最近的充电站
            Location charging_location = FindNearestChargingStation(pair.first);
            adj.adjusted_path.push_back(charging_location);
            
            // 估算节省的能量
            adj.energy_saving = pair.second->GetBatteryStatus().current_energy * 0.1;
            adj.reason = "低电量，建议立即返回充电";
            
            adjustments.push_back(adj);
        } else if (soc < 0.5 && pair.second->NeedsImmediateCharging()) {
            PathAdjustment adj;
            adj.vehicle_id = pair.first;
            adj.reason = "预测电量不足完成任务，建议缩短路径";
            adj.energy_saving = pair.second->GetBatteryStatus().current_energy * 0.2;
            
            adjustments.push_back(adj);
        }
    }
    
    return adjustments;
}

std::vector<EnergyMonitor::EnergyAlert> EnergyMonitor::GetActiveAlerts() const {
    return active_alerts;
}

double EnergyMonitor::GetFleetAverageSOC() const {
    double total_soc = 0;
    int count = 0;
    
    for (const auto& pair : uav_models) {
        total_soc += pair.second->GetBatteryStatus().GetSOC();
        count++;
    }
    
    for (const auto& pair : ugv_models) {
        total_soc += pair.second->GetBatteryStatus().GetSOC();
        count++;
    }
    
    return count > 0 ? total_soc / count : 0;
}

double EnergyMonitor::GetTotalEnergyConsumption() const {
    return total_energy_consumed;
}

double EnergyMonitor::GetTotalChargingTime() const {
    return total_charging_time;
}

void EnergyMonitor::CheckBatteryLevels() {
    active_alerts.clear();
    
    // 检查UAVs
    for (const auto& pair : uav_models) {
        double soc = pair.second->GetBatteryStatus().GetSOC();
        int id = pair.first;
        
        if (soc < 0.1) {
            EnergyAlert alert;
            alert.vehicle_id = id;
            alert.level = AlertLevel::EMERGENCY;
            alert.message = "紧急：UAV " + std::to_string(id) + " 电量严重不足（" + 
                          std::to_string(int(soc * 100)) + "%）";
            alert.time_to_critical = pair.second->PredictRemainingFlightTime(
                pair.second->GetBatteryStatus().current_energy, UAVFlightPhase::HOVER);
            active_alerts.push_back(alert);
        } else if (soc < 0.2) {
            EnergyAlert alert;
            alert.vehicle_id = id;
            alert.level = AlertLevel::CRITICAL;
            alert.message = "危急：UAV " + std::to_string(id) + " 需要立即充电（" + 
                          std::to_string(int(soc * 100)) + "%）";
            alert.time_to_critical = pair.second->PredictRemainingFlightTime(
                pair.second->GetBatteryStatus().current_energy, UAVFlightPhase::CRUISE) * 0.5;
            active_alerts.push_back(alert);
        } else if (soc < 0.3) {
            EnergyAlert alert;
            alert.vehicle_id = id;
            alert.level = AlertLevel::WARNING;
            alert.message = "警告：UAV " + std::to_string(id) + " 电量偏低（" + 
                          std::to_string(int(soc * 100)) + "%）";
            alert.time_to_critical = pair.second->PredictRemainingFlightTime(
                pair.second->GetBatteryStatus().current_energy, UAVFlightPhase::CRUISE);
            active_alerts.push_back(alert);
        }
    }
    
    // 检查UGVs
    for (const auto& pair : ugv_models) {
        double soc = pair.second->GetBatteryStatus().GetSOC();
        int id = pair.first;
        
        if (soc < 0.15) {
            EnergyAlert alert;
            alert.vehicle_id = id + 1000; // UGV ID偏移
            alert.level = AlertLevel::CRITICAL;
            alert.message = "危急：UGV " + std::to_string(id) + " 电量不足（" + 
                          std::to_string(int(soc * 100)) + "%）";
            alert.time_to_critical = soc * 3600; // 简化计算
            active_alerts.push_back(alert);
        } else if (soc < 0.3) {
            EnergyAlert alert;
            alert.vehicle_id = id + 1000;
            alert.level = AlertLevel::WARNING;
            alert.message = "警告：UGV " + std::to_string(id) + " 需要充电（" + 
                          std::to_string(int(soc * 100)) + "%）";
            alert.time_to_critical = soc * 7200;
            active_alerts.push_back(alert);
        }
    }
}

void EnergyMonitor::GenerateAlerts() {
    // 额外的警报生成逻辑
    
    // 检查整体舰队状态
    double avg_soc = GetFleetAverageSOC();
    if (avg_soc < 0.3) {
        EnergyAlert alert;
        alert.vehicle_id = -1; // 系统级警报
        alert.level = AlertLevel::WARNING;
        alert.message = "系统警告：舰队平均电量偏低（" + 
                      std::to_string(int(avg_soc * 100)) + "%）";
        alert.time_to_critical = 0;
        active_alerts.push_back(alert);
    }
}

double EnergyMonitor::CalculateChargingPriority(int vehicle_id, double soc) {
    // 计算充电优先级（0-1，越高越优先）
    double base_priority = (1.0 - soc); // SOC越低优先级越高
    
    // 任务重要性调整（简化）
    double task_factor = 1.0;
    if (vehicle_id < 100) { // 假设ID小的任务更重要
        task_factor = 1.2;
    }
    
    // 紧急程度调整
    double urgency_factor = 1.0;
    if (soc < 0.1) {
        urgency_factor = 2.0;
    } else if (soc < 0.2) {
        urgency_factor = 1.5;
    }
    
    return std::min(1.0, base_priority * task_factor * urgency_factor);
}

Location EnergyMonitor::FindNearestChargingStation(int vehicle_id) {
    // 简化实现：返回原点作为充电站
    Location depot;
    depot.x = 0;
    depot.y = 0;
    return depot;
}

// ===================== 充电站管理器实现 =====================

ChargingStationManager::ChargingStationManager() {
}

ChargingStationManager::~ChargingStationManager() {
}

void ChargingStationManager::AddChargingStation(const ChargingStation& station) {
    stations[station.id] = station;
}

void ChargingStationManager::UpdateStationStatus(int station_id, bool available, int occupancy) {
    if (stations.find(station_id) != stations.end()) {
        stations[station_id].is_available = available;
        stations[station_id].current_occupancy = occupancy;
    }
}

std::vector<ChargingStationManager::ChargingStation> 
ChargingStationManager::GetAvailableStations() const {
    std::vector<ChargingStation> available;
    
    for (const auto& pair : stations) {
        if (pair.second.is_available && 
            pair.second.current_occupancy < pair.second.max_capacity) {
            available.push_back(pair.second);
        }
    }
    
    return available;
}

ChargingStationManager::ChargingStation* 
ChargingStationManager::FindNearestAvailable(const Location& from) {
    ChargingStation* nearest = nullptr;
    double min_distance = std::numeric_limits<double>::max();
    
    for (auto& pair : stations) {
        if (pair.second.is_available && 
            pair.second.current_occupancy < pair.second.max_capacity) {
            double dist = CalculateDistance(from, pair.second.location);
            if (dist < min_distance) {
                min_distance = dist;
                nearest = &pair.second;
            }
        }
    }
    
    return nearest;
}

double ChargingStationManager::EstimateWaitTime(int station_id) const {
    auto it = stations.find(station_id);
    if (it == stations.end()) return 0;
    
    const ChargingStation& station = it->second;
    if (station.current_occupancy >= station.max_capacity) {
        // 站点满了，估算等待时间
        auto res_it = reservations.find(station_id);
        if (res_it != reservations.end() && !res_it->second.empty()) {
            // 假设平均充电时间20分钟
            return res_it->second.size() * 1200.0;
        }
        return 1200.0; // 默认20分钟
    }
    
    return 0; // 立即可用
}

bool ChargingStationManager::ReserveStation(int station_id, int vehicle_id, double arrival_time) {
    if (stations.find(station_id) == stations.end()) return false;
    
    reservations[station_id].push_back({vehicle_id, arrival_time});
    return true;
}

void ChargingStationManager::ReleaseStation(int station_id, int vehicle_id) {
    auto it = reservations.find(station_id);
    if (it != reservations.end()) {
        auto& res_list = it->second;
        res_list.erase(
            std::remove_if(res_list.begin(), res_list.end(),
                          [vehicle_id](const auto& p) { return p.first == vehicle_id; }),
            res_list.end()
        );
    }
    
    // 更新站点占用状态
    if (stations.find(station_id) != stations.end()) {
        stations[station_id].current_occupancy = 
            std::max(0, stations[station_id].current_occupancy - 1);
    }
}

std::map<int, int> ChargingStationManager::OptimizeStationAssignments(
    const std::vector<int>& vehicles_needing_charge) {
    
    std::map<int, int> assignments; // vehicle_id -> station_id
    
    // 简化算法：就近分配
    for (int vehicle_id : vehicles_needing_charge) {
        double min_total_time = std::numeric_limits<double>::max();
        int best_station = -1;
        
        for (const auto& pair : stations) {
            if (!pair.second.is_available) continue;
            
            // 计算总时间 = 行驶时间 + 等待时间
            double travel_time = 100.0; // 简化：假设固定行驶时间
            double wait_time = EstimateWaitTime(pair.first);
            double total_time = travel_time + wait_time;
            
            if (total_time < min_total_time) {
                min_total_time = total_time;
                best_station = pair.first;
            }
        }
        
        if (best_station >= 0) {
            assignments[vehicle_id] = best_station;
            stations[best_station].current_occupancy++;
        }
    }
    
    return assignments;
}

double ChargingStationManager::CalculateDistance(const Location& a, const Location& b) {
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return sqrt(dx * dx + dy * dy);
}

// ===================== 能量优化器实现 =====================

EnergyOptimizer::EnergyOptimizer() {
    station_manager = new ChargingStationManager();
}

EnergyOptimizer::~EnergyOptimizer() {
    delete station_manager;
}

double EnergyOptimizer::EstimateTaskEnergy(int vehicle_type, const std::vector<Location>& path) {
    double total_energy = 0;
    
    if (vehicle_type == 0) { // UAV
        // 计算UAV任务能耗
        std::vector<double> hover_times(path.size(), 10.0); // 每点悬停10秒
        total_energy = uav_model.CalculateMissionEnergy(path, hover_times, 0);
    } else { // UGV
        // 计算UGV任务能耗
        double total_distance = 0;
        for (size_t i = 0; i < path.size() - 1; i++) {
            double dx = path[i+1].x - path[i].x;
            double dy = path[i+1].y - path[i].y;
            total_distance += sqrt(dx * dx + dy * dy);
        }
        total_energy = ugv_model.CalculateDrivingEnergy(total_distance, 5.0, 1.0);
    }
    
    return total_energy;
}

std::vector<Location> EnergyOptimizer::OptimizePathForEnergy(
    const std::vector<Location>& original_path, double available_energy) {
    
    // 如果能量充足，返回原路径
    double required_energy = EstimateTaskEnergy(0, original_path); // 假设UAV
    if (required_energy < available_energy * 0.8) {
        return original_path;
    }
    
    // 否则，缩短路径
    std::vector<Location> optimized_path;
    double accumulated_energy = 0;
    
    for (size_t i = 0; i < original_path.size(); i++) {
        optimized_path.push_back(original_path[i]);
        
        if (i > 0) {
            double segment_energy = EstimateTaskEnergy(0, 
                {original_path[i-1], original_path[i]});
            accumulated_energy += segment_energy;
            
            // 如果能量不足完成剩余任务，终止
            if (accumulated_energy > available_energy * 0.7) {
                break;
            }
        }
    }
    
    // 确保能返回起点
    if (optimized_path.size() > 1 && 
        optimized_path.back().x != 0 && optimized_path.back().y != 0) {
        Location depot;
        depot.x = 0;
        depot.y = 0;
        optimized_path.push_back(depot);
    }
    
    return optimized_path;
}

std::vector<double> EnergyOptimizer::OptimizeSpeedProfile(
    const std::vector<Location>& path, double available_energy, double time_constraint) {
    
    std::vector<double> speed_profile;
    
    // 计算每段的最优速度
    for (size_t i = 0; i < path.size() - 1; i++) {
        double dx = path[i+1].x - path[i].x;
        double dy = path[i+1].y - path[i].y;
        double distance = sqrt(dx * dx + dy * dy);
        
        // 优化速度以平衡能耗和时间
        double optimal_speed = uav_model.OptimizeFlightSpeed(distance, 
            available_energy / (path.size() - i));
        
        speed_profile.push_back(optimal_speed);
    }
    
    return speed_profile;
}

EnergyOptimizer::ChargingStrategy EnergyOptimizer::OptimizeChargingStrategy(
    const std::vector<int>& vehicles, const std::vector<double>& energy_needs,
    double time_limit) {
    
    ChargingStrategy strategy;
    
    // 按能量需求排序（优先充电量需求大的）
    std::vector<std::pair<int, double>> sorted_needs;
    for (size_t i = 0; i < vehicles.size(); i++) {
        sorted_needs.push_back({vehicles[i], energy_needs[i]});
    }
    std::sort(sorted_needs.begin(), sorted_needs.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    double total_time = 0;
    
    for (const auto& need : sorted_needs) {
        int vehicle_id = need.first;
        double energy_needed = need.second;
        
        // 根据剩余时间选择充电模式
        ChargingMode mode;
        double remaining_time = time_limit - total_time;
        
        if (remaining_time > 1800) {
            mode = ChargingMode::NORMAL_CHARGE;
        } else if (remaining_time > 600) {
            mode = ChargingMode::FAST_CHARGE;
        } else {
            mode = ChargingMode::TRICKLE_CHARGE;
        }
        
        strategy.charging_sequence.push_back(vehicle_id);
        strategy.modes[vehicle_id] = mode;
        strategy.charging_amounts[vehicle_id] = energy_needed;
        
        // 估算充电时间
        double charge_time = ugv_model.EstimateChargingTime(energy_needed, mode);
        total_time += charge_time;
        
        if (total_time > time_limit) break;
    }
    
    strategy.total_time = total_time;
    strategy.total_cost = total_time * 0.1; // 简化成本计算
    
    return strategy;
}
