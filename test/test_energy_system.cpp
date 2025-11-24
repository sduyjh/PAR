/*
 * test_energy_system.cpp
 *
 * 描述: 电量管理系统测试
 * 测试UAV/UGV能耗模型、充电策略和路径调整
 */

#include <iostream>
#include <vector>
#include <iomanip>
#include "../inc/EnergyModel.h"

using namespace std;

// 测试UAV能耗模型
void TestUAVEnergyModel() {
    cout << "\n========================================" << endl;
    cout << "测试1: UAV能耗模型" << endl;
    cout << "========================================" << endl;
    
    UAVEnergyModel uav;
    uav.Initialize(5.0, 20.0, 360000.0); // 5kg, 20m/s, 360kJ电池
    
    cout << "\n各飞行阶段功率消耗:" << endl;
    cout << fixed << setprecision(2);
    cout << "  起飞功率: " << uav.CalculateTakeoffPower(5.0, 3.0) << " W" << endl;
    cout << "  爬升功率: " << uav.CalculateClimbPower(5.0, 2.0, 10.0) << " W" << endl;
    cout << "  巡航功率: " << uav.CalculateCruisePower(5.0, 15.0, 100) << " W" << endl;
    cout << "  悬停功率: " << uav.CalculateHoverPower(5.0, 100, 5.0) << " W" << endl;
    cout << "  降落功率: " << uav.CalculateLandingPower(5.0, 2.0) << " W" << endl;
    
    // 测试任务能耗
    vector<Location> waypoints;
    for (int i = 0; i <= 5; i++) {
        Location loc;
        loc.x = i * 100;
        loc.y = i * 50;
        waypoints.push_back(loc);
    }
    
    vector<double> hover_times = {10, 20, 30, 20, 10, 0}; // 每点悬停时间
    
    double mission_energy = uav.CalculateMissionEnergy(waypoints, hover_times, 0.5); // 0.5kg载荷
    cout << "\n任务能耗分析:" << endl;
    cout << "  路径点数: " << waypoints.size() << endl;
    cout << "  总悬停时间: " << accumulate(hover_times.begin(), hover_times.end(), 0.0) << " 秒" << endl;
    cout << "  预计总能耗: " << mission_energy / 1000.0 << " kJ" << endl;
    cout << "  能耗占比: " << (mission_energy / 360000.0) * 100 << "%" << endl;
    
    // 测试续航预测
    double remaining_energy = 180000; // 50%电量
    double predicted_time = uav.PredictRemainingFlightTime(remaining_energy, UAVFlightPhase::CRUISE);
    double predicted_range = uav.PredictRangeWithEnergy(remaining_energy, 0);
    
    cout << "\n续航能力预测:" << endl;
    cout << "  剩余电量: " << remaining_energy / 1000.0 << " kJ (" 
         << (remaining_energy / 360000.0) * 100 << "%)" << endl;
    cout << "  预计飞行时间: " << predicted_time / 60.0 << " 分钟" << endl;
    cout << "  预计飞行距离: " << predicted_range << " 米" << endl;
    
    // 测试能否完成任务段
    bool can_complete = uav.CanCompleteSegment(2000, 60); // 2km距离，60秒悬停
    cout << "\n任务可行性检查:" << endl;
    cout << "  2km飞行+60秒悬停: " << (can_complete ? "可以完成" : "无法完成") << endl;
    
    // 测试速度优化
    double optimal_speed = uav.OptimizeFlightSpeed(3000, remaining_energy);
    cout << "\n速度优化:" << endl;
    cout << "  目标距离: 3000米" << endl;
    cout << "  可用能量: " << remaining_energy / 1000.0 << " kJ" << endl;
    cout << "  最优速度: " << optimal_speed << " m/s" << endl;
}

// 测试UGV能耗模型
void TestUGVEnergyModel() {
    cout << "\n========================================" << endl;
    cout << "测试2: UGV能耗模型" << endl;
    cout << "========================================" << endl;
    
    UGVEnergyModel ugv;
    ugv.Initialize(20.0, 10.0, 1000000.0, 2); // 20kg, 10m/s, 1MJ电池, 2个充电板
    
    cout << "\n各运行模式功率消耗:" << endl;
    cout << "  空闲功率: " << ugv.CalculateIdlePower() << " W" << endl;
    cout << "  移动功率(5m/s): " << ugv.CalculateMovingPower(5.0, 0, 0) << " W" << endl;
    cout << "  移动功率(10m/s): " << ugv.CalculateMovingPower(10.0, 0, 0) << " W" << endl;
    cout << "  爬坡功率(5°): " << ugv.CalculateMovingPower(5.0, 0.087, 0) << " W" << endl;
    cout << "  服务功率(2 UAVs): " << ugv.CalculateServingPower(2) << " W" << endl;
    
    // 测试行驶能耗
    double driving_energy = ugv.CalculateDrivingEnergy(5000, 5.0, 1.2); // 5km, 5m/s, 地形系数1.2
    cout << "\n行驶能耗分析:" << endl;
    cout << "  行驶距离: 5000米" << endl;
    cout << "  平均速度: 5.0 m/s" << endl;
    cout << "  地形系数: 1.2" << endl;
    cout << "  预计能耗: " << driving_energy / 1000.0 << " kJ" << endl;
    cout << "  能耗占比: " << (driving_energy / 1000000.0) * 100 << "%" << endl;
    
    // 测试充电管理
    cout << "\n充电策略分析:" << endl;
    double energy_needed = 200000; // 需要200kJ
    
    for (auto mode : {ChargingMode::FAST_CHARGE, ChargingMode::NORMAL_CHARGE, ChargingMode::TRICKLE_CHARGE}) {
        double charge_time = ugv.EstimateChargingTime(energy_needed, mode);
        cout << "  ";
        switch(mode) {
            case ChargingMode::FAST_CHARGE: cout << "快充"; break;
            case ChargingMode::NORMAL_CHARGE: cout << "普通充电"; break;
            case ChargingMode::TRICKLE_CHARGE: cout << "涓流充电"; break;
        }
        cout << ": " << charge_time / 60.0 << " 分钟" << endl;
    }
    
    // 测试最优充电模式选择
    double time_available = 1500; // 25分钟
    ChargingMode optimal_mode = ugv.SelectOptimalChargingMode(time_available, energy_needed);
    cout << "\n最优充电模式选择:" << endl;
    cout << "  可用时间: " << time_available / 60.0 << " 分钟" << endl;
    cout << "  需要能量: " << energy_needed / 1000.0 << " kJ" << endl;
    cout << "  推荐模式: ";
    switch(optimal_mode) {
        case ChargingMode::FAST_CHARGE: cout << "快充"; break;
        case ChargingMode::NORMAL_CHARGE: cout << "普通充电"; break;
        case ChargingMode::TRICKLE_CHARGE: cout << "涓流充电"; break;
    }
    cout << endl;
    
    // 测试UAV充电服务
    double uav_energy_need = 100000; // UAV需要100kJ
    bool can_charge = ugv.CanChargeUAV(uav_energy_need);
    double charge_time = ugv.EstimateUAVChargingTime(uav_energy_need);
    
    cout << "\nUAV充电服务:" << endl;
    cout << "  UAV能量需求: " << uav_energy_need / 1000.0 << " kJ" << endl;
    cout << "  能否充电: " << (can_charge ? "是" : "否") << endl;
    cout << "  充电时间: " << charge_time / 60.0 << " 分钟" << endl;
}

// 测试电量监控器
void TestEnergyMonitor() {
    cout << "\n========================================" << endl;
    cout << "测试3: 电量监控系统" << endl;
    cout << "========================================" << endl;
    
    EnergyMonitor monitor;
    
    // 注册多个UAV
    vector<UAVEnergyModel*> uav_models;
    for (int i = 0; i < 4; i++) {
        UAVEnergyModel* uav = new UAVEnergyModel();
        uav->Initialize(5.0, 20.0, 360000.0);
        
        // 设置不同的电量水平
        double energy_consumed = 360000.0 * (0.2 + i * 0.2); // 20%, 40%, 60%, 80%消耗
        uav->UpdateBatteryStatus(energy_consumed, 600);
        
        uav_models.push_back(uav);
        monitor.RegisterUAV(i, uav);
    }
    
    // 注册UGV
    UGVEnergyModel* ugv = new UGVEnergyModel();
    ugv->Initialize(20.0, 10.0, 1000000.0, 2);
    ugv->UpdateBatteryStatus(700000.0, 3600); // 70%消耗
    monitor.RegisterUGV(0, ugv);
    
    // 更新状态
    monitor.UpdateStatus(1000);
    
    // 获取低电量UAV
    auto low_battery = monitor.GetLowBatteryUAVs();
    auto critical = monitor.GetCriticalBatteryUAVs();
    
    cout << "\n电量状态监控:" << endl;
    cout << "  低电量UAV: ";
    for (int id : low_battery) cout << id << " ";
    if (low_battery.empty()) cout << "无";
    cout << endl;
    
    cout << "  危急电量UAV: ";
    for (int id : critical) cout << id << " ";
    if (critical.empty()) cout << "无";
    cout << endl;
    
    cout << "  舰队平均SOC: " << monitor.GetFleetAverageSOC() * 100 << "%" << endl;
    
    // 生成充电计划
    auto charging_plan = monitor.GenerateChargingPlan();
    cout << "\n充电计划:" << endl;
    for (const auto& decision : charging_plan) {
        cout << "  车辆" << decision.vehicle_id 
             << " -> 充电站" << decision.charging_station_id
             << ", 优先级: " << decision.priority
             << ", 预计充电时间: " << decision.required_charging_time / 60.0 << "分钟"
             << endl;
    }
    
    // 路径调整建议
    auto path_adjustments = monitor.SuggestPathAdjustments();
    cout << "\n路径调整建议:" << endl;
    for (const auto& adj : path_adjustments) {
        cout << "  UAV" << adj.vehicle_id << ": " << adj.reason << endl;
        cout << "    预计节省能量: " << adj.energy_saving / 1000.0 << " kJ" << endl;
    }
    
    // 获取警报
    auto alerts = monitor.GetActiveAlerts();
    cout << "\n系统警报:" << endl;
    for (const auto& alert : alerts) {
        cout << "  [";
        switch(alert.level) {
            case EnergyMonitor::AlertLevel::INFO: cout << "信息"; break;
            case EnergyMonitor::AlertLevel::WARNING: cout << "警告"; break;
            case EnergyMonitor::AlertLevel::CRITICAL: cout << "危急"; break;
            case EnergyMonitor::AlertLevel::EMERGENCY: cout << "紧急"; break;
        }
        cout << "] " << alert.message << endl;
    }
    
    // 清理
    for (auto uav : uav_models) delete uav;
    delete ugv;
}

// 测试充电站管理
void TestChargingStation() {
    cout << "\n========================================" << endl;
    cout << "测试4: 充电站管理" << endl;
    cout << "========================================" << endl;
    
    ChargingStationManager manager;
    
    // 添加充电站
    for (int i = 0; i < 3; i++) {
        ChargingStationManager::ChargingStation station;
        station.id = i;
        station.location.x = i * 1000;
        station.location.y = i * 500;
        station.max_capacity = 2;
        station.current_occupancy = i > 0 ? 1 : 0; // 站1和站2有占用
        station.max_power_output = 2000;
        station.is_available = true;
        
        manager.AddChargingStation(station);
    }
    
    cout << "充电站配置:" << endl;
    auto available = manager.GetAvailableStations();
    for (const auto& station : available) {
        cout << "  站点" << station.id 
             << ": 位置(" << station.location.x << "," << station.location.y << ")"
             << ", 容量" << station.current_occupancy << "/" << station.max_capacity
             << endl;
    }
    
    // 查找最近可用充电站
    Location vehicle_pos = {800, 400};
    auto nearest = manager.FindNearestAvailable(vehicle_pos);
    if (nearest) {
        cout << "\n从位置(800,400)最近的充电站: 站点" << nearest->id << endl;
    }
    
    // 预约充电站
    bool reserved = manager.ReserveStation(0, 101, 300);
    cout << "\n预约结果: " << (reserved ? "成功" : "失败") << endl;
    
    // 优化分配
    vector<int> vehicles_needing = {101, 102, 103};
    auto assignments = manager.OptimizeStationAssignments(vehicles_needing);
    cout << "\n充电站分配优化:" << endl;
    for (const auto& pair : assignments) {
        cout << "  车辆" << pair.first << " -> 充电站" << pair.second << endl;
    }
}

// 测试能量优化器
void TestEnergyOptimizer() {
    cout << "\n========================================" << endl;
    cout << "测试5: 能量优化器" << endl;
    cout << "========================================" << endl;
    
    EnergyOptimizer optimizer;
    
    // 创建测试路径
    vector<Location> path;
    for (int i = 0; i < 10; i++) {
        Location loc = {i * 200.0, i * 100.0};
        path.push_back(loc);
    }
    
    // 估算任务能耗
    double uav_energy = optimizer.EstimateTaskEnergy(0, path); // UAV
    double ugv_energy = optimizer.EstimateTaskEnergy(1, path); // UGV
    
    cout << "任务能耗估算:" << endl;
    cout << "  UAV能耗: " << uav_energy / 1000.0 << " kJ" << endl;
    cout << "  UGV能耗: " << ugv_energy / 1000.0 << " kJ" << endl;
    
    // 优化路径
    double available_energy = 200000; // 200kJ可用
    auto optimized_path = optimizer.OptimizePathForEnergy(path, available_energy);
    
    cout << "\n路径优化:" << endl;
    cout << "  原始路径点数: " << path.size() << endl;
    cout << "  优化后路径点数: " << optimized_path.size() << endl;
    cout << "  路径缩短: " << (path.size() - optimized_path.size()) << " 个点" << endl;
    
    // 速度剖面优化
    auto speed_profile = optimizer.OptimizeSpeedProfile(optimized_path, available_energy, 600);
    
    cout << "\n速度剖面优化:" << endl;
    cout << "  平均速度: " << accumulate(speed_profile.begin(), speed_profile.end(), 0.0) 
                               / speed_profile.size() << " m/s" << endl;
    cout << "  最大速度: " << *max_element(speed_profile.begin(), speed_profile.end()) << " m/s" << endl;
    cout << "  最小速度: " << *min_element(speed_profile.begin(), speed_profile.end()) << " m/s" << endl;
    
    // 充电策略优化
    vector<int> vehicles = {1, 2, 3};
    vector<double> energy_needs = {150000, 200000, 100000}; // kJ
    double time_limit = 3600; // 1小时
    
    auto charging_strategy = optimizer.OptimizeChargingStrategy(vehicles, energy_needs, time_limit);
    
    cout << "\n充电策略优化:" << endl;
    cout << "  充电顺序: ";
    for (int v : charging_strategy.charging_sequence) cout << v << " ";
    cout << endl;
    cout << "  总充电时间: " << charging_strategy.total_time / 60.0 << " 分钟" << endl;
    cout << "  总成本: " << charging_strategy.total_cost << endl;
}

// 综合场景测试
void TestIntegratedScenario() {
    cout << "\n========================================" << endl;
    cout << "测试6: 综合场景 - 多UAV协同任务" << endl;
    cout << "========================================" << endl;
    
    // 创建监控器和优化器
    EnergyMonitor monitor;
    EnergyOptimizer optimizer;
    
    // 创建3个UAV，不同初始电量
    vector<UAVEnergyModel*> uavs;
    vector<double> initial_socs = {0.8, 0.5, 0.3}; // 80%, 50%, 30%
    
    for (int i = 0; i < 3; i++) {
        UAVEnergyModel* uav = new UAVEnergyModel();
        uav->Initialize(5.0, 20.0, 360000.0);
        uav->UpdateBatteryStatus(360000.0 * (1.0 - initial_socs[i]), 0);
        uavs.push_back(uav);
        monitor.RegisterUAV(i, uav);
    }
    
    cout << "初始状态:" << endl;
    for (int i = 0; i < 3; i++) {
        cout << "  UAV" << i << " - SOC: " 
             << uavs[i]->GetBatteryStatus().GetSOC() * 100 << "%" << endl;
    }
    
    // 模拟任务执行
    cout << "\n执行任务模拟:" << endl;
    for (int t = 0; t < 5; t++) {
        cout << "\n时刻 T=" << t * 100 << "秒:" << endl;
        
        // 每个UAV消耗能量
        for (int i = 0; i < 3; i++) {
            double energy_consumed = 10000 + i * 5000; // 不同消耗率
            uavs[i]->UpdateBatteryStatus(energy_consumed, 100);
            
            // 检查是否需要充电
            if (uavs[i]->NeedsImmediateCharging()) {
                cout << "  ⚠ UAV" << i << " 需要立即充电 (SOC: " 
                     << uavs[i]->GetBatteryStatus().GetSOC() * 100 << "%)" << endl;
            }
        }
        
        // 更新监控器
        monitor.UpdateStatus(t * 100);
        
        // 检查警报
        auto alerts = monitor.GetActiveAlerts();
        if (!alerts.empty()) {
            cout << "  系统警报:" << endl;
            for (const auto& alert : alerts) {
                if (alert.level >= EnergyMonitor::AlertLevel::WARNING) {
                    cout << "    " << alert.message << endl;
                }
            }
        }
    }
    
    // 最终充电计划
    cout << "\n最终充电计划:" << endl;
    auto final_plan = monitor.GenerateChargingPlan();
    for (const auto& decision : final_plan) {
        cout << "  UAV" << decision.vehicle_id 
             << " - 优先级: " << decision.priority
             << ", 充电模式: ";
        switch(decision.recommended_mode) {
            case ChargingMode::FAST_CHARGE: cout << "快充"; break;
            case ChargingMode::NORMAL_CHARGE: cout << "普通"; break;
            case ChargingMode::TRICKLE_CHARGE: cout << "涓流"; break;
        }
        cout << endl;
    }
    
    // 清理
    for (auto uav : uavs) delete uav;
}

int main() {
    cout << "=====================================" << endl;
    cout << "电量管理系统测试" << endl;
    cout << "=====================================" << endl;
    
    // 运行各项测试
    TestUAVEnergyModel();
    TestUGVEnergyModel();
    TestEnergyMonitor();
    TestChargingStation();
    TestEnergyOptimizer();
    TestIntegratedScenario();
    
    cout << "\n=====================================" << endl;
    cout << "所有测试完成!" << endl;
    cout << "=====================================" << endl;
    
    return 0;
}
