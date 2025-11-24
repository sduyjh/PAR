/*
 * EnergyModel.h
 *
 * 描述: 高级电量管理模型
 * 
 * 主要功能:
 * 1. UAV多阶段能耗模型（起飞、巡航、悬停、降落）
 * 2. UGV能耗模型（行驶、等待、充电）
 * 3. 电量监控和预警
 * 4. 充电策略优化
 * 5. 基于电量的路径调整
 */

#pragma once

#include <vector>
#include <map>
#include <string>
#include <cmath>
#include <algorithm>
#include "Utilities.h"

// UAV飞行阶段
enum class UAVFlightPhase {
    IDLE,       // 空闲
    TAKEOFF,    // 起飞
    CLIMB,      // 爬升
    CRUISE,     // 巡航
    HOVER,      // 悬停
    DESCEND,    // 下降
    LANDING,    // 降落
    CHARGING    // 充电
};

// UGV运行状态
enum class UGVOperationMode {
    IDLE,       // 空闲
    MOVING,     // 行驶
    WAITING,    // 等待
    CHARGING,   // 充电中
    SERVING     // 为UAV服务
};

// 充电模式
enum class ChargingMode {
    FAST_CHARGE,    // 快充
    NORMAL_CHARGE,  // 普通充电
    TRICKLE_CHARGE  // 涓流充电
};

// 电量状态
struct BatteryStatus {
    double current_energy;      // 当前电量 (J)
    double max_capacity;        // 最大容量 (J)
    double state_of_charge;     // SOC (0-1)
    double state_of_health;     // SOH (0-1)
    double temperature;         // 电池温度 (°C)
    double voltage;            // 电压 (V)
    double current;            // 电流 (A)
    int charge_cycles;         // 充电循环次数
    
    BatteryStatus() : current_energy(0), max_capacity(0), state_of_charge(1.0),
                     state_of_health(1.0), temperature(25.0), voltage(12.0),
                     current(0), charge_cycles(0) {}
    
    double GetSOC() const { return current_energy / max_capacity; }
    bool IsLowBattery() const { return GetSOC() < 0.2; }
    bool IsCriticalBattery() const { return GetSOC() < 0.1; }
};

// UAV能耗模型
class UAVEnergyModel {
public:
    UAVEnergyModel();
    ~UAVEnergyModel();
    
    // 初始化参数
    void Initialize(double mass, double max_speed, double battery_capacity);
    
    // 计算不同飞行阶段的功率消耗
    double CalculateTakeoffPower(double mass, double climb_rate);
    double CalculateClimbPower(double mass, double climb_rate, double speed);
    double CalculateCruisePower(double mass, double speed, double altitude);
    double CalculateHoverPower(double mass, double altitude, double wind_speed = 0);
    double CalculateLandingPower(double mass, double descent_rate);
    
    // 计算飞行段能耗
    double CalculateSegmentEnergy(UAVFlightPhase phase, double duration, 
                                  double distance = 0, double payload = 0);
    
    // 计算完整任务能耗
    double CalculateMissionEnergy(const std::vector<Location>& waypoints,
                                  const std::vector<double>& hover_times,
                                  double payload = 0);
    
    // 电量预测
    double PredictRemainingFlightTime(double current_energy, UAVFlightPhase phase);
    double PredictRangeWithEnergy(double available_energy, double payload = 0);
    
    // 能耗优化
    double OptimizeFlightSpeed(double distance, double available_energy);
    double OptimizeFlightAltitude(double distance, double wind_direction);
    
    // 电池管理
    void UpdateBatteryStatus(double energy_consumed, double time_elapsed);
    BatteryStatus GetBatteryStatus() const { return battery_status; }
    
    // 安全检查
    bool CanCompleteSegment(double distance, double required_hover_time);
    bool NeedsImmediateCharging() const;
    double GetSafetyMarginEnergy() const; // 安全余量
    
private:
    // UAV参数
    double uav_mass;           // 质量 (kg)
    double rotor_efficiency;   // 旋翼效率
    double drag_coefficient;   // 阻力系数
    double frontal_area;       // 迎风面积 (m²)
    double max_speed;          // 最大速度 (m/s)
    
    // 电池参数
    BatteryStatus battery_status;
    double battery_degradation_rate; // 电池衰减率
    
    // 环境参数
    double air_density;        // 空气密度 (kg/m³)
    double gravity;            // 重力加速度 (m/s²)
    
    // 能耗系数（基于实验数据）
    std::map<UAVFlightPhase, double> power_coefficients;
    
    // 内部计算方法
    double CalculateInducedPower(double thrust, double velocity);
    double CalculateProfilePower(double velocity);
    double CalculateParasiticPower(double velocity);
    double CalculateBatteryEfficiency(double soc, double temperature);
};

// UGV能耗模型
class UGVEnergyModel {
public:
    UGVEnergyModel();
    ~UGVEnergyModel();
    
    // 初始化参数
    void Initialize(double mass, double max_speed, double battery_capacity,
                   int num_charging_pads);
    
    // 计算不同模式的功率消耗
    double CalculateMovingPower(double speed, double slope = 0, double payload = 0);
    double CalculateIdlePower();
    double CalculateServingPower(int num_uavs_charging);
    
    // 计算行驶能耗
    double CalculateDrivingEnergy(double distance, double avg_speed, 
                                 double terrain_factor = 1.0);
    
    // 充电管理
    double CalculateChargingPower(ChargingMode mode, double soc);
    double EstimateChargingTime(double energy_needed, ChargingMode mode);
    ChargingMode SelectOptimalChargingMode(double time_available, double energy_needed);
    
    // UAV充电服务
    double CalculateUAVChargingPower(int num_uavs, double charging_rate);
    bool CanChargeUAV(double uav_energy_needed);
    double EstimateUAVChargingTime(double uav_energy_needed);
    
    // 电量管理
    void UpdateBatteryStatus(double energy_consumed, double time_elapsed);
    BatteryStatus GetBatteryStatus() const { return battery_status; }
    
    // 能量调度
    double AllocateEnergyForUAVs(int num_uavs, double total_energy_needed);
    bool ShouldStartCharging() const; // 判断是否需要充电
    
private:
    // UGV参数
    double ugv_mass;               // 质量 (kg)
    double rolling_resistance;     // 滚动阻力系数
    double motor_efficiency;       // 电机效率
    double max_speed;             // 最大速度 (m/s)
    int num_charging_pads;        // 充电板数量
    
    // 电池参数
    BatteryStatus battery_status;
    double charging_efficiency;    // 充电效率
    
    // 充电参数
    std::map<ChargingMode, double> charging_rates;     // 充电速率
    std::map<ChargingMode, double> charging_efficiency_map; // 充电效率映射
    
    // 内部计算
    double CalculateTractionPower(double speed, double mass, double slope);
    double CalculateAuxiliaryPower(); // 辅助系统功耗
};

// 电量监控器
class EnergyMonitor {
public:
    EnergyMonitor();
    ~EnergyMonitor();
    
    // 注册车辆
    void RegisterUAV(int id, UAVEnergyModel* model);
    void RegisterUGV(int id, UGVEnergyModel* model);
    
    // 实时监控
    void UpdateStatus(double current_time);
    std::vector<int> GetLowBatteryUAVs() const;
    std::vector<int> GetCriticalBatteryUAVs() const;
    
    // 充电决策
    struct ChargingDecision {
        int vehicle_id;
        int charging_station_id;
        double estimated_arrival_time;
        double required_charging_time;
        ChargingMode recommended_mode;
        double priority;
    };
    
    std::vector<ChargingDecision> GenerateChargingPlan();
    
    // 路径调整建议
    struct PathAdjustment {
        int vehicle_id;
        std::vector<Location> adjusted_path;
        double energy_saving;
        std::string reason;
    };
    
    std::vector<PathAdjustment> SuggestPathAdjustments();
    
    // 预警系统
    enum class AlertLevel {
        INFO,
        WARNING,
        CRITICAL,
        EMERGENCY
    };
    
    struct EnergyAlert {
        int vehicle_id;
        AlertLevel level;
        std::string message;
        double time_to_critical;
    };
    
    std::vector<EnergyAlert> GetActiveAlerts() const;
    
    // 统计信息
    double GetFleetAverageSOC() const;
    double GetTotalEnergyConsumption() const;
    double GetTotalChargingTime() const;
    
private:
    std::map<int, UAVEnergyModel*> uav_models;
    std::map<int, UGVEnergyModel*> ugv_models;
    std::vector<EnergyAlert> active_alerts;
    
    double total_energy_consumed;
    double total_charging_time;
    double last_update_time;
    
    // 内部方法
    void CheckBatteryLevels();
    void GenerateAlerts();
    double CalculateChargingPriority(int vehicle_id, double soc);
    Location FindNearestChargingStation(int vehicle_id);
};

// 充电站管理
class ChargingStationManager {
public:
    struct ChargingStation {
        int id;
        Location location;
        int max_capacity;          // 最大同时充电数
        int current_occupancy;     // 当前占用数
        double max_power_output;   // 最大输出功率 (W)
        ChargingMode supported_modes; // 支持的充电模式
        bool is_available;
        
        ChargingStation() : id(0), max_capacity(1), current_occupancy(0),
                          max_power_output(1000), is_available(true) {}
    };
    
    ChargingStationManager();
    ~ChargingStationManager();
    
    // 充电站管理
    void AddChargingStation(const ChargingStation& station);
    void UpdateStationStatus(int station_id, bool available, int occupancy);
    
    // 查询接口
    std::vector<ChargingStation> GetAvailableStations() const;
    ChargingStation* FindNearestAvailable(const Location& from);
    double EstimateWaitTime(int station_id) const;
    
    // 预约系统
    bool ReserveStation(int station_id, int vehicle_id, double arrival_time);
    void ReleaseStation(int station_id, int vehicle_id);
    
    // 优化调度
    std::map<int, int> OptimizeStationAssignments(
        const std::vector<int>& vehicles_needing_charge);
    
private:
    std::map<int, ChargingStation> stations;
    std::map<int, std::vector<std::pair<int, double>>> reservations; // station_id -> (vehicle_id, arrival_time)
    
    double CalculateDistance(const Location& a, const Location& b);
};

// 能量优化器
class EnergyOptimizer {
public:
    EnergyOptimizer();
    ~EnergyOptimizer();
    
    // 任务能耗预估
    double EstimateTaskEnergy(int vehicle_type, const std::vector<Location>& path);
    
    // 路径优化（考虑能耗）
    std::vector<Location> OptimizePathForEnergy(const std::vector<Location>& original_path,
                                                double available_energy);
    
    // 速度剖面优化
    std::vector<double> OptimizeSpeedProfile(const std::vector<Location>& path,
                                            double available_energy,
                                            double time_constraint);
    
    // 充电策略优化
    struct ChargingStrategy {
        std::vector<int> charging_sequence;     // 充电顺序
        std::map<int, ChargingMode> modes;      // 充电模式
        std::map<int, double> charging_amounts; // 充电量
        double total_time;
        double total_cost;
    };
    
    ChargingStrategy OptimizeChargingStrategy(const std::vector<int>& vehicles,
                                              const std::vector<double>& energy_needs,
                                              double time_limit);
    
    // 任务分配（考虑能耗）
    std::map<int, std::vector<int>> OptimizeTaskAllocationWithEnergy(
        const std::vector<int>& tasks,
        const std::vector<int>& vehicles,
        const std::vector<double>& vehicle_energies);
    
private:
    UAVEnergyModel uav_model;
    UGVEnergyModel ugv_model;
    ChargingStationManager* station_manager;
    
    // 优化算法
    double CalculatePathEnergy(const std::vector<Location>& path, double speed);
    std::vector<Location> SmoothPath(const std::vector<Location>& path);
    double InterpolateSpeed(double distance, double energy, double time);
};
