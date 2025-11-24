#include "EnergyModel.h"
#include <iostream>
#include <algorithm>
#include <cmath>

// ===================== UAV能耗模型实现 =====================

UAVEnergyModel::UAVEnergyModel() 
    : uav_mass(5.0), rotor_efficiency(0.75), drag_coefficient(0.5),
      frontal_area(0.1), max_speed(20.0), battery_degradation_rate(0.001),
      air_density(1.225), gravity(9.81) {
    
    // 初始化功率系数（基于DJI Matrice等商用无人机数据）
    power_coefficients[UAVFlightPhase::IDLE] = 50.0;      // 50W
    power_coefficients[UAVFlightPhase::TAKEOFF] = 800.0;  // 800W
    power_coefficients[UAVFlightPhase::CLIMB] = 600.0;    // 600W
    power_coefficients[UAVFlightPhase::CRUISE] = 300.0;   // 300W
    power_coefficients[UAVFlightPhase::HOVER] = 250.0;    // 250W
    power_coefficients[UAVFlightPhase::DESCEND] = 150.0;  // 150W
    power_coefficients[UAVFlightPhase::LANDING] = 200.0;  // 200W
}

UAVEnergyModel::~UAVEnergyModel() {}

void UAVEnergyModel::Initialize(double mass, double max_spd, double battery_cap) {
    uav_mass = mass;
    max_speed = max_spd;
    battery_status.max_capacity = battery_cap;
    battery_status.current_energy = battery_cap;
    battery_status.state_of_charge = 1.0;
}

double UAVEnergyModel::CalculateTakeoffPower(double mass, double climb_rate) {
    // P_takeoff = mg*v_climb / η + P_hover
    double thrust = mass * gravity;
    double hover_power = CalculateHoverPower(mass, 0);
    double climb_power = thrust * climb_rate / rotor_efficiency;
    return hover_power + climb_power;
}

double UAVEnergyModel::CalculateClimbPower(double mass, double climb_rate, double speed) {
    // 爬升功率 = 悬停功率 + 爬升额外功率 + 前进功率
    double hover_power = CalculateHoverPower(mass, 100); // 假设爬升到100m
    double climb_additional = mass * gravity * climb_rate / rotor_efficiency;
    double forward_power = CalculateParasiticPower(speed);
    return hover_power + climb_additional + forward_power;
}

double UAVEnergyModel::CalculateCruisePower(double mass, double speed, double altitude) {
    // 巡航功率 = 诱导功率 + 型阻功率 + 废阻功率
    double thrust = mass * gravity;
    
    // 诱导功率（induced power）
    double induced_power = CalculateInducedPower(thrust, speed);
    
    // 型阻功率（profile power）
    double profile_power = CalculateProfilePower(speed);
    
    // 废阻功率（parasitic power）
    double parasitic_power = CalculateParasiticPower(speed);
    
    // 海拔修正（高海拔空气稀薄，需要更多功率）
    double altitude_factor = 1.0 + altitude / 10000.0;
    
    return (induced_power + profile_power + parasitic_power) * altitude_factor;
}

double UAVEnergyModel::CalculateHoverPower(double mass, double altitude, double wind_speed) {
    // 悬停功率计算（基于动量理论）
    double thrust = mass * gravity;
    double disk_area = 0.5; // 旋翼盘面积，简化假设
    
    // 基础悬停功率
    double hover_power = thrust * sqrt(thrust / (2 * air_density * disk_area)) / rotor_efficiency;
    
    // 风速修正
    double wind_factor = 1.0 + 0.1 * wind_speed / 10.0; // 每10m/s风速增加10%功率
    
    // 海拔修正
    double altitude_factor = 1.0 + altitude / 10000.0;
    
    return hover_power * wind_factor * altitude_factor;
}

double UAVEnergyModel::CalculateLandingPower(double mass, double descent_rate) {
    // 降落功率（下降时旋翼仍需提供升力）
    double hover_power = CalculateHoverPower(mass, 0);
    
    // 下降时可以回收部分能量
    double energy_recovery = mass * gravity * descent_rate * 0.2; // 20%能量回收
    
    return hover_power - energy_recovery;
}

double UAVEnergyModel::CalculateSegmentEnergy(UAVFlightPhase phase, double duration,
                                              double distance, double payload) {
    double total_mass = uav_mass + payload;
    double power = 0;
    
    switch (phase) {
        case UAVFlightPhase::TAKEOFF:
            power = CalculateTakeoffPower(total_mass, 3.0); // 3m/s爬升率
            break;
        case UAVFlightPhase::CLIMB:
            power = CalculateClimbPower(total_mass, 2.0, 10.0);
            break;
        case UAVFlightPhase::CRUISE:
            power = CalculateCruisePower(total_mass, distance / duration, 100);
            break;
        case UAVFlightPhase::HOVER:
            power = CalculateHoverPower(total_mass, 100, 5.0); // 100m高度，5m/s风速
            break;
        case UAVFlightPhase::DESCEND:
            power = CalculateLandingPower(total_mass, 2.0);
            break;
        case UAVFlightPhase::LANDING:
            power = CalculateLandingPower(total_mass, 1.0);
            break;
        default:
            power = power_coefficients[phase];
    }
    
    // 电池效率修正
    double battery_efficiency = CalculateBatteryEfficiency(battery_status.GetSOC(), 
                                                          battery_status.temperature);
    
    return power * duration / battery_efficiency;
}

double UAVEnergyModel::CalculateMissionEnergy(const std::vector<Location>& waypoints,
                                              const std::vector<double>& hover_times,
                                              double payload) {
    double total_energy = 0;
    
    // 起飞阶段（30秒）
    total_energy += CalculateSegmentEnergy(UAVFlightPhase::TAKEOFF, 30, 0, payload);
    
    // 爬升阶段（到巡航高度100m，50秒）
    total_energy += CalculateSegmentEnergy(UAVFlightPhase::CLIMB, 50, 0, payload);
    
    // 巡航和悬停阶段
    for (size_t i = 0; i < waypoints.size() - 1; i++) {
        // 计算段距离
        double dx = waypoints[i+1].x - waypoints[i].x;
        double dy = waypoints[i+1].y - waypoints[i].y;
        double distance = sqrt(dx*dx + dy*dy);
        
        // 巡航时间（假设15m/s速度）
        double cruise_time = distance / 15.0;
        total_energy += CalculateSegmentEnergy(UAVFlightPhase::CRUISE, cruise_time, 
                                              distance, payload);
        
        // 悬停时间
        if (i < hover_times.size() && hover_times[i] > 0) {
            total_energy += CalculateSegmentEnergy(UAVFlightPhase::HOVER, 
                                                  hover_times[i], 0, payload);
        }
    }
    
    // 下降阶段（40秒）
    total_energy += CalculateSegmentEnergy(UAVFlightPhase::DESCEND, 40, 0, payload);
    
    // 降落阶段（20秒）
    total_energy += CalculateSegmentEnergy(UAVFlightPhase::LANDING, 20, 0, payload);
    
    return total_energy;
}

double UAVEnergyModel::PredictRemainingFlightTime(double current_energy, UAVFlightPhase phase) {
    double power = power_coefficients[phase];
    if (power > 0) {
        return current_energy / power;
    }
    return 0;
}

double UAVEnergyModel::PredictRangeWithEnergy(double available_energy, double payload) {
    // 估算可飞行距离
    double total_mass = uav_mass + payload;
    double cruise_power = CalculateCruisePower(total_mass, 15.0, 100); // 15m/s巡航
    
    // 预留起飞降落能量（约占20%）
    double cruise_energy = available_energy * 0.8;
    double flight_time = cruise_energy / cruise_power;
    
    return flight_time * 15.0; // 距离 = 时间 * 速度
}

double UAVEnergyModel::OptimizeFlightSpeed(double distance, double available_energy) {
    // 优化飞行速度以完成给定距离
    // 使用二分搜索找到最佳速度
    double min_speed = 5.0;
    double max_speed = this->max_speed;
    double optimal_speed = 10.0;
    
    while (max_speed - min_speed > 0.1) {
        double mid_speed = (min_speed + max_speed) / 2.0;
        double flight_time = distance / mid_speed;
        double required_energy = CalculateCruisePower(uav_mass, mid_speed, 100) * flight_time;
        
        if (required_energy <= available_energy * 0.9) { // 留10%余量
            min_speed = mid_speed;
            optimal_speed = mid_speed;
        } else {
            max_speed = mid_speed;
        }
    }
    
    return optimal_speed;
}

bool UAVEnergyModel::CanCompleteSegment(double distance, double required_hover_time) {
    // 检查是否能完成指定段
    double flight_time = distance / 15.0; // 假设15m/s
    double segment_energy = CalculateSegmentEnergy(UAVFlightPhase::CRUISE, flight_time, distance, 0);
    segment_energy += CalculateSegmentEnergy(UAVFlightPhase::HOVER, required_hover_time, 0, 0);
    
    // 加上返回能量
    double return_energy = segment_energy;
    
    return (segment_energy + return_energy + GetSafetyMarginEnergy()) < battery_status.current_energy;
}

bool UAVEnergyModel::NeedsImmediateCharging() const {
    return battery_status.GetSOC() < 0.2; // SOC低于20%需要立即充电
}

double UAVEnergyModel::GetSafetyMarginEnergy() const {
    // 安全余量：5分钟悬停能量
    return CalculateHoverPower(uav_mass, 100, 0) * 300; // 300秒
}

void UAVEnergyModel::UpdateBatteryStatus(double energy_consumed, double time_elapsed) {
    battery_status.current_energy -= energy_consumed;
    battery_status.state_of_charge = battery_status.GetSOC();
    
    // 更新电池健康度（简化模型）
    if (battery_status.GetSOC() < 0.2 || battery_status.GetSOC() > 0.9) {
        battery_status.state_of_health -= battery_degradation_rate * time_elapsed / 3600.0;
    }
    
    // 更新温度（简化模型）
    double power = energy_consumed / time_elapsed;
    battery_status.temperature = 25.0 + power / 100.0; // 简化的温升模型
}

// 内部方法实现
double UAVEnergyModel::CalculateInducedPower(double thrust, double velocity) {
    double disk_area = 0.5; // 简化的旋翼盘面积
    double v_induced = sqrt(thrust / (2 * air_density * disk_area));
    return thrust * v_induced / rotor_efficiency;
}

double UAVEnergyModel::CalculateProfilePower(double velocity) {
    // 型阻功率，与速度成正比
    return 50.0 + 2.0 * velocity; // 简化模型
}

double UAVEnergyModel::CalculateParasiticPower(double velocity) {
    // 废阻功率，与速度立方成正比
    return 0.5 * drag_coefficient * frontal_area * air_density * pow(velocity, 3);
}

double UAVEnergyModel::CalculateBatteryEfficiency(double soc, double temperature) {
    // 电池效率模型
    double soc_efficiency = 0.9 + 0.1 * soc; // SOC越高效率越高
    double temp_efficiency = 1.0 - abs(temperature - 25.0) / 100.0; // 25°C时最高
    return soc_efficiency * temp_efficiency * 0.95; // 总体效率
}

// ===================== UGV能耗模型实现 =====================

UGVEnergyModel::UGVEnergyModel()
    : ugv_mass(20.0), rolling_resistance(0.015), motor_efficiency(0.85),
      max_speed(10.0), num_charging_pads(2), charging_efficiency(0.9) {
    
    // 初始化充电速率
    charging_rates[ChargingMode::FAST_CHARGE] = 2000.0;     // 2kW
    charging_rates[ChargingMode::NORMAL_CHARGE] = 1000.0;   // 1kW
    charging_rates[ChargingMode::TRICKLE_CHARGE] = 200.0;   // 200W
    
    // 充电效率
    charging_efficiency_map[ChargingMode::FAST_CHARGE] = 0.85;
    charging_efficiency_map[ChargingMode::NORMAL_CHARGE] = 0.92;
    charging_efficiency_map[ChargingMode::TRICKLE_CHARGE] = 0.95;
}

UGVEnergyModel::~UGVEnergyModel() {}

void UGVEnergyModel::Initialize(double mass, double max_spd, double battery_cap, int charging_pads) {
    ugv_mass = mass;
    max_speed = max_spd;
    battery_status.max_capacity = battery_cap;
    battery_status.current_energy = battery_cap;
    num_charging_pads = charging_pads;
}

double UGVEnergyModel::CalculateMovingPower(double speed, double slope, double payload) {
    double total_mass = ugv_mass + payload;
    
    // 牵引功率
    double traction_power = CalculateTractionPower(speed, total_mass, slope);
    
    // 辅助系统功率
    double aux_power = CalculateAuxiliaryPower();
    
    return (traction_power + aux_power) / motor_efficiency;
}

double UGVEnergyModel::CalculateIdlePower() {
    // 空闲功率：控制系统、传感器、通信等
    return 50.0; // 50W
}

double UGVEnergyModel::CalculateServingPower(int num_uavs_charging) {
    // 为UAV充电时的功率消耗
    double base_power = CalculateIdlePower();
    double charging_power = num_uavs_charging * 500.0; // 每个UAV 500W充电功率
    return base_power + charging_power / charging_efficiency;
}

double UGVEnergyModel::CalculateDrivingEnergy(double distance, double avg_speed, double terrain_factor) {
    double driving_time = distance / avg_speed;
    double avg_power = CalculateMovingPower(avg_speed, 0, 0) * terrain_factor;
    return avg_power * driving_time;
}

double UGVEnergyModel::CalculateChargingPower(ChargingMode mode, double soc) {
    double base_rate = charging_rates[mode];
    
    // SOC越高充电越慢
    double soc_factor = 1.0;
    if (soc > 0.8) {
        soc_factor = 1.0 - (soc - 0.8) * 2.5; // 80%后快速降低
    }
    
    return base_rate * soc_factor;
}

double UGVEnergyModel::EstimateChargingTime(double energy_needed, ChargingMode mode) {
    double avg_power = charging_rates[mode];
    double efficiency = charging_efficiency_map[mode];
    return energy_needed / (avg_power * efficiency);
}

ChargingMode UGVEnergyModel::SelectOptimalChargingMode(double time_available, double energy_needed) {
    // 根据可用时间选择最佳充电模式
    double fast_time = EstimateChargingTime(energy_needed, ChargingMode::FAST_CHARGE);
    double normal_time = EstimateChargingTime(energy_needed, ChargingMode::NORMAL_CHARGE);
    
    if (fast_time < time_available * 0.8) {
        return ChargingMode::FAST_CHARGE;
    } else if (normal_time < time_available) {
        return ChargingMode::NORMAL_CHARGE;
    } else {
        return ChargingMode::TRICKLE_CHARGE;
    }
}

double UGVEnergyModel::CalculateUAVChargingPower(int num_uavs, double charging_rate) {
    // 计算给UAV充电所需的功率
    return num_uavs * charging_rate / charging_efficiency;
}

bool UGVEnergyModel::CanChargeUAV(double uav_energy_needed) {
    // 检查是否有足够能量给UAV充电
    double required_energy = uav_energy_needed / charging_efficiency;
    double min_self_energy = battery_status.max_capacity * 0.3; // 保留30%自用
    return (battery_status.current_energy - required_energy) > min_self_energy;
}

double UGVEnergyModel::EstimateUAVChargingTime(double uav_energy_needed) {
    // 估算给UAV充电所需时间
    double charging_rate = 500.0; // 500W充电速率
    return uav_energy_needed / charging_rate;
}

void UGVEnergyModel::UpdateBatteryStatus(double energy_consumed, double time_elapsed) {
    battery_status.current_energy -= energy_consumed;
    battery_status.state_of_charge = battery_status.GetSOC();
    
    // 更新充电循环次数
    static double last_soc = 1.0;
    if (battery_status.state_of_charge > 0.9 && last_soc < 0.2) {
        battery_status.charge_cycles++;
    }
    last_soc = battery_status.state_of_charge;
}

double UGVEnergyModel::AllocateEnergyForUAVs(int num_uavs, double total_energy_needed) {
    // 分配能量给UAV充电
    double available_for_charging = battery_status.current_energy * 0.6; // 最多用60%
    return std::min(available_for_charging, total_energy_needed);
}

bool UGVEnergyModel::ShouldStartCharging() const {
    // 判断是否需要开始充电
    return battery_status.GetSOC() < 0.3; // SOC低于30%
}

// 内部方法实现
double UGVEnergyModel::CalculateTractionPower(double speed, double mass, double slope) {
    // 牵引功率 = (滚动阻力 + 爬坡阻力 + 空气阻力) * 速度
    double g = 9.81;
    double rolling_force = rolling_resistance * mass * g * cos(slope);
    double grade_force = mass * g * sin(slope);
    double drag_force = 0.3 * speed * speed; // 简化的空气阻力
    
    return (rolling_force + grade_force + drag_force) * speed;
}

double UGVEnergyModel::CalculateAuxiliaryPower() {
    // 辅助系统功率：控制、传感器、通信、充电板维持等
    return 100.0 + num_charging_pads * 20.0; // 基础100W + 每个充电板20W
}
