/*
 * UGV.h
 * 
 * 描述：无人地面车类 - 定义UGV的属性和能量模型
 * 
 * 主要功能：
 * 1. UGV行驶参数管理（速度、电池更换时间）
 * 2. 充电管理（充电效率、充电板管理） 
 * 3. 能量消耗模型（行驶能耗与速度关系）
 * 4. UAV携带和充电能力
 */
#include <string>
#include <vector>
#include <iostream>
#include "Agent.h"
#include "math.h"

#pragma once


class UGV : public Agent{
    // 电池状态存储在Agent基类中  
public:
    UGV();
    std::vector<ChargingPad> charging_pads;  // 充电板列表

    // 速度参数
    double maxDriveSpeed;             // 最大行驶速度(m/s)
    double maxDriveAndChargeSpeed;    // 边充电边行驶的最大速度(m/s)
    double ugv_v_crg;                 // UGV充电时速度(m/s)
    
    // 电池和充电参数
    double batterySwapTime;           // 电池更换时间(秒)
    double chargeEfficiency;          // 充电效率(给UAV充电的效率)
    double joulesPerSecondWhileWaiting; // 等待时每秒消耗能量(焦耳/秒)
    
    // 路径参数
    double SPlineSegDist;             // 样条线段距离
    
    // UAV携带能力
    int dronesPerVehicle;             // 每台UGV可携带的UAV数量
    
    // 能耗模型参数 P = a*v^3 + b*v^2 + c*v + d
    double speed_cubed_coefficient;   // 速度三次方系数a
    double speed_squared_coefficient; // 速度二次方系数b
    double speed_linear_coefficient;  // 速度一次方系数c
    double speed_const;               // 常数项d
    
    void printInfo(){
        std::cout << "UGV " << this->ID << std::endl;
        std::cout << "Type: " << this->type << std::endl;
        std::cout << "Subtype: " << this->subtype << std::endl;
        std::cout << "Location: (" << this->location.x << ", " << this->location.y << ")" << std::endl;
        std::cout << "Max Battery Energy: " << this->battery_state.max_battery_energy << std::endl;
        std::cout << "Current Battery Energy: " << this->battery_state.current_battery_energy << std::endl;
        std::cout << "Max Drive Speed: " << this->maxDriveSpeed << std::endl;
        std::cout << "Max Drive and Charge Speed: " << this->maxDriveAndChargeSpeed << std::endl;
        std::cout << "Battery Swap Time: " << this->batterySwapTime << std::endl;
        std::cout << "Joules Per Second While Waiting: " << this->joulesPerSecondWhileWaiting << std::endl;
        std::cout << "Charge Efficiency: " << this->chargeEfficiency << std::endl;
        std::cout << "Spline Segment Distance: " << this->SPlineSegDist << std::endl;
        std::cout << "Drones Per Vehicle: " << this->dronesPerVehicle << std::endl;
        std::cout << "UGV Charge Speed: " << this->ugv_v_crg << std::endl;
        std::cout << "Speed Cubed Coefficient: " << this->speed_cubed_coefficient << std::endl;
        std::cout << "Speed Squared Coefficient: " << this->speed_squared_coefficient << std::endl;
        std::cout << "Speed Linear Coefficient: " << this->speed_linear_coefficient << std::endl;
        std::cout << "Speed Constant: " << this->speed_const << std::endl;
        
        for(auto& pad : charging_pads) {
            std::cout << "Charging Pad ID: " << pad.ID << std::endl;
            std::cout << "  Mode: " << pad.mode << std::endl;
            std::cout << "  UAV ID: " << pad.UAV_ID << std::endl;
            std::cout << "  Is Charging: " << (pad.is_charging ? "true" : "false") << std::endl;
        }
    }

    // 计算行驶时每秒消耗的能量(焦耳/秒)
    // 使用三次方模型: P = a*v^3 + b*v^2 + c*v + d
    // velocity: 行驶速度(m/s)
    // 返回: 每秒消耗的焦耳数
    double getJoulesPerSecondDriving(double velocity){
        return ((speed_cubed_coefficient * pow(velocity, 3)) + (speed_squared_coefficient * pow(velocity, 2)) + 
        (speed_linear_coefficient *  velocity) + speed_const);
    }
      
};