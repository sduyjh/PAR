/*
 * UAV.h
 * 
 * 描述：无人机类 - 定义UAV的属性和能量模型
 * 
 * 主要功能：
 * 1. UAV飞行参数管理（速度、起飞/降落时间）
 * 2. 能量消耗模型（飞行能耗与速度的三次方关系）
 * 3. 充电管理（快充/慢充切换、充电时间计算）
 * 4. 电池状态跟踪
 */
#include <string>
#include <iostream>
#include "Agent.h"
#include <cmath>
#include "defines.h"

#pragma once

class UAV : public Agent{
    // 电池状态存储在Agent基类中
public:
    UAV();
    // 充电板信息
    int chargingPadIndex;             // 充电板索引
    double t_star;                     // 充电时间参数
    std::string stratum;              // UAV当前状态（docked/airborne）
    std::string charging_pad_ID;      // 充电板ID

    // 起飞降落参数
public:
    double timeNeededToLaunch;        // 起飞所需时间(秒)
    double timeNeededToLand;          // 降落所需时间(秒)
    double energyToLand;              // 降落所需能量(焦耳)
    double energyToTakeOff;           // 起飞所需能量(焦耳)
    
    // 充电参数
    double slowChargePoint;           // 慢充切换点E*(焦耳)
    double charge_startup_t;          // 充电启动时间(秒)
    double fast_charge_a;             // 快充参数a
    double fast_charge_b;             // 快充参数b
    double t_max;                     // 最大充电时间
    double t_star;                    // 快慢充切换时间点
    double p_star;                    // 充电功率参数
    double e_star;                    // 能量参数
    
    // 速度参数
    double maxSpeed;                  // 最大飞行速度(m/s)
    double maxSpeedAfield;            // 野外最大速度(m/s)
    
    // 能耗模型参数 P = a*v^3 + b*v^2 + c*v + d
    double speed_cubed_coefficient;   // 速度三次方系数a
    double speed_squared_coefficient; // 速度二次方系数b
    double speed_linear_coefficient;  // 速度一次方系数c  
    double speed_const;               // 常数项d

    
    void printInfo(){
        // Print UAV information
        std::cout << "UAV " << this->ID << std::endl;
        std::cout << "Type: " << this->type << std::endl;
        std::cout << "Subtype: " << this->subtype << std::endl;
        std::cout << "Location: (" << this->location.x << ", " << this->location.y << ")" << std::endl;
        std::cout << "Max Battery Energy: " << this->battery_state.max_battery_energy << std::endl;
        std::cout << "Current Battery Energy: " << this->battery_state.current_battery_energy << std::endl;
        std::cout << "Stratum: " << this->stratum << std::endl;
        std::cout << "Charging Pad ID: " << this->charging_pad_ID << std::endl;
        std::cout << "Time Needed to Launch: " << this->timeNeededToLaunch << std::endl;
        std::cout << "Time Needed to Land: " << this->timeNeededToLand << std::endl;
        std::cout << "Energy to Land: " << this->energyToLand << std::endl;
        std::cout << "Energy to Take Off: " << this->energyToTakeOff << std::endl;
        std::cout << "Slow Charge Point: " << this->slowChargePoint << std::endl;
        std::cout << "Max Speed: " << this->maxSpeed << std::endl;
        std::cout << "Max Speed Afield: " << this->maxSpeedAfield << std::endl;
        std::cout << "Speed Cubed Coefficient: " << this->speed_cubed_coefficient << std::endl;
        std::cout << "Speed Squared Coefficient: " << this->speed_squared_coefficient << std::endl;
        std::cout << "Speed Linear Coefficient: " << this->speed_linear_coefficient << std::endl;
        std::cout << "Speed Constant: " << this->speed_const << std::endl;
        std::cout << "Charge Startup Time: " << this->charge_startup_t << std::endl;
        std::cout << "Fast Charge A: " << this->fast_charge_a << std::endl;
        std::cout << "Fast Charge B: " << this->fast_charge_b << std::endl;
        std::cout << "T Max: " << this->t_max << std::endl;
        std::cout << "T Star: " << this->t_star << std::endl;
        std::cout << "P Star: " << this->p_star << std::endl;
        std::cout << "E Star: " << this->e_star << std::endl;
    }

    // 计算飞行时每秒消耗的能量(焦耳/秒)
    // 使用三次方模型: P = a*v^3 + b*v^2 + c*v + d
    // velocity: 飞行速度(m/s)
    // 返回: 每秒消耗的焦耳数
    double getJoulesPerSecondFlying(double velocity){
        return ((speed_cubed_coefficient * pow(velocity, 3)) + (speed_squared_coefficient * pow(velocity, 2)) + 
        (speed_linear_coefficient *  velocity) + speed_const);
    }

};