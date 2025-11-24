/*
 * VRPSolver.h
 *
 * Created by:	Jonathan Diller
 * On: 			Jun 26, 2024
 *
 * Description: 车辆路径问题(VRP)求解器封装类
 * 
 * 主要功能:
 * 1. 解决多车辆路径规划问题
 * 2. 支持两种求解方法: RichVRP(vrp-cli)和FastVRP(LKH基于的快速方法)
 * 3. 用于UGV访问聚类中心和UAV访问任务点的路径规划
 * 4. 自动处理depot(基地)和任务点的坐标转换
 */


#pragma once

#include <vector>
#include <iostream>
#include <fstream>
#include <cstdlib>
#include <cmath>

#include <nlohmann/json.hpp>
#include "ClusteringAlgorithm.h"
#include "LKH_TSP_Solver.h"

#include "defines.h"
#include "Utilities.h"

#define DEBUG_VRP	DEBUG || 0
// Select VRP solver. 0 for richVRP, 1 for LKH-based solver (FastVRP)
#define VRP_ALGORITHM  1

using json = nlohmann::json;


// VRP求解器输入点数据结构
struct VRPPoint {
	// 原始问题坐标
    double x, y;
    // 节点ID (任务点在输入向量中的索引，-1表示基地)
    int ID;

    VRPPoint(int id, double x, double y) {
    	ID = id;
    	this->x = x;
    	this->y = y;
    }

    VRPPoint(const VRPPoint& other) {
    	ID = other.ID;
    	x = other.x;
    	y = other.y;
    }
};

// VRP位置结构(经纬度)
struct VRPLocation {
	double lat;     // 纬度
	double lng;     // 经度
};

// VRP任务结构
struct VRPJob {
	std::string id;         // 任务唯一标识
	VRPLocation location;   // 任务位置
	int duration;           // 任务持续时间
	int demand;             // 需求量(容量约束)
};

// VRP车辆结构
struct VRPVehicle {
	std::string id;             // 车辆标识
	VRPLocation start_location; // 起始位置
	VRPLocation end_location;   // 结束位置
	std::string start_time;     // 开始时间
	std::string end_time;       // 结束时间
	double fixed_cost;          // 固定成本
	double distance_cost;       // 距离成本
	double time_cost;           // 时间成本
	int capacity;               // 车辆容量
};


class VRPSolver {
public:
	VRPSolver();
	virtual ~VRPSolver();

	// 主要VRP求解接口
	// nodes: 任务点列表(最后一个点是depot/基地)
	// num_vehicles: 车辆数量
	// tours: 输出的路径，每个向量代表一辆车的访问顺序
	// 返回: 求解是否成功
	bool SolveVRP(std::vector<VRPPoint>& nodes, int num_vehicles, std::vector<std::vector<int>>& tours);
	
	// 使用vrp-cli求解器(功能丰富，速度较慢)
	bool SolveRichVRP(std::vector<VRPPoint>& nodes, int num_vehicles, std::vector<std::vector<int>>& tours);
	
	// 使用基于LKH的快速求解器(速度快，适合大规模问题)
	bool SolveFastVRP(std::vector<VRPPoint>& nodes, int num_vehicles, std::vector<std::vector<int>>& tours);
	
protected:
private:
	// 基地位置(用于坐标转换)
	double base_lat = 38.780365;
	double base_long = -107.341204;

	// RichVRP相关方法
	void generateInputJson(const std::string& filename, const std::vector<VRPJob>& jobs, const std::vector<VRPVehicle>& vehicles);
	void runVrpCli(const std::string& inputFilename, const std::string& outputFilename);
	void readOutputJson(const std::string& filename, std::vector<std::vector<int>>& tour);
	
	// 坐标转换方法(XY到经纬度)
	double getLat(double dy);
	double getLng(double dx);
};
