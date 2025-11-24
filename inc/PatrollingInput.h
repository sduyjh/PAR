/*
 * PatrollingInput.h
 *
 * Created by:	Jonathan Diller
 * On: 			Jun 25, 2024
 *
 * Description: 巡逻问题输入类 - 读取和管理场景配置
 * 
 * 主要功能:
 * 1. 读取YAML格式的场景文件和车辆配置文件
 * 2. 管理POI(兴趣点)集合和任务点
 * 3. 管理UAV和UGV车辆配置
 * 4. 处理隐藏任务和动态任务分配
 */

#pragma once

#include <vector>
#include <map>
#include <iostream>
// #include <boost/numeric/conversion/cast.hpp>  // Commented out - not needed
// External library for YAML files
#include <yaml-cpp/yaml.h>

#include "Input.h"
#include "Roots.h"
#include "UGV.h"
#include "UAV.h"
#include "Agent.h"


#define DEBUG_PATROLINPUT	DEBUG || 0




// 节点(任务点)数据结构
struct Node {
	std::string ID;              // 节点唯一标识符
	std::string type;            // 节点类型(task_ground/task_air_only等)
	Location location;           // 节点坐标位置
	double time_last_service;    // 上次服务时间(用于PAR计算)
};


class PatrollingInput : public Input {
public:
	/*
	 * 数据集合:
	 * I: POI(兴趣点)集合, |I| = N
	 * R^a: UAV(无人机)集合, |R^a| = Ma
	 * R^g: UGV(地面车)集合, |R^g| = Mg
	 */

	PatrollingInput(std::string scenario_input, std::string vehicle_input);
	virtual ~PatrollingInput();

	

	/// Getters
	// Number of agents
	int GetN() {return nodes.size();}
	// Number of drones
	int GetMa() {return mRa.size();}
	// Number of UGVs
	int GetMg() {return mRg.size();}
	// Get list of nodes
	const std::vector<Node>& GetNodes() {return nodes;}
	// Get the location of the depot (we assume a single depot)
	void GetDepot(int j, double* x, double* y);
	// Get the initial location of drone j
	void GetDroneInitLocal(int j, double* x, double* y);
	// Get the initial location of UGV j
	void GetUGVInitLocal(int j, double* x, double* y);
	// Get the designated name for node i
	std::string GetNodeID(int i) {return nodes.at(i).ID;}
	// Get the designated name for drone j
	std::string GetDroneID(int j) {return mRa.at(j).ID;}
	// Get the designated name for UGV j
	std::string GetUGVID(int j) {return mRg.at(j).ID;}
	// Get the max battery capacity of drone j
	double GetDroneBatCap(int j) {return mRa.at(j).battery_state.max_battery_energy;}
	// Get the max battery capacity of drone j
	double GetUGVBatCap(int j) {return mRg.at(j).battery_state.max_battery_energy;}
	// Get the max range of drone j (on a full charge)
	double GetDroneMaxDist(int j);
	// Get the max range of drone j (on a full charge)
	double GetUGVMaxDist(int j);
	// Determines the time required to charge drone j for J jules
	double calcChargeTime(int drone_j, double J);
	// Get the maximum time required to fully charge drone j
	double GetTMax(int drone_j);
	// Get the maximum speed of drone j
	double GetDroneVMax(int drone_j);
	// Assign UAVs to UGVs
	void AssignDronesToUGV(std::vector<std::vector<int>>& drones_to_UGV);

	

	UAV getUAV(int ID){
		return mRa.at(ID);
	}
	UGV getUGV(int ID){
		return mRg.at(ID);
	}


	// Determines a theoretical upper bound on a possible solution
	double LowerBound();

private:
	std::vector<UAV> mRa;
	std::vector<UGV> mRg;
	std::vector<Node> nodes;
	double depot_x;
	double depot_y;
	void parseAgents(const YAML::Node& agents);
	void parseScenario(const YAML::Node& scenario);
	void parseUAVs(const YAML::Node& UAVs);
	void parseUGVs(const YAML::Node& UGVs);
};
