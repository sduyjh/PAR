/*
 * LaunchOptimizer.h
 *
 * Created by:	Jonathan Diller
 * On: 			Aug 7, 2024
 *
 * Description: 发射优化器 - 使用二阶锥规划优化UAV发射和接收点
 * 
 * 主要功能:
 * 1. 优化UAV从UGV的发射位置和时机
 * 2. 优化UAV返回UGV的接收位置和时机
 * 3. 使用Gurobi的SOCP求解器进行优化
 * 4. 最小化总任务时间或改善PAR指标
 * 
 * 注意: 该模块需要Gurobi许可证才能运行
 */

#pragma once

#include <tuple>
#include <queue>
// #include <boost/numeric/conversion/cast.hpp> // Removed - not needed

#include "Utilities.h"
#include "Solution.h"
#include "gurobi_c++.h"

#define DEBUG_LAUNCHOPT	DEBUG || 0

#define CONST_RELAXATION(X)		X,X+0.1

// SOCP动作类型枚举
enum E_SOCActionType {
	e_LaunchDrone=0,   // 发射UAV
	e_ReceiveDrone,    // 接收UAV
	e_BaseStation,     // 基地操作
};

// UAV子巡逻路径数据结构
struct SubTour {
	// 内部巡逻路径的固定距离
	double tour_dist;   // 子路径总距离
	int ID;             // 子路径ID
	int launch_ID;      // 发射点ID
	int land_ID;        // 降落点ID
	double start_x;     // 起始X坐标
	double start_y;     // 起始Y坐标
	double end_x;       // 结束X坐标
	double end_y;       // 结束Y坐标

	// Constructor
	SubTour(double dist, int id, double sx, double sy, double ex, double ey) :
			tour_dist(dist), ID(id), start_x(sx), start_y(sy), end_x(ex), end_y(ey) {
		launch_ID = -1;
		land_ID = -1;
	}
	SubTour(const SubTour& other) {
		tour_dist = other.tour_dist;
		ID = other.ID;
		launch_ID = other.launch_ID;
		land_ID = other.land_ID;
		start_x = other.start_x;
		start_y = other.start_y;
		end_x = other.end_x;
		end_y =other.end_y;
	}


};

// Data structure for actions in the SOC program
struct SOCAction {
	double time; // Time that the action is completed
	int ID; // Which drone?
	E_SOCActionType action_type;
	int subtour_index; // Which sub-tour?

	// Constructor
	SOCAction(double t, int id, E_SOCActionType type, int subtour) : time(t), ID(id), action_type(type), subtour_index(subtour) {}
	SOCAction(const SOCAction& other) : time(other.time), ID(other.ID), action_type(other.action_type), subtour_index(other.subtour_index) {}
};

// Comparison function to SOC Actions by time
struct CompareSOCAction {
	bool operator()(const SOCAction& a1, const SOCAction& a2) {
		return a1.time > a2.time;
	}
};


class LaunchOptimizer {
public:
	LaunchOptimizer();
	~LaunchOptimizer();

	void OptLaunching(int ugv_num, std::vector<int>& drones_on_UGV, PatrollingInput* input, Solution* sol_final);

protected:
};
