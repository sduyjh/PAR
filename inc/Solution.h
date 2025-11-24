/*
 * Solution.h
 *
 * Created by:	Jonathan Diller
 * On: 			Jun 25, 2024
 *
 * Description: 解决方案类 - 存储和管理巡逻任务的完整解决方案
 * 
 * 主要功能：
 * 1. 存储UAV和UGV的动作序列
 * 2. 计算PAR（Period Average Response）指标
 * 3. 管理充电、发射、接收等操作时间
 * 4. 输出解决方案到文件或控制台
 */

#pragma once

#include <iostream>
#include <iomanip>
#include <vector>
#include <cmath>
#include <queue>
#include <iomanip>
#include <sstream>

#include "Utilities.h"
#include "PatrollingInput.h"

#define DEBUG_SOL	DEBUG || 0


// UAV动作类型枚举
enum class E_DroneActionTypes {
	e_LaunchFromUGV=0,	// 从UGV起飞
	e_LandOnUGV,		// 降落到UGV
	e_MoveToNode,		// 移动到任务点
	e_MoveToUGV,		// 返回UGV
	e_AtUGV,			// 停靠在UGV上
	e_KernelEnd			// 核心周期结束
};

// UGV动作类型枚举  
enum class E_UGVActionTypes {
	e_LaunchDrone=0,	// 发射UAV
	e_ReceiveDrone,		// 接收UAV
	e_MoveToNode,		// 移动到任务点
	e_MoveToWaypoint,	// 移动到路径点
	e_MoveToDepot,		// 返回基地
	e_AtDepot,			// 停靠在基地
	e_KernelEnd			// 核心周期结束
};

// UAV动作数据结构
struct DroneAction {
	int mActionID;                   // 动作唯一ID
	E_DroneActionTypes mActionType;  // 动作类型
	double fX, fY;                   // 动作执行位置坐标
	double fCompletionTime;          // 动作完成时间
	int mDetails;                    // 附加信息(节点ID或UGV ID)

	DroneAction(E_DroneActionTypes actionType, double x, double y, double t, int details = -1) {
		// Track how many actions have been created
		static int action_count = 0;

		mActionID = action_count++;
		mActionType = actionType;
		fX = x;
		fY = y;
		fCompletionTime = t;
		mDetails = details;
	}

	DroneAction(const DroneAction& other) {
		mActionID = other.mActionID;
		mActionType = other.mActionType;
		fX = other.fX;
		fY = other.fY;
		fCompletionTime = other.fCompletionTime;
		mDetails = other.mDetails;
	}
};

// UGV动作数据结构
struct UGVAction {
	int mActionID;                  // 动作唯一ID
	E_UGVActionTypes mActionType;   // 动作类型
	double fX, fY;                  // 动作执行位置坐标
	double fCompletionTime;         // 动作完成时间
	int mDetails;                   // 附加信息(节点ID或UAV ID)

	UGVAction(E_UGVActionTypes actionType, double x, double y, double t, int details = -1) {
		// Track how many actions have been created
		static int action_count = 0;

		mActionID = action_count++;
		mActionType = actionType;
		fX = x;
		fY = y;
		fCompletionTime = t;
		mDetails = details;
	}

	UGVAction(const UGVAction& other) {
		mActionID = other.mActionID;
		fX = other.fX;
		fY = other.fY;
		mActionType = other.mActionType;
		fCompletionTime = other.fCompletionTime;
		mDetails = other.mDetails;
	}
};

// Data structure for when a PoI is visited
struct NodeService {
	double time;
	int ActionID;

	// Constructor
	NodeService(double t, int id) : time(t), ActionID(id) {}
};

// Comparison function to order NodeServices by time
struct CompareNoderService {
	bool operator()(const NodeService& a1, const NodeService& a2) {
		return a1.time > a2.time;
	}
};


class Solution {
public:
	Solution(PatrollingInput* input);
	Solution(const Solution &other);
	Solution& operator=(const Solution &other);
	virtual ~Solution();

	// Prints this solution
	double CalculatePar();

	// Prints this solution
	void PrintSolution();
	// Prints the current solution into a yaml file (for testing with ARL)
	void GenerateYAML(const std::string& filename);
	// Calculates the Penalty Accumulation Rate of the current solution stored in this solution object.
	double Benchmark();
	// Determines if this is a valid solution (doesn't break constraints)
	bool ValidSolution();
	// Pushes action onto drone j's action list
	void PushDroneAction(int j, const DroneAction& action);
	// Pushes action onto UGV j's action list
	void PushUGVAction(int j, const UGVAction& action);
	// Get the last action for drone j
	const DroneAction& GetLastDroneAction(int j);
	// Get the last action for UGV j
	const UGVAction& GetLastUGVAction(int j);
	// Get the current action list of drone j
	void GetDroneActionList(int j, std::vector<DroneAction>& lst);
	// Get the current action list of UGV j
	void GetUGVActionList(int j, std::vector<UGVAction>& lst);
	// Returns the time of the last action of UGV j
	double GetTotalTourTime(int j);
	// Completely clears the current solution (deletes all actions and completion times)
	void ClearSolution();
	// Deletes the current plan (actions and completion times) for drone j
	void ClearDroneSolution(int j);
	// Deletes the current plan (actions and completion times) for UGV j
	void ClearUGVSolution(int j);

private:
	PatrollingInput* m_input;

	// Lists of actions for each robot
	std::vector<std::vector<DroneAction>> m_Aa;
	std::vector<std::vector<UGVAction>> m_Ag;

	// Helper function to convert DroneActionType enum to string
	std::string droneActionTypeToString(E_DroneActionTypes actionType);
	// Helper function to convert UGVActionType enum to string
	std::string ugvActionTypeToString(E_UGVActionTypes actionType);
	// Reduce precision of floating point number and convert to string
	std::string floatingPointToString(double val);
};
