/*
 * Solver.h
 *
 * Created by:	Jonathan Diller
 * On: 			Jun 25, 2024
 *
 * Description: 求解器基类 - 所有求解算法的父类
 * 
 * 核心功能：
 * 1. 定义求解器接口，统一算法调用方式
 * 2. 实现基线算法RunBaseline，供所有子类使用
 * 3. 提供TSP求解器接口solverTSP_LKH
 * 4. 集成K-means聚类和VRP求解器
 * 
 * 算法流程：
 * 1. K-means将POI分类成k个聚类
 * 2. VRP规划UGV访问聚类中心的路径
 * 3. 每个聚类内部再次使用VRP分配UAV子路径
 * 4. 生成动作序列和充电计划
 */

#pragma once

#include <iostream>
#include <iomanip>
#include <sstream>
#include <vector>
#include <cmath>
#include <complex>

#include "Solution.h"
#include "PatrollingInput.h"
#include "Utilities.h"
#include "Roots.h"
#include "KMeansSolver.h"
#include "VRPSolver.h"
// #include <boost/numeric/conversion/cast.hpp> // Removed - not needed


#define DEBUG_SOLVER	DEBUG || 0


// 数据结构：记录无人机到达TGV的时间
struct Arrival {
	double time;    // 到达时间
	int ID;         // 无人机ID

	// 构造函数
	Arrival(double t, int id) : time(t), ID(id) {}
};

// 比较函数：按时间排序（优先队列使用）
struct CompareArrival {
	bool operator()(const Arrival& a1, const Arrival& a2) {
		return a1.time > a2.time;  // 最小堆，时间早的优先
	}
};

// TSP求解器用的顶点数据结构
struct TSPVertex {
	int nID;        // 节点ID（-1=depot起点, -2=terminal终点）
	double x;       // X坐标
	double y;       // Y坐标
};


class Solver {
public:
	Solver();
	virtual ~Solver();

	// 纯虚函数：所有子类必须实现的求解接口
	// input: 输入数据（POI、车辆配置等）
	// sol_final: 输出的解决方案
	virtual void Solve(PatrollingInput* input, Solution* sol_final) = 0;
	
	// 运行基线求解器，生成初始解
	// 所有优化算法都基于该初始解进行改进
	// drones_to_UGV: UAV到UGV的分配关系
	void RunBaseline(PatrollingInput* input, Solution* sol_final, std::vector<std::vector<int>>& drones_to_UGV);

protected:
	/*
	 * 使用LKH算法求解TSP问题
	 * lst: 输入的顶点列表
	 * result: 输出的最优访问顺序
	 * multiplier: 权重系数，用于强制固定汉密尔顿路径问题(HPP)
	 *            通过设置较大的multiplier，可以强制连接起终点
	 */
	void solverTSP_LKH(std::vector<TSPVertex>& lst, std::vector<TSPVertex>& result, double multiplier);
	
private:
	KMeansSolver mKMeansSolver;  // K-means聚类求解器
	VRPSolver mVRPSolver;        // VRP车辆路径求解器
};
