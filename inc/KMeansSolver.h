/*
 * KMeansSolver.h
 *
 * Created by:	Jonathan Diller
 * On: 			Jun 26, 2024
 *
 * Description: K-means聚类算法求解器
 * 
 * 主要功能:
 * 1. 将POI(兴趣点)进行聚类分组
 * 2. 每个聚类对应一个UGV的访问区域
 * 3. 通过迭代优化聚类中心和分配
 * 4. 支持动态调整聚类数量
 */


#pragma once

#include <iostream>
#include <vector>
#include <cstdlib>
#include <ctime>
#include <cmath>
#include <limits>

#include "defines.h"

#define DEBUG_KMEANS	DEBUG || 0

#define DEFAULT_ITERATIONS	1000


// 聚类点数据结构
struct ClusteringPoint {
    double x, y;    // 点的坐标
    int ID;         // 点的唯一标识符(任务点索引)
    int cluster;    // 所属聚类编号(0到k-1)

    // 构造函数
    ClusteringPoint(int id, double x, double y, int clstr) {
    	ID = id;
    	this->x = x;
    	this->y = y;
    	cluster = clstr;
    }

    // 复制构造函数
    ClusteringPoint(const ClusteringPoint& other) {
    	ID = other.ID;
    	x = other.x;
    	y = other.y;
    	cluster = other.cluster;
    }
};


class KMeansSolver {
public:
	KMeansSolver();
	virtual ~KMeansSolver();

	// 运行K-means聚类算法
	// points: 输入/输出的点集合，算法完成后每个点的cluster字段会被更新
	// k: 聚类数量
	// max_iterations: 最大迭代次数(默认1000)
	// 返回: 聚类是否成功
	bool SolveKMeans(std::vector<ClusteringPoint>& points, int k, int max_iterations = DEFAULT_ITERATIONS);
	
protected:
private:
	// 初始化k个聚类中心(随机选择k个点作为初始中心)
	void initializeCentroids(int k, std::vector<ClusteringPoint>& points, std::vector<ClusteringPoint>& centroids);
	
	// 将每个点分配到最近的聚类中心
	// 返回: 是否有点的归属发生变化
	bool assignClusters(int k, std::vector<ClusteringPoint>& points, std::vector<ClusteringPoint>& centroids);
	
	// 更新每个聚类的中心位置(计算均值)
	// 返回: 中心位置是否发生变化
	bool updateCentroids(int k, std::vector<ClusteringPoint>& points, std::vector<ClusteringPoint>& centroids);
	
	// 计算两点间的欧氏距离
	double euclideanDistance(const ClusteringPoint& a, const ClusteringPoint& b);
};
