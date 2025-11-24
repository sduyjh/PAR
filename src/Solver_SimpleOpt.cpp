/*
 * Solver_SimpleOpt.cpp
 * 
 * 简化版优化求解器 - 不需要Gurobi
 * 在基线算法基础上增加简单的优化策略
 * 可在Ubuntu环境下直接使用
 */

#include <iostream>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>

#include "Solver.h"
#include "PatrollingInput.h"
#include "Solution.h"

class SimpleOptSolver : public Solver {
private:
    // 计算两点间距离
    double calculateDistance(double x1, double y1, double x2, double y2) {
        return std::sqrt((x2-x1)*(x2-x1) + (y2-y1)*(y2-y1));
    }
    
    // 简单的最近邻算法
    std::vector<int> nearestNeighborTSP(const std::vector<std::pair<double, double>>& points, int start = 0) {
        int n = points.size();
        std::vector<int> path;
        std::vector<bool> visited(n, false);
        
        int current = start;
        path.push_back(current);
        visited[current] = true;
        
        for (int i = 1; i < n; ++i) {
            double minDist = std::numeric_limits<double>::max();
            int nearest = -1;
            
            for (int j = 0; j < n; ++j) {
                if (!visited[j]) {
                    double dist = calculateDistance(
                        points[current].first, points[current].second,
                        points[j].first, points[j].second
                    );
                    if (dist < minDist) {
                        minDist = dist;
                        nearest = j;
                    }
                }
            }
            
            if (nearest != -1) {
                path.push_back(nearest);
                visited[nearest] = true;
                current = nearest;
            }
        }
        
        return path;
    }
    
    // 2-opt局部优化
    void twoOptImprovement(std::vector<int>& path, const std::vector<std::pair<double, double>>& points) {
        int n = path.size();
        bool improved = true;
        
        while (improved) {
            improved = false;
            
            for (int i = 1; i < n - 2; ++i) {
                for (int j = i + 1; j < n; ++j) {
                    if (j - i == 1) continue;
                    
                    // 计算当前路径长度
                    double currentDist = 
                        calculateDistance(points[path[i-1]].first, points[path[i-1]].second,
                                        points[path[i]].first, points[path[i]].second) +
                        calculateDistance(points[path[j-1]].first, points[path[j-1]].second,
                                        points[path[j % n]].first, points[path[j % n]].second);
                    
                    // 计算交换后路径长度
                    double newDist = 
                        calculateDistance(points[path[i-1]].first, points[path[i-1]].second,
                                        points[path[j-1]].first, points[path[j-1]].second) +
                        calculateDistance(points[path[i]].first, points[path[i]].second,
                                        points[path[j % n]].first, points[path[j % n]].second);
                    
                    // 如果改进了，执行交换
                    if (newDist < currentDist) {
                        std::reverse(path.begin() + i, path.begin() + j);
                        improved = true;
                    }
                }
            }
        }
    }
    
    // 简单的任务聚类
    std::vector<std::vector<int>> clusterTasks(PatrollingInput* input, int numClusters) {
        int n = input->GetN();
        std::vector<std::vector<int>> clusters(numClusters);
        
        // 简单的K-means聚类
        std::vector<std::pair<double, double>> centers(numClusters);
        
        // 初始化聚类中心
        for (int i = 0; i < numClusters; ++i) {
            centers[i].first = input->GetNodeX(i * n / numClusters);
            centers[i].second = input->GetNodeY(i * n / numClusters);
        }
        
        // 迭代分配
        for (int iter = 0; iter < 10; ++iter) {
            // 清空聚类
            for (auto& cluster : clusters) {
                cluster.clear();
            }
            
            // 分配任务点到最近的聚类中心
            for (int i = 0; i < n; ++i) {
                double minDist = std::numeric_limits<double>::max();
                int bestCluster = 0;
                
                for (int j = 0; j < numClusters; ++j) {
                    double dist = calculateDistance(
                        input->GetNodeX(i), input->GetNodeY(i),
                        centers[j].first, centers[j].second
                    );
                    if (dist < minDist) {
                        minDist = dist;
                        bestCluster = j;
                    }
                }
                
                clusters[bestCluster].push_back(i);
            }
            
            // 更新聚类中心
            for (int i = 0; i < numClusters; ++i) {
                if (!clusters[i].empty()) {
                    double sumX = 0, sumY = 0;
                    for (int node : clusters[i]) {
                        sumX += input->GetNodeX(node);
                        sumY += input->GetNodeY(node);
                    }
                    centers[i].first = sumX / clusters[i].size();
                    centers[i].second = sumY / clusters[i].size();
                }
            }
        }
        
        return clusters;
    }
    
public:
    SimpleOptSolver() {
        std::cout << "[SimpleOpt] 初始化简化优化求解器（不需要Gurobi）" << std::endl;
    }
    
    virtual ~SimpleOptSolver() {}
    
    virtual void Solve(PatrollingInput* input, Solution* solution) override {
        std::cout << "[SimpleOpt] 开始求解..." << std::endl;
        
        int n = input->GetN();  // 任务点数量
        int ma = input->GetMa(); // UAV数量
        int mg = input->GetMg(); // UGV数量
        
        if (n == 0) {
            std::cout << "[SimpleOpt] 没有任务点，直接返回" << std::endl;
            return;
        }
        
        // 步骤1：任务聚类
        std::cout << "[SimpleOpt] 步骤1: 任务聚类..." << std::endl;
        int numClusters = std::min(mg, (n + 9) / 10); // 每个聚类至少10个点
        auto clusters = clusterTasks(input, numClusters);
        
        // 步骤2：为每个聚类规划路径
        std::cout << "[SimpleOpt] 步骤2: 路径规划..." << std::endl;
        std::vector<std::vector<int>> clusterPaths;
        
        for (const auto& cluster : clusters) {
            if (cluster.empty()) continue;
            
            // 构建点集
            std::vector<std::pair<double, double>> points;
            for (int node : cluster) {
                points.push_back({input->GetNodeX(node), input->GetNodeY(node)});
            }
            
            // 使用最近邻算法
            auto path = nearestNeighborTSP(points);
            
            // 2-opt优化
            twoOptImprovement(path, points);
            
            // 转换回原始索引
            std::vector<int> originalPath;
            for (int idx : path) {
                originalPath.push_back(cluster[idx]);
            }
            
            clusterPaths.push_back(originalPath);
        }
        
        // 步骤3：分配UAV到UGV
        std::cout << "[SimpleOpt] 步骤3: UAV分配..." << std::endl;
        int uavsPerUgv = ma / mg;
        int extraUavs = ma % mg;
        
        // 步骤4：生成解决方案
        std::cout << "[SimpleOpt] 步骤4: 生成解决方案..." << std::endl;
        
        double currentTime = 0;
        int uavIndex = 0;
        
        for (int ugvId = 0; ugvId < mg && ugvId < (int)clusterPaths.size(); ++ugvId) {
            const auto& path = clusterPaths[ugvId];
            if (path.empty()) continue;
            
            // 该UGV负责的UAV数量
            int numUavsForThisUgv = uavsPerUgv + (ugvId < extraUavs ? 1 : 0);
            
            // UGV移动到第一个聚类中心
            if (!path.empty()) {
                solution->AddUGVAction(ugvId, E_UGVActionTypes::e_MoveToNode,
                                     input->GetNodeX(path[0]), 
                                     input->GetNodeY(path[0]),
                                     currentTime, path[0]);
                currentTime += 10; // 移动时间
            }
            
            // 分配任务给UAV
            int tasksPerUav = path.size() / numUavsForThisUgv;
            int taskIndex = 0;
            
            for (int i = 0; i < numUavsForThisUgv && uavIndex < ma; ++i, ++uavIndex) {
                // UAV起飞
                solution->AddDroneAction(uavIndex, E_DroneActionTypes::e_LaunchFromUGV,
                                       input->GetNodeX(path[0]),
                                       input->GetNodeY(path[0]),
                                       currentTime, ugvId);
                currentTime += 5;
                
                // UAV访问任务点
                int endTask = std::min(taskIndex + tasksPerUav + 1, (int)path.size());
                for (int j = taskIndex; j < endTask; ++j) {
                    solution->AddDroneAction(uavIndex, E_DroneActionTypes::e_MoveToNode,
                                           input->GetNodeX(path[j]),
                                           input->GetNodeY(path[j]),
                                           currentTime, path[j]);
                    currentTime += 5;
                }
                taskIndex = endTask;
                
                // UAV返回并降落
                solution->AddDroneAction(uavIndex, E_DroneActionTypes::e_MoveToUGV,
                                       input->GetNodeX(path[0]),
                                       input->GetNodeY(path[0]),
                                       currentTime, ugvId);
                currentTime += 5;
                
                solution->AddDroneAction(uavIndex, E_DroneActionTypes::e_LandOnUGV,
                                       input->GetNodeX(path[0]),
                                       input->GetNodeY(path[0]),
                                       currentTime, ugvId);
                currentTime += 5;
            }
        }
        
        // 计算优化统计
        double totalDistance = 0;
        for (const auto& path : clusterPaths) {
            for (size_t i = 1; i < path.size(); ++i) {
                totalDistance += calculateDistance(
                    input->GetNodeX(path[i-1]), input->GetNodeY(path[i-1]),
                    input->GetNodeX(path[i]), input->GetNodeY(path[i])
                );
            }
        }
        
        std::cout << "[SimpleOpt] 优化完成" << std::endl;
        std::cout << "  - 聚类数: " << numClusters << std::endl;
        std::cout << "  - 总路径长度: " << totalDistance << std::endl;
        std::cout << "  - 总时间: " << currentTime << std::endl;
    }
};

// 注册求解器（算法ID=5）
extern "C" Solver* createSimpleOptSolver() {
    return new SimpleOptSolver();
}
