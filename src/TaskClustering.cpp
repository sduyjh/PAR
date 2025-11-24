#include "TaskClustering.h"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <fstream>
#include <iomanip>

// ===================== 聚类中心实现 =====================

void ClusterCenter::UpdateCenter(const std::vector<TaskPoint>& points) {
    if (member_ids.empty()) return;
    
    x = y = z = 0;
    total_workload = 0;
    avg_priority = 0;
    
    for (int id : member_ids) {
        for (const auto& point : points) {
            if (point.id == id) {
                x += point.x;
                y += point.y;
                z += point.z;
                total_workload += point.duration;
                avg_priority += point.priority;
                break;
            }
        }
    }
    
    size_t n = member_ids.size();
    x /= n;
    y /= n;
    z /= n;
    avg_priority /= n;
}

double ClusterCenter::DistanceTo(const TaskPoint& point) const {
    return sqrt(pow(x - point.x, 2) + pow(y - point.y, 2) + pow(z - point.z, 2));
}

// ===================== K-means聚类实现 =====================

KMeansClustering::KMeansClustering() : random_gen_(42) {
    params_.k = 3;
    params_.max_iterations = 100;
    params_.convergence_threshold = 0.01;
    params_.use_kmeans_plus = true;
    params_.random_seed = 42;
}

std::vector<ClusterCenter> KMeansClustering::InitializeCentersPlusPlus(
    const std::vector<TaskPoint>& points, int k) {
    
    std::vector<ClusterCenter> centers;
    std::uniform_int_distribution<> init_dist(0, points.size() - 1);
    
    // 随机选择第一个中心
    ClusterCenter first_center;
    int first_idx = init_dist(random_gen_);
    first_center.id = 0;
    first_center.x = points[first_idx].x;
    first_center.y = points[first_idx].y;
    first_center.z = points[first_idx].z;
    centers.push_back(first_center);
    
    // K-means++初始化
    for (int i = 1; i < k; i++) {
        std::vector<double> distances(points.size());
        double total_distance = 0;
        
        // 计算每个点到最近中心的距离
        for (size_t j = 0; j < points.size(); j++) {
            double min_dist = std::numeric_limits<double>::max();
            for (const auto& center : centers) {
                double dist = center.DistanceTo(points[j]);
                min_dist = std::min(min_dist, dist);
            }
            distances[j] = min_dist * min_dist;  // 使用距离的平方
            total_distance += distances[j];
        }
        
        // 根据距离概率选择下一个中心
        std::uniform_real_distribution<> prob_dist(0, total_distance);
        double random_val = prob_dist(random_gen_);
        double cumulative = 0;
        
        for (size_t j = 0; j < points.size(); j++) {
            cumulative += distances[j];
            if (cumulative >= random_val) {
                ClusterCenter new_center;
                new_center.id = i;
                new_center.x = points[j].x;
                new_center.y = points[j].y;
                new_center.z = points[j].z;
                centers.push_back(new_center);
                break;
            }
        }
    }
    
    return centers;
}

std::vector<ClusterCenter> KMeansClustering::InitializeCentersRandom(
    const std::vector<TaskPoint>& points, int k) {
    
    std::vector<ClusterCenter> centers;
    std::vector<int> indices(points.size());
    std::iota(indices.begin(), indices.end(), 0);
    std::shuffle(indices.begin(), indices.end(), random_gen_);
    
    for (int i = 0; i < k; i++) {
        ClusterCenter center;
        center.id = i;
        center.x = points[indices[i]].x;
        center.y = points[indices[i]].y;
        center.z = points[indices[i]].z;
        centers.push_back(center);
    }
    
    return centers;
}

std::vector<int> KMeansClustering::AssignPointsToCenters(
    const std::vector<TaskPoint>& points,
    const std::vector<ClusterCenter>& centers) {
    
    std::vector<int> assignments(points.size());
    
    for (size_t i = 0; i < points.size(); i++) {
        double min_dist = std::numeric_limits<double>::max();
        int best_center = 0;
        
        for (const auto& center : centers) {
            double dist = center.DistanceTo(points[i]);
            if (dist < min_dist) {
                min_dist = dist;
                best_center = center.id;
            }
        }
        
        assignments[i] = best_center;
    }
    
    return assignments;
}

void KMeansClustering::UpdateCenters(std::vector<ClusterCenter>& centers,
                                    const std::vector<TaskPoint>& points,
                                    const std::vector<int>& assignments) {
    // 清空成员列表
    for (auto& center : centers) {
        center.member_ids.clear();
    }
    
    // 分配点到中心
    for (size_t i = 0; i < assignments.size(); i++) {
        centers[assignments[i]].member_ids.push_back(points[i].id);
    }
    
    // 更新中心位置
    for (auto& center : centers) {
        center.UpdateCenter(points);
    }
}

double KMeansClustering::CalculateTotalDistance(const std::vector<TaskPoint>& points,
                                               const std::vector<ClusterCenter>& centers,
                                               const std::vector<int>& assignments) {
    double total = 0;
    
    for (size_t i = 0; i < points.size(); i++) {
        for (const auto& center : centers) {
            if (center.id == assignments[i]) {
                total += center.DistanceTo(points[i]);
                break;
            }
        }
    }
    
    return total;
}

double KMeansClustering::CalculateSilhouetteScore(const std::vector<TaskPoint>& points,
                                                 const std::vector<int>& assignments,
                                                 int k) {
    if (points.size() < 2 || k < 2) return 0;
    
    std::vector<double> silhouette_values(points.size(), 0);
    
    for (size_t i = 0; i < points.size(); i++) {
        // 计算点i到同簇其他点的平均距离 a(i)
        double a_i = 0;
        int same_cluster_count = 0;
        
        for (size_t j = 0; j < points.size(); j++) {
            if (i != j && assignments[i] == assignments[j]) {
                a_i += points[i].distanceTo(points[j]);
                same_cluster_count++;
            }
        }
        
        if (same_cluster_count > 0) {
            a_i /= same_cluster_count;
        }
        
        // 计算点i到其他簇的最小平均距离 b(i)
        double b_i = std::numeric_limits<double>::max();
        
        for (int cluster = 0; cluster < k; cluster++) {
            if (cluster != assignments[i]) {
                double avg_dist = 0;
                int other_cluster_count = 0;
                
                for (size_t j = 0; j < points.size(); j++) {
                    if (assignments[j] == cluster) {
                        avg_dist += points[i].distanceTo(points[j]);
                        other_cluster_count++;
                    }
                }
                
                if (other_cluster_count > 0) {
                    avg_dist /= other_cluster_count;
                    b_i = std::min(b_i, avg_dist);
                }
            }
        }
        
        // 计算轮廓系数
        double max_val = std::max(a_i, b_i);
        if (max_val > 0) {
            silhouette_values[i] = (b_i - a_i) / max_val;
        }
    }
    
    // 返回平均轮廓系数
    return std::accumulate(silhouette_values.begin(), silhouette_values.end(), 0.0) / 
           silhouette_values.size();
}

KMeansClustering::ClusteringResult KMeansClustering::Cluster(const std::vector<TaskPoint>& points) {
    ClusteringResult result;
    
    if (points.size() < params_.k) {
        std::cerr << "[K-means] 点数少于簇数" << std::endl;
        return result;
    }
    
    // 设置随机种子
    random_gen_.seed(params_.random_seed);
    
    // 初始化中心
    if (params_.use_kmeans_plus) {
        result.centers = InitializeCentersPlusPlus(points, params_.k);
    } else {
        result.centers = InitializeCentersRandom(points, params_.k);
    }
    
    double prev_distance = std::numeric_limits<double>::max();
    result.converged = false;
    
    // 迭代优化
    for (result.iterations = 0; result.iterations < params_.max_iterations; result.iterations++) {
        // 分配点到中心
        result.assignments = AssignPointsToCenters(points, result.centers);
        
        // 更新中心
        UpdateCenters(result.centers, points, result.assignments);
        
        // 计算总距离
        result.total_distance = CalculateTotalDistance(points, result.centers, result.assignments);
        
        // 检查收敛
        double improvement = prev_distance - result.total_distance;
        if (improvement >= 0 && improvement < params_.convergence_threshold) {
            result.converged = true;
            break;
        }
        
        prev_distance = result.total_distance;
    }
    
    // 计算轮廓系数
    result.silhouette_score = CalculateSilhouetteScore(points, result.assignments, params_.k);
    
    std::cout << "[K-means] 聚类完成: " << params_.k << " 个簇, "
              << result.iterations << " 次迭代, "
              << "总距离: " << result.total_distance << ", "
              << "轮廓系数: " << result.silhouette_score << std::endl;
    
    return result;
}

int KMeansClustering::FindOptimalK(const std::vector<TaskPoint>& points,
                                  int min_k, int max_k) {
    std::vector<double> scores;
    std::vector<double> distances;
    
    for (int k = min_k; k <= max_k; k++) {
        params_.k = k;
        auto result = Cluster(points);
        scores.push_back(result.silhouette_score);
        distances.push_back(result.total_distance);
    }
    
    // 使用肘部法则
    // 计算二阶导数找到拐点
    int best_k = min_k;
    double max_curvature = 0;
    
    for (int i = 1; i < distances.size() - 1; i++) {
        double curvature = distances[i-1] - 2*distances[i] + distances[i+1];
        if (curvature > max_curvature) {
            max_curvature = curvature;
            best_k = min_k + i;
        }
    }
    
    // 也考虑轮廓系数
    auto max_score_it = std::max_element(scores.begin(), scores.end());
    int k_by_score = min_k + std::distance(scores.begin(), max_score_it);
    
    // 综合考虑
    best_k = (best_k + k_by_score) / 2;
    
    std::cout << "[K-means] 最优K值: " << best_k << std::endl;
    
    return best_k;
}

KMeansClustering::ClusteringResult KMeansClustering::ClusterMultipleTimes(
    const std::vector<TaskPoint>& points, int num_runs) {
    
    ClusteringResult best_result;
    double best_score = -1;
    
    for (int run = 0; run < num_runs; run++) {
        params_.random_seed = 42 + run;  // 不同的种子
        auto result = Cluster(points);
        
        if (result.silhouette_score > best_score) {
            best_score = result.silhouette_score;
            best_result = result;
        }
    }
    
    std::cout << "[K-means] 多次运行最佳结果: 轮廓系数 = " << best_score << std::endl;
    
    return best_result;
}

void KMeansClustering::IncrementalUpdate(ClusteringResult& result,
                                        const TaskPoint& new_point) {
    // 找到最近的中心
    double min_dist = std::numeric_limits<double>::max();
    int best_center = 0;
    
    for (const auto& center : result.centers) {
        double dist = center.DistanceTo(new_point);
        if (dist < min_dist) {
            min_dist = dist;
            best_center = center.id;
        }
    }
    
    // 添加到最近的簇
    result.centers[best_center].member_ids.push_back(new_point.id);
    result.assignments.push_back(best_center);
    result.total_distance += min_dist;
    
    std::cout << "[K-means] 增量更新: 新点分配到簇 " << best_center << std::endl;
}

KMeansClustering::ClusteringResult KMeansClustering::AdaptiveClustering(
    const std::vector<TaskPoint>& points, double max_cluster_size) {
    
    // 估算需要的簇数
    double total_area = 0;
    
    if (points.size() >= 2) {
        double min_x = points[0].x, max_x = points[0].x;
        double min_y = points[0].y, max_y = points[0].y;
        
        for (const auto& p : points) {
            min_x = std::min(min_x, p.x);
            max_x = std::max(max_x, p.x);
            min_y = std::min(min_y, p.y);
            max_y = std::max(max_y, p.y);
        }
        
        total_area = (max_x - min_x) * (max_y - min_y);
    }
    
    int estimated_k = std::max(2, static_cast<int>(sqrt(total_area / (max_cluster_size * max_cluster_size))));
    estimated_k = std::min(estimated_k, static_cast<int>(points.size() / 3));
    
    params_.k = estimated_k;
    
    std::cout << "[K-means] 自适应聚类: 估算K = " << estimated_k << std::endl;
    
    return Cluster(points);
}
