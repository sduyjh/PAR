#include "AdvancedTaskScheduler.h"
#include <iostream>
#include <algorithm>
#include <random>
#include <cmath>
#include <chrono>

// ===================== 调度优化器实现 =====================

ScheduleOptimizer::ScheduleOptimizer() {
    config_.use_genetic_algorithm = false;
    config_.use_simulated_annealing = true;
    config_.use_local_search = true;
    config_.max_iterations = 1000;
    config_.convergence_threshold = 0.001;
    config_.time_limit = 10.0;
}

std::vector<ScheduledTask> ScheduleOptimizer::Optimize(
    const std::vector<ScheduledTask>& initial_schedule) {
    
    auto start_time = std::chrono::steady_clock::now();
    std::vector<ScheduledTask> best_solution = initial_schedule;
    double best_cost = EvaluateSolution(best_solution);
    
    std::cout << "[Optimizer] 开始优化，初始成本: " << best_cost << std::endl;
    
    // 应用选定的优化算法
    if (config_.use_genetic_algorithm) {
        auto ga_solution = GeneticAlgorithm(best_solution);
        double ga_cost = EvaluateSolution(ga_solution);
        if (ga_cost < best_cost) {
            best_solution = ga_solution;
            best_cost = ga_cost;
        }
    }
    
    if (config_.use_simulated_annealing) {
        auto sa_solution = SimulatedAnnealing(best_solution);
        double sa_cost = EvaluateSolution(sa_solution);
        if (sa_cost < best_cost) {
            best_solution = sa_solution;
            best_cost = sa_cost;
        }
    }
    
    if (config_.use_local_search) {
        auto ls_solution = LocalSearch(best_solution);
        double ls_cost = EvaluateSolution(ls_solution);
        if (ls_cost < best_cost) {
            best_solution = ls_solution;
            best_cost = ls_cost;
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(end_time - start_time).count();
    
    std::cout << "[Optimizer] 优化完成，最终成本: " << best_cost 
              << ", 耗时: " << elapsed << "秒" << std::endl;
    
    return best_solution;
}

std::vector<ScheduledTask> ScheduleOptimizer::SimulatedAnnealing(
    const std::vector<ScheduledTask>& initial) {
    
    std::vector<ScheduledTask> current = initial;
    std::vector<ScheduledTask> best = initial;
    double current_cost = EvaluateSolution(current);
    double best_cost = current_cost;
    
    // 模拟退火参数
    double temperature = 1000.0;
    double cooling_rate = 0.995;
    double min_temperature = 1.0;
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(0.0, 1.0);
    std::uniform_int_distribution<> task_dis(0, current.size() - 1);
    
    int iteration = 0;
    
    while (temperature > min_temperature && iteration < config_.max_iterations) {
        // 生成邻域解
        std::vector<ScheduledTask> neighbor = current;
        
        // 随机选择操作：交换或移动
        if (dis(gen) < 0.5 && neighbor.size() >= 2) {
            // 交换两个任务
            int i = task_dis(gen);
            int j = task_dis(gen);
            if (i != j) {
                neighbor = SwapTasks(neighbor, i, j);
            }
        } else {
            // 移动任务到另一个车辆
            if (!neighbor.empty()) {
                int task_idx = task_dis(gen);
                
                // 获取所有车辆ID
                std::set<int> vehicle_ids;
                for (const auto& task : neighbor) {
                    vehicle_ids.insert(task.vehicle_id);
                }
                
                if (vehicle_ids.size() > 1) {
                    std::vector<int> vehicles(vehicle_ids.begin(), vehicle_ids.end());
                    std::uniform_int_distribution<> vehicle_dis(0, vehicles.size() - 1);
                    int new_vehicle = vehicles[vehicle_dis(gen)];
                    
                    if (new_vehicle != neighbor[task_idx].vehicle_id) {
                        neighbor = MoveTask(neighbor, task_idx, new_vehicle);
                    }
                }
            }
        }
        
        // 计算新解的成本
        double neighbor_cost = EvaluateSolution(neighbor);
        double delta = neighbor_cost - current_cost;
        
        // 接受准则
        if (delta < 0 || dis(gen) < exp(-delta / temperature)) {
            current = neighbor;
            current_cost = neighbor_cost;
            
            if (current_cost < best_cost) {
                best = current;
                best_cost = current_cost;
            }
        }
        
        // 降温
        temperature *= cooling_rate;
        iteration++;
        
        if (iteration % 100 == 0) {
            std::cout << "[SA] 迭代 " << iteration 
                      << ", 温度: " << temperature 
                      << ", 当前成本: " << current_cost 
                      << ", 最佳成本: " << best_cost << std::endl;
        }
    }
    
    return best;
}

std::vector<ScheduledTask> ScheduleOptimizer::LocalSearch(
    const std::vector<ScheduledTask>& initial) {
    
    std::vector<ScheduledTask> current = initial;
    double current_cost = EvaluateSolution(current);
    bool improved = true;
    int iteration = 0;
    
    std::cout << "[LocalSearch] 开始局部搜索，初始成本: " << current_cost << std::endl;
    
    while (improved && iteration < config_.max_iterations) {
        improved = false;
        
        // 尝试所有可能的交换
        for (size_t i = 0; i < current.size(); i++) {
            for (size_t j = i + 1; j < current.size(); j++) {
                auto neighbor = SwapTasks(current, i, j);
                double neighbor_cost = EvaluateSolution(neighbor);
                
                if (neighbor_cost < current_cost) {
                    current = neighbor;
                    current_cost = neighbor_cost;
                    improved = true;
                    break;
                }
            }
            if (improved) break;
        }
        
        // 尝试任务迁移
        if (!improved) {
            // 获取所有车辆ID
            std::set<int> vehicle_ids;
            for (const auto& task : current) {
                vehicle_ids.insert(task.vehicle_id);
            }
            
            for (size_t i = 0; i < current.size(); i++) {
                for (int vehicle_id : vehicle_ids) {
                    if (vehicle_id != current[i].vehicle_id) {
                        auto neighbor = MoveTask(current, i, vehicle_id);
                        double neighbor_cost = EvaluateSolution(neighbor);
                        
                        if (neighbor_cost < current_cost) {
                            current = neighbor;
                            current_cost = neighbor_cost;
                            improved = true;
                            break;
                        }
                    }
                }
                if (improved) break;
            }
        }
        
        iteration++;
    }
    
    std::cout << "[LocalSearch] 完成，迭代次数: " << iteration 
              << ", 最终成本: " << current_cost << std::endl;
    
    return current;
}

std::vector<ScheduledTask> ScheduleOptimizer::GeneticAlgorithm(
    const std::vector<ScheduledTask>& initial) {
    
    // 简化的遗传算法实现
    const int population_size = 50;
    const int generations = 100;
    const double mutation_rate = 0.1;
    const double crossover_rate = 0.7;
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(0.0, 1.0);
    
    // 初始化种群
    std::vector<std::vector<ScheduledTask>> population(population_size);
    population[0] = initial;
    
    // 生成初始种群
    for (int i = 1; i < population_size; i++) {
        population[i] = initial;
        std::shuffle(population[i].begin(), population[i].end(), gen);
    }
    
    std::vector<ScheduledTask> best_solution = initial;
    double best_fitness = EvaluateSolution(best_solution);
    
    for (int generation = 0; generation < generations; generation++) {
        // 评估适应度
        std::vector<double> fitness(population_size);
        for (int i = 0; i < population_size; i++) {
            fitness[i] = 1.0 / (1.0 + EvaluateSolution(population[i]));
            
            if (fitness[i] > best_fitness) {
                best_fitness = fitness[i];
                best_solution = population[i];
            }
        }
        
        // 选择和繁殖
        std::vector<std::vector<ScheduledTask>> new_population;
        
        while (new_population.size() < population_size) {
            // 轮盘赌选择
            double total_fitness = std::accumulate(fitness.begin(), fitness.end(), 0.0);
            
            auto select_parent = [&]() {
                double r = dis(gen) * total_fitness;
                double cumsum = 0;
                for (int i = 0; i < population_size; i++) {
                    cumsum += fitness[i];
                    if (cumsum >= r) return i;
                }
                return population_size - 1;
            };
            
            int parent1_idx = select_parent();
            int parent2_idx = select_parent();
            
            // 交叉
            if (dis(gen) < crossover_rate) {
                // 简单的单点交叉
                auto child = population[parent1_idx];
                
                if (!child.empty()) {
                    int crossover_point = std::uniform_int_distribution<>(0, child.size() - 1)(gen);
                    for (int i = crossover_point; i < child.size(); i++) {
                        if (i < population[parent2_idx].size()) {
                            child[i].vehicle_id = population[parent2_idx][i].vehicle_id;
                        }
                    }
                }
                
                // 变异
                if (dis(gen) < mutation_rate && child.size() >= 2) {
                    int i = std::uniform_int_distribution<>(0, child.size() - 1)(gen);
                    int j = std::uniform_int_distribution<>(0, child.size() - 1)(gen);
                    if (i != j) {
                        child = SwapTasks(child, i, j);
                    }
                }
                
                new_population.push_back(child);
            } else {
                new_population.push_back(population[parent1_idx]);
            }
        }
        
        population = new_population;
        
        if (generation % 20 == 0) {
            std::cout << "[GA] 代数 " << generation 
                      << ", 最佳适应度: " << best_fitness << std::endl;
        }
    }
    
    return best_solution;
}

double ScheduleOptimizer::EvaluateSolution(const std::vector<ScheduledTask>& solution) {
    if (solution.empty()) return 0;
    
    double total_cost = 0;
    
    // 计算完成时间
    double makespan = 0;
    for (const auto& task : solution) {
        makespan = std::max(makespan, task.end_time);
    }
    total_cost += makespan * 1.0;
    
    // 计算总等待时间
    double total_waiting = 0;
    for (const auto& task : solution) {
        total_waiting += task.start_time;
    }
    total_cost += total_waiting * 0.5;
    
    // 计算负载不均衡度
    std::map<int, double> vehicle_load;
    for (const auto& task : solution) {
        vehicle_load[task.vehicle_id] += task.duration;
    }
    
    if (vehicle_load.size() > 1) {
        double mean = 0;
        for (const auto& pair : vehicle_load) {
            mean += pair.second;
        }
        mean /= vehicle_load.size();
        
        double variance = 0;
        for (const auto& pair : vehicle_load) {
            variance += pow(pair.second - mean, 2);
        }
        variance /= vehicle_load.size();
        
        total_cost += sqrt(variance) * 0.3;
    }
    
    return total_cost;
}

std::vector<ScheduledTask> ScheduleOptimizer::SwapTasks(
    const std::vector<ScheduledTask>& solution, int i, int j) {
    
    if (i >= solution.size() || j >= solution.size() || i == j) {
        return solution;
    }
    
    std::vector<ScheduledTask> new_solution = solution;
    std::swap(new_solution[i], new_solution[j]);
    
    // 重新计算受影响任务的时间
    // 这里简化处理，实际应该重新调度
    
    return new_solution;
}

std::vector<ScheduledTask> ScheduleOptimizer::MoveTask(
    const std::vector<ScheduledTask>& solution, int task_idx, int new_vehicle) {
    
    if (task_idx >= solution.size()) {
        return solution;
    }
    
    std::vector<ScheduledTask> new_solution = solution;
    new_solution[task_idx].vehicle_id = new_vehicle;
    
    // 重新计算该车辆上任务的时间
    double current_time = 0;
    for (auto& task : new_solution) {
        if (task.vehicle_id == new_vehicle) {
            task.start_time = current_time;
            task.end_time = task.start_time + task.duration;
            current_time = task.end_time;
        }
    }
    
    return new_solution;
}

std::vector<ScheduledTask> ScheduleOptimizer::MultiObjectiveOptimize(
    const std::vector<ScheduledTask>& initial,
    const std::vector<std::function<double(const std::vector<ScheduledTask>&)>>& objectives,
    const std::vector<double>& weights) {
    
    if (objectives.size() != weights.size()) {
        std::cerr << "[Optimizer] 目标函数和权重数量不匹配" << std::endl;
        return initial;
    }
    
    // 定义多目标评估函数
    auto multi_objective_eval = [&](const std::vector<ScheduledTask>& solution) {
        double total_score = 0;
        for (size_t i = 0; i < objectives.size(); i++) {
            total_score += weights[i] * objectives[i](solution);
        }
        return total_score;
    };
    
    // 使用模拟退火进行多目标优化
    std::vector<ScheduledTask> current = initial;
    std::vector<ScheduledTask> best = initial;
    double current_score = multi_objective_eval(current);
    double best_score = current_score;
    
    double temperature = 1000.0;
    double cooling_rate = 0.995;
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(0.0, 1.0);
    
    for (int iter = 0; iter < config_.max_iterations; iter++) {
        // 生成邻域解
        std::vector<ScheduledTask> neighbor = current;
        
        if (neighbor.size() >= 2) {
            int i = std::uniform_int_distribution<>(0, neighbor.size() - 1)(gen);
            int j = std::uniform_int_distribution<>(0, neighbor.size() - 1)(gen);
            if (i != j) {
                neighbor = SwapTasks(neighbor, i, j);
            }
        }
        
        double neighbor_score = multi_objective_eval(neighbor);
        double delta = neighbor_score - current_score;
        
        if (delta < 0 || dis(gen) < exp(-delta / temperature)) {
            current = neighbor;
            current_score = neighbor_score;
            
            if (current_score < best_score) {
                best = current;
                best_score = current_score;
            }
        }
        
        temperature *= cooling_rate;
    }
    
    std::cout << "[MultiObjective] 优化完成，最佳分数: " << best_score << std::endl;
    
    return best;
}

void ScheduleOptimizer::IncrementalOptimize(std::vector<ScheduledTask>& schedule,
                                           const ScheduledTask& new_task) {
    // 添加新任务
    schedule.push_back(new_task);
    
    // 局部优化
    double current_cost = EvaluateSolution(schedule);
    bool improved = true;
    
    while (improved) {
        improved = false;
        
        // 只优化与新任务相关的部分
        int new_task_idx = schedule.size() - 1;
        
        for (size_t i = 0; i < schedule.size() - 1; i++) {
            auto neighbor = SwapTasks(schedule, i, new_task_idx);
            double neighbor_cost = EvaluateSolution(neighbor);
            
            if (neighbor_cost < current_cost) {
                schedule = neighbor;
                current_cost = neighbor_cost;
                improved = true;
                break;
            }
        }
    }
}
