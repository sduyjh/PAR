#include "GurobiTaskAllocator.h"
#include <cmath>
#include <numeric>

GurobiTaskAllocator::GurobiTaskAllocator() : env(nullptr), model(nullptr) {
    InitializeGurobi();
}

GurobiTaskAllocator::~GurobiTaskAllocator() {
    CleanupGurobi();
}

void GurobiTaskAllocator::InitializeGurobi() {
    try {
        env = new GRBEnv();
        if (!DEBUG_TASK_ALLOC) {
            env->set(GRB_INT_PAR_OUTPUTFLAG, 0);
        }
    } catch (GRBException& e) {
        std::cerr << "[ERROR] Gurobi初始化失败: " << e.getMessage() << std::endl;
        env = nullptr;
    }
}

void GurobiTaskAllocator::CleanupGurobi() {
    if (model) {
        delete model;
        model = nullptr;
    }
    if (env) {
        delete env;
        env = nullptr;
    }
}

bool GurobiTaskAllocator::AllocateTasks(const std::vector<Task>& tasks,
                                        const std::vector<UAVCapability>& uavs,
                                        AllocationResult& result) {
    if (!env) {
        std::cerr << "[ERROR] Gurobi环境未初始化" << std::endl;
        return false;
    }
    
    try {
        // 创建新模型
        model = new GRBModel(*env);
        model->set(GRB_StringParam_ModelName, "TaskAllocation");
        
        // 设置求解参数
        model->set(GRB_DoubleParam_MIPGap, solver_mip_gap);
        model->set(GRB_DoubleParam_TimeLimit, solver_time_limit);
        
        if (DEBUG_TASK_ALLOC) {
            std::cout << "分配 " << tasks.size() << " 个任务给 " 
                     << uavs.size() << " 架UAV" << std::endl;
        }
        
        // 构建基础模型
        BuildBaseModel(tasks, uavs);
        
        // 创建决策变量
        CreateAllocationVariables(tasks.size(), uavs.size());
        CreateSequenceVariables(tasks.size(), uavs.size());
        CreateTimeVariables(tasks.size(), uavs.size());
        
        // 添加约束
        AddAssignmentConstraints(tasks.size(), uavs.size());
        AddCapabilityConstraints(tasks, uavs);
        AddSequenceConstraints(tasks.size(), uavs.size());
        AddTimeConstraints(tasks, uavs);
        AddDeadlineConstraints(tasks);
        AddBalanceConstraints(tasks.size(), uavs.size());
        
        // 设置目标函数
        SetMultiObjective();
        
        // 求解
        model->optimize();
        
        // 检查求解状态
        int status = model->get(GRB_IntAttr_Status);
        if (status == GRB_OPTIMAL || status == GRB_SUBOPTIMAL) {
            bool success = ExtractAllocation(result, tasks, uavs);
            
            if (DEBUG_TASK_ALLOC && success) {
                result.PrintSummary();
            }
            
            delete model;
            model = nullptr;
            return success;
        } else {
            std::cerr << "[WARNING] 未找到可行的任务分配方案 (status=" << status << ")" << std::endl;
            delete model;
            model = nullptr;
            return false;
        }
        
    } catch (GRBException& e) {
        std::cerr << "[ERROR] Gurobi异常: " << e.getMessage() << std::endl;
        if (model) {
            delete model;
            model = nullptr;
        }
        return false;
    }
}

void GurobiTaskAllocator::BuildBaseModel(const std::vector<Task>& tasks,
                                         const std::vector<UAVCapability>& uavs) {
    // 基础模型设置
    model->set(GRB_IntParam_Method, 2); // Barrier method for continuous relaxation
    model->set(GRB_IntParam_Presolve, 2); // Aggressive presolve
    model->set(GRB_IntParam_Cuts, 2); // Aggressive cuts
}

void GurobiTaskAllocator::CreateAllocationVariables(int num_tasks, int num_uavs) {
    // 创建分配变量 x[i,j]: 任务i是否分配给UAVj
    for (int i = 0; i < num_tasks; i++) {
        for (int j = 0; j < num_uavs; j++) {
            std::string var_name = "x_" + std::to_string(i) + "_" + std::to_string(j);
            GRBVar var = model->addVar(0.0, 1.0, 0.0, GRB_BINARY, var_name);
            x_vars[std::make_pair(i, j)] = var;
        }
    }
}

void GurobiTaskAllocator::CreateSequenceVariables(int num_tasks, int num_uavs) {
    // 创建顺序变量 y[i,j]: 任务i在UAVj上的执行位置
    for (int i = 0; i < num_tasks; i++) {
        for (int j = 0; j < num_uavs; j++) {
            std::string var_name = "y_" + std::to_string(i) + "_" + std::to_string(j);
            GRBVar var = model->addVar(0.0, num_tasks, 0.0, GRB_INTEGER, var_name);
            y_vars[std::make_pair(i, j)] = var;
        }
    }
}

void GurobiTaskAllocator::CreateTimeVariables(int num_tasks, int num_uavs) {
    // 创建时间变量
    // t[j]: UAVj的完成时间
    for (int j = 0; j < num_uavs; j++) {
        std::string var_name = "t_" + std::to_string(j);
        GRBVar var = model->addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS, var_name);
        t_vars[j] = var;
    }
    
    // s[i,j]: 任务i在UAVj上的开始时间
    for (int i = 0; i < num_tasks; i++) {
        for (int j = 0; j < num_uavs; j++) {
            std::string var_name = "s_" + std::to_string(i) + "_" + std::to_string(j);
            GRBVar var = model->addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS, var_name);
            s_vars[std::make_pair(i, j)] = var;
        }
    }
    
    // makespan: 总完成时间
    makespan = model->addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS, "makespan");
}

void GurobiTaskAllocator::AddAssignmentConstraints(int num_tasks, int num_uavs) {
    // 每个任务必须被恰好一个UAV执行
    for (int i = 0; i < num_tasks; i++) {
        GRBLinExpr sum = 0;
        for (int j = 0; j < num_uavs; j++) {
            auto it = x_vars.find(std::make_pair(i, j));
            if (it != x_vars.end()) {
                sum += it->second;
            }
        }
        model->addConstr(sum == 1, "assign_task_" + std::to_string(i));
    }
}

void GurobiTaskAllocator::AddCapabilityConstraints(const std::vector<Task>& tasks,
                                                   const std::vector<UAVCapability>& uavs) {
    // UAV能力约束: 只能执行其能力范围内的任务
    for (size_t i = 0; i < tasks.size(); i++) {
        for (size_t j = 0; j < uavs.size(); j++) {
            // 检查UAV是否能执行该类型任务
            if (uavs[j].capable_tasks.find(tasks[i].type) == uavs[j].capable_tasks.end()) {
                auto it = x_vars.find(std::make_pair(i, j));
                if (it != x_vars.end()) {
                    model->addConstr(it->second == 0, 
                                   "capability_" + std::to_string(i) + "_" + std::to_string(j));
                }
            }
        }
    }
}

void GurobiTaskAllocator::AddSequenceConstraints(int num_tasks, int num_uavs) {
    // 顺序约束: 如果任务分配给UAV，则必须有执行顺序
    for (int i = 0; i < num_tasks; i++) {
        for (int j = 0; j < num_uavs; j++) {
            auto x_it = x_vars.find(std::make_pair(i, j));
            auto y_it = y_vars.find(std::make_pair(i, j));
            
            if (x_it != x_vars.end() && y_it != y_vars.end()) {
                // 如果x[i,j] = 0, 则y[i,j] = 0
                model->addConstr(y_it->second <= num_tasks * x_it->second,
                               "seq_if_assigned_" + std::to_string(i) + "_" + std::to_string(j));
                
                // 如果x[i,j] = 1, 则y[i,j] >= 1
                model->addConstr(y_it->second >= x_it->second,
                               "seq_positive_" + std::to_string(i) + "_" + std::to_string(j));
            }
        }
    }
}

void GurobiTaskAllocator::AddTimeConstraints(const std::vector<Task>& tasks,
                                            const std::vector<UAVCapability>& uavs) {
    // 时间约束
    for (size_t j = 0; j < uavs.size(); j++) {
        GRBLinExpr total_time = 0;
        
        for (size_t i = 0; i < tasks.size(); i++) {
            auto x_it = x_vars.find(std::make_pair(i, j));
            if (x_it != x_vars.end()) {
                // 计算任务执行时间
                double task_time = CalculateTaskTime(tasks[i], uavs[j]);
                total_time += task_time * x_it->second;
            }
        }
        
        // UAV完成时间
        auto t_it = t_vars.find(j);
        if (t_it != t_vars.end()) {
            model->addConstr(t_it->second >= total_time,
                           "uav_time_" + std::to_string(j));
            
            // Makespan约束
            model->addConstr(makespan >= t_it->second,
                           "makespan_" + std::to_string(j));
        }
    }
}

void GurobiTaskAllocator::AddDeadlineConstraints(const std::vector<Task>& tasks) {
    // 截止时间约束
    for (size_t i = 0; i < tasks.size(); i++) {
        for (auto& s_entry : s_vars) {
            if (s_entry.first.first == static_cast<int>(i)) {
                // 任务必须在截止时间前开始
                model->addConstr(s_entry.second <= tasks[i].deadline,
                               "deadline_" + std::to_string(i));
            }
        }
    }
}

void GurobiTaskAllocator::AddBalanceConstraints(int num_tasks, int num_uavs) {
    // 负载均衡约束: 限制每个UAV的最大任务数
    int max_tasks_per_uav = (num_tasks + num_uavs - 1) / num_uavs + 1; // 向上取整+1
    
    for (int j = 0; j < num_uavs; j++) {
        GRBLinExpr task_count = 0;
        for (int i = 0; i < num_tasks; i++) {
            auto it = x_vars.find(std::make_pair(i, j));
            if (it != x_vars.end()) {
                task_count += it->second;
            }
        }
        model->addConstr(task_count <= max_tasks_per_uav,
                       "balance_" + std::to_string(j));
    }
}

void GurobiTaskAllocator::SetMultiObjective() {
    GRBQuadExpr obj = 0;  // Changed to GRBQuadExpr to handle quadratic terms
    
    // 1. 最小化总完成时间
    obj += weight_time * makespan;
    
    // 2. 最小化负载不均衡度
    GRBQuadExpr balance_obj = 0;
    int num_uavs = t_vars.size();
    for (auto& t1 : t_vars) {
        for (auto& t2 : t_vars) {
            if (t1.first != t2.first) {
                // (t_i - t_j)^2
                balance_obj += (t1.second - t2.second) * (t1.second - t2.second);
            }
        }
    }
    obj += weight_balance * balance_obj / (num_uavs * num_uavs);
    
    // 3. 最小化总能耗（简化为总飞行距离）
    // 这里需要根据实际任务位置计算
    
    model->setObjective(obj, GRB_MINIMIZE);
}

bool GurobiTaskAllocator::ExtractAllocation(AllocationResult& result,
                                           const std::vector<Task>& tasks,
                                           const std::vector<UAVCapability>& uavs) {
    result.uav_to_tasks.clear();
    result.task_to_uav.clear();
    result.task_times.clear();
    
    try {
        // 提取分配结果
        for (auto& x_entry : x_vars) {
            if (x_entry.second.get(GRB_DoubleAttr_X) > 0.5) {
                int task_id = x_entry.first.first;
                int uav_id = x_entry.first.second;
                
                result.uav_to_tasks[uav_id].push_back(task_id);
                result.task_to_uav[task_id] = uav_id;
            }
        }
        
        // 提取时间信息
        result.total_completion_time = makespan.get(GRB_DoubleAttr_X);
        result.max_individual_time = 0.0;
        
        for (auto& t_entry : t_vars) {
            double time = t_entry.second.get(GRB_DoubleAttr_X);
            result.max_individual_time = std::max(result.max_individual_time, time);
        }
        
        // 计算负载均衡得分
        result.load_balance_score = CalculateLoadBalance(result);
        
        return true;
        
    } catch (GRBException& e) {
        std::cerr << "[ERROR] 提取分配结果失败: " << e.getMessage() << std::endl;
        return false;
    }
}

double GurobiTaskAllocator::CalculateTaskTime(const Task& task, const UAVCapability& uav) {
    // 飞行时间 + 执行时间
    double flight_time = std::sqrt(task.x * task.x + task.y * task.y) / uav.max_speed;
    double execution_time = task.workload / uav.efficiency_factor;
    double hover_time = task.requires_hover ? task.hover_time : 0.0;
    
    return flight_time + execution_time + hover_time;
}

double GurobiTaskAllocator::CalculateLoadBalance(const AllocationResult& result) {
    if (result.uav_to_tasks.empty()) return 0.0;
    
    std::vector<int> task_counts;
    for (const auto& pair : result.uav_to_tasks) {
        task_counts.push_back(pair.second.size());
    }
    
    double mean = std::accumulate(task_counts.begin(), task_counts.end(), 0.0) / task_counts.size();
    double variance = 0.0;
    
    for (int count : task_counts) {
        variance += (count - mean) * (count - mean);
    }
    variance /= task_counts.size();
    
    // 返回标准差的倒数作为均衡得分（越大越均衡）
    return variance > 0 ? 1.0 / std::sqrt(variance) : 1.0;
}

// 其他方法实现...
bool GurobiTaskAllocator::FairAllocation(const std::vector<Task>& tasks,
                                        const std::vector<UAVCapability>& uavs,
                                        AllocationResult& result) {
    // 设置权重以优先考虑公平性
    double old_balance = weight_balance;
    weight_balance = 0.7;  // 增加均衡权重
    weight_time = 0.3;
    
    bool success = AllocateTasks(tasks, uavs, result);
    
    // 恢复原始权重
    weight_balance = old_balance;
    
    return success;
}
