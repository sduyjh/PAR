#include "PerformanceTester.h"
#include "AdvancedTaskScheduler.h"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <random>
#include <cmath>
#include <iomanip>
#include <sstream>

#ifdef _WIN32
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#include <unistd.h>
#endif

// ===================== 测试场景实现 =====================

TestScenario::TestScenario() {
    config_.name = "Default";
    config_.num_tasks = 100;
    config_.num_vehicles = 5;
}

TestScenario::TestScenario(const ScenarioConfig& config) : config_(config) {
}

void TestScenario::GenerateTasks() {
    generated_tasks_.clear();
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> duration_dist(config_.task_duration_mean, 
                                            config_.task_duration_stddev);
    std::exponential_distribution<> arrival_dist(config_.task_arrival_rate);
    std::uniform_real_distribution<> priority_dist(0.1, 1.0);
    std::uniform_real_distribution<> location_dist(-500, 500);
    
    double current_time = 0;
    
    for (int i = 0; i < config_.num_tasks; i++) {
        ScheduledTask task;
        task.id = i;
        task.priority = priority_dist(gen);
        task.duration = std::max(10.0, duration_dist(gen));
        task.energy_required = task.duration * 10; // 简化计算
        task.location.x = location_dist(gen);
        task.location.y = location_dist(gen);
        task.status = ScheduledTask::WAITING;
        
        // 计算到达时间
        if (config_.enable_dynamics) {
            current_time += arrival_dist(gen);
            task.start_time = current_time;
        } else {
            task.start_time = 0;
        }
        
        generated_tasks_.push_back(task);
    }
    
    std::cout << "[Scenario] 生成 " << generated_tasks_.size() 
              << " 个任务，场景: " << config_.name << std::endl;
}

void TestScenario::GenerateVehicles(std::vector<AdvancedTaskScheduler::VehicleState>& vehicles) {
    vehicles.clear();
    
    for (int i = 0; i < config_.num_vehicles; i++) {
        AdvancedTaskScheduler::VehicleState vehicle;
        vehicle.id = i;
        vehicle.type = (i < config_.num_vehicles / 2) ? 0 : 1; // 一半UAV，一半UGV
        vehicle.current_time = 0;
        vehicle.next_available_time = 0;
        vehicle.current_location = {0, 0};
        vehicle.energy_level = 1000;
        vehicle.max_energy = 1000;
        vehicle.speed = (vehicle.type == 0) ? 15.0 : 5.0;
        vehicle.current_task_id = -1;
        vehicle.total_idle_time = 0;
        vehicle.total_work_time = 0;
        
        vehicles.push_back(vehicle);
    }
}

PerformanceMetrics TestScenario::Execute(AdvancedTaskScheduler& scheduler) {
    auto start_time = std::chrono::steady_clock::now();
    
    // 添加任务到调度器
    scheduler.AddTasks(generated_tasks_);
    
    // 执行调度
    auto result = scheduler.ScheduleTasks();
    
    auto end_time = std::chrono::steady_clock::now();
    
    // 计算性能指标
    PerformanceMetrics metrics;
    metrics.total_execution_time = std::chrono::duration<double>(end_time - start_time).count();
    metrics.total_tasks_processed = result.scheduled_tasks.size();
    metrics.successful_tasks = result.completed_tasks;
    metrics.failed_tasks = result.failed_tasks;
    
    if (!result.scheduled_tasks.empty()) {
        metrics.avg_task_completion_time = result.avg_turnaround_time;
        metrics.throughput = metrics.total_tasks_processed / metrics.total_execution_time;
        metrics.load_balance_factor = result.load_balance_factor;
        metrics.resource_utilization = result.resource_utilization;
        
        // 计算最大最小完成时间
        metrics.max_task_completion_time = 0;
        metrics.min_task_completion_time = std::numeric_limits<double>::max();
        
        for (const auto& task : result.scheduled_tasks) {
            double completion_time = task.end_time - task.start_time;
            metrics.max_task_completion_time = std::max(metrics.max_task_completion_time, 
                                                       completion_time);
            metrics.min_task_completion_time = std::min(metrics.min_task_completion_time, 
                                                       completion_time);
        }
    }
    
    metrics.efficiency_ratio = static_cast<double>(metrics.successful_tasks) / 
                              metrics.total_tasks_processed;
    
    return metrics;
}

TestScenario TestScenario::CreateLightLoadScenario() {
    ScenarioConfig config;
    config.name = "Light Load";
    config.num_tasks = 50;
    config.num_vehicles = 10;
    config.task_arrival_rate = 0.5;
    config.task_duration_mean = 30;
    config.task_duration_stddev = 10;
    
    return TestScenario(config);
}

TestScenario TestScenario::CreateHeavyLoadScenario() {
    ScenarioConfig config;
    config.name = "Heavy Load";
    config.num_tasks = 500;
    config.num_vehicles = 10;
    config.task_arrival_rate = 5.0;
    config.task_duration_mean = 120;
    config.task_duration_stddev = 40;
    
    return TestScenario(config);
}

TestScenario TestScenario::CreateBurstScenario() {
    ScenarioConfig config;
    config.name = "Burst";
    config.num_tasks = 200;
    config.num_vehicles = 5;
    config.task_arrival_rate = 20.0;  // 高到达率
    config.task_duration_mean = 60;
    config.task_duration_stddev = 20;
    config.enable_dynamics = true;
    
    return TestScenario(config);
}

TestScenario TestScenario::CreateComplexScenario() {
    ScenarioConfig config;
    config.name = "Complex";
    config.num_tasks = 300;
    config.num_vehicles = 8;
    config.task_arrival_rate = 2.0;
    config.task_duration_mean = 90;
    config.task_duration_stddev = 30;
    config.enable_dependencies = true;
    config.enable_resources = true;
    config.enable_dynamics = true;
    config.failure_probability = 0.05;
    
    return TestScenario(config);
}

// ===================== 基准测试实现 =====================

BenchmarkTest::BenchmarkTest() {
    config_.warm_up_runs = 3;
    config_.test_runs = 10;
    config_.measure_memory = true;
    config_.measure_cpu = true;
}

BenchmarkTest::BenchmarkTest(const BenchmarkConfig& config) : config_(config) {
}

BenchmarkTest::BenchmarkResult BenchmarkTest::RunBenchmark(
    const std::string& name,
    std::function<PerformanceMetrics()> test_func) {
    
    BenchmarkResult result;
    result.test_name = name;
    result.passed = true;
    
    std::cout << "\n[Benchmark] 运行: " << name << std::endl;
    std::cout << "  预热运行: " << config_.warm_up_runs << " 次" << std::endl;
    
    // 预热运行
    for (int i = 0; i < config_.warm_up_runs; i++) {
        test_func();
    }
    
    std::cout << "  测试运行: " << config_.test_runs << " 次" << std::endl;
    
    // 正式测试运行
    for (int i = 0; i < config_.test_runs; i++) {
        auto start = std::chrono::steady_clock::now();
        
        PerformanceMetrics metrics = test_func();
        
        auto end = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(end - start).count();
        
        if (elapsed > config_.time_limit) {
            result.passed = false;
            result.notes = "超时";
        }
        
        // 测量系统资源
        if (config_.measure_cpu) {
            metrics.cpu_utilization = MeasureCPUUsage();
        }
        if (config_.measure_memory) {
            metrics.memory_usage_mb = MeasureMemoryUsage();
        }
        
        result.all_runs.push_back(metrics);
        
        std::cout << "    运行 " << (i + 1) << "/" << config_.test_runs 
                  << " - 时间: " << elapsed << "秒" << std::endl;
    }
    
    // 计算统计信息
    CalculateStatistics(result);
    
    std::cout << "  平均执行时间: " << result.avg_metrics.total_execution_time << "秒" << std::endl;
    std::cout << "  最佳执行时间: " << result.best_metrics.total_execution_time << "秒" << std::endl;
    std::cout << "  最差执行时间: " << result.worst_metrics.total_execution_time << "秒" << std::endl;
    
    return result;
}

void BenchmarkTest::CalculateStatistics(BenchmarkResult& result) {
    if (result.all_runs.empty()) return;
    
    // 初始化
    result.avg_metrics = PerformanceMetrics();
    result.best_metrics = result.all_runs[0];
    result.worst_metrics = result.all_runs[0];
    
    // 计算总和
    for (const auto& metrics : result.all_runs) {
        result.avg_metrics.total_execution_time += metrics.total_execution_time;
        result.avg_metrics.throughput += metrics.throughput;
        result.avg_metrics.cpu_utilization += metrics.cpu_utilization;
        result.avg_metrics.memory_usage_mb += metrics.memory_usage_mb;
        
        // 更新最佳和最差
        if (metrics.total_execution_time < result.best_metrics.total_execution_time) {
            result.best_metrics = metrics;
        }
        if (metrics.total_execution_time > result.worst_metrics.total_execution_time) {
            result.worst_metrics = metrics;
        }
    }
    
    // 计算平均值
    size_t n = result.all_runs.size();
    result.avg_metrics.total_execution_time /= n;
    result.avg_metrics.throughput /= n;
    result.avg_metrics.cpu_utilization /= n;
    result.avg_metrics.memory_usage_mb /= n;
    
    // 计算标准差
    double sum_squared_diff = 0;
    for (const auto& metrics : result.all_runs) {
        double diff = metrics.total_execution_time - result.avg_metrics.total_execution_time;
        sum_squared_diff += diff * diff;
    }
    double std_dev = sqrt(sum_squared_diff / n);
    
    // 计算95%置信区间
    double z_score = 1.96; // 95%置信度的z分数
    double margin = z_score * std_dev / sqrt(n);
    result.confidence_interval_95[0] = result.avg_metrics.total_execution_time - margin;
    result.confidence_interval_95[1] = result.avg_metrics.total_execution_time + margin;
}

double BenchmarkTest::MeasureCPUUsage() {
#ifdef _WIN32
    // Windows实现
    FILETIME idle_time, kernel_time, user_time;
    GetSystemTimes(&idle_time, &kernel_time, &user_time);
    
    // 简化计算
    return 50.0; // 返回示例值
#else
    // Linux实现
    struct rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    
    double user_time = usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1000000.0;
    double sys_time = usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1000000.0;
    
    return (user_time + sys_time) * 100.0; // 简化计算
#endif
}

double BenchmarkTest::MeasureMemoryUsage() {
#ifdef _WIN32
    // Windows实现
    PROCESS_MEMORY_COUNTERS pmc;
    GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc));
    return pmc.WorkingSetSize / (1024.0 * 1024.0);
#else
    // Linux实现
    struct rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    return usage.ru_maxrss / 1024.0; // KB转MB
#endif
}

void BenchmarkTest::PrintResults() {
    std::cout << "\n========== 基准测试结果 ==========" << std::endl;
    
    for (const auto& result : results_) {
        std::cout << "\n测试: " << result.test_name << std::endl;
        std::cout << "  状态: " << (result.passed ? "通过" : "失败") << std::endl;
        
        if (!result.notes.empty()) {
            std::cout << "  备注: " << result.notes << std::endl;
        }
        
        std::cout << "  平均时间: " << result.avg_metrics.total_execution_time << "秒" << std::endl;
        std::cout << "  95%置信区间: [" << result.confidence_interval_95[0] 
                  << ", " << result.confidence_interval_95[1] << "]" << std::endl;
        std::cout << "  吞吐量: " << result.avg_metrics.throughput << " 任务/秒" << std::endl;
        std::cout << "  CPU使用率: " << result.avg_metrics.cpu_utilization << "%" << std::endl;
        std::cout << "  内存使用: " << result.avg_metrics.memory_usage_mb << " MB" << std::endl;
    }
    
    std::cout << "\n=================================" << std::endl;
}

void BenchmarkTest::ExportResults(const std::string& filename) {
    std::ofstream file(filename);
    
    if (!file.is_open()) {
        std::cerr << "[Benchmark] 无法创建文件: " << filename << std::endl;
        return;
    }
    
    file << "Test Name,Status,Avg Time,Best Time,Worst Time,Throughput,CPU%,Memory MB\n";
    
    for (const auto& result : results_) {
        file << result.test_name << ","
             << (result.passed ? "PASS" : "FAIL") << ","
             << result.avg_metrics.total_execution_time << ","
             << result.best_metrics.total_execution_time << ","
             << result.worst_metrics.total_execution_time << ","
             << result.avg_metrics.throughput << ","
             << result.avg_metrics.cpu_utilization << ","
             << result.avg_metrics.memory_usage_mb << "\n";
    }
    
    file.close();
    std::cout << "[Benchmark] 结果导出到: " << filename << std::endl;
}
