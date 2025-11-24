/*
 * test_advanced_scheduler.cpp
 * 
 * 描述: 高级任务调度系统和性能测试
 * 测试任务调度、资源管理、冲突检测、优化算法和性能分析
 */

#include <iostream>
#include <vector>
#include <map>
#include <random>
#include <chrono>
#include <thread>
#include "../inc/AdvancedTaskScheduler.h"
#include "../inc/PerformanceTester.h"

using namespace std;

// ===================== 任务调度测试 =====================

void TestBasicScheduling() {
    cout << "\n========================================" << endl;
    cout << "测试1: 基本任务调度" << endl;
    cout << "========================================" << endl;
    
    AdvancedTaskScheduler scheduler;
    
    // 配置调度器
    AdvancedTaskScheduler::SchedulingConfig config;
    config.strategy_type = SchedulingStrategy::PRIORITY;
    config.enable_preemption = false;
    config.enable_migration = true;
    config.enable_parallel = true;
    scheduler.Initialize(config);
    
    // 添加车辆
    cout << "\n添加车辆:" << endl;
    for (int i = 0; i < 3; i++) {
        AdvancedTaskScheduler::VehicleState vehicle;
        vehicle.id = i;
        vehicle.type = (i == 0) ? 0 : 1;  // 第一个是UAV，其他是UGV
        vehicle.current_time = 0;
        vehicle.next_available_time = 0;
        vehicle.energy_level = 1000;
        vehicle.max_energy = 1000;
        vehicle.speed = (vehicle.type == 0) ? 15.0 : 5.0;
        scheduler.AddVehicle(vehicle);
        cout << "  车辆#" << i << " (" << (vehicle.type == 0 ? "UAV" : "UGV") << ")" << endl;
    }
    
    // 添加任务
    cout << "\n添加任务:" << endl;
    vector<ScheduledTask> tasks;
    random_device rd;
    mt19937 gen(rd());
    uniform_real_distribution<> priority_dist(0.1, 1.0);
    uniform_real_distribution<> duration_dist(30, 120);
    
    for (int i = 0; i < 10; i++) {
        ScheduledTask task;
        task.id = i;
        task.priority = priority_dist(gen);
        task.duration = duration_dist(gen);
        task.energy_required = task.duration * 5;
        task.location = {i * 50.0, i * 30.0};
        task.status = ScheduledTask::WAITING;
        tasks.push_back(task);
        
        cout << "  任务#" << i 
             << " 优先级:" << task.priority 
             << " 时长:" << task.duration << "秒" << endl;
    }
    
    scheduler.AddTasks(tasks);
    
    // 执行调度
    cout << "\n执行调度:" << endl;
    auto result = scheduler.ScheduleTasks();
    
    cout << "调度结果:" << endl;
    cout << "  总完成时间: " << result.makespan << "秒" << endl;
    cout << "  平均等待时间: " << result.avg_waiting_time << "秒" << endl;
    cout << "  平均周转时间: " << result.avg_turnaround_time << "秒" << endl;
    cout << "  资源利用率: " << result.resource_utilization * 100 << "%" << endl;
    cout << "  负载均衡因子: " << result.load_balance_factor << endl;
    cout << "  完成任务数: " << result.completed_tasks << endl;
    cout << "  失败任务数: " << result.failed_tasks << endl;
    
    // 打印调度详情
    scheduler.PrintSchedule(result);
}

void TestSchedulingStrategies() {
    cout << "\n========================================" << endl;
    cout << "测试2: 不同调度策略比较" << endl;
    cout << "========================================" << endl;
    
    // 创建测试任务
    vector<ScheduledTask> tasks;
    for (int i = 0; i < 20; i++) {
        ScheduledTask task;
        task.id = i;
        task.priority = 0.1 + (i % 5) * 0.2;
        task.duration = 30 + (i % 4) * 20;
        task.energy_required = task.duration * 5;
        tasks.push_back(task);
    }
    
    // 创建车辆
    vector<AdvancedTaskScheduler::VehicleState> vehicles;
    for (int i = 0; i < 4; i++) {
        AdvancedTaskScheduler::VehicleState vehicle;
        vehicle.id = i;
        vehicle.type = 0;
        vehicle.energy_level = 1000;
        vehicle.max_energy = 1000;
        vehicles.push_back(vehicle);
    }
    
    // 测试不同策略
    vector<SchedulingStrategy::Type> strategies = {
        SchedulingStrategy::FIFO,
        SchedulingStrategy::PRIORITY,
        SchedulingStrategy::LOAD_BALANCED
    };
    
    const char* strategy_names[] = {"FIFO", "Priority", "Load Balanced"};
    
    cout << "\n策略比较:" << endl;
    cout << "策略\t\tMakespan\t等待时间\t负载均衡" << endl;
    cout << "------------------------------------------------------" << endl;
    
    for (size_t i = 0; i < strategies.size(); i++) {
        AdvancedTaskScheduler scheduler;
        
        AdvancedTaskScheduler::SchedulingConfig config;
        config.strategy_type = strategies[i];
        scheduler.Initialize(config);
        
        // 添加车辆和任务
        for (const auto& v : vehicles) {
            scheduler.AddVehicle(v);
        }
        scheduler.AddTasks(tasks);
        
        // 执行调度
        auto result = scheduler.ScheduleTasks();
        
        cout << strategy_names[i] << "\t\t" 
             << result.makespan << "\t\t"
             << result.avg_waiting_time << "\t\t"
             << result.load_balance_factor << endl;
    }
}

void TestResourceManagement() {
    cout << "\n========================================" << endl;
    cout << "测试3: 资源管理" << endl;
    cout << "========================================" << endl;
    
    ResourceManager resource_mgr;
    
    // 添加资源
    cout << "\n添加资源:" << endl;
    resource_mgr.AddResource(1, "CPU", 4);
    resource_mgr.AddResource(2, "Memory", 8);
    resource_mgr.AddResource(3, "Storage", 100);
    
    // 分配资源
    cout << "\n分配资源:" << endl;
    
    if (resource_mgr.AllocateResource(1, 101, 2)) {
        cout << "  成功: 分配2个CPU给车辆#101" << endl;
    }
    
    if (resource_mgr.AllocateResource(2, 101, 4)) {
        cout << "  成功: 分配4GB内存给车辆#101" << endl;
    }
    
    // 批量分配
    vector<pair<int, int>> batch_requests = {{1, 1}, {2, 2}, {3, 20}};
    if (resource_mgr.AllocateMultipleResources(batch_requests, 102)) {
        cout << "  成功: 批量分配资源给车辆#102" << endl;
    }
    
    // 查询可用资源
    cout << "\n可用资源:" << endl;
    cout << "  CPU: " << resource_mgr.GetAvailableQuantity(1) << endl;
    cout << "  Memory: " << resource_mgr.GetAvailableQuantity(2) << " GB" << endl;
    cout << "  Storage: " << resource_mgr.GetAvailableQuantity(3) << " GB" << endl;
    
    // 资源利用率
    cout << "\n资源利用率: " << resource_mgr.GetResourceUtilization() * 100 << "%" << endl;
    
    // 释放资源
    cout << "\n释放资源:" << endl;
    resource_mgr.ReleaseResource(1, 101, 2);
    resource_mgr.ReleaseResource(2, 101, 4);
    cout << "  已释放车辆#101的资源" << endl;
    
    // 优化资源分配
    resource_mgr.OptimizeResourceAllocation();
}

void TestConflictDetection() {
    cout << "\n========================================" << endl;
    cout << "测试4: 冲突检测与解决" << endl;
    cout << "========================================" << endl;
    
    ConflictDetector detector;
    detector.SetSafetyBuffer(5.0, 50.0);
    
    // 创建可能有冲突的任务
    vector<ScheduledTask> tasks;
    
    // 任务1和2：同车辆时间重叠
    ScheduledTask task1;
    task1.id = 1;
    task1.vehicle_id = 1;
    task1.start_time = 10;
    task1.end_time = 30;
    task1.location = {100, 100};
    tasks.push_back(task1);
    
    ScheduledTask task2;
    task2.id = 2;
    task2.vehicle_id = 1;
    task2.start_time = 25;
    task2.end_time = 45;
    task2.location = {150, 150};
    tasks.push_back(task2);
    
    // 任务3和4：不同车辆位置冲突
    ScheduledTask task3;
    task3.id = 3;
    task3.vehicle_id = 2;
    task3.start_time = 20;
    task3.end_time = 40;
    task3.location = {100, 100};
    tasks.push_back(task3);
    
    ScheduledTask task4;
    task4.id = 4;
    task4.vehicle_id = 3;
    task4.start_time = 25;
    task4.end_time = 35;
    task4.location = {105, 105};  // 很近的位置
    task4.energy_required = 600;   // 高能量需求
    tasks.push_back(task4);
    
    // 检测冲突
    cout << "\n检测冲突:" << endl;
    auto conflicts = detector.DetectConflicts(tasks);
    
    cout << "发现 " << conflicts.size() << " 个冲突:" << endl;
    for (const auto& conflict : conflicts) {
        cout << "  - ";
        switch (conflict.type) {
            case ConflictDetector::RESOURCE_CONFLICT:
                cout << "资源冲突";
                break;
            case ConflictDetector::TIME_CONFLICT:
                cout << "时间冲突";
                break;
            case ConflictDetector::LOCATION_CONFLICT:
                cout << "位置冲突";
                break;
            case ConflictDetector::ENERGY_CONFLICT:
                cout << "能量冲突";
                break;
            default:
                cout << "其他冲突";
        }
        cout << " - " << conflict.description << endl;
        cout << "    严重度: " << conflict.severity << endl;
    }
    
    // 解决冲突
    if (!conflicts.empty()) {
        cout << "\n解决冲突:" << endl;
        auto resolved = detector.ResolveConflicts(tasks, conflicts);
        cout << "  冲突已解决，调整了 " << resolved.size() << " 个任务" << endl;
    }
}

void TestScheduleOptimization() {
    cout << "\n========================================" << endl;
    cout << "测试5: 调度优化" << endl;
    cout << "========================================" << endl;
    
    // 创建初始调度
    vector<ScheduledTask> initial_schedule;
    for (int i = 0; i < 15; i++) {
        ScheduledTask task;
        task.id = i;
        task.vehicle_id = i % 3;  // 轮流分配
        task.priority = 0.5;
        task.duration = 60;
        task.start_time = (i / 3) * 60;
        task.end_time = task.start_time + task.duration;
        initial_schedule.push_back(task);
    }
    
    // 优化器配置
    ScheduleOptimizer optimizer;
    ScheduleOptimizer::OptimizationConfig opt_config;
    opt_config.use_simulated_annealing = true;
    opt_config.use_local_search = true;
    opt_config.max_iterations = 100;
    optimizer.SetConfig(opt_config);
    
    cout << "\n初始调度成本: " << endl;
    double initial_cost = 0;
    for (const auto& task : initial_schedule) {
        initial_cost += task.end_time;
    }
    cout << "  总成本: " << initial_cost << endl;
    
    // 执行优化
    cout << "\n执行优化..." << endl;
    auto optimized = optimizer.Optimize(initial_schedule);
    
    cout << "\n优化后调度成本: " << endl;
    double optimized_cost = 0;
    for (const auto& task : optimized) {
        optimized_cost += task.end_time;
    }
    cout << "  总成本: " << optimized_cost << endl;
    cout << "  改进: " << ((initial_cost - optimized_cost) / initial_cost * 100) << "%" << endl;
}

void TestParallelScheduling() {
    cout << "\n========================================" << endl;
    cout << "测试6: 并行调度" << endl;
    cout << "========================================" << endl;
    
    ParallelScheduler parallel_scheduler(4);  // 4个工作线程
    
    // 创建大量任务
    vector<ScheduledTask> tasks;
    for (int i = 0; i < 100; i++) {
        ScheduledTask task;
        task.id = i;
        task.priority = 0.1 + (i % 10) * 0.09;
        task.duration = 30 + (i % 5) * 10;
        tasks.push_back(task);
    }
    
    cout << "\n并行调度 " << tasks.size() << " 个任务..." << endl;
    
    auto start = chrono::steady_clock::now();
    auto scheduled = parallel_scheduler.ParallelSchedule(tasks, 5);
    auto end = chrono::steady_clock::now();
    
    double elapsed = chrono::duration<double>(end - start).count();
    
    cout << "并行调度完成:" << endl;
    cout << "  任务数: " << scheduled.size() << endl;
    cout << "  耗时: " << elapsed << "秒" << endl;
    cout << "  吞吐量: " << scheduled.size() / elapsed << " 任务/秒" << endl;
    
    // 并行优化
    cout << "\n并行优化任务..." << endl;
    start = chrono::steady_clock::now();
    parallel_scheduler.ParallelOptimize(scheduled);
    end = chrono::steady_clock::now();
    
    elapsed = chrono::duration<double>(end - start).count();
    cout << "并行优化完成，耗时: " << elapsed << "秒" << endl;
}

// ===================== 性能测试 =====================

void TestBenchmark() {
    cout << "\n========================================" << endl;
    cout << "测试7: 基准性能测试" << endl;
    cout << "========================================" << endl;
    
    BenchmarkTest benchmark;
    BenchmarkTest::BenchmarkConfig bench_config;
    bench_config.warm_up_runs = 2;
    bench_config.test_runs = 5;
    benchmark = BenchmarkTest(bench_config);
    
    // 定义测试函数
    auto light_load_test = []() {
        AdvancedTaskScheduler scheduler;
        TestScenario scenario = TestScenario::CreateLightLoadScenario();
        scenario.GenerateTasks();
        
        vector<AdvancedTaskScheduler::VehicleState> vehicles;
        scenario.GenerateVehicles(vehicles);
        
        for (const auto& v : vehicles) {
            scheduler.AddVehicle(v);
        }
        
        return scenario.Execute(scheduler);
    };
    
    auto heavy_load_test = []() {
        AdvancedTaskScheduler scheduler;
        TestScenario scenario = TestScenario::CreateHeavyLoadScenario();
        scenario.GenerateTasks();
        
        vector<AdvancedTaskScheduler::VehicleState> vehicles;
        scenario.GenerateVehicles(vehicles);
        
        for (const auto& v : vehicles) {
            scheduler.AddVehicle(v);
        }
        
        return scenario.Execute(scheduler);
    };
    
    // 运行基准测试
    auto light_result = benchmark.RunBenchmark("Light Load", light_load_test);
    auto heavy_result = benchmark.RunBenchmark("Heavy Load", heavy_load_test);
    
    // 打印结果
    benchmark.PrintResults();
    
    // 导出结果
    benchmark.ExportResults("benchmark_results.csv");
}

void TestStressTest() {
    cout << "\n========================================" << endl;
    cout << "测试8: 压力测试" << endl;
    cout << "========================================" << endl;
    
    AdvancedTaskScheduler scheduler;
    
    // 初始化调度器
    AdvancedTaskScheduler::SchedulingConfig config;
    config.strategy_type = SchedulingStrategy::LOAD_BALANCED;
    scheduler.Initialize(config);
    
    // 添加车辆
    for (int i = 0; i < 10; i++) {
        AdvancedTaskScheduler::VehicleState vehicle;
        vehicle.id = i;
        vehicle.type = 0;
        vehicle.energy_level = 1000;
        vehicle.max_energy = 1000;
        scheduler.AddVehicle(vehicle);
    }
    
    StressTest stress_test;
    StressTest::StressConfig stress_config;
    stress_config.initial_load = 10;
    stress_config.max_load = 100;
    stress_config.load_increment = 10;
    stress_config.duration_per_load = 2.0;
    stress_test = StressTest(stress_config);
    
    cout << "\n运行压力测试..." << endl;
    cout << "负载级别: " << stress_config.initial_load 
         << " - " << stress_config.max_load << endl;
    
    // 简化的压力测试（实际应该更复杂）
    for (int load = stress_config.initial_load; 
         load <= stress_config.max_load; 
         load += stress_config.load_increment) {
        
        cout << "\n负载级别: " << load << endl;
        
        // 添加任务
        vector<ScheduledTask> tasks;
        for (int i = 0; i < load; i++) {
            ScheduledTask task;
            task.id = i;
            task.priority = 0.5;
            task.duration = 60;
            tasks.push_back(task);
        }
        
        scheduler.AddTasks(tasks);
        
        auto start = chrono::steady_clock::now();
        auto result = scheduler.ScheduleTasks();
        auto end = chrono::steady_clock::now();
        
        double elapsed = chrono::duration<double>(end - start).count();
        double throughput = load / elapsed;
        
        cout << "  处理时间: " << elapsed << "秒" << endl;
        cout << "  吞吐量: " << throughput << " 任务/秒" << endl;
        cout << "  完成率: " << (result.completed_tasks * 100.0 / load) << "%" << endl;
        
        if (throughput < 1.0) {
            cout << "  [警告] 系统接近饱和!" << endl;
        }
    }
}

void TestPerformanceScenarios() {
    cout << "\n========================================" << endl;
    cout << "测试9: 综合性能场景" << endl;
    cout << "========================================" << endl;
    
    // 测试不同场景
    vector<TestScenario> scenarios = {
        TestScenario::CreateLightLoadScenario(),
        TestScenario::CreateHeavyLoadScenario(),
        TestScenario::CreateBurstScenario(),
        TestScenario::CreateComplexScenario()
    };
    
    cout << "\n场景性能对比:" << endl;
    cout << "场景\t\t任务数\t车辆数\t执行时间\t吞吐量\t\t成功率" << endl;
    cout << "------------------------------------------------------------------------" << endl;
    
    for (auto& scenario : scenarios) {
        AdvancedTaskScheduler scheduler;
        
        // 初始化
        AdvancedTaskScheduler::SchedulingConfig config;
        config.strategy_type = SchedulingStrategy::HYBRID;
        scheduler.Initialize(config);
        
        // 生成场景
        scenario.GenerateTasks();
        vector<AdvancedTaskScheduler::VehicleState> vehicles;
        scenario.GenerateVehicles(vehicles);
        
        for (const auto& v : vehicles) {
            scheduler.AddVehicle(v);
        }
        
        // 执行
        auto metrics = scenario.Execute(scheduler);
        
        cout << scenario.GetConfig().name << "\t"
             << scenario.GetConfig().num_tasks << "\t"
             << scenario.GetConfig().num_vehicles << "\t"
             << metrics.total_execution_time << "s\t"
             << metrics.throughput << " t/s\t"
             << metrics.efficiency_ratio * 100 << "%" << endl;
    }
}

int main() {
    cout << "=====================================" << endl;
    cout << "高级任务调度系统测试" << endl;
    cout << "=====================================" << endl;
    
    // 基础功能测试
    TestBasicScheduling();
    TestSchedulingStrategies();
    TestResourceManagement();
    TestConflictDetection();
    TestScheduleOptimization();
    TestParallelScheduling();
    
    // 性能测试
    TestBenchmark();
    TestStressTest();
    TestPerformanceScenarios();
    
    cout << "\n=====================================" << endl;
    cout << "所有测试完成!" << endl;
    cout << "=====================================" << endl;
    
    return 0;
}
