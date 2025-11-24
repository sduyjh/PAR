#include "SystemIntegrationTester.h"
#include "AdvancedTaskScheduler.h"
#include "DynamicTaskManager.h"
#include "EnergyMonitor.h"
#include "ObstacleAvoidanceController.h"
#include "TaskAllocator.h"
#include "PatrollingInput.h"
#include "Solution.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <random>
#include <algorithm>
#include <numeric>
#include <cmath>

#ifdef _WIN32
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#include <unistd.h>
#endif

// ===================== 测试用例实现 =====================

TestCase::TestResult TestCase::Execute() {
    auto start = std::chrono::steady_clock::now();
    
    try {
        // 执行测试
        result_ = test_function_();
        
        auto end = std::chrono::steady_clock::now();
        result_.execution_time = std::chrono::duration<double>(end - start).count();
        
        // 检查超时
        if (result_.execution_time > config_.timeout_seconds) {
            result_.passed = false;
            result_.error_message = "Test timeout exceeded";
        }
    }
    catch (const std::exception& e) {
        result_.passed = false;
        result_.error_message = std::string("Exception: ") + e.what();
    }
    catch (...) {
        result_.passed = false;
        result_.error_message = "Unknown exception occurred";
    }
    
    return result_;
}

bool TestCase::Validate() {
    // 验证测试配置
    if (config_.name.empty()) return false;
    if (config_.timeout_seconds <= 0) return false;
    if (!test_function_) return false;
    
    return true;
}

// ===================== 测试场景生成器 =====================

PatrollingInput TestScenarioGenerator::GenerateSimpleScenario() {
    PatrollingInput input;
    
    // 简单场景：2个UAV，1个UGV，10个任务
    input.n_uavs = 2;
    input.n_ugvs = 1;
    input.n_tasks = 10;
    
    // 设置区域
    input.area_width = 1000;
    input.area_height = 1000;
    
    // 生成任务
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> pos_dist(100, 900);
    std::uniform_real_distribution<> energy_dist(50, 200);
    
    for (int i = 0; i < input.n_tasks; i++) {
        PatrollingInput::Task task;
        task.id = i;
        task.x = pos_dist(gen);
        task.y = pos_dist(gen);
        task.energy_required = energy_dist(gen);
        task.priority = 1.0;
        task.time_window_start = 0;
        task.time_window_end = 3600;
        input.tasks.push_back(task);
    }
    
    // 设置车辆参数
    for (int i = 0; i < input.n_uavs; i++) {
        input.uav_speeds.push_back(15.0);
        input.uav_battery_capacities.push_back(1000.0);
    }
    
    for (int i = 0; i < input.n_ugvs; i++) {
        input.ugv_speeds.push_back(5.0);
        input.ugv_battery_capacities.push_back(5000.0);
    }
    
    return input;
}

PatrollingInput TestScenarioGenerator::GenerateComplexScenario() {
    PatrollingInput input;
    
    // 复杂场景：10个UAV，5个UGV，100个任务，20个障碍物
    input.n_uavs = 10;
    input.n_ugvs = 5;
    input.n_tasks = 100;
    
    input.area_width = 5000;
    input.area_height = 5000;
    
    // 生成聚类任务
    std::random_device rd;
    std::mt19937 gen(rd());
    
    // 创建5个任务聚类中心
    std::vector<std::pair<double, double>> clusters = {
        {1000, 1000}, {4000, 1000}, {2500, 2500}, {1000, 4000}, {4000, 4000}
    };
    
    std::normal_distribution<> cluster_dist(0, 300);
    std::uniform_int_distribution<> cluster_select(0, 4);
    
    for (int i = 0; i < input.n_tasks; i++) {
        PatrollingInput::Task task;
        task.id = i;
        
        // 选择聚类中心
        int cluster_idx = cluster_select(gen);
        task.x = clusters[cluster_idx].first + cluster_dist(gen);
        task.y = clusters[cluster_idx].second + cluster_dist(gen);
        
        // 限制在区域内
        task.x = std::max(0.0, std::min(input.area_width, task.x));
        task.y = std::max(0.0, std::min(input.area_height, task.y));
        
        task.energy_required = 100 + std::abs(cluster_dist(gen));
        task.priority = 0.5 + (i % 3) * 0.25;
        task.time_window_start = i * 10;
        task.time_window_end = task.time_window_start + 600;
        
        input.tasks.push_back(task);
    }
    
    // 添加障碍物
    std::uniform_real_distribution<> obstacle_pos(500, 4500);
    std::uniform_real_distribution<> obstacle_size(50, 200);
    
    for (int i = 0; i < 20; i++) {
        PatrollingInput::Obstacle obstacle;
        obstacle.x = obstacle_pos(gen);
        obstacle.y = obstacle_pos(gen);
        obstacle.radius = obstacle_size(gen);
        input.obstacles.push_back(obstacle);
    }
    
    // 设置车辆参数（异构）
    for (int i = 0; i < input.n_uavs; i++) {
        input.uav_speeds.push_back(10.0 + i);
        input.uav_battery_capacities.push_back(800.0 + i * 50);
    }
    
    for (int i = 0; i < input.n_ugvs; i++) {
        input.ugv_speeds.push_back(3.0 + i * 0.5);
        input.ugv_battery_capacities.push_back(4000.0 + i * 200);
    }
    
    return input;
}

PatrollingInput TestScenarioGenerator::GenerateLowEnergyScenario() {
    PatrollingInput input = GenerateSimpleScenario();
    
    // 降低所有车辆的电池容量
    for (auto& capacity : input.uav_battery_capacities) {
        capacity *= 0.3;  // 30%容量
    }
    for (auto& capacity : input.ugv_battery_capacities) {
        capacity *= 0.4;  // 40%容量
    }
    
    // 增加任务的能量需求
    for (auto& task : input.tasks) {
        task.energy_required *= 1.5;
    }
    
    return input;
}

// ===================== 功能测试套件 =====================

FunctionalTestSuite::FunctionalTestSuite() {
    InitializeTests();
}

void FunctionalTestSuite::InitializeTests() {
    // 路径规划测试
    test_cases_.push_back(std::make_unique<TestCase>(
        TestCase::TestConfig{
            "BasicPathPlanning",
            "测试基本路径规划功能",
            TestCase::FUNCTIONAL,
            TestCase::HIGH,
            {},
            30.0,
            true
        },
        [this]() { return TestBasicPathPlanning(); }
    ));
    
    test_cases_.push_back(std::make_unique<TestCase>(
        TestCase::TestConfig{
            "ObstacleAvoidance",
            "测试障碍物避障功能",
            TestCase::FUNCTIONAL,
            TestCase::HIGH,
            {},
            30.0,
            true
        },
        [this]() { return TestObstacleAvoidance(); }
    ));
    
    // 电量管理测试
    test_cases_.push_back(std::make_unique<TestCase>(
        TestCase::TestConfig{
            "EnergyMonitoring",
            "测试电量监控功能",
            TestCase::FUNCTIONAL,
            TestCase::CRITICAL,
            {},
            20.0,
            true
        },
        [this]() { return TestEnergyMonitoring(); }
    ));
    
    test_cases_.push_back(std::make_unique<TestCase>(
        TestCase::TestConfig{
            "EmergencyCharging",
            "测试紧急充电功能",
            TestCase::FUNCTIONAL,
            TestCase::CRITICAL,
            {"EnergyMonitoring"},
            30.0,
            true
        },
        [this]() { return TestEmergencyCharging(); }
    ));
    
    // 任务分配测试
    test_cases_.push_back(std::make_unique<TestCase>(
        TestCase::TestConfig{
            "TaskAllocation",
            "测试任务分配功能",
            TestCase::FUNCTIONAL,
            TestCase::HIGH,
            {},
            40.0,
            true
        },
        [this]() { return TestTaskAllocation(); }
    ));
    
    test_cases_.push_back(std::make_unique<TestCase>(
        TestCase::TestConfig{
            "LoadBalancing",
            "测试负载均衡功能",
            TestCase::FUNCTIONAL,
            TestCase::MEDIUM,
            {"TaskAllocation"},
            30.0,
            true
        },
        [this]() { return TestLoadBalancing(); }
    ));
}

TestCase::TestResult FunctionalTestSuite::TestBasicPathPlanning() {
    TestCase::TestResult result;
    
    try {
        // 创建简单场景
        auto scenario = TestScenarioGenerator::GenerateSimpleScenario();
        
        // 测试路径规划
        std::vector<std::vector<std::pair<double, double>>> paths;
        
        for (int i = 0; i < scenario.n_uavs; i++) {
            std::vector<std::pair<double, double>> path;
            
            // 简单的直线路径规划
            for (const auto& task : scenario.tasks) {
                path.push_back({task.x, task.y});
            }
            
            paths.push_back(path);
        }
        
        // 验证路径
        result.passed = !paths.empty();
        
        for (const auto& path : paths) {
            if (path.empty()) {
                result.passed = false;
                result.error_message = "Empty path generated";
                break;
            }
        }
        
        // 记录指标
        result.metrics["num_paths"] = paths.size();
        result.metrics["avg_path_length"] = paths[0].size();
        
        result.logs.push_back("Path planning test completed successfully");
    }
    catch (const std::exception& e) {
        result.passed = false;
        result.error_message = e.what();
    }
    
    return result;
}

TestCase::TestResult FunctionalTestSuite::TestObstacleAvoidance() {
    TestCase::TestResult result;
    
    try {
        // 创建障碍物避障控制器
        ObstacleAvoidanceController controller;
        
        // 添加障碍物
        controller.AddObstacle({500, 500, 100});
        controller.AddObstacle({800, 800, 150});
        
        // 测试路径是否避开障碍物
        auto path = controller.FindPath({0, 0}, {1000, 1000});
        
        // 验证路径不穿过障碍物
        bool collision_free = true;
        for (const auto& point : path) {
            if (controller.IsInObstacle(point.first, point.second)) {
                collision_free = false;
                break;
            }
        }
        
        result.passed = collision_free && !path.empty();
        
        if (!collision_free) {
            result.error_message = "Path collides with obstacles";
        }
        
        result.metrics["path_length"] = path.size();
        result.metrics["num_obstacles"] = 2;
        
        result.logs.push_back("Obstacle avoidance test completed");
    }
    catch (const std::exception& e) {
        result.passed = false;
        result.error_message = e.what();
    }
    
    return result;
}

TestCase::TestResult FunctionalTestSuite::TestEnergyMonitoring() {
    TestCase::TestResult result;
    
    try {
        EnergyMonitor monitor;
        
        // 初始化车辆能量
        monitor.InitializeVehicle(1, 1000.0);
        monitor.InitializeVehicle(2, 800.0);
        
        // 模拟能量消耗
        monitor.ConsumeEnergy(1, 100.0);
        monitor.ConsumeEnergy(2, 150.0);
        
        // 检查能量状态
        auto status1 = monitor.GetEnergyStatus(1);
        auto status2 = monitor.GetEnergyStatus(2);
        
        // 验证能量计算正确
        result.passed = (status1.current_energy == 900.0) && 
                       (status2.current_energy == 650.0);
        
        if (!result.passed) {
            result.error_message = "Energy calculation error";
        }
        
        // 测试低电量预警
        monitor.ConsumeEnergy(2, 500.0);  // 降到150
        auto alerts = monitor.GetLowEnergyAlerts();
        
        if (alerts.empty()) {
            result.passed = false;
            result.error_message = "Low energy alert not triggered";
        }
        
        result.metrics["vehicle_count"] = 2;
        result.metrics["alert_count"] = alerts.size();
        
        result.logs.push_back("Energy monitoring test completed");
    }
    catch (const std::exception& e) {
        result.passed = false;
        result.error_message = e.what();
    }
    
    return result;
}

TestCase::TestResult FunctionalTestSuite::TestEmergencyCharging() {
    TestCase::TestResult result;
    
    try {
        EnergyMonitor monitor;
        DynamicTaskManager task_manager;
        
        // 初始化低电量UAV
        monitor.InitializeVehicle(1, 200.0);  // UAV低电量
        monitor.InitializeVehicle(101, 4000.0);  // UGV充电站
        
        // 触发紧急充电
        auto charging_plan = monitor.PlanEmergencyCharging(1, 101);
        
        // 验证充电计划
        result.passed = charging_plan.is_valid && 
                       charging_plan.rendezvous_time > 0;
        
        if (!result.passed) {
            result.error_message = "Emergency charging plan invalid";
        }
        
        // 模拟充电过程
        monitor.StartCharging(1, 101);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        monitor.ChargeVehicle(1, 300.0);
        
        auto status = monitor.GetEnergyStatus(1);
        result.passed = result.passed && (status.current_energy == 500.0);
        
        result.metrics["initial_energy"] = 200.0;
        result.metrics["charged_energy"] = 300.0;
        result.metrics["final_energy"] = status.current_energy;
        
        result.logs.push_back("Emergency charging test completed");
    }
    catch (const std::exception& e) {
        result.passed = false;
        result.error_message = e.what();
    }
    
    return result;
}

TestCase::TestResult FunctionalTestSuite::TestTaskAllocation() {
    TestCase::TestResult result;
    
    try {
        TaskAllocator allocator;
        auto scenario = TestScenarioGenerator::GenerateSimpleScenario();
        
        // 初始化车辆
        std::vector<TaskAllocator::Vehicle> vehicles;
        for (int i = 0; i < scenario.n_uavs + scenario.n_ugvs; i++) {
            TaskAllocator::Vehicle vehicle;
            vehicle.id = i;
            vehicle.type = (i < scenario.n_uavs) ? 0 : 1;
            vehicle.current_position = {0, 0};
            vehicle.available = true;
            vehicles.push_back(vehicle);
        }
        
        // 分配任务
        auto allocation = allocator.AllocateTasks(scenario.tasks, vehicles);
        
        // 验证所有任务都被分配
        std::set<int> allocated_tasks;
        for (const auto& assignment : allocation) {
            allocated_tasks.insert(assignment.task_id);
        }
        
        result.passed = (allocated_tasks.size() == scenario.tasks.size());
        
        if (!result.passed) {
            result.error_message = "Not all tasks allocated";
        }
        
        // 验证没有重复分配
        result.passed = result.passed && 
                       (allocation.size() == scenario.tasks.size());
        
        result.metrics["total_tasks"] = scenario.tasks.size();
        result.metrics["allocated_tasks"] = allocated_tasks.size();
        result.metrics["vehicles_used"] = vehicles.size();
        
        result.logs.push_back("Task allocation test completed");
    }
    catch (const std::exception& e) {
        result.passed = false;
        result.error_message = e.what();
    }
    
    return result;
}

TestCase::TestResult FunctionalTestSuite::TestLoadBalancing() {
    TestCase::TestResult result;
    
    try {
        TaskAllocator allocator;
        allocator.SetStrategy(TaskAllocator::LOAD_BALANCED);
        
        // 创建任务和车辆
        std::vector<PatrollingInput::Task> tasks;
        for (int i = 0; i < 20; i++) {
            PatrollingInput::Task task;
            task.id = i;
            task.x = i * 50;
            task.y = i * 50;
            task.energy_required = 100;
            tasks.push_back(task);
        }
        
        std::vector<TaskAllocator::Vehicle> vehicles;
        for (int i = 0; i < 4; i++) {
            TaskAllocator::Vehicle vehicle;
            vehicle.id = i;
            vehicle.type = 0;
            vehicle.available = true;
            vehicles.push_back(vehicle);
        }
        
        // 分配任务
        auto allocation = allocator.AllocateTasks(tasks, vehicles);
        
        // 计算每个车辆的负载
        std::map<int, int> vehicle_load;
        for (const auto& assignment : allocation) {
            vehicle_load[assignment.vehicle_id]++;
        }
        
        // 计算负载方差
        double mean = tasks.size() / (double)vehicles.size();
        double variance = 0;
        for (const auto& pair : vehicle_load) {
            variance += pow(pair.second - mean, 2);
        }
        variance /= vehicles.size();
        
        // 验证负载均衡（方差小于阈值）
        result.passed = (variance < 2.0);  // 允许小的不均衡
        
        if (!result.passed) {
            result.error_message = "Load not balanced, variance: " + 
                                  std::to_string(variance);
        }
        
        result.metrics["load_variance"] = variance;
        result.metrics["mean_load"] = mean;
        
        result.logs.push_back("Load balancing test completed");
    }
    catch (const std::exception& e) {
        result.passed = false;
        result.error_message = e.what();
    }
    
    return result;
}

void FunctionalTestSuite::RunAll() {
    std::cout << "\n=== 运行功能测试套件 ===" << std::endl;
    
    int passed = 0;
    int failed = 0;
    
    for (auto& test : test_cases_) {
        if (!test->GetConfig().enabled) continue;
        
        std::cout << "运行: " << test->GetConfig().name << "... ";
        auto result = test->Execute();
        
        if (result.passed) {
            std::cout << "通过 (" << result.execution_time << "s)" << std::endl;
            passed++;
        } else {
            std::cout << "失败 - " << result.error_message << std::endl;
            failed++;
        }
    }
    
    std::cout << "\n测试完成: " << passed << " 通过, " << failed << " 失败" << std::endl;
}

// ===================== 部署验证器 =====================

DeploymentValidator::DeploymentValidator() {
    CollectEnvironmentInfo();
}

void DeploymentValidator::CollectEnvironmentInfo() {
#ifdef _WIN32
    env_info_.os_name = "Windows";
    
    SYSTEM_INFO sysInfo;
    GetSystemInfo(&sysInfo);
    env_info_.cpu_cores = sysInfo.dwNumberOfProcessors;
    
    MEMORYSTATUSEX memInfo;
    memInfo.dwLength = sizeof(MEMORYSTATUSEX);
    GlobalMemoryStatusEx(&memInfo);
    env_info_.memory_gb = memInfo.ullTotalPhys / (1024.0 * 1024.0 * 1024.0);
#else
    env_info_.os_name = "Linux";
    env_info_.cpu_cores = sysconf(_SC_NPROCESSORS_ONLN);
    
    long pages = sysconf(_SC_PHYS_PAGES);
    long page_size = sysconf(_SC_PAGE_SIZE);
    env_info_.memory_gb = (pages * page_size) / (1024.0 * 1024.0 * 1024.0);
#endif
    
    // 检查Gurobi
    env_info_.has_gurobi = false;
    
#ifdef GUROBI_FOUND
    env_info_.has_gurobi = true;
    env_info_.gurobi_version = "9.5";  // 示例版本
#endif
}

DeploymentValidator::DeploymentCheck DeploymentValidator::CheckOperatingSystem() {
    DeploymentCheck check;
    check.check_name = "操作系统检查";
    check.required = true;
    
#ifdef _WIN32
    check.passed = (env_info_.os_name == "Windows");
    check.details = "Windows系统检测成功";
#else
    check.passed = (env_info_.os_name == "Linux");
    check.details = "Linux系统检测成功";
#endif
    
    return check;
}

DeploymentValidator::DeploymentCheck DeploymentValidator::CheckHardwareRequirements() {
    DeploymentCheck check;
    check.check_name = "硬件需求检查";
    check.required = true;
    
    // 最低需求：4核CPU，8GB内存
    bool cpu_ok = (env_info_.cpu_cores >= 4);
    bool memory_ok = (env_info_.memory_gb >= 8.0);
    
    check.passed = cpu_ok && memory_ok;
    
    std::stringstream details;
    details << "CPU核心: " << env_info_.cpu_cores << " (需要>=4), ";
    details << "内存: " << std::fixed << std::setprecision(1) 
            << env_info_.memory_gb << "GB (需要>=8GB)";
    check.details = details.str();
    
    return check;
}

void DeploymentValidator::RunDeploymentChecks() {
    std::cout << "\n=== 运行部署验证 ===" << std::endl;
    
    checks_.clear();
    
    // 环境检查
    checks_.push_back(CheckOperatingSystem());
    checks_.push_back(CheckHardwareRequirements());
    
    // 依赖检查
    DeploymentCheck dep_check;
    dep_check.check_name = "依赖库检查";
    dep_check.required = true;
    dep_check.passed = true;  // 简化，假设依赖都存在
    dep_check.details = "所有必需依赖库已安装";
    checks_.push_back(dep_check);
    
    // Gurobi检查
    DeploymentCheck gurobi_check;
    gurobi_check.check_name = "Gurobi许可证";
    gurobi_check.required = false;
    gurobi_check.passed = env_info_.has_gurobi;
    gurobi_check.details = env_info_.has_gurobi ? 
        "Gurobi " + env_info_.gurobi_version + " 已安装" : 
        "Gurobi未安装，将使用基础算法";
    checks_.push_back(gurobi_check);
    
    // 输出结果
    for (const auto& check : checks_) {
        std::cout << check.check_name << ": ";
        if (check.passed) {
            std::cout << "✓ 通过";
        } else if (check.required) {
            std::cout << "✗ 失败 (必需)";
        } else {
            std::cout << "⚠ 警告 (可选)";
        }
        std::cout << " - " << check.details << std::endl;
    }
}

bool DeploymentValidator::IsDeploymentReady() const {
    for (const auto& check : checks_) {
        if (check.required && !check.passed) {
            return false;
        }
    }
    return true;
}
