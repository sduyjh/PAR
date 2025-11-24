/*
 * test_dynamic_task.cpp
 * 
 * 描述: 动态任务管理系统测试
 * 测试动态任务发现、路径重规划和冲突检测功能
 */

#include <iostream>
#include <vector>
#include <random>
#include <thread>
#include <chrono>
#include "../inc/DynamicTaskManager.h"
#include "../inc/PatrollingInput.h"
#include "../inc/Solution.h"

using namespace std;

// 测试动态任务添加和管理
void TestTaskManagement() {
    cout << "\n========================================" << endl;
    cout << "测试1: 动态任务管理" << endl;
    cout << "========================================" << endl;
    
    DynamicTaskManager manager;
    
    // 添加不同类型的任务
    cout << "\n添加任务:" << endl;
    
    // 普通巡逻任务
    DynamicTask patrol_task;
    patrol_task.type = TaskType::PATROL;
    patrol_task.priority = TaskPriority::NORMAL;
    patrol_task.location = {100, 200};
    patrol_task.duration = 120;
    patrol_task.deadline = 600;
    int task1_id = manager.AddTask(patrol_task);
    cout << "  巡逻任务ID: " << task1_id << endl;
    
    // 紧急任务
    DynamicTask emergency_task;
    emergency_task.type = TaskType::EMERGENCY;
    emergency_task.priority = TaskPriority::URGENT;
    emergency_task.location = {-50, 150};
    emergency_task.duration = 60;
    emergency_task.deadline = 300;
    int task2_id = manager.AddTask(emergency_task);
    cout << "  紧急任务ID: " << task2_id << endl;
    
    // 检查任务
    DynamicTask inspection_task;
    inspection_task.type = TaskType::INSPECTION;
    inspection_task.priority = TaskPriority::HIGH;
    inspection_task.location = {200, -100};
    inspection_task.duration = 180;
    inspection_task.deadline = 900;
    int task3_id = manager.AddTask(inspection_task);
    cout << "  检查任务ID: " << task3_id << endl;
    
    // 获取待处理任务
    auto pending = manager.GetPendingTasks();
    cout << "\n待处理任务数: " << pending.size() << endl;
    for (const auto& task : pending) {
        cout << "  任务#" << task.id 
             << " 优先级: " << static_cast<int>(task.priority)
             << " 位置: (" << task.location.x << ", " << task.location.y << ")"
             << " 截止: " << task.deadline << "秒" << endl;
    }
    
    // 更新任务状态
    cout << "\n更新任务状态:" << endl;
    manager.UpdateTaskStatus(task1_id, TaskStatus::ASSIGNED);
    cout << "  任务#" << task1_id << " -> ASSIGNED" << endl;
    
    manager.UpdateTaskStatus(task2_id, TaskStatus::IN_PROGRESS);
    cout << "  任务#" << task2_id << " -> IN_PROGRESS" << endl;
    
    // 更新优先级
    manager.UpdateTaskPriority(task3_id, TaskPriority::CRITICAL);
    cout << "  任务#" << task3_id << " 优先级 -> CRITICAL" << endl;
}

// 测试车辆管理和任务分配
void TestVehicleManagement() {
    cout << "\n========================================" << endl;
    cout << "测试2: 车辆管理与任务分配" << endl;
    cout << "========================================" << endl;
    
    DynamicTaskManager manager;
    
    // 创建模拟输入
    PatrollingInput input;
    // 简化：直接设置车辆数
    input.num_drones = 3;
    input.num_vehicles = 1;
    
    Solution initial_solution;
    manager.Initialize(&input, &initial_solution);
    
    // 更新车辆状态
    cout << "\n初始化车辆:" << endl;
    
    VehicleState uav1;
    uav1.id = 0;
    uav1.type = 0; // UAV
    uav1.current_location = {0, 0};
    uav1.speed = 15.0;
    uav1.energy = 300;
    uav1.max_energy = 360;
    manager.UpdateVehicleState(0, uav1);
    cout << "  UAV#0: 位置(0,0), SOC=" << (uav1.energy/uav1.max_energy)*100 << "%" << endl;
    
    VehicleState uav2;
    uav2.id = 1;
    uav2.type = 0;
    uav2.current_location = {100, 100};
    uav2.speed = 15.0;
    uav2.energy = 200;
    uav2.max_energy = 360;
    manager.UpdateVehicleState(1, uav2);
    cout << "  UAV#1: 位置(100,100), SOC=" << (uav2.energy/uav2.max_energy)*100 << "%" << endl;
    
    VehicleState ugv;
    ugv.id = 100;
    ugv.type = 1; // UGV
    ugv.current_location = {50, 50};
    ugv.speed = 5.0;
    ugv.energy = 800;
    ugv.max_energy = 1000;
    manager.UpdateVehicleState(100, ugv);
    cout << "  UGV#100: 位置(50,50), SOC=" << (ugv.energy/ugv.max_energy)*100 << "%" << endl;
    
    // 获取可用车辆
    auto available = manager.GetAvailableVehicles();
    cout << "\n可用车辆数: " << available.size() << endl;
    
    // 添加任务并分配
    cout << "\n任务分配:" << endl;
    
    DynamicTask task1;
    task1.type = TaskType::PATROL;
    task1.priority = TaskPriority::NORMAL;
    task1.location = {150, 50};
    task1.duration = 60;
    task1.deadline = 600;
    int t1_id = manager.AddTask(task1);
    
    DynamicTask task2;
    task2.type = TaskType::INSPECTION;
    task2.priority = TaskPriority::HIGH;
    task2.location = {-100, 200};
    task2.duration = 120;
    task2.deadline = 500;
    int t2_id = manager.AddTask(task2);
    
    // 分配任务
    if (manager.AssignTaskToVehicle(t1_id, 0)) {
        cout << "  任务#" << t1_id << " -> UAV#0" << endl;
    }
    
    if (manager.AssignTaskToVehicle(t2_id, 1)) {
        cout << "  任务#" << t2_id << " -> UAV#1" << endl;
    }
    
    // 检查低电量车辆
    VehicleState low_energy_uav;
    low_energy_uav.id = 2;
    low_energy_uav.type = 0;
    low_energy_uav.current_location = {-50, -50};
    low_energy_uav.speed = 15.0;
    low_energy_uav.energy = 50;  // 低电量
    low_energy_uav.max_energy = 360;
    manager.UpdateVehicleState(2, low_energy_uav);
    cout << "\n低电量UAV#2: SOC=" << (low_energy_uav.energy/low_energy_uav.max_energy)*100 
         << "% (将自动添加充电任务)" << endl;
}

// 测试任务发现功能
void TestTaskDiscovery() {
    cout << "\n========================================" << endl;
    cout << "测试3: 动态任务发现" << endl;
    cout << "========================================" << endl;
    
    DynamicTaskManager manager;
    
    // 启用任务发现
    manager.EnableTaskDiscovery(true);
    manager.SetDiscoveryRange(500.0); // 500米发现范围
    cout << "任务发现已启用，范围: 500米" << endl;
    
    // 模拟车辆在不同位置发现任务
    cout << "\n模拟任务发现:" << endl;
    
    Location pos1 = {100, 100};
    auto discovered1 = manager.DiscoverNearbyTasks(pos1, 500);
    cout << "  位置(100,100)发现 " << discovered1.size() << " 个任务" << endl;
    for (const auto& task : discovered1) {
        cout << "    - 任务位置: (" << task.location.x << ", " << task.location.y << ")" << endl;
    }
    
    Location pos2 = {-200, 300};
    auto discovered2 = manager.DiscoverNearbyTasks(pos2, 500);
    cout << "  位置(-200,300)发现 " << discovered2.size() << " 个任务" << endl;
    for (const auto& task : discovered2) {
        cout << "    - 任务位置: (" << task.location.x << ", " << task.location.y << ")" << endl;
    }
    
    // 添加发现的任务
    int total_discovered = 0;
    for (const auto& task : discovered1) {
        manager.AddTask(task);
        total_discovered++;
    }
    for (const auto& task : discovered2) {
        manager.AddTask(task);
        total_discovered++;
    }
    cout << "\n共添加 " << total_discovered << " 个新发现的任务" << endl;
}

// 测试重规划触发
void TestReplanningTrigger() {
    cout << "\n========================================" << endl;
    cout << "测试4: 重规划触发条件" << endl;
    cout << "========================================" << endl;
    
    DynamicTaskManager manager;
    
    // 设置重规划触发条件
    ReplanningTrigger trigger;
    trigger.time_threshold = 60;        // 60秒
    trigger.distance_threshold = 100;   // 100米
    trigger.new_task_threshold = 3;     // 3个新任务
    trigger.energy_threshold = 0.2;     // 20%能量
    trigger.enable_periodic = true;     // 启用周期性
    trigger.periodic_interval = 300;    // 300秒
    
    manager.SetReplanningTrigger(trigger);
    cout << "重规划触发条件已设置:" << endl;
    cout << "  时间阈值: " << trigger.time_threshold << "秒" << endl;
    cout << "  距离阈值: " << trigger.distance_threshold << "米" << endl;
    cout << "  新任务阈值: " << trigger.new_task_threshold << "个" << endl;
    cout << "  能量阈值: " << trigger.energy_threshold * 100 << "%" << endl;
    cout << "  周期间隔: " << trigger.periodic_interval << "秒" << endl;
    
    // 测试不同触发条件
    cout << "\n测试触发条件:" << endl;
    
    // 1. 新任务触发
    cout << "  添加任务触发测试:" << endl;
    for (int i = 0; i < 3; i++) {
        DynamicTask task;
        task.type = TaskType::PATROL;
        task.priority = TaskPriority::NORMAL;
        task.location = {i * 100.0, i * 50.0};
        task.duration = 60;
        task.deadline = 600;
        manager.AddTask(task);
    }
    
    if (manager.NeedsReplanning(100)) {
        cout << "    ✓ 新任务触发重规划" << endl;
    }
    
    // 2. 紧急任务触发
    cout << "  紧急任务触发测试:" << endl;
    DynamicTask urgent;
    urgent.type = TaskType::EMERGENCY;
    urgent.priority = TaskPriority::URGENT;
    urgent.location = {0, 0};
    urgent.duration = 30;
    urgent.deadline = 60;
    manager.AddTask(urgent);
    
    if (manager.NeedsReplanning(100)) {
        cout << "    ✓ 紧急任务触发重规划" << endl;
    }
    
    // 3. 手动触发
    cout << "  手动触发测试:" << endl;
    manager.TriggerReplanning("测试手动触发");
    if (manager.NeedsReplanning(100)) {
        cout << "    ✓ 手动触发成功" << endl;
    }
}

// 测试冲突检测
void TestConflictDetection() {
    cout << "\n========================================" << endl;
    cout << "测试5: 冲突检测与解决" << endl;
    cout << "========================================" << endl;
    
    ConflictDetector detector;
    detector.SetSafetyDistance(50.0);  // 50米安全距离
    detector.SetTimeHorizon(600.0);    // 10分钟预测范围
    
    // 创建测试场景
    map<int, VehicleState> vehicles;
    map<int, DynamicTask> tasks;
    
    // 两个可能碰撞的车辆
    VehicleState v1;
    v1.id = 1;
    v1.current_location = {0, 0};
    v1.target_location = {100, 100};
    v1.speed = 10;
    v1.energy = 200;
    v1.max_energy = 300;
    vehicles[1] = v1;
    
    VehicleState v2;
    v2.id = 2;
    v2.current_location = {100, 0};
    v2.target_location = {0, 100};
    v2.speed = 10;
    v2.energy = 150;
    v2.max_energy = 300;
    vehicles[2] = v2;
    
    // 低电量车辆
    VehicleState v3;
    v3.id = 3;
    v3.current_location = {50, 50};
    v3.target_location = {200, 200};
    v3.speed = 15;
    v3.energy = 20;  // 很低
    v3.max_energy = 300;
    vehicles[3] = v3;
    
    // 重复分配的任务
    DynamicTask task1;
    task1.id = 101;
    task1.assigned_vehicle = 1;
    task1.location = {150, 150};
    tasks[101] = task1;
    
    // 检测冲突
    cout << "\n检测冲突:" << endl;
    auto conflicts = detector.DetectConflicts(vehicles, tasks);
    cout << "发现 " << conflicts.size() << " 个冲突:" << endl;
    
    for (const auto& conflict : conflicts) {
        cout << "  - ";
        switch (conflict.type) {
            case ConflictDetector::ConflictType::PATH_COLLISION:
                cout << "路径碰撞";
                break;
            case ConflictDetector::ConflictType::ENERGY_SHORTAGE:
                cout << "能量不足";
                break;
            case ConflictDetector::ConflictType::TASK_OVERLAP:
                cout << "任务重叠";
                break;
            default:
                cout << "其他冲突";
        }
        cout << ", 严重度: " << conflict.severity;
        cout << ", " << conflict.description << endl;
    }
    
    // 解决冲突
    if (!conflicts.empty()) {
        cout << "\n解决冲突:" << endl;
        auto resolution = detector.ResolveConflicts(conflicts, vehicles, tasks);
        
        cout << "  路径调整: " << resolution.path_adjustments.size() << " 个" << endl;
        cout << "  任务重分配: " << resolution.task_reassignments.size() << " 个" << endl;
        cout << "  延迟任务: " << resolution.delayed_tasks.size() << " 个" << endl;
        cout << "  总成本: " << resolution.cost << endl;
    }
}

// 测试任务调度
void TestTaskScheduling() {
    cout << "\n========================================" << endl;
    cout << "测试6: 任务调度策略" << endl;
    cout << "========================================" << endl;
    
    TaskScheduler scheduler;
    
    // 创建测试任务
    vector<DynamicTask> tasks;
    
    for (int i = 0; i < 5; i++) {
        DynamicTask task;
        task.id = i;
        task.type = TaskType::PATROL;
        task.priority = static_cast<TaskPriority>(1 + (i % 3));
        task.location = {i * 100.0, i * 50.0};
        task.duration = 60 + i * 20;
        task.deadline = 300 + i * 100;
        task.discovery_time = i * 10;
        tasks.push_back(task);
    }
    
    // 创建测试车辆
    map<int, VehicleState> vehicles;
    
    for (int i = 0; i < 3; i++) {
        VehicleState v;
        v.id = i;
        v.type = 0;
        v.current_location = {i * 50.0, 0};
        v.speed = 10 + i * 2;
        v.energy = 200 + i * 50;
        v.max_energy = 400;
        v.task_status = TaskStatus::PENDING;
        vehicles[i] = v;
    }
    
    // 测试不同调度策略
    vector<TaskScheduler::SchedulingStrategy> strategies = {
        TaskScheduler::SchedulingStrategy::FIFO,
        TaskScheduler::SchedulingStrategy::PRIORITY_BASED,
        TaskScheduler::SchedulingStrategy::DEADLINE_DRIVEN,
        TaskScheduler::SchedulingStrategy::HYBRID
    };
    
    const char* strategy_names[] = {
        "FIFO", "基于优先级", "截止时间驱动", "混合策略"
    };
    
    cout << "\n测试不同调度策略:" << endl;
    
    for (size_t i = 0; i < strategies.size(); i++) {
        auto schedule = scheduler.CreateSchedule(tasks, vehicles, strategies[i]);
        
        cout << "\n策略: " << strategy_names[i] << endl;
        cout << "  Makespan: " << schedule.makespan << "秒" << endl;
        cout << "  总成本: " << schedule.total_cost << endl;
        cout << "  总距离: " << schedule.total_distance << "米" << endl;
        
        // 评估调度
        double score = scheduler.EvaluateSchedule(schedule, tasks);
        cout << "  评分: " << score << endl;
        
        // 显示分配
        cout << "  分配方案:" << endl;
        for (const auto& v_tasks : schedule.vehicle_tasks) {
            cout << "    车辆#" << v_tasks.first << ": ";
            for (int task_id : v_tasks.second) {
                cout << task_id << " ";
            }
            cout << endl;
        }
    }
    
    // 测试调度优化
    cout << "\n优化调度:" << endl;
    auto initial = scheduler.CreateSchedule(tasks, vehicles, 
                                           TaskScheduler::SchedulingStrategy::FIFO);
    auto optimized = scheduler.OptimizeSchedule(initial, vehicles);
    
    cout << "  初始Makespan: " << initial.makespan << "秒" << endl;
    cout << "  优化后Makespan: " << optimized.makespan << "秒" << endl;
    cout << "  改进: " << (initial.makespan - optimized.makespan) << "秒" << endl;
    
    // 测试负载均衡
    cout << "\n负载均衡:" << endl;
    scheduler.BalanceWorkload(optimized, vehicles);
    cout << "  负载均衡后的分配:" << endl;
    for (const auto& v_tasks : optimized.vehicle_tasks) {
        cout << "    车辆#" << v_tasks.first << ": " 
             << v_tasks.second.size() << " 个任务" << endl;
    }
}

// 综合测试：滚动重规划
void TestRollingReplanning() {
    cout << "\n========================================" << endl;
    cout << "测试7: 滚动重规划（5秒演示）" << endl;
    cout << "========================================" << endl;
    
    DynamicTaskManager manager;
    
    // 初始化
    PatrollingInput input;
    input.num_drones = 2;
    input.num_vehicles = 1;
    
    Solution solution;
    manager.Initialize(&input, &solution);
    
    // 启用任务发现
    manager.EnableTaskDiscovery(true);
    manager.SetDiscoveryRange(300.0);
    
    // 启动滚动重规划
    cout << "启动滚动重规划..." << endl;
    manager.StartRollingReplanning(600, 2); // 10分钟窗口，2秒更新
    
    // 运行5秒
    for (int t = 0; t < 5; t++) {
        cout << "\n时刻 T=" << t << "秒:" << endl;
        
        // 随机添加新任务
        if (t % 2 == 0) {
            DynamicTask new_task;
            new_task.type = TaskType::DISCOVERED;
            new_task.priority = TaskPriority::NORMAL;
            new_task.location = {t * 50.0, t * 30.0};
            new_task.duration = 60;
            new_task.deadline = 600;
            int id = manager.AddTask(new_task);
            cout << "  新任务#" << id << " 添加" << endl;
        }
        
        // 更新车辆位置
        VehicleState v;
        v.id = 0;
        v.current_location = {t * 10.0, t * 5.0};
        v.energy = 300 - t * 20;
        v.max_energy = 360;
        manager.UpdateVehicleState(0, v);
        cout << "  UAV#0 位置更新: (" << v.current_location.x 
             << ", " << v.current_location.y << ")" << endl;
        
        this_thread::sleep_for(chrono::seconds(1));
    }
    
    // 停止滚动重规划
    manager.StopRollingReplanning();
    cout << "\n滚动重规划已停止" << endl;
}

int main() {
    cout << "=====================================" << endl;
    cout << "动态任务管理系统测试" << endl;
    cout << "=====================================" << endl;
    
    // 运行各项测试
    TestTaskManagement();
    TestVehicleManagement();
    TestTaskDiscovery();
    TestReplanningTrigger();
    TestConflictDetection();
    TestTaskScheduling();
    TestRollingReplanning();
    
    cout << "\n=====================================" << endl;
    cout << "所有测试完成!" << endl;
    cout << "=====================================" << endl;
    
    return 0;
}
