/*
 * test_obstacle_clustering.cpp
 * 
 * 描述: 障碍物避障和任务聚类系统测试
 * 测试障碍物检测、路径规划、K-means聚类和任务分配功能
 */

#include <iostream>
#include <vector>
#include <random>
#include <chrono>
#include "../inc/ObstacleAvoidance.h"
#include "../inc/TaskClustering.h"

using namespace std;

// ===================== 障碍物避障测试 =====================

void TestObstacleDetection() {
    cout << "\n========================================" << endl;
    cout << "测试1: 障碍物检测" << endl;
    cout << "========================================" << endl;
    
    ObstacleDetector detector;
    detector.Initialize(500.0, 30.0);
    
    // 添加静态障碍物
    cout << "\n添加静态障碍物:" << endl;
    Obstacle static_obs1;
    static_obs1.id = 1;
    static_obs1.type = ObstacleType::STATIC;
    static_obs1.shape = ObstacleShape::CIRCLE;
    static_obs1.center = Point3D(100, 100, 0);
    static_obs1.radius = 30;
    detector.AddStaticObstacle(static_obs1);
    
    Obstacle static_obs2;
    static_obs2.id = 2;
    static_obs2.type = ObstacleType::STATIC;
    static_obs2.shape = ObstacleShape::RECTANGLE;
    static_obs2.center = Point3D(200, 150, 0);
    static_obs2.width = 40;
    static_obs2.height = 60;
    detector.AddStaticObstacle(static_obs2);
    
    // 添加动态障碍物
    cout << "\n添加动态障碍物:" << endl;
    Obstacle dynamic_obs;
    dynamic_obs.id = 3;
    dynamic_obs.type = ObstacleType::DYNAMIC;
    dynamic_obs.shape = ObstacleShape::CIRCLE;
    dynamic_obs.center = Point3D(50, 50, 0);
    dynamic_obs.radius = 20;
    dynamic_obs.velocity_x = 5;  // 5 m/s
    dynamic_obs.velocity_y = 3;
    detector.AddDynamicObstacle(dynamic_obs);
    
    // 测试检测
    cout << "\n从不同位置检测障碍物:" << endl;
    
    Point2D pos1(0, 0);
    auto detected1 = detector.DetectObstacles(pos1, 200);
    cout << "  位置(0,0): 检测到 " << detected1.size() << " 个障碍物" << endl;
    
    Point2D pos2(150, 150);
    auto detected2 = detector.DetectObstacles(pos2, 100);
    cout << "  位置(150,150): 检测到 " << detected2.size() << " 个障碍物" << endl;
    
    // 测试动态预测
    cout << "\n预测动态障碍物:" << endl;
    detector.PredictDynamicObstacles(10.0);
    Point3D predicted = dynamic_obs.PredictPosition(5.0);
    cout << "  5秒后位置: (" << predicted.x << ", " << predicted.y << ")" << endl;
    
    // 测试路径碰撞检测
    cout << "\n路径碰撞检测:" << endl;
    vector<Point2D> path = {{0, 0}, {50, 50}, {100, 100}, {150, 150}, {200, 200}};
    bool collision = detector.CheckPathCollision(path, 10.0, 0, 10.0);
    cout << "  路径是否有碰撞: " << (collision ? "是" : "否") << endl;
    
    // 测试威胁评估
    cout << "\n威胁级别评估:" << endl;
    double threat = detector.AssessThreatLevel(Point2D(80, 80), 0.785, 10.0);
    cout << "  位置(80,80)的威胁级别: " << threat << endl;
}

void TestAStarPathFinding() {
    cout << "\n========================================" << endl;
    cout << "测试2: A*路径搜索" << endl;
    cout << "========================================" << endl;
    
    AStarPathFinder pathFinder;
    pathFinder.InitializeMap(Point2D(-500, -500), Point2D(500, 500), 10.0);
    
    // 创建障碍物
    vector<Obstacle> obstacles;
    
    // 添加一些障碍物
    for (int i = 0; i < 5; i++) {
        Obstacle obs;
        obs.id = i;
        obs.type = ObstacleType::STATIC;
        obs.shape = ObstacleShape::CIRCLE;
        obs.center = Point3D(i * 100 - 200, i * 50 - 100, 0);
        obs.radius = 30;
        obstacles.push_back(obs);
    }
    
    // 搜索路径
    cout << "\n搜索路径:" << endl;
    Point2D start(-400, -400);
    Point2D goal(400, 400);
    
    auto path = pathFinder.FindPath(start, goal, obstacles, 15.0);
    
    if (!path.empty()) {
        cout << "  找到路径，包含 " << path.size() << " 个节点" << endl;
        cout << "  起点: (" << path.front().x << ", " << path.front().y << ")" << endl;
        cout << "  终点: (" << path.back().x << ", " << path.back().y << ")" << endl;
        
        // 计算路径长度
        double total_distance = 0;
        for (size_t i = 1; i < path.size(); i++) {
            total_distance += path[i].distanceTo(path[i-1]);
        }
        cout << "  路径总长度: " << total_distance << " 米" << endl;
        
        // 测试路径平滑
        cout << "\n路径平滑:" << endl;
        auto smoothed = pathFinder.SmoothPath(path);
        cout << "  平滑后节点数: " << smoothed.size() << endl;
        
        double smooth_distance = 0;
        for (size_t i = 1; i < smoothed.size(); i++) {
            smooth_distance += smoothed[i].distanceTo(smoothed[i-1]);
        }
        cout << "  平滑后长度: " << smooth_distance << " 米" << endl;
        cout << "  路径缩短: " << (total_distance - smooth_distance) << " 米" << endl;
    } else {
        cout << "  未找到可行路径" << endl;
    }
    
    // 测试直线路径检查
    cout << "\n直线路径检查:" << endl;
    bool clear = pathFinder.IsPathClear(start, goal, obstacles, 15.0);
    cout << "  直线路径是否清晰: " << (clear ? "是" : "否") << endl;
}

void TestObstacleAvoidance() {
    cout << "\n========================================" << endl;
    cout << "测试3: 避障控制" << endl;
    cout << "========================================" << endl;
    
    // 初始化系统
    ObstacleDetector detector;
    AStarPathFinder pathFinder;
    ObstacleAvoidanceController controller;
    
    detector.Initialize(300.0, 30.0);
    pathFinder.InitializeMap(Point2D(-500, -500), Point2D(500, 500), 10.0);
    controller.Initialize(&detector, &pathFinder);
    controller.SetSafetyDistance(50.0);
    controller.SetEmergencyDistance(20.0);
    
    // 添加障碍物
    Obstacle obs;
    obs.id = 1;
    obs.type = ObstacleType::STATIC;
    obs.shape = ObstacleShape::CIRCLE;
    obs.center = Point3D(100, 100, 0);
    obs.radius = 40;
    detector.AddStaticObstacle(obs);
    
    // 测试避障动作
    cout << "\n测试不同距离的避障动作:" << endl;
    
    // 测试1: 远距离
    Point2D current1(0, 0);
    Point2D target(200, 200);
    auto action1 = controller.CheckAndAvoid(1, current1, target, 10.0, 0);
    cout << "  远距离: 策略=" << static_cast<int>(action1.strategy) 
         << ", 速度系数=" << action1.speed_factor
         << ", 安全分数=" << action1.safety_score << endl;
    
    // 测试2: 安全距离内
    Point2D current2(60, 60);
    auto action2 = controller.CheckAndAvoid(1, current2, target, 10.0, 0);
    cout << "  安全距离内: 策略=" << static_cast<int>(action2.strategy)
         << ", 速度系数=" << action2.speed_factor
         << ", 安全分数=" << action2.safety_score << endl;
    
    // 测试3: 紧急距离内
    Point2D current3(85, 85);
    auto action3 = controller.CheckAndAvoid(1, current3, target, 10.0, 0);
    cout << "  紧急距离内: 策略=" << static_cast<int>(action3.strategy)
         << ", 速度系数=" << action3.speed_factor
         << ", 安全分数=" << action3.safety_score << endl;
    
    // 测试安全路径生成
    cout << "\n生成安全路径:" << endl;
    auto safe_path = controller.GetSafePath(Point2D(0, 0), Point2D(200, 200), 0);
    cout << "  安全路径节点数: " << safe_path.size() << endl;
    
    if (!safe_path.empty()) {
        double path_length = 0;
        for (size_t i = 1; i < safe_path.size(); i++) {
            path_length += safe_path[i].distanceTo(safe_path[i-1]);
        }
        cout << "  路径长度: " << path_length << " 米" << endl;
    }
}

void TestDynamicObstacleManager() {
    cout << "\n========================================" << endl;
    cout << "测试4: 动态避障管理" << endl;
    cout << "========================================" << endl;
    
    DynamicObstacleManager manager;
    manager.Initialize(Point2D(-1000, -1000), Point2D(1000, 1000));
    
    // 添加障碍物
    cout << "\n添加障碍物环境:" << endl;
    
    vector<Obstacle> obstacles;
    for (int i = 0; i < 3; i++) {
        Obstacle obs;
        obs.id = i;
        obs.type = (i % 2 == 0) ? ObstacleType::STATIC : ObstacleType::DYNAMIC;
        obs.shape = ObstacleShape::CIRCLE;
        obs.center = Point3D(i * 200 - 200, i * 100 - 100, 0);
        obs.radius = 25 + i * 5;
        if (obs.type == ObstacleType::DYNAMIC) {
            obs.velocity_x = 2;
            obs.velocity_y = 1;
        }
        obstacles.push_back(obs);
    }
    
    manager.AddObstacles(obstacles);
    cout << "  添加了 " << obstacles.size() << " 个障碍物" << endl;
    
    // 启动监控
    cout << "\n启动动态监控:" << endl;
    manager.StartMonitoring(1.0);
    cout << "  监控已启动，更新间隔: 1秒" << endl;
    
    // 测试动态变化处理
    cout << "\n处理动态变化:" << endl;
    
    for (int t = 0; t < 3; t++) {
        Point2D current(t * 50.0, t * 30.0);
        Point2D target(500, 500);
        
        manager.HandleDynamicChange(1, current, target);
        
        cout << "  T=" << t << "s: 车辆位置(" << current.x << ", " << current.y << ")" << endl;
        
        // 获取避障路径
        auto path = manager.GetAvoidancePath(1, current, target, 0);
        cout << "    避障路径节点数: " << path.size() << endl;
        
        this_thread::sleep_for(chrono::milliseconds(500));
    }
    
    // 获取统计信息
    cout << "\n系统统计:" << endl;
    auto stats = manager.GetStatistics();
    cout << "  总障碍物数: " << stats.total_obstacles << endl;
    cout << "  静态障碍物: " << stats.static_obstacles << endl;
    cout << "  动态障碍物: " << stats.dynamic_obstacles << endl;
    
    // 停止监控
    manager.StopMonitoring();
    cout << "\n监控已停止" << endl;
}

// ===================== 任务聚类测试 =====================

void TestKMeansClustering() {
    cout << "\n========================================" << endl;
    cout << "测试5: K-means聚类" << endl;
    cout << "========================================" << endl;
    
    KMeansClustering kmeans;
    
    // 生成测试任务点
    vector<TaskPoint> tasks;
    random_device rd;
    mt19937 gen(42);
    normal_distribution<> cluster_dist(0, 100);
    
    cout << "\n生成测试任务点:" << endl;
    
    // 生成3个簇的任务点
    vector<pair<double, double>> centers = {{-200, -200}, {200, -100}, {0, 200}};
    
    for (size_t c = 0; c < centers.size(); c++) {
        for (int i = 0; i < 10; i++) {
            TaskPoint task;
            task.id = c * 10 + i;
            task.x = centers[c].first + cluster_dist(gen);
            task.y = centers[c].second + cluster_dist(gen);
            task.z = 0;
            task.priority = 0.5 + (gen() % 50) / 100.0;
            task.duration = 60 + (gen() % 120);
            tasks.push_back(task);
        }
    }
    
    cout << "  生成 " << tasks.size() << " 个任务点，分布在3个区域" << endl;
    
    // 测试聚类
    cout << "\n执行K-means聚类 (K=3):" << endl;
    
    KMeansClustering::ClusteringParams params;
    params.k = 3;
    params.max_iterations = 100;
    params.use_kmeans_plus = true;
    kmeans.SetParams(params);
    
    auto result = kmeans.Cluster(tasks);
    
    cout << "  迭代次数: " << result.iterations << endl;
    cout << "  是否收敛: " << (result.converged ? "是" : "否") << endl;
    cout << "  总距离: " << result.total_distance << endl;
    cout << "  轮廓系数: " << result.silhouette_score << endl;
    
    // 显示每个簇的信息
    cout << "\n簇信息:" << endl;
    for (const auto& center : result.centers) {
        cout << "  簇 #" << center.id 
             << ": 中心(" << center.x << ", " << center.y << ")"
             << ", 成员数: " << center.member_ids.size()
             << ", 总负载: " << center.total_workload << "秒"
             << ", 平均优先级: " << center.avg_priority << endl;
    }
    
    // 测试最优K值查找
    cout << "\n查找最优K值:" << endl;
    int optimal_k = kmeans.FindOptimalK(tasks, 2, 6);
    cout << "  最优K值: " << optimal_k << endl;
    
    // 测试多次运行
    cout << "\n多次运行选择最佳结果:" << endl;
    auto best = kmeans.ClusterMultipleTimes(tasks, 5);
    cout << "  最佳轮廓系数: " << best.silhouette_score << endl;
    
    // 测试增量更新
    cout << "\n增量添加新任务:" << endl;
    TaskPoint new_task;
    new_task.id = 999;
    new_task.x = 150;
    new_task.y = 150;
    kmeans.IncrementalUpdate(result, new_task);
}

void TestTaskAllocation() {
    cout << "\n========================================" << endl;
    cout << "测试6: 任务分配" << endl;
    cout << "========================================" << endl;
    
    TaskAllocator allocator;
    
    // 创建测试任务
    vector<TaskPoint> tasks;
    for (int i = 0; i < 15; i++) {
        TaskPoint task;
        task.id = i;
        task.x = (i % 5) * 100 - 200;
        task.y = (i / 5) * 100 - 100;
        task.z = 0;
        task.priority = 0.3 + (i % 3) * 0.3;
        task.duration = 60 + (i % 4) * 30;
        task.deadline = 3600 - i * 100;
        tasks.push_back(task);
    }
    
    cout << "创建 " << tasks.size() << " 个测试任务" << endl;
    
    // 创建测试车辆
    vector<TaskAllocator::VehicleCapability> vehicles;
    
    // UAV
    for (int i = 0; i < 2; i++) {
        TaskAllocator::VehicleCapability uav;
        uav.id = i;
        uav.type = 0;
        uav.speed = 15.0;
        uav.max_range = 5000;
        uav.energy_capacity = 360000;
        uav.current_energy = 300000;
        uav.x = i * 200 - 100;
        uav.y = 0;
        uav.z = 0;
        uav.max_tasks = 8;
        vehicles.push_back(uav);
    }
    
    // UGV
    TaskAllocator::VehicleCapability ugv;
    ugv.id = 100;
    ugv.type = 1;
    ugv.speed = 5.0;
    ugv.max_range = 10000;
    ugv.energy_capacity = 1000000;
    ugv.current_energy = 800000;
    ugv.x = 0;
    ugv.y = 0;
    ugv.z = 0;
    ugv.max_tasks = 10;
    vehicles.push_back(ugv);
    
    cout << "创建 " << vehicles.size() << " 个车辆 (2 UAV, 1 UGV)" << endl;
    
    // 测试贪婪分配
    cout << "\n贪婪任务分配:" << endl;
    
    TaskAllocator::AllocationParams params;
    params.distance_weight = 0.3;
    params.workload_weight = 0.3;
    params.priority_weight = 0.2;
    params.energy_weight = 0.2;
    params.enable_load_balancing = true;
    allocator.SetParams(params);
    
    auto allocation = allocator.AllocateTasks(tasks, vehicles);
    
    // 显示分配结果
    cout << "\n分配结果:" << endl;
    for (const auto& v_tasks : allocation.vehicle_tasks) {
        cout << "  车辆 #" << v_tasks.first << ": " 
             << v_tasks.second.size() << " 个任务 [";
        for (int tid : v_tasks.second) {
            cout << tid << " ";
        }
        cout << "]" << endl;
    }
    
    cout << "\n工作负载:" << endl;
    for (size_t i = 0; i < vehicles.size(); i++) {
        cout << "  车辆 #" << vehicles[i].id << ": " 
             << allocation.vehicle_workloads[i] << " 秒" << endl;
    }
    
    // 测试基于聚类的分配
    cout << "\n基于聚类的任务分配:" << endl;
    
    KMeansClustering kmeans;
    KMeansClustering::ClusteringParams cluster_params;
    cluster_params.k = 3;
    kmeans.SetParams(cluster_params);
    auto clustering = kmeans.Cluster(tasks);
    
    auto cluster_allocation = allocator.ClusterBasedAllocation(tasks, vehicles, clustering);
    
    cout << "  总成本: " << cluster_allocation.total_cost << endl;
    cout << "  最大完成时间: " << cluster_allocation.max_completion_time << " 秒" << endl;
    
    // 测试优化
    cout << "\n优化分配:" << endl;
    auto optimized = allocator.OptimizeAllocation(allocation, tasks, vehicles);
    cout << "  优化后成本: " << optimized.total_cost 
         << " (改进: " << allocation.total_cost - optimized.total_cost << ")" << endl;
}

void TestIntegratedSystem() {
    cout << "\n========================================" << endl;
    cout << "测试7: 集成系统（避障+聚类+分配）" << endl;
    cout << "========================================" << endl;
    
    // 初始化系统组件
    DynamicObstacleManager obstacle_manager;
    IntegratedTaskManager task_manager;
    
    obstacle_manager.Initialize(Point2D(-1000, -1000), Point2D(1000, 1000));
    
    // 创建复杂环境
    cout << "\n创建复杂任务环境:" << endl;
    
    // 添加障碍物
    vector<Obstacle> obstacles;
    for (int i = 0; i < 5; i++) {
        Obstacle obs;
        obs.id = i;
        obs.type = ObstacleType::STATIC;
        obs.shape = ObstacleShape::CIRCLE;
        obs.center = Point3D(i * 150 - 300, i * 100 - 200, 0);
        obs.radius = 30 + i * 5;
        obstacles.push_back(obs);
    }
    obstacle_manager.AddObstacles(obstacles);
    cout << "  添加 " << obstacles.size() << " 个障碍物" << endl;
    
    // 创建任务点（考虑障碍物）
    vector<TaskPoint> tasks;
    for (int i = 0; i < 20; i++) {
        TaskPoint task;
        task.id = i;
        // 避开障碍物的位置
        task.x = (i % 5) * 150 - 300 + 75;
        task.y = (i / 5) * 150 - 225 + 75;
        task.z = 0;
        task.priority = 0.3 + (i % 3) * 0.3;
        task.duration = 60 + (i % 4) * 30;
        tasks.push_back(task);
    }
    cout << "  创建 " << tasks.size() << " 个任务点" << endl;
    
    // 创建车辆
    vector<TaskAllocator::VehicleCapability> vehicles;
    for (int i = 0; i < 3; i++) {
        TaskAllocator::VehicleCapability vehicle;
        vehicle.id = i;
        vehicle.type = (i < 2) ? 0 : 1;  // 2 UAV, 1 UGV
        vehicle.speed = (i < 2) ? 15.0 : 5.0;
        vehicle.max_range = 5000;
        vehicle.energy_capacity = (i < 2) ? 360000 : 1000000;
        vehicle.current_energy = vehicle.energy_capacity * 0.8;
        vehicle.x = i * 200 - 200;
        vehicle.y = -400;
        vehicle.max_tasks = 10;
        vehicles.push_back(vehicle);
    }
    cout << "  创建 " << vehicles.size() << " 个车辆" << endl;
    
    // 初始化任务管理器
    task_manager.Initialize(tasks, vehicles);
    
    // 创建分配计划（使用K-means）
    cout << "\n创建任务分配计划:" << endl;
    auto plan = task_manager.CreatePlanWithKMeans(4);  // 4个簇
    
    cout << "  聚类数: " << plan.clustering.centers.size() << endl;
    cout << "  总距离: " << plan.total_distance << " 米" << endl;
    cout << "  预计完成时间: " << plan.total_time << " 秒" << endl;
    cout << "  效率分数: " << plan.efficiency_score << endl;
    
    // 为每个车辆生成避障路径
    cout << "\n生成避障路径:" << endl;
    
    for (const auto& v_tasks : plan.allocation.vehicle_tasks) {
        int vehicle_id = v_tasks.first;
        
        // 找到车辆
        TaskAllocator::VehicleCapability* vehicle = nullptr;
        for (auto& v : vehicles) {
            if (v.id == vehicle_id) {
                vehicle = &v;
                break;
            }
        }
        
        if (!vehicle) continue;
        
        cout << "  车辆 #" << vehicle_id << ":" << endl;
        
        // 为每个任务生成避障路径
        Point2D current(vehicle->x, vehicle->y);
        double total_path_length = 0;
        
        for (int task_id : v_tasks.second) {
            // 找到任务
            TaskPoint* task = nullptr;
            for (auto& t : tasks) {
                if (t.id == task_id) {
                    task = &t;
                    break;
                }
            }
            
            if (!task) continue;
            
            Point2D target(task->x, task->y);
            auto path = obstacle_manager.GetAvoidancePath(vehicle_id, current, target, vehicle->type);
            
            if (!path.empty()) {
                double segment_length = 0;
                for (size_t i = 1; i < path.size(); i++) {
                    segment_length += path[i].distanceTo(path[i-1]);
                }
                total_path_length += segment_length;
                current = target;  // 更新位置
            }
        }
        
        cout << "    任务数: " << v_tasks.second.size() << endl;
        cout << "    路径总长度: " << total_path_length << " 米" << endl;
        cout << "    预计时间: " << total_path_length / vehicle->speed << " 秒" << endl;
    }
    
    // 获取统计信息
    cout << "\n系统统计:" << endl;
    auto stats = task_manager.GetStatistics();
    cout << "  总任务数: " << stats.total_tasks << endl;
    cout << "  已分配任务: " << stats.assigned_tasks << endl;
    cout << "  平均簇大小: " << stats.avg_cluster_size << endl;
    cout << "  负载均衡度: " << stats.workload_balance << endl;
}

int main() {
    cout << "=====================================" << endl;
    cout << "障碍物避障与任务聚类系统测试" << endl;
    cout << "=====================================" << endl;
    
    // 障碍物避障测试
    TestObstacleDetection();
    TestAStarPathFinding();
    TestObstacleAvoidance();
    TestDynamicObstacleManager();
    
    // 任务聚类测试
    TestKMeansClustering();
    TestTaskAllocation();
    
    // 集成测试
    TestIntegratedSystem();
    
    cout << "\n=====================================" << endl;
    cout << "所有测试完成!" << endl;
    cout << "=====================================" << endl;
    
    return 0;
}
