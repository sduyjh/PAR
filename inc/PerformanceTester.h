/*
 * PerformanceTester.h
 * 
 * 描述: 性能测试与优化框架
 * 包含基准测试、压力测试、性能分析和Gurobi优化调试功能
 */

#ifndef PERFORMANCE_TESTER_H
#define PERFORMANCE_TESTER_H

#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <functional>
#include <atomic>
#include <thread>
#include <fstream>

// 包含必要的头文件
#include "AdvancedTaskScheduler.h"

// 前向声明
class PatrollingInput;
class Solution;

// ===================== 性能指标 =====================

struct PerformanceMetrics {
    // 时间指标
    double total_execution_time;     // 总执行时间（秒）
    double avg_task_completion_time;  // 平均任务完成时间
    double max_task_completion_time;  // 最大任务完成时间
    double min_task_completion_time;  // 最小任务完成时间
    
    // 效率指标
    double cpu_utilization;          // CPU利用率
    double memory_usage_mb;          // 内存使用（MB）
    double throughput;               // 吞吐量（任务/秒）
    double efficiency_ratio;         // 效率比率
    
    // 质量指标
    double schedule_quality_score;   // 调度质量分数
    double load_balance_factor;      // 负载均衡因子
    double resource_utilization;     // 资源利用率
    double optimization_improvement; // 优化改进率
    
    // 系统指标
    int total_tasks_processed;       // 处理的总任务数
    int successful_tasks;            // 成功完成的任务数
    int failed_tasks;                // 失败的任务数
    int context_switches;            // 上下文切换次数
    
    // 统计信息
    double variance;                 // 方差
    double standard_deviation;       // 标准差
    double percentile_95;            // 95百分位
    double percentile_99;            // 99百分位
    
    PerformanceMetrics() : total_execution_time(0), avg_task_completion_time(0),
                          max_task_completion_time(0), min_task_completion_time(0),
                          cpu_utilization(0), memory_usage_mb(0), throughput(0),
                          efficiency_ratio(0), schedule_quality_score(0),
                          load_balance_factor(0), resource_utilization(0),
                          optimization_improvement(0), total_tasks_processed(0),
                          successful_tasks(0), failed_tasks(0), context_switches(0),
                          variance(0), standard_deviation(0),
                          percentile_95(0), percentile_99(0) {}
};

// ===================== 测试场景 =====================

class TestScenario {
public:
    struct ScenarioConfig {
        std::string name;
        int num_tasks;
        int num_vehicles;
        double task_arrival_rate;    // 任务到达率
        double task_duration_mean;   // 任务持续时间均值
        double task_duration_stddev; // 任务持续时间标准差
        bool enable_dependencies;    // 启用任务依赖
        bool enable_resources;       // 启用资源约束
        bool enable_dynamics;        // 启用动态变化
        double failure_probability;  // 失败概率
        
        ScenarioConfig() : name("Default"), num_tasks(100), num_vehicles(5),
                          task_arrival_rate(1.0), task_duration_mean(60),
                          task_duration_stddev(20), enable_dependencies(false),
                          enable_resources(false), enable_dynamics(false),
                          failure_probability(0.01) {}
    };
    
private:
    ScenarioConfig config_;
    std::vector<ScheduledTask> generated_tasks_;
    
public:
    TestScenario();
    explicit TestScenario(const ScenarioConfig& config);
    
    // 场景生成
    void GenerateTasks();
    void GenerateVehicles(std::vector<AdvancedTaskScheduler::VehicleState>& vehicles);
    void GenerateDependencies(std::map<int, std::vector<int>>& dependencies);
    void GenerateResources(ResourceManager& resource_manager);
    
    // 场景执行
    PerformanceMetrics Execute(AdvancedTaskScheduler& scheduler);
    
    // 获取配置和任务
    const ScenarioConfig& GetConfig() const { return config_; }
    const std::vector<ScheduledTask>& GetTasks() const { return generated_tasks_; }
    
    // 预定义场景
    static TestScenario CreateLightLoadScenario();
    static TestScenario CreateHeavyLoadScenario();
    static TestScenario CreateBurstScenario();
    static TestScenario CreateComplexScenario();
};

// ===================== 基准测试 =====================

class BenchmarkTest {
public:
    struct BenchmarkConfig {
        int warm_up_runs;          // 预热运行次数
        int test_runs;             // 测试运行次数
        bool measure_memory;       // 测量内存
        bool measure_cpu;          // 测量CPU
        bool detailed_timing;      // 详细计时
        double time_limit;         // 时间限制（秒）
        
        BenchmarkConfig() : warm_up_runs(3), test_runs(10),
                          measure_memory(true), measure_cpu(true),
                          detailed_timing(false), time_limit(300.0) {}
    };
    
    struct BenchmarkResult {
        std::string test_name;
        PerformanceMetrics avg_metrics;
        PerformanceMetrics best_metrics;
        PerformanceMetrics worst_metrics;
        std::vector<PerformanceMetrics> all_runs;
        double confidence_interval_95[2];  // 95%置信区间
        bool passed;
        std::string notes;
    };
    
private:
    BenchmarkConfig config_;
    std::vector<BenchmarkResult> results_;
    std::chrono::steady_clock::time_point start_time_;
    
    // 内部测量方法
    double MeasureCPUUsage();
    double MeasureMemoryUsage();
    void CalculateStatistics(BenchmarkResult& result);
    
public:
    BenchmarkTest();
    explicit BenchmarkTest(const BenchmarkConfig& config);
    
    // 运行基准测试
    BenchmarkResult RunBenchmark(const std::string& name,
                                 std::function<PerformanceMetrics()> test_func);
    
    // 比较测试
    BenchmarkResult CompareBenchmarks(
        const std::string& name,
        std::function<PerformanceMetrics()> baseline,
        std::function<PerformanceMetrics()> optimized);
    
    // 结果管理
    void AddResult(const BenchmarkResult& result);
    void PrintResults();
    void ExportResults(const std::string& filename);
    void PlotResults(const std::string& output_file);
    
    // 获取结果
    const std::vector<BenchmarkResult>& GetResults() const { return results_; }
};

// ===================== 压力测试 =====================

class StressTest {
public:
    struct StressConfig {
        int initial_load;           // 初始负载
        int max_load;              // 最大负载
        int load_increment;        // 负载增量
        double duration_per_load;  // 每个负载级别的持续时间
        bool test_until_failure;   // 测试直到失败
        double failure_threshold;  // 失败阈值
        
        StressConfig() : initial_load(10), max_load(1000),
                        load_increment(10), duration_per_load(10.0),
                        test_until_failure(false), failure_threshold(0.95) {}
    };
    
    struct StressResult {
        int load_level;                    // 负载级别
        PerformanceMetrics metrics;        // 性能指标
        bool system_stable;                // 系统是否稳定
        double response_time_degradation;  // 响应时间退化
        double throughput_degradation;     // 吞吐量退化
        int breaking_point;                // 崩溃点
    };
    
private:
    StressConfig config_;
    std::vector<StressResult> results_;
    std::atomic<bool> stop_test_;
    
    // 负载生成
    void GenerateLoad(int level, AdvancedTaskScheduler& scheduler);
    bool CheckSystemStability(const PerformanceMetrics& metrics);
    
public:
    StressTest();
    explicit StressTest(const StressConfig& config);
    
    // 运行压力测试
    std::vector<StressResult> RunStressTest(AdvancedTaskScheduler& scheduler);
    
    // 查找崩溃点
    int FindBreakingPoint(AdvancedTaskScheduler& scheduler);
    
    // 耐久测试
    StressResult RunEnduranceTest(AdvancedTaskScheduler& scheduler,
                                  int load_level,
                                  double duration_hours);
    
    // 峰值测试
    StressResult RunSpikeTest(AdvancedTaskScheduler& scheduler,
                             int normal_load,
                             int spike_load,
                             double spike_duration);
    
    // 结果分析
    void AnalyzeResults();
    void PlotStressCurve(const std::string& output_file);
    
    // 获取结果
    const std::vector<StressResult>& GetResults() const { return results_; }
};

// ===================== Gurobi优化调试器 =====================

class GurobiOptimizationProfiler {
public:
    struct OptimizationProfile {
        double model_build_time;      // 模型构建时间
        double presolve_time;         // 预求解时间
        double simplex_time;          // 单纯形法时间
        double barrier_time;          // 障碍法时间
        double node_processing_time;  // 节点处理时间
        double total_solve_time;      // 总求解时间
        
        int num_variables;            // 变量数
        int num_constraints;          // 约束数
        int num_nonzeros;             // 非零元素数
        int num_iterations;           // 迭代次数
        int num_nodes_explored;       // 探索的节点数
        
        double objective_value;        // 目标函数值
        double optimality_gap;        // 最优性间隙
        double bound;                 // 界限
        
        bool optimal_found;           // 是否找到最优解
        std::string termination_reason; // 终止原因
    };
    
    struct OptimizationConfig {
        double time_limit;            // 时间限制
        double gap_limit;             // 间隙限制
        int thread_count;             // 线程数
        int presolve_level;           // 预求解级别
        bool use_warm_start;          // 使用热启动
        std::string method;           // 求解方法
        
        OptimizationConfig() : time_limit(300.0), gap_limit(0.01),
                              thread_count(0), presolve_level(-1),
                              use_warm_start(false), method("auto") {}
    };
    
private:
    OptimizationConfig config_;
    std::vector<OptimizationProfile> profiles_;
    
public:
    GurobiOptimizationProfiler();
    
    // 配置优化
    void SetConfig(const OptimizationConfig& config) { config_ = config; }
    OptimizationConfig GetOptimalConfig(const std::string& problem_type);
    
    // 性能分析
    OptimizationProfile ProfileOptimization(
        std::function<void()> optimization_func);
    
    // 参数调优
    OptimizationConfig TuneParameters(
        std::function<double(const OptimizationConfig&)> objective_func);
    
    // 瓶颈分析
    void IdentifyBottlenecks(const OptimizationProfile& profile);
    void SuggestImprovements(const OptimizationProfile& profile);
    
    // 结果输出
    void PrintProfile(const OptimizationProfile& profile);
    void CompareProfiles(const OptimizationProfile& p1,
                        const OptimizationProfile& p2);
    void ExportProfiles(const std::string& filename);
};

// ===================== 性能监控器 =====================

class PerformanceMonitor {
private:
    std::atomic<bool> monitoring_;
    std::thread monitor_thread_;
    std::vector<PerformanceMetrics> history_;
    std::chrono::milliseconds sampling_interval_;
    
    // 监控线程
    void MonitoringThread();
    
public:
    PerformanceMonitor();
    ~PerformanceMonitor();
    
    // 监控控制
    void StartMonitoring(int sampling_interval_ms = 100);
    void StopMonitoring();
    
    // 实时数据
    PerformanceMetrics GetCurrentMetrics();
    std::vector<PerformanceMetrics> GetHistory() const { return history_; }
    
    // 分析
    void DetectAnomalies();
    void PredictTrends();
    
    // 警报
    void SetThreshold(const std::string& metric, double threshold);
    void CheckThresholds();
    
    // 输出
    void ExportHistory(const std::string& filename);
    void CreateDashboard(const std::string& html_file);
};

// ===================== 集成测试框架 =====================

class IntegratedPerformanceTester {
private:
    std::unique_ptr<BenchmarkTest> benchmark_;
    std::unique_ptr<StressTest> stress_;
    std::unique_ptr<GurobiOptimizationProfiler> gurobi_profiler_;
    std::unique_ptr<PerformanceMonitor> monitor_;
    
public:
    IntegratedPerformanceTester();
    
    // 运行完整测试套件
    void RunFullTestSuite(AdvancedTaskScheduler& scheduler);
    
    // 生成性能报告
    void GeneratePerformanceReport(const std::string& report_file);
    
    // 自动优化
    void AutoOptimize(AdvancedTaskScheduler& scheduler);
    
    // 持续集成测试
    bool RunCITests(AdvancedTaskScheduler& scheduler,
                    const std::map<std::string, double>& thresholds);
};

#endif // PERFORMANCE_TESTER_H
