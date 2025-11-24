/*
 * MultiThreadOptimizer.h
 * 
 * Multi-threading optimization for path planning and task allocation
 * Expected performance improvement: 40-60%
 */

#ifndef MULTI_THREAD_OPTIMIZER_H
#define MULTI_THREAD_OPTIMIZER_H

#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <future>
#include <condition_variable>
#include <queue>
#include <functional>
#include <memory>
#include <chrono>

#ifdef _OPENMP
#include <omp.h>
#endif

// Forward declarations
class PatrollingInput;
class Solution;
struct Point2D;

// ===================== Thread Pool Implementation =====================

class ThreadPool {
private:
    std::vector<std::thread> workers;
    std::queue<std::function<void()>> tasks;
    std::mutex queue_mutex;
    std::condition_variable condition;
    std::atomic<bool> stop;
    std::atomic<int> active_tasks;
    
public:
    ThreadPool(size_t num_threads = 0);
    ~ThreadPool();
    
    // Add task to the pool
    template<typename F, typename... Args>
    auto Enqueue(F&& f, Args&&... args) 
        -> std::future<typename std::result_of<F(Args...)>::type>;
    
    // Get number of threads
    size_t GetThreadCount() const { return workers.size(); }
    
    // Wait for all tasks to complete
    void WaitAll();
    
private:
    void WorkerThread();
};

// ===================== Parallel Path Planner =====================

class ParallelPathPlanner {
private:
    ThreadPool* thread_pool_;
    int num_threads_;
    
    // Parallel A* search data structures
    struct SearchNode {
        Point2D position;
        double cost;
        SearchNode* parent;
    };
    
    // Parallel computation metrics
    std::atomic<int> paths_computed_;
    std::atomic<double> total_computation_time_;
    
public:
    ParallelPathPlanner(int num_threads = 0);
    ~ParallelPathPlanner();
    
    // Parallel path planning for multiple UAVs
    std::vector<std::vector<Point2D>> PlanPathsParallel(
        const std::vector<Point2D>& starts,
        const std::vector<Point2D>& goals,
        const std::vector<std::vector<Point2D>>& obstacles);
    
    // Parallel TSP solver
    std::vector<int> SolveTSPParallel(
        const std::vector<Point2D>& points,
        int num_partitions = 4);
    
    // Parallel path optimization
    std::vector<Point2D> OptimizePathParallel(
        const std::vector<Point2D>& path,
        int smoothing_iterations = 3);
    
    // Get performance metrics
    double GetSpeedup() const;
    int GetPathsComputed() const { return paths_computed_; }
};

// ===================== Parallel Task Allocator =====================

class ParallelTaskAllocator {
private:
    ThreadPool* thread_pool_;
    int num_threads_;
    
    // Task allocation data
    struct Task {
        int id;
        Point2D location;
        double priority;
        double duration;
        double energy_required;
    };
    
    struct UAV {
        int id;
        Point2D location;
        double battery_level;
        double speed;
        std::vector<int> assigned_tasks;
    };
    
    // Parallel computation
    std::mutex allocation_mutex_;
    std::atomic<int> allocations_computed_;
    
public:
    ParallelTaskAllocator(int num_threads = 0);
    ~ParallelTaskAllocator();
    
    // Parallel task allocation
    std::vector<std::vector<int>> AllocateTasksParallel(
        const std::vector<Task>& tasks,
        const std::vector<UAV>& uavs);
    
    // Parallel load balancing
    void BalanceLoadParallel(
        std::vector<std::vector<int>>& allocation,
        const std::vector<Task>& tasks,
        const std::vector<UAV>& uavs);
    
    // Parallel priority sorting
    std::vector<int> SortByPriorityParallel(
        const std::vector<Task>& tasks);
    
    // Hungarian algorithm with parallelization
    std::vector<int> HungarianAssignmentParallel(
        const std::vector<std::vector<double>>& cost_matrix);
    
    // Get performance metrics
    double GetSpeedup() const;
};

// ===================== OpenMP Optimizations =====================

#ifdef _OPENMP

// Parallel distance matrix computation
void ComputeDistanceMatrixOpenMP(
    const std::vector<Point2D>& points,
    std::vector<std::vector<double>>& distances);

// Parallel clustering
std::vector<std::vector<int>> KMeansClusteringOpenMP(
    const std::vector<Point2D>& points,
    int num_clusters,
    int max_iterations = 100);

// Parallel collision detection
std::vector<bool> CheckCollisionsOpenMP(
    const std::vector<Point2D>& paths,
    const std::vector<Point2D>& obstacles,
    double safety_radius);

#endif // _OPENMP

// ===================== Performance Monitor =====================

class PerformanceMonitor {
private:
    struct TimingData {
        std::string name;
        std::chrono::high_resolution_clock::time_point start;
        std::chrono::high_resolution_clock::time_point end;
        double duration_ms;
    };
    
    std::vector<TimingData> timings_;
    std::mutex timing_mutex_;
    
    // Performance counters
    std::atomic<long> total_tasks_processed_;
    std::atomic<long> total_paths_computed_;
    std::atomic<double> total_cpu_time_;
    std::atomic<double> total_wall_time_;
    
public:
    PerformanceMonitor();
    
    // Start timing a section
    void StartTiming(const std::string& section_name);
    
    // End timing a section
    void EndTiming(const std::string& section_name);
    
    // Get speedup ratio
    double GetSpeedup(const std::string& section_name) const;
    
    // Print performance report
    void PrintReport() const;
    
    // Reset all counters
    void Reset();
    
    // Update counters
    void IncrementTaskCount(int count = 1) { 
        total_tasks_processed_ += count; 
    }
    void IncrementPathCount(int count = 1) { 
        total_paths_computed_ += count; 
    }
};

// ===================== Multi-threaded System Manager =====================

class MultiThreadedSystem {
private:
    std::unique_ptr<ThreadPool> thread_pool_;
    std::unique_ptr<ParallelPathPlanner> path_planner_;
    std::unique_ptr<ParallelTaskAllocator> task_allocator_;
    std::unique_ptr<PerformanceMonitor> performance_monitor_;
    
    int num_threads_;
    bool use_openmp_;
    
    // System configuration
    struct Config {
        int max_threads;
        bool enable_openmp;
        bool enable_thread_pool;
        int chunk_size;
        double load_balance_threshold;
    } config_;
    
public:
    MultiThreadedSystem(int num_threads = 0);
    ~MultiThreadedSystem();
    
    // Initialize system
    void Initialize(const Config& config);
    
    // Set number of threads
    void SetThreadCount(int num_threads);
    
    // Get optimal thread count
    static int GetOptimalThreadCount();
    
    // Process tasks in parallel
    void ProcessTasksParallel(
        const std::vector<std::function<void()>>& tasks);
    
    // Get components
    ParallelPathPlanner* GetPathPlanner() { return path_planner_.get(); }
    ParallelTaskAllocator* GetTaskAllocator() { return task_allocator_.get(); }
    PerformanceMonitor* GetPerformanceMonitor() { return performance_monitor_.get(); }
    
    // Performance analysis
    void RunBenchmark();
    void PrintPerformanceReport();
};

// ===================== Template Implementation =====================

template<typename F, typename... Args>
auto ThreadPool::Enqueue(F&& f, Args&&... args) 
    -> std::future<typename std::result_of<F(Args...)>::type> {
    using return_type = typename std::result_of<F(Args...)>::type;
    
    auto task = std::make_shared<std::packaged_task<return_type()>>(
        std::bind(std::forward<F>(f), std::forward<Args>(args)...)
    );
    
    std::future<return_type> res = task->get_future();
    {
        std::unique_lock<std::mutex> lock(queue_mutex);
        
        if (stop) {
            throw std::runtime_error("Enqueue on stopped ThreadPool");
        }
        
        tasks.emplace([task](){ (*task)(); });
        active_tasks++;
    }
    condition.notify_one();
    return res;
}

#endif // MULTI_THREAD_OPTIMIZER_H
