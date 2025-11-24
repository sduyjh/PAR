/*
 * 主程序入口 - Hitchhiker Patrolling Solver
 * 
 * 功能描述：
 * - UGV（无人地面车）和UAV（无人机）协同巡逻系统
 * - 支持多种求解算法：基线算法、优化发射算法、迭代优化算法
 * - 处理任务分配、路径规划、能量管理等核心问题
 * 
 * 算法选择：
 * 1. Baseline (贪心算法) - 不需要Gurobi许可证
 * 2. OptLaunch (发射优化) - 需要Gurobi许可证，使用二阶锥规划
 * 3. ILO (迭代发射优化) - 需要Gurobi许可证，迭代改进解决方案
 */
#include <stdio.h>
#include <vector>
#include <limits>
#include <chrono>

#include "defines.h"
#include "PatrollingInput.h"     // 输入处理：解析YAML格式的场景和车辆配置
#include "Solution.h"            // 解决方案：存储和输出动作序列
#include "Solver.h"              // 求解器基类：定义通用接口
#include "Solver_Baseline.h"     // 基线求解器：贪心算法实现
#include "Solver_ILO.h"          // 迭代优化求解器：需要Gurobi
#include "Solver_OptLaunch.h"    // 发射优化求解器：需要Gurobi
#include "Solver_GurobiOpt.h"    // Gurobi综合优化求解器：需要Gurobi


#define DEBUG_MAIN	DEBUG || 0

#define DEFAULT_PRINT_ACTIONS	false
#define DEFAULT_PRINT_RESULTS	0
#define DATA_LOG_FORMAT	"alg_%d.dat"
#define DEFAULT_DATA_LOG_PATH	""
#define DEFAULT_RUN_NUM	0
#define DEFAULT_VEHICLE_DEFINE_LOCATION "../../VehicleInputs/StandardDefinitionVehicle.yaml"



int main(int argc, char *argv[]) {
	const char* inputPath;
	int algorithm;
	bool print_actions;
	bool printResults;
	const char* outputPath;
	int runnum;
	const char* vehiclePath;

	// Verify user input
	// 命令行参数解析
	// 用法: ./patrolling-solver <场景文件> <算法ID> [打印动作] [打印结果] [输出路径] [运行编号] [车辆配置]
	// 算法ID: 1=基线算法, 2=发射优化, 3=迭代优化
	if(argc == 3) {
		inputPath = argv[1];      // 场景YAML文件路径
		algorithm = atoi(argv[2]);// 算法选择(1,2,3)
		print_actions = DEFAULT_PRINT_ACTIONS;
		printResults = DEFAULT_PRINT_RESULTS;
		outputPath = DEFAULT_DATA_LOG_PATH;
		runnum = DEFAULT_RUN_NUM;
		vehiclePath = DEFAULT_VEHICLE_DEFINE_LOCATION;
	}
	else if(argc == 4) {
		inputPath = argv[1];
		algorithm = atoi(argv[2]);
		print_actions = atoi(argv[3]);
		printResults = DEFAULT_PRINT_RESULTS;
		outputPath = DEFAULT_DATA_LOG_PATH;
		runnum = DEFAULT_RUN_NUM;
		vehiclePath = DEFAULT_VEHICLE_DEFINE_LOCATION;
	}
	else if(argc == 5) {
		inputPath = argv[1];
		algorithm = atoi(argv[2]);
		print_actions = atoi(argv[3]);
		printResults = atoi(argv[4]);
		outputPath = DEFAULT_DATA_LOG_PATH;
		runnum = DEFAULT_RUN_NUM;
		vehiclePath = DEFAULT_VEHICLE_DEFINE_LOCATION;
	}
	else if(argc == 6) {
		inputPath = argv[1];
		algorithm = atoi(argv[2]);
		print_actions = atoi(argv[3]);
		printResults = atoi(argv[4]);
		outputPath = argv[5];
		runnum = DEFAULT_RUN_NUM;
		vehiclePath = DEFAULT_VEHICLE_DEFINE_LOCATION;
	}
	else if(argc == 7) {
		inputPath = argv[1];
		algorithm = atoi(argv[2]);
		print_actions = atoi(argv[3]);
		printResults = atoi(argv[4]);
		outputPath = argv[5];
		runnum = atoi(argv[6]);
		vehiclePath = DEFAULT_VEHICLE_DEFINE_LOCATION;
	}
	else if(argc == 8) {
		inputPath = argv[1];
		algorithm = atoi(argv[2]);
		print_actions = atoi(argv[3]);
		printResults = atoi(argv[4]);
		outputPath = argv[5];
		runnum = atoi(argv[6]);
		vehiclePath = argv[7];
	}
	else {
		printf("Received %d args, expected 1 or more.\nExpected use:\t./find-assignment <file path> <algorithm> [print actions] [print results] [result output path] [run number]\n\n", argc - 1);
		return 1;
	}

	// Seed random using runnum
	srand(runnum);

	Solver* solver = NULL;
	PatrollingInput input(inputPath,vehiclePath);
	Solution solution(&input);

	// Capture start time
	auto start = std::chrono::high_resolution_clock::now();

	// 根据用户选择创建相应的求解器
	switch(algorithm) {
	case e_Algo_GREEDY: {        // 算法1: 基线贪心算法
		// 优点：快速、不需要Gurobi许可证
		// 缺点：解的质量相对较低
		solver = new BaselineSolver();
	}
	break;

	case e_Algo_OPTLAUNCH: {     // 算法2: 发射点优化算法  
		// 使用二阶锥规划(SOCP)优化UAV发射和接收位置
		// 需要Gurobi许可证
		solver = new OptLaunchSolver();
	}
	break;

	case e_Algo_ILO: {           // 算法3: 迭代优化
		// 迭代改进子路径和发射时机直到收敛
		// 需要Gurobi许可证，解质量最高
		solver = new Solver_ILO();
	}
	break;
	
	case 4: {                    // 算法4: Gurobi综合优化
		// 使用Gurobi进行任务分配和路径规划的综合优化
		// 考虑碰撞避免、能量约束、多目标优化
		// 需要Gurobi许可证，适合复杂场景
		printf("[INFO] 使用Gurobi综合优化求解器\n");
		solver = new Solver_GurobiOpt();
	}
	break;
	
	case 5: {                    // 算法5: 简化优化（不需要Gurobi）
		// 基于最近邻和2-opt的简单优化算法
		// 不需要Gurobi，可在Ubuntu直接使用
		// 性能介于基线算法和Gurobi优化之间
		printf("[INFO] 使用简化优化求解器（无需Gurobi）\n");
		extern Solver* createSimpleOptSolver();
		solver = createSimpleOptSolver();
	}
	break;

	case e_Algo_COMP: // Not implemented...
	default:
		// No valid algorithm given
		fprintf(stderr, "[ERROR][main] : \n\tInvalid algorithm identifier!\n");
		exit(1);
	}

	// 执行求解过程
	// 主要步骤：
	// 1. K-means聚类将任务点分组
	// 2. VRP求解UGV访问聚类中心的路径
	// 3. 为每个聚类分配UAV并规划子路径
	// 4. 优化发射/接收时机和能量管理
	solver->Solve(&input, &solution);

	// Capture end time
	auto stop = std::chrono::high_resolution_clock::now();
	// Determine the time it took to solve this
	long long int duration = std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count();
	double duration_s = (double)duration/1000.0; 

	// 计算PAR（Period Average Response time）指标
	// PAR是衡量巡逻效率的关键指标，表示任务的平均等待时间
	double par = solution.CalculatePar();

	if(SANITY_PRINT) {
		printf("PAR: %f, computation time = %f\n", par, duration_s);
	}

	// Print results to file
	if(printResults) {
		FILE * pOutputFile;
		char buff[100];
		sprintf(buff, "%s", outputPath);
		sprintf(buff + strlen(buff), DATA_LOG_FORMAT, algorithm);
		if(SANITY_PRINT)
			printf(" Printing results to: %s\n", buff);
		pOutputFile = fopen(buff, "a");
		// File format: n m runmun computed_Z estimated_Z comp-time
		fprintf(pOutputFile, "%d %d %d %d ", input.GetN(), input.GetMa(), input.GetMg(), runnum);
		fprintf(pOutputFile, "%f %f", par, duration_s);
		fprintf(pOutputFile, " %d\n", solution.ValidSolution());
		fclose(pOutputFile);
	}

	if(print_actions) {
		solution.GenerateYAML("output_plan.yaml");
	}

	delete solver;

	if(SANITY_PRINT)
		printf("Done!\n");
}
