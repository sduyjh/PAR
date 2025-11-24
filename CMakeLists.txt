#
# This very appreciated template was provided by Matthias Miltenberger.
# To build:
#  > cmake -H. -Bbuild
#  > cmake --build build
#

cmake_minimum_required(VERSION 3.14)

# Set policy for compatibility with older CMake in fetched dependencies
if(POLICY CMP0091)
    cmake_policy(SET CMP0091 NEW)
endif()

project(patrolling-solver)

include(FetchContent)

# Set a minimum version for fetched content
set(CMAKE_POLICY_DEFAULT_CMP0048 NEW)

# Fetch yaml-cpp
FetchContent_Declare(
	yaml-cpp
	GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git
	GIT_TAG master
	GIT_SHALLOW TRUE
)

# Fetch nlohmann_json with stable release
FetchContent_Declare(
	nlohmann_json
	URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
	URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d
)

# Make available both dependencies
FetchContent_MakeAvailable(yaml-cpp nlohmann_json)

option(CXX "enable C++ compilation" ON)
if(CXX)
	enable_language(CXX)
endif()

set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR})
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE "Release")
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

# Set compiler-specific flags
if(MSVC)
	# MSVC compiler flags
	set(CMAKE_CXX_FLAGS "/W3 /EHsc")
	if(MT)
		set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /MT /O2")
		set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /MTd /Od /Zi")
		set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /MT /O2")
		set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} /MTd /Od /Zi")
	else()
		set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /MD /O2")
		set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /MDd /Od /Zi")
		set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /MD /O2")
		set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} /MDd /Od /Zi")
	endif()
else()
	# GCC/Clang compiler flags
	set(CMAKE_CXX_FLAGS "-O3 -ggdb -g -Wall -Werror")
endif()

# Get Gurobi
find_package(GUROBI REQUIRED)

include_directories(
	${GUROBI_INCLUDE_DIRS}
	${CMAKE_CURRENT_LIST_DIR}/inc
)

# list source files here
set(sources src/main.cpp)

add_executable(${CMAKE_PROJECT_NAME}
	${sources}
	src/Input.cpp
	src/KMeansSolver.cpp
	src/LaunchOptimizer.cpp
	src/PatrollingInput.cpp
	src/Roots.cpp
	src/Solution.cpp
	src/Solver.cpp
	src/Solver_Baseline.cpp
	src/Solver_ILO.cpp
	src/Solver_OptLaunch.cpp
	src/Solver_GurobiOpt.cpp
	src/Utilities.cpp
	src/VRPSolver.cpp
	src/ClusteringAlgorithm.cpp 
	src/LKH_TSP_Solver.cpp 
	src/UAV.cpp
	src/UGV.cpp
	src/EnergyModel.cpp
	src/EnergyMonitor.cpp
	src/DynamicTaskManager.cpp
	src/ConflictDetector.cpp
	src/TaskScheduler.cpp
	src/ObstacleAvoidance.cpp
	src/AStarPathFinder.cpp
	src/ObstacleAvoidanceController.cpp
	src/TaskClustering.cpp
	src/TaskAllocator.cpp
	src/IntegratedTaskManager.cpp
	src/AdvancedTaskScheduler.cpp
	src/ScheduleOptimizer.cpp
	src/ParallelScheduler.cpp
	src/PerformanceTester.cpp
	src/SystemIntegrationTester.cpp
	src/GurobiPathOptimizer.cpp
	src/GurobiTaskAllocator.cpp
)

# Add test executable for Gurobi optimization
add_executable(test_gurobi_opt
	test/test_gurobi_optimization.cpp
	src/GurobiPathOptimizer.cpp
	src/GurobiTaskAllocator.cpp
	src/PatrollingInput.cpp
	src/Input.cpp
	src/Solution.cpp
	src/UAV.cpp
	src/UGV.cpp
	src/Utilities.cpp
	src/Roots.cpp
)

# Add Gurobi license test
add_executable(test_gurobi_license
	test/test_gurobi_license.cpp
)

# Add energy system test
add_executable(test_energy_system
	test/test_energy_system.cpp
	src/EnergyModel.cpp
	src/EnergyMonitor.cpp
	src/Utilities.cpp
)

# Add dynamic task management test
add_executable(test_dynamic_task
	test/test_dynamic_task.cpp
	src/DynamicTaskManager.cpp
	src/ConflictDetector.cpp
	src/TaskScheduler.cpp
	src/PatrollingInput.cpp
	src/Solution.cpp
	src/GurobiPathOptimizer.cpp
	src/GurobiTaskAllocator.cpp
	src/Utilities.cpp
	src/UAV.cpp
	src/UGV.cpp
	src/Roots.cpp
)

# Add obstacle avoidance and clustering test
add_executable(test_obstacle_clustering
	test/test_obstacle_clustering.cpp
	src/ObstacleAvoidance.cpp
	src/AStarPathFinder.cpp
	src/ObstacleAvoidanceController.cpp
	src/TaskClustering.cpp
	src/TaskAllocator.cpp
	src/IntegratedTaskManager.cpp
	src/Utilities.cpp
	src/PatrollingInput.cpp
)

if(CXX)
	set(CMAKE_CXX_STANDARD 11)
	target_link_libraries(${CMAKE_PROJECT_NAME} optimized ${GUROBI_CXX_LIBRARY} debug ${GUROBI_CXX_DEBUG_LIBRARY})
endif()

# Link Gurobi
target_link_libraries(${CMAKE_PROJECT_NAME} ${GUROBI_LIBRARY})
# Link yaml-cpp library
target_link_libraries(${CMAKE_PROJECT_NAME} yaml-cpp::yaml-cpp)
# Link nlohmann_json
target_link_libraries(${CMAKE_PROJECT_NAME} nlohmann_json::nlohmann_json)

# Link libraries for test executable
target_link_libraries(test_gurobi_opt ${GUROBI_LIBRARY})
target_link_libraries(test_gurobi_opt yaml-cpp::yaml-cpp)
target_link_libraries(test_gurobi_opt nlohmann_json::nlohmann_json)
if(CXX)
	target_link_libraries(test_gurobi_opt optimized ${GUROBI_CXX_LIBRARY} debug ${GUROBI_CXX_DEBUG_LIBRARY})
endif()

# Link Gurobi for license test
target_link_libraries(test_gurobi_license ${GUROBI_LIBRARY})
if(CXX)
	target_link_libraries(test_gurobi_license optimized ${GUROBI_CXX_LIBRARY} debug ${GUROBI_CXX_DEBUG_LIBRARY})
endif()

# Link libraries for energy system test
target_link_libraries(test_energy_system yaml-cpp::yaml-cpp)
target_link_libraries(test_energy_system nlohmann_json::nlohmann_json)

# Link libraries for dynamic task test
target_link_libraries(test_dynamic_task yaml-cpp::yaml-cpp)
target_link_libraries(test_dynamic_task nlohmann_json::nlohmann_json)
target_link_libraries(test_dynamic_task ${GUROBI_LIBRARY})
if(CXX)
	target_link_libraries(test_dynamic_task optimized ${GUROBI_CXX_LIBRARY} debug ${GUROBI_CXX_DEBUG_LIBRARY})
endif()

# Link libraries for obstacle and clustering test
target_link_libraries(test_obstacle_clustering yaml-cpp::yaml-cpp)
target_link_libraries(test_obstacle_clustering nlohmann_json::nlohmann_json)

# Add advanced scheduler test
add_executable(test_advanced_scheduler
	test/test_advanced_scheduler.cpp
	src/AdvancedTaskScheduler.cpp
	src/ScheduleOptimizer.cpp
	src/ParallelScheduler.cpp
	src/PerformanceTester.cpp
	src/PatrollingInput.cpp
	src/Solution.cpp
	src/Utilities.cpp
)

# Link libraries for advanced scheduler test
target_link_libraries(test_advanced_scheduler yaml-cpp::yaml-cpp)
target_link_libraries(test_advanced_scheduler nlohmann_json::nlohmann_json)

# Add system integration test
add_executable(test_system_integration
	test/test_system_integration.cpp
	src/SystemIntegrationTester.cpp
	src/AdvancedTaskScheduler.cpp
	src/ScheduleOptimizer.cpp
	src/ParallelScheduler.cpp
	src/PerformanceTester.cpp
	src/DynamicTaskManager.cpp
	src/EnergyMonitor.cpp
	src/ObstacleAvoidanceController.cpp
	src/AStarPathFinder.cpp
	src/TaskAllocator.cpp
	src/TaskClustering.cpp
	src/IntegratedTaskManager.cpp
	src/PatrollingInput.cpp
	src/Solution.cpp
	src/Utilities.cpp
)

# Link libraries for system integration test
target_link_libraries(test_system_integration yaml-cpp::yaml-cpp)
target_link_libraries(test_system_integration nlohmann_json::nlohmann_json)

# Add simple integration test
add_executable(test_simple_integration
	test/test_simple_integration.cpp
)

# Link libraries for simple integration test
target_link_libraries(test_simple_integration yaml-cpp::yaml-cpp)

# Add core modules test
add_executable(test_core_modules
	test/test_core_modules.cpp
)

# Link libraries for core modules test
target_link_libraries(test_core_modules yaml-cpp::yaml-cpp)

# Add multi-thread performance test
add_executable(test_multithread_performance
	test/test_multithread_performance.cpp
)

# Link libraries for multi-thread test
target_link_libraries(test_multithread_performance yaml-cpp::yaml-cpp)
if(OPENMP_FOUND)
	target_link_libraries(test_multithread_performance OpenMP::OpenMP_CXX)
endif()

# Add distributed system test
add_executable(test_distributed_system
	test/test_distributed_system.cpp
)

# Link libraries for distributed test
target_link_libraries(test_distributed_system yaml-cpp::yaml-cpp)

if(${CMAKE_SOURCE_DIR} STREQUAL ${CMAKE_CURRENT_SOURCE_DIR})
	include(FeatureSummary)
	feature_summary(WHAT ALL)
endif()

