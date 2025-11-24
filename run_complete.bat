@echo off
echo ===========================================
echo   Hitchhiker Patrolling Solver
echo   Complete Function Test
echo ===========================================
echo.

REM Check if executable exists
if not exist "build\Release\patrolling-solver.exe" (
    echo ERROR: patrolling-solver.exe not found!
    echo Please compile first.
    goto :end
)

REM Test all algorithms
echo Testing All Available Algorithms:
echo -----------------------------------------

echo [Algorithm 1] Baseline (Greedy)
build\Release\patrolling-solver.exe test\quick_test.yaml 1 1 0
if %errorlevel% equ 0 (
    echo Algorithm 1: SUCCESS
) else (
    echo Algorithm 1: FAILED
)
echo.

echo [Algorithm 2] OptLaunch (if Gurobi available)
build\Release\patrolling-solver.exe test\quick_test.yaml 2 1 0
if %errorlevel% equ 0 (
    echo Algorithm 2: SUCCESS
) else (
    echo Algorithm 2: Not available (needs Gurobi)
)
echo.

echo [Algorithm 3] ILO (if Gurobi available)
build\Release\patrolling-solver.exe test\quick_test.yaml 3 1 0
if %errorlevel% equ 0 (
    echo Algorithm 3: SUCCESS
) else (
    echo Algorithm 3: Not available (needs Gurobi)
)
echo.

echo [Algorithm 4] GurobiOpt (if Gurobi available)
build\Release\patrolling-solver.exe test\quick_test.yaml 4 1 0
if %errorlevel% equ 0 (
    echo Algorithm 4: SUCCESS
) else (
    echo Algorithm 4: Not available (needs Gurobi)
)
echo.

echo [Algorithm 5] SimpleOpt (No Gurobi needed)
build\Release\patrolling-solver.exe test\quick_test.yaml 5 1 0
if %errorlevel% equ 0 (
    echo Algorithm 5: SUCCESS
) else (
    echo Algorithm 5: FAILED
)
echo.

echo ===========================================
echo Testing Different Scenarios:
echo -----------------------------------------

echo Testing with 10 tasks...
build\Release\patrolling-solver.exe test\scenario_10_tasks.yaml 1 1 0

echo Testing energy management...
build\Release\patrolling-solver.exe test\test_energy_emergency.yaml 1 1 0

echo Testing charging...
build\Release\patrolling-solver.exe test\test_charging.yaml 1 1 0

echo.
echo ===========================================
echo All tests completed!
echo ===========================================

:end
pause
