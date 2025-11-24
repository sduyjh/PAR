#!/bin/bash

# Ubuntu/WSL运行脚本
echo "==========================================="
echo "   Hitchhiker Patrolling Solver"
echo "   Ubuntu/WSL Execution Script"
echo "==========================================="

# 颜色定义
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

# 1. 运行Windows编译的exe文件（在WSL中可以直接运行）
echo -e "${YELLOW}可用的测试程序：${NC}"
echo "1. ./build/Release/test_core_modules.exe         - 核心功能测试"
echo "2. ./build/Release/test_multithread_performance.exe - 多线程性能测试"
echo "3. ./build/Release/test_distributed_system.exe    - 分布式系统测试"
echo "4. ./build/Release/test_simple_integration.exe    - 集成测试"
echo ""

# 2. 如果要在Ubuntu原生编译
echo -e "${YELLOW}如需在Ubuntu原生编译：${NC}"
cat << 'EOF'
# 安装依赖
sudo apt-get update
sudo apt-get install -y build-essential cmake g++ \
    libyaml-cpp-dev nlohmann-json3-dev libomp-dev

# 编译
mkdir -p build_linux
cd build_linux
cmake .. -DCMAKE_BUILD_TYPE=Release -DUSE_GUROBI=OFF
make -j$(nproc)

# 运行测试
./test_core_modules
./test_multithread_performance
./test_distributed_system
./test_simple_integration
EOF

echo ""
echo -e "${GREEN}提示：Windows编译的.exe文件可在WSL中直接运行！${NC}"
