#!/bin/bash

echo "==========================================="
echo "   Hitchhiker Patrolling Solver"
echo "   Complete Function Test (Ubuntu/WSL)"
echo "==========================================="
echo

# Color definitions
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Check if we're in the right directory
if [ ! -d "build" ]; then
    echo -e "${RED}Error: build directory not found!${NC}"
    echo "Please run this script from the project root directory."
    exit 1
fi

# Function to run test
run_test() {
    local test_name=$1
    local test_exe=$2
    
    echo -e "${YELLOW}Running $test_name...${NC}"
    
    if [ -f "$test_exe" ]; then
        if $test_exe; then
            echo -e "${GREEN}✓ $test_name: PASS${NC}"
        else
            echo -e "${RED}✗ $test_name: FAIL${NC}"
        fi
    else
        echo -e "${RED}✗ $test_name: Not found${NC}"
    fi
    echo
}

# Run all tests
echo "Testing All Available Modules:"
echo "-----------------------------------------"

# Test core modules
run_test "Core Modules Test" "build/Release/test_core_modules.exe"

# Test multi-threading
run_test "Multi-Thread Performance" "build/Release/test_multithread_performance.exe"

# Test distributed system
run_test "Distributed System" "build/Release/test_distributed_system.exe"

# Test simple integration
run_test "Simple Integration" "build/Release/test_simple_integration.exe"

echo "==========================================="
echo "         All Tests Completed!"
echo "==========================================="
