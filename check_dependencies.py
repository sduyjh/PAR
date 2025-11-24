#!/usr/bin/env python3
"""
Hitchhiker Patrolling Solver 依赖检查脚本
检查项目所需的各种依赖是否已正确安装
"""

import os
import sys
import subprocess
import shutil

class Colors:
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    BLUE = '\033[94m'
    ENDC = '\033[0m'

def check_command(command):
    """检查命令是否存在"""
    return shutil.which(command) is not None

def check_cmake():
    """检查CMake"""
    if check_command('cmake'):
        try:
            result = subprocess.run(['cmake', '--version'], capture_output=True, text=True)
            version = result.stdout.split('\n')[0]
            print(f"{Colors.GREEN}✓ CMake: {version}{Colors.ENDC}")
            return True
        except:
            pass
    print(f"{Colors.RED}✗ CMake 未安装{Colors.ENDC}")
    return False

def check_compiler():
    """检查C++编译器"""
    compilers = ['g++', 'clang++', 'cl']
    for compiler in compilers:
        if check_command(compiler):
            print(f"{Colors.GREEN}✓ C++编译器: {compiler}{Colors.ENDC}")
            return True
    print(f"{Colors.RED}✗ C++编译器未安装{Colors.ENDC}")
    return False

def check_gurobi():
    """检查Gurobi"""
    gurobi_home = os.environ.get('GUROBI_HOME')
    if gurobi_home and os.path.exists(gurobi_home):
        print(f"{Colors.GREEN}✓ Gurobi: {gurobi_home}{Colors.ENDC}")
        # 检查许可证
        gurobi_lic = os.environ.get('GRB_LICENSE_FILE')
        if gurobi_lic and os.path.exists(gurobi_lic):
            print(f"{Colors.GREEN}  许可证: {gurobi_lic}{Colors.ENDC}")
        else:
            print(f"{Colors.YELLOW}  警告: 未找到Gurobi许可证文件{Colors.ENDC}")
        return True
    else:
        print(f"{Colors.YELLOW}⚠ Gurobi 未安装（可选，算法2和3需要）{Colors.ENDC}")
        return False

def check_lkh():
    """检查LKH求解器"""
    if check_command('LKH'):
        print(f"{Colors.GREEN}✓ LKH TSP求解器{Colors.ENDC}")
        return True
    else:
        print(f"{Colors.YELLOW}⚠ LKH TSP求解器未安装{Colors.ENDC}")
        print(f"  下载: http://webhotel4.ruc.dk/~keld/research/LKH-3/")
        return False

def check_vrp_cli():
    """检查vrp-cli"""
    if check_command('vrp-cli'):
        print(f"{Colors.GREEN}✓ vrp-cli (RichVRP求解器){Colors.ENDC}")
        return True
    else:
        print(f"{Colors.YELLOW}⚠ vrp-cli 未安装（可选）{Colors.ENDC}")
        print(f"  项目默认使用FastVRP，不需要vrp-cli")
        return False

def check_yaml_files():
    """检查示例输入文件"""
    test_files = [
        'test/IncreaseTeamsExps/plot_10_20_50_1.yaml',
        'VehicleInputs/StandardDefinitionVehicle.yaml'
    ]
    
    found_any = False
    for file in test_files:
        if os.path.exists(file):
            print(f"{Colors.GREEN}✓ 示例文件: {file}{Colors.ENDC}")
            found_any = True
            break
    
    if not found_any:
        print(f"{Colors.YELLOW}⚠ 未找到示例输入文件{Colors.ENDC}")
    return found_any

def main():
    print("=" * 50)
    print("Hitchhiker Patrolling Solver 依赖检查")
    print("=" * 50)
    print()
    
    print(f"{Colors.BLUE}【必需依赖】{Colors.ENDC}")
    cmake_ok = check_cmake()
    compiler_ok = check_compiler()
    
    print()
    print(f"{Colors.BLUE}【可选依赖】{Colors.ENDC}")
    gurobi_ok = check_gurobi()
    lkh_ok = check_lkh()
    vrp_ok = check_vrp_cli()
    
    print()
    print(f"{Colors.BLUE}【输入文件】{Colors.ENDC}")
    yaml_ok = check_yaml_files()
    
    print()
    print("=" * 50)
    
    if cmake_ok and compiler_ok:
        print(f"{Colors.GREEN}基础环境检查通过！可以编译基线算法版本。{Colors.ENDC}")
        
        if gurobi_ok:
            print(f"{Colors.GREEN}Gurobi已安装，可以使用全部三种算法。{Colors.ENDC}")
        else:
            print(f"{Colors.YELLOW}提示: 安装Gurobi后可使用优化算法（算法2和3）{Colors.ENDC}")
            
        if not lkh_ok:
            print(f"{Colors.YELLOW}警告: LKH未安装，TSP求解功能可能受限{Colors.ENDC}")
            
        print()
        print("编译命令:")
        if sys.platform == "win32":
            print("  build_windows.bat")
        else:
            print("  ./build_linux.sh")
    else:
        print(f"{Colors.RED}基础环境检查失败！请安装必需的依赖。{Colors.ENDC}")
        return 1
    
    return 0

if __name__ == "__main__":
    sys.exit(main())
