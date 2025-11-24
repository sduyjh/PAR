/*
 * test_gurobi_license.cpp
 * 
 * 描述：测试Gurobi许可证是否正确配置
 */

#include <iostream>
#include <cstdlib>
#include "gurobi_c++.h"

int main(int argc, char* argv[]) {
    std::cout << "=====================================" << std::endl;
    std::cout << "Gurobi许可证测试" << std::endl;
    std::cout << "=====================================" << std::endl;
    
    // 检查许可证环境变量
    const char* license_file = std::getenv("GRB_LICENSE_FILE");
    if (license_file) {
        std::cout << "✓ GRB_LICENSE_FILE = " << license_file << std::endl;
    } else {
        std::cout << "⚠ GRB_LICENSE_FILE 环境变量未设置" << std::endl;
        std::cout << "  请运行: setup_gurobi_env.bat (Windows) 或 source setup_gurobi_env.sh (Linux)" << std::endl;
    }
    
    std::cout << "\n测试Gurobi环境..." << std::endl;
    
    try {
        // 创建Gurobi环境
        GRBEnv env = GRBEnv();
        
        std::cout << "✓ Gurobi环境创建成功！" << std::endl;
        
        // 获取版本信息
        int major = env.get(GRB_INT_ATTR_VERSION_MAJOR);
        int minor = env.get(GRB_INT_ATTR_VERSION_MINOR);
        int technical = env.get(GRB_INT_ATTR_VERSION_TECHNICAL);
        
        std::cout << "  版本: " << major << "." << minor << "." << technical << std::endl;
        
        // 创建简单的测试模型
        std::cout << "\n创建测试模型..." << std::endl;
        GRBModel model = GRBModel(env);
        
        // 添加变量
        GRBVar x = model.addVar(0.0, 1.0, 0.0, GRB_BINARY, "x");
        GRBVar y = model.addVar(0.0, 1.0, 0.0, GRB_BINARY, "y");
        
        // 设置目标函数: 最大化 x + y
        model.setObjective(x + y, GRB_MAXIMIZE);
        
        // 添加约束: x + 2y <= 1.5
        model.addConstr(x + 2 * y <= 1.5, "c0");
        
        // 求解
        model.optimize();
        
        // 获取结果
        std::cout << "✓ 模型求解成功！" << std::endl;
        std::cout << "  最优值: " << model.get(GRB_DBL_ATTR_OBJVAL) << std::endl;
        std::cout << "  x = " << x.get(GRB_DoubleAttr_X) << std::endl;
        std::cout << "  y = " << y.get(GRB_DoubleAttr_X) << std::endl;
        
        std::cout << "\n=====================================" << std::endl;
        std::cout << "✅ Gurobi许可证配置正确，可以使用！" << std::endl;
        std::cout << "=====================================" << std::endl;
        
        return 0;
        
    } catch (GRBException& e) {
        std::cerr << "\n❌ Gurobi错误: " << e.getMessage() << std::endl;
        std::cerr << "  错误码: " << e.getErrorCode() << std::endl;
        
        if (e.getErrorCode() == 10009) {
            std::cerr << "\n许可证问题解决建议：" << std::endl;
            std::cerr << "1. 确保gurobi.lic文件在项目根目录" << std::endl;
            std::cerr << "2. 运行环境设置脚本：" << std::endl;
            std::cerr << "   Windows: setup_gurobi_env.bat" << std::endl;
            std::cerr << "   Linux: source setup_gurobi_env.sh" << std::endl;
            std::cerr << "3. 检查许可证是否有效（未过期）" << std::endl;
        }
        
        return 1;
    }
}
