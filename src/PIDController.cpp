#include "pid_control/PIDController.hpp"
#include <algorithm> // 引入算法库以使用 std::clamp 或手动判断

namespace control {

// 1. 更新构造函数：加入 min_out 和 max_out 的初始化
PIDController::PIDController(double kp, double ki, double kd, double min_out, double max_out) 
    : kp_(kp), ki_(ki), kd_(kd), min_output_(min_out), max_output_(max_out) {} 

double PIDController::calculate(double setpoint, double pv) {
    double error = setpoint - pv;
    integral_ += error;
    double derivative = error - pre_error_;
    
    // 计算原始输出
    double output = kp_ * error + ki_ * integral_ + kd_ * derivative;
    
    // 2. 工业级限幅逻辑：确保输出不会烧坏电机或超出物理极限 [cite: 62]
    if (output > max_output_) {
        output = max_output_;
    } else if (output < min_output_) {
        output = min_output_;
    }
    
    pre_error_ = error;
    return output;
}

void PIDController::reset() {
    pre_error_ = 0.0;
    integral_ = 0.0;
}

} // namespace control
