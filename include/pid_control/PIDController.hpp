#ifndef PID_CONTROLLER_HPP
#define PID_CONTROLLER_HPP

namespace control { // 使用命名空间，大厂标准做法

class PIDController {
public:
    // 构造函数：初始化列表赋值，比在函数体内赋值更高效 [cite: 48]
    PIDController(double kp, double ki, double kd, double min_out, double max_out);

    // 计算输出：传入设定值(setpoint)和当前值(pv)
    double calculate(double setpoint, double pv);

    // 重置 PID 内部状态
    void reset();

private:
    // PID 参数
    double kp_, ki_, kd_;
    // 内部状态，使用下划线后缀是常见的成员变量命名规范
    double pre_error_ = 0.0;
    double integral_ = 0.0;
    double max_output_;
    double min_output_;
};

} // namespace control

#endif