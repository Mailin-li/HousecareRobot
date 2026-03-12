
import numpy as np
import matplotlib.pyplot as plt

class PIDController:
    def __init__(self, Kp, Ki, Kd, setpoint):
        self.Kp = Kp
        self.Ki = Ki 
        self.Kd = Kd
        self.setpoint = setpoint
        self.last_error = 0
        self.integral = 0

    def compute(self, current_value, dt=1):
        error = self.setpoint - current_value
        self.integral += error * dt
        derivative = (error - self.last_error) / dt
        output = self.Kp*error + self.Ki*self.integral + self.Kd*derivative
        self.last_error = error
        return output

def main():
    # 初始化参数
    pid = PIDController(0.8, 0.05, 0.2, 50)
    current_value = 20
    time_steps = np.arange(0, 100)
    actual_values = []
    
    # 模拟运行
    for _ in time_steps:
        output = pid.compute(current_value)
        current_value += output * 0.7
        actual_values.append(current_value)
    
    # 绘图设置
    plt.figure(figsize=(10,6))
    plt.plot(time_steps, actual_values, 'b-', linewidth=2, label='实际值')
    plt.axhline(y=50, color='r', linestyle='--', label='目标值')
    plt.title('PID控制效果可视化', fontsize=14)
    plt.xlabel('时间步长', fontsize=12)
    plt.ylabel('系统响应值', fontsize=12)
    plt.grid(True, linestyle='--', alpha=0.7)
    plt.legend(fontsize=12)
    plt.tight_layout()
    
    # 显示图像
    plt.show()

if __name__ == "__main__":
    main()
