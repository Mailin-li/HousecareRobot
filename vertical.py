import numpy as np
import matplotlib.pyplot as plt

# 1. 基础参数设定（玩具车典型值）
t = np.linspace(0, 4, 1000) # 模拟4秒响应（玩具车响应快，无需过长时间）
target_speed = 800 # 目标转速800rpm
max_speed = 1500 # 电机最大转速上限

# 2. 模拟不同PID效果曲线
# 理想曲线（匹配速度环PID：P=2.5, I=0.15, D=0.08）
ideal_speed = target_speed * (1 - np.exp(-5 * t) - 5 * t * np.exp(-5 * t)) # 快速无超调
# 稳态误差（I值偏小，模拟I=0.05时的效果）
steady_error_speed = 750 * (1 - np.exp(-4 * t)) # 稳定在750rpm（50rpm静差）
# 响应缓慢（P值偏小，模拟P=1.0时的效果）
slow_speed = target_speed * (1 - np.exp(-2 * t)) # 4秒才接近目标值

# 3. 绘图
plt.figure(figsize=(10, 6))
plt.plot(t, ideal_speed, label='ideal curve(P=2.5,I=0.15,D=0.08)', color='#2E86AB', linewidth=2.5)
plt.plot(t, steady_error_speed, label='steady error(I=0.05)', color='#F18F01', linestyle='-.', linewidth=2)
plt.plot(t, slow_speed, label='slow speed(P=1.0)', color='#C73E1D', linestyle=':', linewidth=2)
plt.axhline(y=target_speed, color='black', alpha=0.6, label='target speed(800rpm)')
plt.axhline(y=max_speed, color='gray', alpha=0.4, linestyle='--', label='max speed(1500rpm)')

# 图表标注（适配玩具车场景）
plt.xlabel('time(s)', fontsize=12)
plt.ylabel('actual speed(rpm)', fontsize=12)
plt.title('vertical speed curve')
plt.legend(loc='lower right')
plt.grid(alpha=0.3)
plt.show()