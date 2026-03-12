import numpy as np
import matplotlib.pyplot as plt

# 1. 基础参数设定（玩具车典型值）
t = np.linspace(0, 5, 1000) # 模拟5秒转向过程
target_angle = 30 # 目标转向角度30°

# 2. 模拟不同PID效果曲线
# 理想曲线（匹配转向环PID：P=3.0, I=0.2, D=0.12）
ideal_angle = target_angle * (1 - 1.03 * np.exp(-3 * t) * np.cos(1.5 * t - 0.1)) # 轻微超调后稳定
# 转向小震荡（D值偏小，模拟D=0.05时的效果）
small_oscill = target_angle * (1 - 1.05 * np.exp(-2.5 * t) * np.cos(4 * t - 0.2)) # 小幅度摇摆
# 转向滞后（P/I偏小，模拟P=1.5, I=0.1时的效果）
lag_angle = target_angle * (1 - np.exp(-1.5 * t)) # 5秒才接近30°
# 过冲漂移（I值偏大，模拟I=0.3时的效果）
overshoot_drift = target_angle * (1 - 1.1 * np.exp(-2 * t) + 0.1 * np.exp(-0.8 * t)) # 过冲后缓慢回正

# 3. 绘图
plt.figure(figsize=(10, 6))
plt.plot(t, ideal_angle, label='ideal curve(P=3.0,I=0.2,D=0.12)', color='#2E86AB', linewidth=2.5)
plt.plot(t, small_oscill, label='small oscill(D=0.2)', color='#A23B72', linestyle='--', linewidth=2)
plt.plot(t, lag_angle, label='lag angle(P=1.5,I=0.1)', color='#F18F01', linestyle='-.', linewidth=2)
plt.plot(t, overshoot_drift, label='overshoot drift(I=0.3)', color='#C73E1D', linestyle=':', linewidth=2)
plt.axhline(y=target_angle, color='black', alpha=0.6, label='target (30°)')

# 图表标注（适配玩具车场景）
plt.xlabel('time(s)', fontsize=12)
plt.ylabel('actual degrees', fontsize=12)
plt.title('angle speed curve', fontsize=14, fontweight='bold')
plt.legend(loc='lower right')
plt.grid(alpha=0.3)
plt.show()

