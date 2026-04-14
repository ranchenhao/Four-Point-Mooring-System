"""
简化版仿真测试
测试主要模块的集成
"""

import numpy as np
import time
from pathlib import Path

# 设置Python路径
import sys
sys.path.append('.')

from config.params import *
from environment.trajectory import TrajectoryGenerator
from sensors.gps import GPSSensor
from sensors.imu import IMUSensor
from estimation.eskf import ESKF
from control.pid_controller import TripleDOFPIDController

def test_system_integration():
    """测试系统集成"""
    print("=== 系统集成测试 ===")
    
    # 创建各模块
    print("初始化模块...")
    trajectory_gen = TrajectoryGenerator()
    gps_sensor = GPSSensor()
    imu_sensor = IMUSensor()
    eskf = ESKF()
    pid_controller = TripleDOFPIDController()
    
    # 初始化ESKF
    initial_state = np.array([0.0, 0.0, 0.0, 0.1, 0.0, 0.0])
    eskf.initialize(initial_state)
    
    print("模块初始化完成")
    
    # 测试仿真循环（简化版）
    print("\n运行简化仿真...")
    simulation_time = 5.0  # 5秒仿真
    dt = 0.1
    steps = int(simulation_time / dt)
    
    # 初始化状态
    current_state = initial_state.copy()
    estimated_state = initial_state.copy()
    
    # 存储历史数据
    history = {
        'time': [],
        'true_pos': [],
        'est_pos': [],
        'target_pos': [],
        'control_output': []
    }
    
    print(f"仿真时长: {simulation_time}s, 步数: {steps}")
    
    start_time = time.time()
    
    for step in range(steps):
        current_time = step * dt
        
        # 1. 获取目标状态
        target_x, target_y, target_theta = trajectory_gen.get_trajectory_point(current_time)
        target_state = np.array([target_x, target_y, target_theta, 0.0, 0.0, 0.0])
        
        # 2. 传感器测量
        center_pos = gps_sensor.get_center_position(current_state)
        imu_accel, imu_omega = imu_sensor.get_measurements(current_state)
        
        # 3. 状态估计
        eskf.predict(np.array([imu_accel[0], imu_accel[1], imu_omega]), dt)
        eskf.update_gps(np.array([center_pos[0], center_pos[1], current_state[2]]))
        estimated_state = eskf.get_state_estimate()
        
        # 4. 控制计算
        control_output, _ = pid_controller.update(estimated_state, target_state, current_time)
        
        # 5. 记录数据
        history['time'].append(current_time)
        history['true_pos'].append([current_state[0], current_state[1]])
        history['est_pos'].append([estimated_state[0], estimated_state[1]])
        history['target_pos'].append([target_x, target_y])
        history['control_output'].append(control_output)
        
        # 显示进度
        if step % 10 == 0:
            progress = (step / steps) * 100
            print(f"进度: {progress:.1f}% - 真实位置: ({current_state[0]:.2f}, {current_state[1]:.2f}), "
                  f"估计位置: ({estimated_state[0]:.2f}, {estimated_state[1]:.2f})")
        
        # 简单的动力学更新（随机游走）
        current_state[0] += current_state[3] * dt + np.random.normal(0, 0.01)
        current_state[1] += current_state[4] * dt + np.random.normal(0, 0.01)
        current_state[2] += current_state[5] * dt + np.random.normal(0, 0.01)
    
    end_time = time.time()
    simulation_duration = end_time - start_time
    
    print(f"\n仿真完成!")
    print(f"总用时: {simulation_duration:.2f}s")
    print(f"平均每步: {simulation_duration/steps*1000:.1f}ms")
    
    # 分析结果
    print("\n=== 结果分析 ===")
    true_pos = np.array(history['true_pos'])
    est_pos = np.array(history['est_pos'])
    target_pos = np.array(history['target_pos'])
    
    # 计算误差
    position_error = np.linalg.norm(true_pos - est_pos, axis=1)
    tracking_error = np.linalg.norm(true_pos - target_pos, axis=1)
    
    print(f"位置估计误差: 均值={np.mean(position_error):.3f}m, 最大={np.max(position_error):.3f}m")
    print(f"轨迹跟踪误差: 均值={np.mean(tracking_error):.3f}m, 最大={np.max(tracking_error):.3f}m")
    
    # 保存结果
    results_dir = Path("test_results")
    results_dir.mkdir(exist_ok=True)
    
    # 保存数据到CSV
    header = "time,true_x,true_y,est_x,est_y,target_x,target_y,control_fx,control_fy,control_mz"
    data = []
    for i in range(len(history['time'])):
        row = [
            history['time'][i],
            history['true_pos'][i][0], history['true_pos'][i][1],
            history['est_pos'][i][0], history['est_pos'][i][1],
            history['target_pos'][i][0], history['target_pos'][i][1],
            history['control_output'][i][0], history['control_output'][i][1], history['control_output'][i][2]
        ]
        data.append(row)
    
    # 写入CSV文件
    with open(results_dir / "simulation_results.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header.split(","))
        writer.writerows(data)
    
    print(f"结果已保存到 {results_dir}")
    
    # 创建简单的可视化
    try:
        import matplotlib.pyplot as plt
        
        plt.figure(figsize=(12, 8))
        
        # 轨迹图
        plt.subplot(2, 2, 1)
        plt.plot(true_pos[:, 0], true_pos[:, 1], 'b-', label='真实轨迹', linewidth=2)
        plt.plot(est_pos[:, 0], est_pos[:, 1], 'r--', label='估计轨迹', linewidth=2)
        plt.plot(target_pos[:, 0], target_pos[:, 1], 'g:', label='目标轨迹', linewidth=2)
        plt.xlabel('X (m)')
        plt.ylabel('Y (m)')
        plt.title('轨迹对比')
        plt.legend()
        plt.grid(True, alpha=0.3)
        plt.axis('equal')
        
        # 位置误差
        plt.subplot(2, 2, 2)
        plt.plot(history['time'], position_error, 'b-', linewidth=2)
        plt.xlabel('时间 (s)')
        plt.ylabel('位置误差 (m)')
        plt.title('位置估计误差')
        plt.grid(True, alpha=0.3)
        
        # 控制输出
        plt.subplot(2, 2, 3)
        control_outputs = np.array(history['control_output'])
        plt.plot(history['time'], control_outputs[:, 0], 'b-', label='Fx', linewidth=2)
        plt.plot(history['time'], control_outputs[:, 1], 'r-', label='Fy', linewidth=2)
        plt.plot(history['time'], control_outputs[:, 2], 'g-', label='Mz', linewidth=2)
        plt.xlabel('时间 (s)')
        plt.ylabel('控制量')
        plt.title('控制输出')
        plt.legend()
        plt.grid(True, alpha=0.3)
        
        # 误差分布
        plt.subplot(2, 2, 4)
        plt.hist(position_error, bins=20, alpha=0.7, density=True)
        plt.xlabel('位置误差 (m)')
        plt.ylabel('概率密度')
        plt.title('误差分布')
        plt.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(results_dir / "simulation_summary.png", dpi=300, bbox_inches='tight')
        plt.close()
        
        print("可视化图表已保存")
        
    except ImportError:
        print("警告: 未安装matplotlib，无法生成可视化")
    
    print("\n=== 测试完成 ===")
    return True

if __name__ == "__main__":
    try:
        import csv
        test_system_integration()
    except Exception as e:
        print(f"测试失败: {e}")
        import traceback
        traceback.print_exc()