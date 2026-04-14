"""
结果可视化模块
绘制仿真结果的各类图表
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from typing import Dict, List, Tuple
from pathlib import Path

class SimulationVisualizer:
    """仿真结果可视化类"""
    
    def __init__(self, simulation_name: str = "mooring_simulation"):
        """
        初始化可视化器
        
        参数:
            simulation_name: 仿真名称
        """
        self.simulation_name = simulation_name
        self.results_dir = Path(f"results_{simulation_name}")
        
        # 设置中文字体
        plt.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans']
        plt.rcParams['axes.unicode_minus'] = False
        
        print(f"可视化器初始化完成，结果目录: {self.results_dir}")
    
    def plot_trajectory_comparison(self, true_trajectory: np.ndarray, 
                                  estimated_trajectory: np.ndarray, 
                                  target_trajectory: np.ndarray,
                                  anchor_positions: np.ndarray):
        """
        绘制轨迹对比图
        
        参数:
            true_trajectory: 真实轨迹
            estimated_trajectory: 估计轨迹
            target_trajectory: 目标轨迹
            anchor_positions: 锚点位置
        """
        fig, ax = plt.subplots(figsize=(12, 10))
        
        # 绘制轨迹
        ax.plot(true_trajectory[:, 0], true_trajectory[:, 1], 'b-', 
                linewidth=2, label='真实轨迹')
        ax.plot(estimated_trajectory[:, 0], estimated_trajectory[:, 1], 'r--', 
                linewidth=2, label='估计轨迹')
        ax.plot(target_trajectory[:, 0], target_trajectory[:, 1], 'g:', 
                linewidth=2, label='目标轨迹')
        
        # 绘制锚点
        for i, anchor in enumerate(anchor_positions):
            ax.plot(anchor[0], anchor[1], 'ks', markersize=10, 
                   label=f'锚点{i+1}' if i == 0 else '')
        
        # 绘制船体矩形（显示初始位置）
        vessel_rect = patches.Rectangle((-12.5, -5), 25, 10, 
                                     linewidth=2, edgecolor='black', 
                                     facecolor='lightgray', alpha=0.7)
        ax.add_patch(vessel_rect)
        
        # 设置图形属性
        ax.set_xlabel('X位置 (m)')
        ax.set_ylabel('Y位置 (m)')
        ax.set_title('船体轨迹对比')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.axis('equal')
        
        # 添加图例
        ax.legend(loc='upper right')
        
        # 保存图片
        plt.savefig(self.results_dir / 'trajectory_comparison.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("轨迹对比图已保存")
    
    def plot_position_error(self, time_array: np.ndarray, position_error: np.ndarray):
        """
        绘制位置误差图
        
        参数:
            time_array: 时间数组
            position_error: 位置误差数组 [δx, δy, δθ]
        """
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 10))
        
        # X位置误差
        ax1.plot(time_array, position_error[:, 0], 'b-', linewidth=2)
        ax1.set_ylabel('X位置误差 (m)')
        ax1.set_title('位置估计误差')
        ax1.grid(True, alpha=0.3)
        
        # Y位置误差
        ax2.plot(time_array, position_error[:, 1], 'r-', linewidth=2)
        ax2.set_ylabel('Y位置误差 (m)')
        ax2.grid(True, alpha=0.3)
        
        # 姿态误差
        ax3.plot(time_array, np.rad2deg(position_error[:, 2]), 'g-', linewidth=2)
        ax3.set_xlabel('时间 (s)')
        ax3.set_ylabel('姿态误差 (度)')
        ax3.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'position_error.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("位置误差图已保存")
    
    def plot_attitude_comparison(self, time_array: np.ndarray, true_theta: np.ndarray, 
                               estimated_theta: np.ndarray):
        """
        绘制姿态对比图
        
        参数:
            time_array: 时间数组
            true_theta: 真实姿态角
            estimated_theta: 估计姿态角
        """
        fig, ax = plt.subplots(figsize=(12, 6))
        
        # 绘制姿态角
        ax.plot(time_array, np.rad2deg(true_theta), 'b-', 
                linewidth=2, label='真实姿态')
        ax.plot(time_array, np.rad2deg(estimated_theta), 'r--', 
                linewidth=2, label='估计姿态')
        
        # 设置图形属性
        ax.set_xlabel('时间 (s)')
        ax.set_ylabel('姿态角 (度)')
        ax.set_title('姿态角对比')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'attitude_comparison.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("姿态对比图已保存")
    
    def plot_rope_tensions(self, time_array: np.ndarray, tensions: np.ndarray):
        """
        绘制绳索张力图
        
        参数:
            time_array: 时间数组
            tensions: 张力数组 [4, N]
        """
        fig, ax = plt.subplots(figsize=(12, 6))
        
        # 绘制各绳索张力
        colors = ['b', 'r', 'g', 'm']
        labels = ['绳索1', '绳索2', '绳索3', '绳索4']
        
        for i in range(4):
            ax.plot(time_array, tensions[i], colors[i], 
                   linewidth=2, label=labels[i])
        
        # 设置图形属性
        ax.set_xlabel('时间 (s)')
        ax.set_ylabel('张力 (N)')
        ax.set_title('四根绳索张力变化')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        # 添加张力限制线
        ax.axhline(y=50000, color='k', linestyle='--', alpha=0.5, label='最大张力')
        ax.legend()
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'rope_tensions.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("绳索张力图已保存")
    
    def plot_motor_torques(self, time_array: np.ndarray, torques: np.ndarray):
        """
        绘制电机转矩图
        
        参数:
            time_array: 时间数组
            torques: 转矩数组 [4, N]
        """
        fig, ax = plt.subplots(figsize=(12, 6))
        
        # 绘制各电机转矩
        colors = ['b', 'r', 'g', 'm']
        labels = ['电机1', '电机2', '电机3', '电机4']
        
        for i in range(4):
            ax.plot(time_array, torques[i], colors[i], 
                   linewidth=2, label=labels[i])
        
        # 设置图形属性
        ax.set_xlabel('时间 (s)')
        ax.set_ylabel('转矩 (N·m)')
        ax.set_title('四个电机转矩变化')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'motor_torques.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("电机转矩图已保存")
    
    def plot_pid_outputs(self, time_array: np.ndarray, pid_outputs: Dict):
        """
        绘制PID控制输出图
        
        参数:
            time_array: 时间数组
            pid_outputs: PID输出字典
        """
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 10))
        
        # X方向PID输出
        if 'x' in pid_outputs:
            x_output = pid_outputs['x']
            ax1.plot(time_array, x_output['P'], 'b-', label='P项', alpha=0.7)
            ax1.plot(time_array, x_output['I'], 'r-', label='I项', alpha=0.7)
            ax1.plot(time_array, x_output['D'], 'g-', label='D项', alpha=0.7)
            ax1.plot(time_array, x_output['output'], 'k-', label='总输出', linewidth=2)
            ax1.set_ylabel('X方向力 (N)')
            ax1.set_title('X方向PID控制输出')
            ax1.legend()
            ax1.grid(True, alpha=0.3)
        
        # Y方向PID输出
        if 'y' in pid_outputs:
            y_output = pid_outputs['y']
            ax2.plot(time_array, y_output['P'], 'b-', label='P项', alpha=0.7)
            ax2.plot(time_array, y_output['I'], 'r-', label='I项', alpha=0.7)
            ax2.plot(time_array, y_output['D'], 'g-', label='D项', alpha=0.7)
            ax2.plot(time_array, y_output['output'], 'k-', label='总输出', linewidth=2)
            ax2.set_ylabel('Y方向力 (N)')
            ax2.set_title('Y方向PID控制输出')
            ax2.legend()
            ax2.grid(True, alpha=0.3)
        
        # 姿态PID输出
        if 'theta' in pid_outputs:
            theta_output = pid_outputs['theta']
            ax3.plot(time_array, theta_output['P'], 'b-', label='P项', alpha=0.7)
            ax3.plot(time_array, theta_output['I'], 'r-', label='I项', alpha=0.7)
            ax3.plot(time_array, theta_output['D'], 'g-', label='D项', alpha=0.7)
            ax3.plot(time_array, theta_output['output'], 'k-', label='总输出', linewidth=2)
            ax3.set_xlabel('时间 (s)')
            ax3.set_ylabel('姿态力矩 (N·m)')
            ax3.set_title('姿态PID控制输出')
            ax3.legend()
            ax3.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'pid_outputs.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("PID控制输出图已保存")
    
    def plot_estimation_performance(self, time_array: np.ndarray, estimation_data: Dict):
        """
        绘制估计性能图
        
        参数:
            time_array: 时间数组
            estimation_data: 估计数据字典
        """
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
        
        # 位置估计误差
        if 'position_error' in estimation_data:
            pos_error = estimation_data['position_error']
            ax1.plot(time_array, pos_error[:, 0], 'b-', label='X误差', linewidth=2)
            ax1.plot(time_array, pos_error[:, 1], 'r-', label='Y误差', linewidth=2)
            ax1.set_ylabel('位置误差 (m)')
            ax1.set_title('位置估计误差')
            ax1.legend()
            ax1.grid(True, alpha=0.3)
        
        # 姿态估计误差
        if 'attitude_error' in estimation_data:
            att_error = estimation_data['attitude_error']
            ax2.plot(time_array, np.rad2deg(att_error), 'g-', linewidth=2)
            ax2.set_xlabel('时间 (s)')
            ax2.set_ylabel('姿态误差 (度)')
            ax2.set_title('姿态估计误差')
            ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'estimation_performance.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("估计性能图已保存")
    
    def plot_energy_analysis(self, time_array: np.ndarray, energy_data: Dict):
        """
        绘制能量分析图
        
        参数:
            time_array: 时间数组
            energy_data: 能量数据字典
        """
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
        
        # 能量随时间变化
        if 'kinetic' in energy_data:
            ax1.plot(time_array, energy_data['kinetic'], 'b-', label='动能', linewidth=2)
        if 'potential' in energy_data:
            ax1.plot(time_array, energy_data['potential'], 'r-', label='势能', linewidth=2)
        if 'total' in energy_data:
            ax1.plot(time_array, energy_data['total'], 'k-', label='总能量', linewidth=2)
        
        ax1.set_ylabel('能量 (J)')
        ax1.set_title('系统能量分析')
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        
        # 能量变化率
        if 'total' in energy_data:
            energy_rate = np.gradient(energy_data['total'], time_array)
            ax2.plot(time_array, energy_rate, 'g-', linewidth=2)
        
        ax2.set_xlabel('时间 (s)')
        ax2.set_ylabel('能量变化率 (J/s)')
        ax2.set_title('能量变化率')
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'energy_analysis.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("能量分析图已保存")
    
    def create_summary_report(self, simulation_stats: Dict):
        """
        创建总结报告
        
        参数:
            simulation_stats: 仿真统计信息
        """
        fig, axes = plt.subplots(2, 3, figsize=(18, 12))
        
        # 位置误差统计
        if 'position' in simulation_stats:
            pos_stats = simulation_stats['position']
            axes[0, 0].bar(['均值', '标准差', '最大值'], 
                          [pos_stats['mean'], pos_stats['std'], pos_stats['max']])
            axes[0, 0].set_title('位置误差统计')
            axes[0, 0].set_ylabel('误差 (m)')
        
        # 控制性能统计
        if 'control' in simulation_stats:
            control_stats = simulation_stats['control']
            axes[0, 1].bar(['均值', '标准差', '最大值'], 
                          [control_stats['mean'], control_stats['std'], control_stats['max']])
            axes[0, 1].set_title('控制输出统计')
            axes[0, 1].set_ylabel('控制量 (N)')
        
        # 估计性能统计
        if 'estimation' in simulation_stats:
            est_stats = simulation_stats['estimation']
            axes[0, 2].bar(['均值', '标准差', '最大值'], 
                          [est_stats['mean'], est_stats['std'], est_stats['max']])
            axes[0, 2].set_title('估计误差统计')
            axes[0, 2].set_ylabel('误差 (m)')
        
        # 能量统计
        if 'energy' in simulation_stats:
            energy_stats = simulation_stats['energy']
            axes[1, 0].bar(['均值', '标准差', '最大值'], 
                          [energy_stats['mean'], energy_stats['std'], energy_stats['max']])
            axes[1, 0].set_title('系统能量统计')
            axes[1, 0].set_ylabel('能量 (J)')
        
        # 绳索张力统计
        if 'tensions' in simulation_stats:
            tensions_stats = simulation_stats['tensions']
            axes[1, 1].bar(['绳索1', '绳索2', '绳索3', '绳索4'], 
                          tensions_stats['mean'])
            axes[1, 1].set_title('平均绳索张力')
            axes[1, 1].set_ylabel('张力 (N)')
        
        # 系统性能总览
        performance_metrics = []
        performance_values = []
        
        if 'position' in simulation_stats:
            performance_metrics.append('位置精度')
            performance_values.append(1.0 / (simulation_stats['position']['mean'] + 1e-6))
        
        if 'estimation' in simulation_stats:
            performance_metrics.append('估计精度')
            performance_values.append(1.0 / (simulation_stats['estimation']['mean'] + 1e-6))
        
        if len(performance_metrics) > 0:
            axes[1, 2].bar(performance_metrics, performance_values)
            axes[1, 2].set_title('系统性能总览')
            axes[1, 2].set_ylabel('性能指标')
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'summary_report.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("总结报告已保存")

def test_visualizer():
    """测试可视化器"""
    print("=== 可视化器测试 ===")
    
    # 创建可视化器
    visualizer = SimulationVisualizer("test_simulation")
    
    # 生成测试数据
    time_array = np.linspace(0, 100, 1000)
    
    # 模拟轨迹数据
    true_trajectory = np.column_stack([
        time_array * 0.5,
        np.sin(time_array * 0.1) * 10
    ])
    
    estimated_trajectory = true_trajectory + np.random.normal(0, 0.5, true_trajectory.shape)
    target_trajectory = np.column_stack([
        np.mod(time_array * 0.5, 20) - 10,
        np.mod(time_array * 0.05, 20) - 10
    ])
    
    # 锚点位置
    anchor_positions = np.array([
        [-75, -75, -10],
        [75, -75, -10],
        [-75, 75, -10],
        [75, 75, -10]
    ])
    
    # 测试各种绘图功能
    visualizer.plot_trajectory_comparison(true_trajectory, estimated_trajectory, 
                                       target_trajectory, anchor_positions)
    
    position_error = np.random.normal(0, 0.5, (1000, 3))
    visualizer.plot_position_error(time_array, position_error)
    
    true_theta = np.sin(time_array * 0.1)
    estimated_theta = true_theta + np.random.normal(0, 0.01, len(time_array))
    visualizer.plot_attitude_comparison(time_array, true_theta, estimated_theta)
    
    tensions = np.random.uniform(10000, 40000, (4, 1000))
    visualizer.plot_rope_tensions(time_array, tensions)
    
    torques = np.random.uniform(100, 800, (4, 1000))
    visualizer.plot_motor_torques(time_array, torques)
    
    # 模拟PID输出
    pid_outputs = {
        'x': {
            'P': np.random.normal(2000, 500, 1000),
            'I': np.random.normal(500, 200, 1000),
            'D': np.random.normal(1000, 300, 1000),
            'output': np.random.normal(3500, 1000, 1000)
        },
        'y': {
            'P': np.random.normal(1500, 400, 1000),
            'I': np.random.normal(400, 150, 1000),
            'D': np.random.normal(800, 250, 1000),
            'output': np.random.normal(2700, 800, 1000)
        },
        'theta': {
            'P': np.random.normal(15000, 3000, 1000),
            'I': np.random.normal(2000, 500, 1000),
            'D': np.random.normal(10000, 2000, 1000),
            'output': np.random.normal(27000, 5000, 1000)
        }
    }
    visualizer.plot_pid_outputs(time_array, pid_outputs)
    
    print("所有测试图表已生成")

if __name__ == "__main__":
    test_visualizer()