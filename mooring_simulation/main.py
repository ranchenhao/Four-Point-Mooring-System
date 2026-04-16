"""
浮体平台三自由度定位控制系统仿真主程序
整合所有模块，完成完整的仿真流程
"""

import numpy as np
import time
from typing import Dict, List, Tuple
from pathlib import Path

# 导入各个模块
from config.params import *
from environment.trajectory import TrajectoryGenerator
from environment.disturbance import EnvironmentDisturbance
from dynamics.vessel_model import VesselDynamics
from dynamics.rope_model import RopeModel
from sensors.gps import GPSSensor
from sensors.imu import IMUSensor
from sensors.angle_sensor import AngleSensorArray
from sensors.encoder import EncoderArray
from estimation.eskf import ESKF
from estimation.angle_filter import AngleFilterArray
from control.pid_controller import TripleDOFPIDController
from control.force_allocator import WeightedForceAllocator
from utils.data_logger import SimulationData
from visualization.plot_results import SimulationVisualizer

class MooringSimulation:
    """浮体平台三自由度定位控制系统仿真类"""
    
    def __init__(self):
        """初始化仿真系统"""
        print("初始化仿真模块...")
        
        # 初始化各模块
        self.trajectory_gen = TrajectoryGenerator()
        self.env_disturbance = EnvironmentDisturbance()
        self.vessel_dynamics = VesselDynamics()
        self.rope_model = RopeModel()
        
        # 传感器模块
        self.gps_sensor = GPSSensor()
        self.imu_sensor = IMUSensor()
        self.angle_sensor_array = AngleSensorArray()
        self.encoder_array = EncoderArray()
        
        # 估计模块
        self.eskf = ESKF()
        self.angle_filter = AngleFilterArray('ema')
        
        # 控制模块
        self.pid_controller = TripleDOFPIDController()
        self.force_allocator = WeightedForceAllocator('quadratic_programming', rope_model=self.rope_model)
        
        # 数据记录
        self.data_logger = SimulationData()
        
        # 可视化
        self.visualizer = SimulationVisualizer()
        
        # 仿真状态
        self.current_time = 0.0
        self.current_step = 0
        self.current_state = simulation_params.initial_state.copy()
        self.estimated_state = simulation_params.initial_state.copy()
        
        # 绳索张力历史
        self.rope_tensions_history = []
        self.motor_torques_history = []
        
        print("仿真系统初始化完成")
    
    def initialize_simulation(self):
        """初始化仿真参数"""
        print("开始初始化仿真...")
        
        # 初始化ESKF
        self.eskf.initialize(self.current_state)
        
        # 重置控制器
        self.pid_controller.reset()
        
        # 重置滤波器
        self.angle_filter.reset_all()
        
        # 重置数据记录器
        self.data_logger = SimulationData()
        
        print("仿真初始化完成")
    
    def simulate_step(self) -> bool:
        """
        执行单步仿真
        
        返回:
            是否继续仿真
        """
        # 1. 获取目标状态（根据时间步获取对应轨迹点）
        target_x, target_y, target_theta = self.trajectory_gen.get_trajectory_point(self.current_time)
        target_state = np.array([target_x, target_y, target_theta, 0.0, 0.0, 0.0])
        
        # 2. 传感器测量
        sensor_data = self._get_sensor_measurements()
        
        # 3. 状态估计
        estimated_state = self._state_estimation(sensor_data)
        
        # 4. 控制计算
        control_output, control_components = self._compute_control(estimated_state, target_state)
        
        # 5. 张力分配（使用角度传感器）
        use_angle = simulation_params.use_angle_sensor_for_rope
        rope_tensions = self._force_allocation(
            control_output, use_angle, sensor_data['filtered_angles']
        )
        
        # 6. 系统动力学更新（静态锚点，不使用角度传感器）
        disturbances = self.env_disturbance.get_total_disturbance(self.current_time)
        self.current_state = self._update_dynamics(
            self.current_state, rope_tensions, disturbances, np.zeros(3)
        )
        
        # 7. 记录数据
        self._log_data(sensor_data, estimated_state, target_state, control_output, rope_tensions)
        
        # 8. 更新时间和步数
        self.current_time += simulation_params.dt
        self.current_step += 1
        
        # 9. 检查仿真结束条件
        if self.current_time >= simulation_params.total_time:
            return False
        
        return True
    
    def _get_sensor_measurements(self) -> Dict:
        """获取传感器测量值"""
        # GPS测量
        antenna1, antenna2, gps_heading = self.gps_sensor.get_measurements(self.current_state)
        center_pos = self.gps_sensor.get_center_position(self.current_state)
        
        # IMU测量
        imu_accel, imu_omega = self.imu_sensor.get_measurements(self.current_state)
        
        # 角度传感器测量
        h_angles, v_angles = self.angle_sensor_array.get_all_measurements(self.current_state)
        # 水平和垂直角度交错排列：[h1, v1, h2, v2, h3, v3, h4, v4]
        all_angles = np.zeros(8)
        all_angles[::2] = h_angles  # 水平角度放在偶数索引
        all_angles[1::2] = v_angles  # 垂直角度放在奇数索引
        filtered_angles = self.angle_filter.update_all(all_angles)
        
        # 编码器测量
        rope_lengths = self.encoder_array.get_all_measurements(self.current_state)
        
        return {
            'center_pos': center_pos,
            'gps_heading': gps_heading,
            'imu_accel': imu_accel,
            'imu_omega': imu_omega,
            'filtered_angles': filtered_angles,
            'rope_lengths': rope_lengths
        }
    
    def _state_estimation(self, sensor_data: Dict) -> np.ndarray:
        """状态估计"""
        # 1. IMU预测
        imu_measurement = np.array([sensor_data['imu_accel'][0], 
                                   sensor_data['imu_accel'][1], 
                                   sensor_data['imu_omega']])
        
        dt = simulation_params.dt
        self.eskf.predict(imu_measurement, dt)
        
        # 2. GPS更新
        gps_measurement = np.array([sensor_data['center_pos'][0], 
                                   sensor_data['center_pos'][1], 
                                   sensor_data['gps_heading']])
        self.eskf.update_gps(gps_measurement)
        
        # 3. 获取估计状态
        estimated_state = self.eskf.get_state_estimate()
        
        return estimated_state
    
    def _compute_control(self, estimated_state: np.ndarray, target_state: np.ndarray) -> Tuple[np.ndarray, Dict]:
        """计算控制输出"""
        # 速度信息（从估计状态获取）
        current_velocity = estimated_state[3:6]
        
        # PID控制
        control_output, components = self.pid_controller.update(
            estimated_state, target_state, self.current_time, current_velocity
        )
        
        return control_output, components
    
    def _force_allocation(self, control_output: np.ndarray,
                        use_angle_sensor: bool = False,
                        filtered_angles: np.ndarray = None) -> np.ndarray:
        """力分配到绳索"""
        # 分配力到绳索
        desired_force = control_output[:2]
        desired_moment = control_output[2]
        
        # 获取当前张力（用于抗积分饱和）
        current_tensions = self.rope_tensions_history[-1] if self.rope_tensions_history else None
        
        # 张力分配
        rope_tensions, validation = self.force_allocator.allocate(
            desired_force, desired_moment, current_tensions,
            use_angle_sensor, filtered_angles
        )
        
        # 计算电机转矩（简化模型）
        motor_torques = self._compute_motor_torques(rope_tensions)
        
        # 记录历史
        self.rope_tensions_history.append(rope_tensions.copy())
        self.motor_torques_history.append(motor_torques.copy())
        
        return rope_tensions
    
    def _compute_motor_torques(self, rope_tensions: np.ndarray) -> np.ndarray:
        """计算电机转矩"""
        # 简化模型：转矩 = 张力 * 绳索半径 + 一阶惯性
        rope_radius = 0.5  # 绳索绞盘半径 [m]
        
        # 获取历史张力
        if len(self.rope_tensions_history) > 0:
            prev_tensions = self.rope_tensions_history[-1]
            tension_change = (rope_tensions - prev_tensions) / simulation_params.dt
        else:
            tension_change = np.zeros(4)
        
        # 电机转矩模型
        motor_time_constant = controller_params.motor_time_constant
        torque_gain = rope_radius
        
        # 考虑电机惯性
        motor_torques = torque_gain * rope_tensions + motor_time_constant * tension_change
        
        # 限制转矩范围
        motor_torques = np.clip(motor_torques, -controller_params.motor_max_torque, 
                               controller_params.motor_max_torque)
        
        return motor_torques
    
    def _update_dynamics(self, state: np.ndarray, rope_tensions: np.ndarray, 
                        disturbances: np.ndarray, control_input: np.ndarray) -> np.ndarray:
        """更新系统状态"""
        # 使用4阶Runge-Kutta积分
        new_state = self.vessel_dynamics.integrate_step(
            state, rope_tensions, disturbances, control_input, 
            simulation_params.dt, simulation_params.integrator
        )
        
        return new_state
    
    def _log_data(self, sensor_data: Dict, estimated_state: np.ndarray, 
                  target_state: np.ndarray, control_output: np.ndarray, rope_tensions: np.ndarray):
        """记录仿真数据"""
        # 记录状态数据
        self.data_logger.log_state(self.current_state, simulation_params.dt)
        
        # 记录控制数据
        if self.rope_tensions_history:
            recent_tensions = self.rope_tensions_history[-1]
        else:
            recent_tensions = rope_tensions
        
        self.data_logger.log_control(control_output, recent_tensions, simulation_params.dt)
        
        # 记录传感器数据
        self.data_logger.log_sensor({
            'gps_x': sensor_data['center_pos'][0],
            'gps_y': sensor_data['center_pos'][1],
            'gps_theta': sensor_data['gps_heading'],
            'imu_ax': sensor_data['imu_accel'][0],
            'imu_ay': sensor_data['imu_accel'][1],
            'imu_omega': sensor_data['imu_omega']
        }, simulation_params.dt)
        
        # 记录估计数据
        self.data_logger.log_estimation(estimated_state, self.current_state, simulation_params.dt)
        
        # 记录能量数据
        energy = self.vessel_dynamics.get_energy(self.current_state)
        self.data_logger.log_energy(energy, simulation_params.dt)
    
    def run_simulation(self) -> Dict:
        """运行完整仿真"""
        print(f"\n开始运行仿真...")
        print(f"仿真时长: {simulation_params.total_time}s")
        print(f"时间步长: {simulation_params.dt}s")
        print(f"总步数: {simulation_params.time_steps}")
        
        # 初始化
        self.initialize_simulation()
        
        # 仿真循环
        start_time = time.time()
        steps_completed = 0
        
        while self.simulate_step():
            steps_completed += 1
            
            # 进度显示
            if steps_completed % 100 == 0:
                progress = (steps_completed / simulation_params.time_steps) * 100
                elapsed = time.time() - start_time
                remaining = (elapsed / steps_completed) * (simulation_params.time_steps - steps_completed)
                
                print(f"进度: {progress:.1f}% ({steps_completed}/{simulation_params.time_steps}) "
                      f"已用时: {elapsed:.1f}s 预计剩余: {remaining:.1f}s")
        
        # 仿真结束
        end_time = time.time()
        simulation_time = end_time - start_time
        
        print(f"\n仿真完成!")
        print(f"总用时: {simulation_time:.2f}s")
        print(f"平均每步用时: {simulation_time/simulation_params.time_steps*1000:.2f}ms")
        
        # 生成可视化
        self._generate_visualization()
        
        # 保存数据
        self.data_logger.save_all_data()
        
        # 返回统计信息
        return self._get_simulation_statistics()
    
    def _generate_visualization(self):
        """生成可视化图表"""
        print("生成可视化图表...")
        
        # 获取数据
        times = self.data_logger.state_logger.get_column('time')
        
        # 轨迹数据（索引1,2,3对应x,y,theta，跳过索引0的time）
        true_trajectory = self.data_logger.state_logger.get_data_array()[:, [1, 2, 3]]
        estimated_trajectory = self.data_logger.estimation_logger.get_data_array()[:, [1, 2, 3]]
        target_trajectory = np.array([self.trajectory_gen.get_trajectory_point(t) for t in times])
        
        # 位置误差
        position_error = self.data_logger.estimation_logger.get_data_array()[:, [7, 8, 9]]
        
        # 姿态数据
        true_theta = true_trajectory[:, 2]
        estimated_theta = estimated_trajectory[:, 2]
        
        # 绳索张力
        tensions_data = self.data_logger.control_logger.get_data_array()[:, [4, 5, 6, 7]]
        motor_torques = np.array(self.motor_torques_history).T if self.motor_torques_history and len(self.motor_torques_history) > 0 else np.zeros((4, len(times)))
        
        # PID输出
        pid_outputs = {
            'x': {
                'P': self.data_logger.control_logger.get_column('fx'),
                'I': np.zeros_like(times),
                'D': np.zeros_like(times),
                'output': self.data_logger.control_logger.get_column('fx')
            },
            'y': {
                'P': self.data_logger.control_logger.get_column('fy'),
                'I': np.zeros_like(times),
                'D': np.zeros_like(times),
                'output': self.data_logger.control_logger.get_column('fy')
            },
            'theta': {
                'P': np.zeros_like(times),
                'I': np.zeros_like(times),
                'D': np.zeros_like(times),
                'output': self.data_logger.control_logger.get_column('mz')
            }
        }
        
        # 绘制图表
        self.visualizer.plot_trajectory_comparison(true_trajectory, estimated_trajectory, 
                                               target_trajectory, rope_params.anchor_positions)
        
        self.visualizer.plot_position_error(times, position_error)
        self.visualizer.plot_attitude_comparison(times, true_theta, estimated_theta)
        self.visualizer.plot_rope_tensions(times, tensions_data)
        self.visualizer.plot_motor_torques(times, motor_torques)
        self.visualizer.plot_pid_outputs(times, pid_outputs)
        
        # 生成总结报告
        stats = self._get_simulation_statistics()
        self.visualizer.create_summary_report(stats)
    
    def _get_simulation_statistics(self) -> Dict:
        """获取仿真统计信息"""
        # 位置误差统计
        position_error = self.data_logger.estimation_logger.get_data_array()[:, [7, 8, 9]]
        position_stats = {
            'mean': np.mean(np.linalg.norm(position_error[:, :2], axis=1)),
            'std': np.std(np.linalg.norm(position_error[:, :2], axis=1)),
            'max': np.max(np.linalg.norm(position_error[:, :2], axis=1))
        }
        
        # 控制输出统计
        control_data = self.data_logger.control_logger.get_data_array()[:, [0, 1, 2]]
        control_stats = {
            'mean': np.mean(np.linalg.norm(control_data[:2], axis=0)),
            'std': np.std(np.linalg.norm(control_data[:2], axis=0)),
            'max': np.max(np.linalg.norm(control_data[:2], axis=0))
        }
        
        # 估计误差统计
        estimation_stats = {
            'mean': np.mean(np.abs(position_error[:, 0])),
            'std': np.std(np.abs(position_error[:, 0])),
            'max': np.max(np.abs(position_error[:, 0]))
        }
        
        # 能量统计
        energy_data = self.data_logger.energy_logger.get_data_array()[:, [2]]
        energy_stats = {
            'mean': np.mean(energy_data),
            'std': np.std(energy_data),
            'max': np.max(energy_data)
        }
        
        # 绳索张力统计
        if len(self.rope_tensions_history) > 0:
            tensions_array = np.array(self.rope_tensions_history)
            tension_stats = {
                'mean': np.mean(tensions_array, axis=0),
                'std': np.std(tensions_array, axis=0),
                'max': np.max(tensions_array, axis=0)
            }
        else:
            tension_stats = {}
        
        return {
            'position': position_stats,
            'control': control_stats,
            'estimation': estimation_stats,
            'energy': energy_stats,
            'tensions': tension_stats
        }

def main():
    """主函数"""
    print("启动浮体平台三自由度定位控制系统仿真")
    
    # 创建仿真器
    simulator = MooringSimulation()
    
    # 运行仿真
    stats = simulator.run_simulation()
    
    # 打印统计信息
    print("\n=== 仿真结果统计 ===")
    print(f"位置误差: {stats['position']['mean']:.4f}±{stats['position']['std']:.4f}m")
    print(f"控制输出: {stats['control']['mean']:.1f}±{stats['control']['std']:.1f}N")
    print(f"估计误差: {stats['estimation']['mean']:.4f}±{stats['estimation']['std']:.4f}m")
    print(f"系统能量: {stats['energy']['mean']:.2f}±{stats['energy']['std']:.2f}J")
    
    if stats['tensions']:
        print(f"平均绳索张力: {[f'{t:.1f}' for t in stats['tensions']['mean']]}N")
    
    print("\n仿真完成！请查看结果目录中的图表文件。")

if __name__ == "__main__":
    main()