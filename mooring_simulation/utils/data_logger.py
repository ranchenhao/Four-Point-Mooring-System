"""
工具模块 - 数据记录器和数据处理
提供数据记录、格式化、保存等功能
"""

import numpy as np
import json
from typing import Dict, List, Tuple, Any
from pathlib import Path
import pickle
import csv

class DataLogger:
    """数据记录器类"""
    
    def __init__(self, columns: List[str], time_column: str = 'time'):
        """
        初始化数据记录器
        
        参数:
            columns: 数据列名列表
            time_column: 时间列名
        """
        self.columns = columns
        self.time_column = time_column
        self.data = {col: [] for col in columns}
        self.current_time = 0.0
        
        print(f"数据记录器初始化完成")
        print(f"数据列: {columns}")
    
    def log_data(self, data_dict: Dict[str, float], dt: float):
        """
        记录数据
        
        参数:
            data_dict: 数据字典
            dt: 时间步长
        """
        # 检查数据完整性
        for col in self.columns:
            if col not in data_dict:
                raise ValueError(f"缺少数据列: {col}")
        
        # 记录时间
        self.data[self.time_column].append(self.current_time)
        
        # 记录其他数据
        for col in self.columns:
            if col != self.time_column:
                self.data[col].append(data_dict[col])
        
        # 更新时间
        self.current_time += dt
    
    def get_data_array(self) -> np.ndarray:
        """
        获取数据数组
        
        返回:
            数据数组，形状为 (N, len(self.columns))
        """
        return np.column_stack([self.data[col] for col in self.columns])
    
    def get_column(self, col_name: str) -> np.ndarray:
        """
        获取指定列的数据
        
        参数:
            col_name: 列名
            
        返回:
            列数据
        """
        if col_name not in self.columns:
            raise ValueError(f"列不存在: {col_name}")
        return np.array(self.data[col_name])
    
    def save_to_csv(self, filename: str):
        """
        保存数据到CSV文件
        
        参数:
            filename: 文件名
        """
        with open(filename, 'w', newline='', encoding='utf-8') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(self.columns)
            writer.writerows(zip(*[self.data[col] for col in self.columns]))
    
    def save_to_numpy(self, filename: str):
        """
        保存数据到numpy文件
        
        参数:
            filename: 文件名
        """
        data_array = self.get_data_array()
        np.save(filename, data_array)
    
    def save_to_json(self, filename: str):
        """
        保存数据到JSON文件
        
        参数:
            filename: 文件名
        """
        # 将numpy数组转换为列表
        json_data = {}
        for col in self.columns:
            json_data[col] = self.data[col].tolist()
        
        with open(filename, 'w', encoding='utf-8') as f:
            json.dump(json_data, f, indent=2)
    
    def clear_data(self):
        """清空数据"""
        for col in self.columns:
            self.data[col] = []
        self.current_time = 0.0
    
    def get_statistics(self, col_name: str) -> Dict[str, float]:
        """
        获取指定列的统计信息
        
        参数:
            col_name: 列名
            
        返回:
            统计信息字典
        """
        if col_name not in self.columns:
            raise ValueError(f"列不存在: {col_name}")
        
        data = np.array(self.data[col_name])
        return {
            'mean': np.mean(data),
            'std': np.std(data),
            'min': np.min(data),
            'max': np.max(data),
            'var': np.var(data)
        }
    
    def get_size(self) -> int:
        """获取数据点数量"""
        return len(self.data[self.time_column])
    
    def get_time_range(self) -> Tuple[float, float]:
        """获取时间范围"""
        times = self.data[self.time_column]
        return (times[0], times[-1]) if times else (0.0, 0.0)

class SimulationData:
    """仿真数据管理类"""
    
    def __init__(self, simulation_name: str = "mooring_simulation"):
        """
        初始化仿真数据
        
        参数:
            simulation_name: 仿真名称
        """
        self.simulation_name = simulation_name
        self.results_dir = Path(f"results_{simulation_name}")
        self.results_dir.mkdir(exist_ok=True)
        
        # 不同类型的数据记录器
        self.state_logger = DataLogger(['time', 'x', 'y', 'theta', 'vx', 'vy', 'omega'])
        self.control_logger = DataLogger(['time', 'fx', 'fy', 'mz', 'rope_tension_1', 'rope_tension_2', 'rope_tension_3', 'rope_tension_4'])
        self.sensor_logger = DataLogger(['time', 'gps_x', 'gps_y', 'gps_theta', 'imu_ax', 'imu_ay', 'imu_omega'])
        self.estimation_logger = DataLogger(['time', 'est_x', 'est_y', 'est_theta', 'est_vx', 'est_vy', 'est_omega', 'est_error_x', 'est_error_y', 'est_error_theta'])
        self.energy_logger = DataLogger(['time', 'kinetic_energy', 'potential_energy', 'total_energy'])
        
        self.motor_torques = []
        
        print(f"仿真数据管理器初始化完成，结果目录: {self.results_dir}")
    
    def log_state(self, state: np.ndarray, dt: float):
        """记录状态数据"""
        x, y, theta, vx, vy, omega = state
        self.state_logger.log_data({
            'time': self.state_logger.current_time,
            'x': x, 'y': y, 'theta': theta,
            'vx': vx, 'vy': vy, 'omega': omega
        }, dt)
    
    def log_control(self, control_input: np.ndarray, rope_tensions: np.ndarray, dt: float):
        """记录控制数据"""
        fx, fy, mz = control_input
        self.control_logger.log_data({
            'time': self.control_logger.current_time,
            'fx': fx, 'fy': fy, 'mz': mz,
            'rope_tension_1': rope_tensions[0],
            'rope_tension_2': rope_tensions[1],
            'rope_tension_3': rope_tensions[2],
            'rope_tension_4': rope_tensions[3]
        }, dt)
    
    def log_sensor(self, sensor_data: Dict[str, float], dt: float):
        """记录传感器数据"""
        self.sensor_logger.log_data({
            'time': self.sensor_logger.current_time,
            'gps_x': sensor_data.get('gps_x', 0.0),
            'gps_y': sensor_data.get('gps_y', 0.0),
            'gps_theta': sensor_data.get('gps_theta', 0.0),
            'imu_ax': sensor_data.get('imu_ax', 0.0),
            'imu_ay': sensor_data.get('imu_ay', 0.0),
            'imu_omega': sensor_data.get('imu_omega', 0.0)
        }, dt)
    
    def log_estimation(self, estimated_state: np.ndarray, true_state: np.ndarray, dt: float):
        """记录估计数据"""
        est_x, est_y, est_theta, est_vx, est_vy, est_omega = estimated_state
        true_x, true_y, true_theta, true_vx, true_vy, true_omega = true_state
        
        est_error_x = est_x - true_x
        est_error_y = est_y - true_y
        
        diff = est_theta - true_theta
        diff = (diff + np.pi) % (2 * np.pi) - np.pi
        est_error_theta = diff
        
        self.estimation_logger.log_data({
            'time': self.estimation_logger.current_time,
            'est_x': est_x, 'est_y': est_y, 'est_theta': est_theta,
            'est_vx': est_vx, 'est_vy': est_vy, 'est_omega': est_omega,
            'est_error_x': est_error_x, 'est_error_y': est_error_y, 'est_error_theta': est_error_theta
        }, dt)
    
    def log_energy(self, energy_dict: Dict[str, float], dt: float):
        """记录能量数据"""
        self.energy_logger.log_data({
            'time': self.energy_logger.current_time,
            'kinetic_energy': energy_dict.get('kinetic', 0.0),
            'potential_energy': energy_dict.get('potential', 0.0),
            'total_energy': energy_dict.get('total', 0.0)
        }, dt)
    
    def log_motor_torques(self, motor_torques: np.ndarray, dt: float):
        """记录电机力矩数据"""
        self.motor_torques.append(motor_torques.tolist())
    
    def save_all_data(self):
        import csv
        
        times = self.state_logger.get_column('time')
        
        true_x = self.state_logger.get_column('x')
        true_y = self.state_logger.get_column('y')
        true_theta = self.state_logger.get_column('theta')
        
        est_x = self.estimation_logger.get_column('est_x')
        est_y = self.estimation_logger.get_column('est_y')
        est_theta = self.estimation_logger.get_column('est_theta')
        
        target_x = []
        target_y = []
        target_theta = []
        from environment.trajectory import TrajectoryGenerator
        tg = TrajectoryGenerator()
        for t in times:
            tx, ty, tth = tg.get_trajectory_point(t)
            target_x.append(tx)
            target_y.append(ty)
            target_theta.append(tth)
        
        fx = self.control_logger.get_column('fx')
        fy = self.control_logger.get_column('fy')
        mz = self.control_logger.get_column('mz')
        rope_tensions = np.array([
            self.control_logger.get_column('rope_tension_1'),
            self.control_logger.get_column('rope_tension_2'),
            self.control_logger.get_column('rope_tension_3'),
            self.control_logger.get_column('rope_tension_4')
        ])

        log_csv_path = self.results_dir / 'simulation_log.csv'
        with open(log_csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'time',
                'true_x', 'true_y', 'true_theta',
                'est_x', 'est_y', 'est_theta',
                'target_x', 'target_y', 'target_theta',
                'control_fx', 'control_fy', 'control_mz',
                'rope_tension_1', 'rope_tension_2', 'rope_tension_3', 'rope_tension_4',
                'motor_torque_1', 'motor_torque_2', 'motor_torque_3', 'motor_torque_4',
                'error_x', 'error_y', 'error_theta',
                'tracking_error_x', 'tracking_error_y', 'tracking_error_theta'
            ])
            for i in range(len(times)):
                ex = est_x[i] - true_x[i]
                ey = est_y[i] - true_y[i]
                eth = est_theta[i] - true_theta[i]
                eth = (eth + np.pi) % (2 * np.pi) - np.pi

                txerr = target_x[i] - true_x[i]
                tyerr = target_y[i] - true_y[i]
                ttheta_err = target_theta[i] - true_theta[i]
                ttheta_err = (ttheta_err + np.pi) % (2 * np.pi) - np.pi

                motor_torques_i = self.motor_torques[i] if i < len(self.motor_torques) else [0, 0, 0, 0]

                writer.writerow([
                    times[i],
                    true_x[i], true_y[i], true_theta[i],
                    est_x[i], est_y[i], est_theta[i],
                    target_x[i], target_y[i], target_theta[i],
                    fx[i], fy[i], mz[i],
                    rope_tensions[0][i], rope_tensions[1][i], rope_tensions[2][i], rope_tensions[3][i],
                    motor_torques_i[0], motor_torques_i[1], motor_torques_i[2], motor_torques_i[3],
                    ex, ey, eth,
                    txerr, tyerr, ttheta_err
                ])
        
        print(f'综合数据已保存到 {log_csv_path}')
    
    def get_summary_statistics(self) -> Dict[str, Dict]:
        """获取所有数据的统计摘要"""
        return {
            'state': self.state_logger.get_statistics('x'),
            'control': self.control_logger.get_statistics('fx'),
            'estimation': self.estimation_logger.get_statistics('est_error_x'),
            'energy': self.energy_logger.get_statistics('total_energy')
        }

def create_simulation_report(simulation_name: str, stats: Dict[str, Dict]):
    """
    创建仿真报告
    
    参数:
        simulation_name: 仿真名称
        stats: 统计信息
    """
    report_path = Path(f"results_{simulation_name}") / "simulation_report.txt"
    
    with open(report_path, 'w', encoding='utf-8') as f:
        f.write(f"=== 仿真报告 ===\n")
        f.write(f"仿真名称: {simulation_name}\n")
        f.write(f"生成时间: {np.datetime64('now')}\n\n")
        
        f.write("=== 统计信息 ===\n")
        for category, data in stats.items():
            f.write(f"\n{category.upper()} 统计:\n")
            f.write(f"  均值: {data['mean']:.4f}\n")
            f.write(f"  标准差: {data['std']:.4f}\n")
            f.write(f"  最小值: {data['min']:.4f}\n")
            f.write(f"  最大值: {data['max']:.4f}\n")
    
    print(f"仿真报告已保存到 {report_path}")

def test_data_logger():
    """测试数据记录器"""
    print("=== 数据记录器测试 ===")
    
    # 创建数据记录器
    logger = DataLogger(['time', 'x', 'y', 'vx', 'vy'])
    
    # 模拟数据记录
    for i in range(10):
        data = {
            'time': i * 0.1,
            'x': i * 0.1,
            'y': np.sin(i * 0.1),
            'vx': 0.1,
            'vy': np.cos(i * 0.1)
        }
        logger.log_data(data, 0.1)
    
    # 获取数据
    data_array = logger.get_data_array()
    print(f"数据数组形状: {data_array.shape}")
    
    # 获取统计信息
    stats = logger.get_statistics('x')
    print(f"X位置统计: {stats}")
    
    # 保存数据
    # logger.save_to_csv("test_data.csv")
    print("测试数据已保存")

if __name__ == "__main__":
    test_data_logger()