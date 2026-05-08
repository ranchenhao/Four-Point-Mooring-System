"""
PID控制器
三自由度PID控制器，分别控制位置(x,y)和姿态(θ)
"""

import numpy as np
from typing import Tuple, Dict
from config import controller_params
from common.logger import get_logger

log = get_logger(__name__)

class PIDController:
    """PID控制器类"""
    
    def __init__(self, name: str, params: Dict):
        """
        初始化PID控制器
        
        参数:
            name: 控制器名称
            params: 控制器参数字典
        """
        self.name = name
        self.kp = params['kp']      # 比例增益
        self.ki = params['ki']      # 积分增益
        self.kd = params['kd']      # 微分增益
        self.output_limit = params['output_limit']    # 输出限幅
        self.integral_limit = params['integral_limit']  # 积分限幅
        
        # 控制器状态
        self.integral = 0.0
        self.previous_error = 0.0
        self.previous_time = 0.0
        
        # 性能统计
        self.total_error = 0.0
        self.max_error = 0.0
        self.error_history = []
        
        log.success(f"{name} PID控制器初始化完成")
        log.debug(f"Kp={self.kp}, Ki={self.ki}, Kd={self.kd}")
    
    def reset(self):
        """重置控制器状态"""
        self.integral = 0.0
        self.previous_error = 0.0
        self.previous_time = 0.0
        self.total_error = 0.0
        self.max_error = 0.0
        self.error_history = []
        log.info(f"{self.name} PID控制器已重置")
    
    def update(self, current_value: float, target_value: float, current_time: float) -> float:
        """
        更新控制器
        
        参数:
            current_value: 当前值
            target_value: 目标值
            current_time: 当前时间
            
        返回:
            控制输出
        """
        # 计算误差
        error = target_value - current_value
        
        # 更新性能统计
        self.error_history.append(abs(error))
        self.total_error += abs(error)
        self.max_error = max(self.max_error, abs(error))
        
        # 计算时间差
        if self.previous_time > 0:
            dt = current_time - self.previous_time
        else:
            dt = 0.1  # 默认时间步长
        
        # 计算各项控制分量
        P = self.kp * error
        
        # 微分项（避免微分突变）
        if dt > 0:
            derivative = (error - self.previous_error) / dt
        else:
            derivative = 0.0
        D = self.kd * derivative
        
        # 积分项（当前值）
        I = self.ki * self.integral
        
        # 总输出（未限幅）
        output_unsaturated = P + I + D
        
        # 抗积分饱和：只有输出未饱和时才累积积分
        if -self.output_limit < output_unsaturated < self.output_limit:
            self.integral += error * dt
            self.integral = np.clip(self.integral, -self.integral_limit, self.integral_limit)
            I = self.ki * self.integral
        
        output = P + I + D
        
        # 限幅
        output = np.clip(output, -self.output_limit, self.output_limit)
        
        # 更新状态
        self.previous_error = error
        self.previous_time = current_time
        
        return output
    
    def get_controller_output(self, current_value: float, target_value: float, 
                            current_time: float, derivative_value: float = 0.0) -> Tuple[float, Dict]:
        """
        获取控制器输出（包含分量信息）
        
        参数:
            current_value: 当前值
            target_value: 目标值
            current_time: 当前时间
            derivative_value: 当前值的导数（可选）
            
        返回:
            output: 控制输出
            components: 控制分量字典
        """
        # 计算误差
        error = target_value - current_value
        
        # 计算时间差
        if self.previous_time > 0:
            dt = current_time - self.previous_time
        else:
            dt = 0.1
        
        # 计算各项控制分量
        P = self.kp * error
        I = self.ki * self.integral
        
        if dt > 0:
            derivative = (error - self.previous_error) / dt
        else:
            derivative = derivative_value if derivative_value != 0.0 else 0.0
        D = self.kd * derivative
        
        # 总输出
        output = P + I + D
        output = np.clip(output, -self.output_limit, self.output_limit)
        
        # 更新状态
        self.integral += error * dt
        self.integral = np.clip(self.integral, -self.integral_limit, self.integral_limit)
        self.previous_error = error
        self.previous_time = current_time
        
        # 返回分量信息
        components = {
            'P': P,
            'I': I,
            'D': D,
            'error': error,
            'output': output
        }
        
        return output, components
    
    def get_performance_metrics(self) -> Dict:
        """
        获取性能指标
        
        返回:
            性能指标字典
        """
        if len(self.error_history) == 0:
            return {
                'mean_error': 0.0,
                'max_error': 0.0,
                'std_error': 0.0,
                'total_error': 0.0
            }
        
        return {
            'mean_error': np.mean(self.error_history),
            'max_error': self.max_error,
            'std_error': np.std(self.error_history),
            'total_error': self.total_error,
            'samples': len(self.error_history)
        }
    
    def adjust_gains(self, new_params: Dict):
        """
        调整控制器参数
        
        参数:
            new_params: 新的参数字典
        """
        self.kp = new_params.get('kp', self.kp)
        self.ki = new_params.get('ki', self.ki)
        self.kd = new_params.get('kd', self.kd)
        self.output_limit = new_params.get('output_limit', self.output_limit)
        self.integral_limit = new_params.get('integral_limit', self.integral_limit)
        
        log.info(f"{self.name} PID控制器参数已更新")
        log.debug(f"新参数: Kp={self.kp}, Ki={self.ki}, Kd={self.kd}")

class PositionPIDController:
    """位置PID控制器类"""
    
    def __init__(self, params: Dict = None):
        """
        初始化位置PID控制器
        
        参数:
            params: 控制器参数
        """
        if params is None:
            params = controller_params.pid_position
        self.pid_x = PIDController('X', params)
        self.pid_y = PIDController('Y', params)
        self.name = "PositionPID"
    
    def update(self, current_pos: np.ndarray, target_pos: np.ndarray, 
               current_time: float, current_vel: np.ndarray = None) -> np.ndarray:
        """
        更新位置控制器
        
        参数:
            current_pos: 当前位置 [x, y]
            target_pos: 目标位置 [x, y]
            current_time: 当前时间
            current_vel: 当前速度 [vx, vy]（用于前馈控制）
            
        返回:
            控制力 [Fx, Fy]
        """
        # 分别控制x和y方向
        fx, components_x = self.pid_x.get_controller_output(
            current_pos[0], target_pos[0], current_time, 
            current_vel[0] if current_vel is not None else 0.0
        )
        fy, components_y = self.pid_y.get_controller_output(
            current_pos[1], target_pos[1], current_time,
            current_vel[1] if current_vel is not None else 0.0
        )
        
        return np.array([fx, fy]), {'x': components_x, 'y': components_y}
    
    def reset(self):
        """重置控制器"""
        self.pid_x.reset()
        self.pid_y.reset()
    
    def get_performance_metrics(self) -> Dict:
        """获取性能指标"""
        return {
            'x': self.pid_x.get_performance_metrics(),
            'y': self.pid_y.get_performance_metrics()
        }

class AttitudePIDController:
    """姿态PID控制器类"""
    
    def __init__(self, params: Dict = None):
        """
        初始化姿态PID控制器
        
        参数:
            params: 控制器参数
        """
        if params is None:
            params = controller_params.pid_angle
        self.pid_theta = PIDController('Theta', params)
        self.name = "AttitudePID"
    
    def update(self, current_theta: float, target_theta: float, 
               current_time: float, current_omega: float = None) -> float:
        """
        更新姿态控制器
        
        参数:
            current_theta: 当前姿态角 [rad]
            target_theta: 目标姿态角 [rad]
            current_time: 当前时间
            current_omega: 当前角速度 [rad/s]（用于前馈控制）
            
        返回:
            控制力矩 Mz
        """
        # 处理角度环绕
        angle_error = target_theta - current_theta
        angle_error = np.arctan2(np.sin(angle_error), np.cos(angle_error))
        
        # 更新控制器
        mz, components = self.pid_theta.get_controller_output(
            current_theta, target_theta, current_time,
            current_omega if current_omega is not None else 0.0
        )
        
        return mz, components
    
    def reset(self):
        """重置控制器"""
        self.pid_theta.reset()
    
    def get_performance_metrics(self) -> Dict:
        """获取性能指标"""
        return self.pid_theta.get_performance_metrics()


class VelocityPIDController:
    """速度PID控制器类"""
    
    def __init__(self, params: Dict = None):
        """
        初始化速度PID控制器
        
        参数:
            params: 控制器参数
        """
        if params is None:
            params = controller_params.pid_position
        
        self.pid_vx = PIDController('Vx', params)
        self.pid_vy = PIDController('Vy', params)
        self.name = "VelocityPID"
    
    def update(self, current_vel: np.ndarray, target_vel: np.ndarray, 
               current_time: float) -> tuple:
        """
        更新速度控制器
        
        参数:
            current_vel: 当前速度 [vx, vy]
            target_vel: 目标速度 [vx, vy]
            current_time: 当前时间
            
        返回:
            force_output: 控制力 [Fx, Fy]
            components: 控制分量信息
        """
        fx, components_x = self.pid_vx.get_controller_output(
            current_vel[0], target_vel[0], current_time
        )
        fy, components_y = self.pid_vy.get_controller_output(
            current_vel[1], target_vel[1], current_time
        )
        
        return np.array([fx, fy]), {'x': components_x, 'y': components_y}
    
    def reset(self):
        """重置控制器"""
        self.pid_vx.reset()
        self.pid_vy.reset()
    
    def get_performance_metrics(self) -> Dict:
        """获取性能指标"""
        return {
            'vx': self.pid_vx.get_performance_metrics(),
            'vy': self.pid_vy.get_performance_metrics()
        }


class AngularVelocityPIDController:
    """角速度PID控制器类"""
    
    def __init__(self, params: Dict = None):
        """
        初始化角速度PID控制器
        
        参数:
            params: 控制器参数
        """
        if params is None:
            params = controller_params.pid_angle
        
        self.pid_omega = PIDController('Omega', params)
        self.name = "AngularVelocityPID"
    
    def update(self, current_omega: float, target_omega: float, 
               current_time: float) -> tuple:
        """
        更新角速度控制器
        
        参数:
            current_omega: 当前角速度 [rad/s]
            target_omega: 目标角速度 [rad/s]
            current_time: 当前时间
            
        返回:
            moment_output: 控制力矩 Mz
            components: 控制分量信息
        """
        mz, components = self.pid_omega.get_controller_output(
            current_omega, target_omega, current_time
        )
        
        return mz, components
    
    def reset(self):
        """重置控制器"""
        self.pid_omega.reset()
    
    def get_performance_metrics(self) -> Dict:
        """获取性能指标"""
        return self.pid_omega.get_performance_metrics()


class TripleDOFPIDController:
    """三自由度PID控制器"""
    
    def __init__(self, position_params: Dict = None, attitude_params: Dict = None,
                 control_mode: str = "velocity"):
        """
        初始化三自由度PID控制器
        
        参数:
            position_params: 位置/速度控制器参数
            attitude_params: 姿态/角速度控制器参数
            control_mode: 控制模式 ("position" 或 "velocity")
        """
        if position_params is None:
            position_params = controller_params.pid_position
        
        if attitude_params is None:
            attitude_params = controller_params.pid_angle
        
        self.position_controller = PositionPIDController(position_params)
        self.attitude_controller = AttitudePIDController(attitude_params)
        self.velocity_controller = VelocityPIDController(position_params)
        self.angular_velocity_controller = AngularVelocityPIDController(attitude_params)
        
        self.control_mode = control_mode
        self.name = "TripleDOFPID"
    
    def set_control_mode(self, mode: str) -> None:
        """设置控制模式"""
        self.control_mode = mode
    
    def update(self, current_state: np.ndarray, target: np.ndarray, 
               current_time: float, current_velocity: np.ndarray = None) -> Tuple[np.ndarray, Dict]:
        """
        更新三自由度控制器
        
        参数:
            current_state: 当前状态 [x, y, θ, vx, vy, ωθ]
            target: 目标值 - 模式不同时含义不同:
                    - position模式: [x, y, θ, ...]
                    - velocity模式: [vx, vy, ωθ]
            current_time: 当前时间
            current_velocity: 当前速度 [vx, vy, ωθ]（可选）
            
        返回:
            control_output: 控制输出 [Fx, Fy, Mz]
            components: 控制分量信息
        """
        if self.control_mode == "velocity":
            current_vel = current_velocity[:2] if current_velocity is not None else current_state[3:5]
            current_omega = current_velocity[2] if current_velocity is not None else current_state[5]
            
            target_vx, target_vy = target[0], target[1]
            target_omega = target[2]
            
            force_output, pos_components = self.velocity_controller.update(
                current_vel, np.array([target_vx, target_vy]), current_time
            )
            
            moment_output, att_components = self.angular_velocity_controller.update(
                current_omega, target_omega, current_time
            )
        else:
            current_pos = current_state[:2]
            current_theta = current_state[2]
            
            target_pos = target[:2]
            target_theta = target[2]
            
            force_output, pos_components = self.position_controller.update(
                current_pos, target_pos, current_time,
                current_velocity[:2] if current_velocity is not None else None
            )
            
            moment_output, att_components = self.attitude_controller.update(
                current_theta, target_theta, current_time,
                current_velocity[2] if current_velocity is not None else None
            )
        
        control_output = np.array([force_output[0], force_output[1], moment_output])
        
        components = {
            'position': pos_components,
            'attitude': att_components,
            'force': force_output,
            'moment': moment_output
        }
        
        return control_output, components
    
    def reset(self):
        """重置所有控制器"""
        self.position_controller.reset()
        self.attitude_controller.reset()
        self.velocity_controller.reset()
        self.angular_velocity_controller.reset()
    
    def get_performance_metrics(self) -> Dict:
        """获取性能指标"""
        return {
            'position': self.position_controller.get_performance_metrics(),
            'attitude': self.attitude_controller.get_performance_metrics(),
            'velocity': self.velocity_controller.get_performance_metrics(),
            'angular_velocity': self.angular_velocity_controller.get_performance_metrics()
        }
    
    def adjust_gains(self, position_params: Dict = None, attitude_params: Dict = None):
        """
        调整控制器参数
        
        参数:
            position_params: 新的位置/速度控制参数
            attitude_params: 新的姿态/角速度控制参数
        """
        if position_params is not None:
            self.position_controller.pid_x.adjust_gains(position_params)
            self.position_controller.pid_y.adjust_gains(position_params)
            self.velocity_controller.pid_vx.adjust_gains(position_params)
            self.velocity_controller.pid_vy.adjust_gains(position_params)
        
        if attitude_params is not None:
            self.attitude_controller.pid_theta.adjust_gains(attitude_params)
            self.angular_velocity_controller.pid_omega.adjust_gains(attitude_params)

def test_pid_controller():
    """测试PID控制器"""
    log.info("=== PID控制器测试 ===")
    
    # 创建PID控制器
    pid = PIDController('Test', {'kp': 1.0, 'ki': 0.1, 'kd': 0.5, 'output_limit': 10.0, 'integral_limit': 5.0})
    
    # 模拟阶跃响应
    time_points = np.linspace(0, 10, 100)
    target = 1.0
    current = 0.0
    
    log.info("测试阶跃响应:")
    for t in time_points:
        output = pid.update(current, target, t)
        current += output * 0.1
        
        if t % 1.0 < 0.1:
            log.debug(f"t={t:.1f}, current={current:.3f}, output={output:.3f}")
    
    metrics = pid.get_performance_metrics()
    log.info(f"性能指标: {metrics}")
    
    log.info("测试三自由度控制器:")
    triple_pid = TripleDOFPIDController()
    
    for i in range(10):
        current_state = np.array([i*0.1, i*0.05, i*0.01, 0.1, 0.05, 0.01])
        target_state = np.array([i*0.1 + 0.1, i*0.05, 0.0, 0.0, 0.0, 0.0])
        
        control_output, components = triple_pid.update(current_state, target_state, i*0.1)
        
        if i % 5 == 0:
            log.debug(f"Step {i}: Control={control_output}, Error={components['position']['x']['error']:.3f}")

if __name__ == "__main__":
    test_pid_controller()