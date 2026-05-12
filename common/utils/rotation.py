"""
工具模块 - 旋转矩阵和数学工具
提供旋转矩阵、坐标系转换等数学工具函数
"""

import numpy as np
from typing import Tuple
from common.utils.system_logger import get_logger

log = get_logger(__name__)

def rotation_matrix_2d(theta: float) -> np.ndarray:
    """
    2D旋转矩阵
    
    参数:
        theta: 旋转角度 [rad]
        
    返回:
        2x2旋转矩阵
    """
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])

def rotation_matrix_3d_x(theta: float) -> np.ndarray:
    """
    绕X轴的3D旋转矩阵
    
    参数:
        theta: 旋转角度 [rad]
        
    返回:
        3x3旋转矩阵
    """
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1, 0, 0],
                     [0, c, -s],
                     [0, s, c]])

def rotation_matrix_3d_y(theta: float) -> np.ndarray:
    """
    绕Y轴的3D旋转矩阵
    
    参数:
        theta: 旋转角度 [rad]
        
    返回:
        3x3旋转矩阵
    """
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0, s],
                     [0, 1, 0],
                     [-s, 0, c]])

def rotation_matrix_3d_z(theta: float) -> np.ndarray:
    """
    绕Z轴的3D旋转矩阵
    
    参数:
        theta: 旋转角度 [rad]
        
    返回:
        3x3旋转矩阵
    """
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0],
                     [s, c, 0],
                     [0, 0, 1]])

def skew_symmetric(v: np.ndarray) -> np.ndarray:
    """
    生成反对称矩阵
    
    参数:
        v: 3D向量
        
    返回:
        3x3反对称矩阵
    """
    return np.array([[0, -v[2], v[1]],
                     [v[2], 0, -v[0]],
                     [-v[1], v[0], 0]])

def wrap_angle(angle: float) -> float:
    """
    将角度限制在[-π, π]范围内
    
    参数:
        angle: 输入角度 [rad]
        
    返回:
        标准化后的角度 [rad]
    """
    return np.arctan2(np.sin(angle), np.cos(angle))

def degree_to_radian(degrees: float) -> float:
    """
    角度转弧度
    
    参数:
        degrees: 角度值
        
    返回:
        弧度值
    """
    return np.deg2rad(degrees)

def radian_to_degree(radians: float) -> float:
    """
    弧度转角度
    
    参数:
        radians: 弧度值
        
    返回:
        角度值
    """
    return np.rad2deg(radians)

def normalize_vector(v: np.ndarray) -> np.ndarray:
    """
    向量归一化
    
    参数:
        v: 输入向量
        
    返回:
        归一化后的向量
    """
    norm = np.linalg.norm(v)
    if norm > 1e-10:
        return v / norm
    else:
        return v / (norm + 1e-10)

def distance_2d(p1: np.ndarray, p2: np.ndarray) -> float:
    """
    计算2D点距离
    
    参数:
        p1, p2: 2D点
        
    返回:
        距离
    """
    return np.linalg.norm(p1 - p2)

def angle_between_vectors(v1: np.ndarray, v2: np.ndarray) -> float:
    """
    计算两个向量之间的夹角
    
    参数:
        v1, v2: 向量
        
    返回:
        夹角 [rad]
    """
    cos_angle = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))
    cos_angle = np.clip(cos_angle, -1.0, 1.0)  # 避免数值误差
    return np.arccos(cos_angle)

def quaternion_to_rotation_matrix(q: np.ndarray) -> np.ndarray:
    """
    四元数转旋转矩阵
    
    参数:
        q: 四元数 [w, x, y, z]
        
    返回:
        3x3旋转矩阵
    """
    w, x, y, z = q
    return np.array([
        [1-2*(y**2+z**2), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x**2+z**2), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x**2+y**2)]
    ])

def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """
    旋转矩阵转四元数
    
    参数:
        R: 3x3旋转矩阵
        
    返回:
        四元数 [w, x, y, z]
    """
    trace = np.trace(R)
    
    if trace > 0:
        S = np.sqrt(trace + 1.0) * 2
        w = 0.25 * S
        x = (R[2,1] - R[1,2]) / S
        y = (R[0,2] - R[2,0]) / S
        z = (R[1,0] - R[0,1]) / S
    else:
        if R[0,0] > R[1,1] and R[0,0] > R[2,2]:
            S = np.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
            w = (R[2,1] - R[1,2]) / S
            x = 0.25 * S
            y = (R[0,1] + R[1,0]) / S
            z = (R[0,2] + R[2,0]) / S
        elif R[1,1] > R[2,2]:
            S = np.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
            w = (R[0,2] - R[2,0]) / S
            x = (R[0,1] + R[1,0]) / S
            y = 0.25 * S
            z = (R[1,2] + R[2,1]) / S
        else:
            S = np.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
            w = (R[1,0] - R[0,1]) / S
            x = (R[0,2] + R[2,0]) / S
            y = (R[1,2] + R[2,1]) / S
            z = 0.25 * S
    
    return np.array([w, x, y, z])

def interpolate_angle(start_angle: float, end_angle: float, t: float) -> float:
    """
    角度插值（处理角度环绕问题）
    
    参数:
        start_angle: 起始角度 [rad]
        end_angle: 结束角度 [rad]
        t: 插值参数 [0, 1]
        
    返回:
        插值后的角度 [rad]
    """
    # 处理角度环绕
    diff = end_angle - start_angle
    if diff > np.pi:
        diff -= 2 * np.pi
    elif diff < -np.pi:
        diff += 2 * np.pi
    
    return start_angle + t * diff

def test_rotation_functions():
    """测试旋转函数"""
    log.info("=== 旋转函数测试 ===")
    
    theta = np.pi / 4
    R2d = rotation_matrix_2d(theta)
    log.debug(f"2D旋转矩阵 ({np.rad2deg(theta):.1f}°):")
    log.debug(f"{R2d}")
    
    test_angles = [0, np.pi/2, np.pi, 3*np.pi/2, 2*np.pi]
    log.info("角度包裹测试:")
    for angle in test_angles:
        wrapped = wrap_angle(angle)
        log.debug(f"{angle:.2f} -> {wrapped:.2f} ({np.rad2deg(wrapped):.1f}°)")
    
    v1 = np.array([1, 0])
    v2 = np.array([0, 1])
    angle = angle_between_vectors(v1, v2)
    log.info("向量夹角测试:")
    log.debug(f"v1={v1}, v2={v2}, 夹角={np.rad2deg(angle):.1f}°")
    
    v = np.array([3, 4])
    v_normalized = normalize_vector(v)
    log.info("向量归一化测试:")
    log.debug(f"原始向量: {v}, 长度: {np.linalg.norm(v):.2f}")
    log.debug(f"归一化向量: {v_normalized}, 长度: {np.linalg.norm(v_normalized):.2f}")

if __name__ == "__main__":
    test_rotation_functions()