"""
路径生成器
生成 20m x 20m 方形路径，用于船舶定位控制测试
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from typing import List, Tuple
from common.logger import get_logger

log = get_logger(__name__)


def generate_square_path(
    size: float = 20.0,
    step: float = 1.0,
    clockwise: bool = True
) -> List[dict]:
    """
    生成方形路径: (0,0) -> (20,0) -> (20,20) -> (0,20) -> (0,0)

    参数:
        size: 方形边长 (米)
        step: 路径点间隔 (米)
        clockwise: 是否顺时针

    返回:
        路径点列表，每个元素为 dict: {x, y, theta, vx, vy, omega}
    """
    waypoints = []

    if clockwise:
        # 第一段：(0,0) -> (20,0) 沿 x 正向
        x = np.arange(0, size + step, step)
        for xi in x:
            waypoints.append({'x': xi, 'y': 0.0, 'theta': 0.0, 'vx': 0.5, 'vy': 0.0, 'omega': 0.0})

        # 第二段：(20,0) -> (20,20) 沿 y 正向
        y = np.arange(step, size + step, step)
        for yi in y:
            waypoints.append({'x': size, 'y': yi, 'theta': np.pi/2, 'vx': 0.0, 'vy': 0.5, 'omega': 0.0})

        # 第三段：(20,20) -> (0,20) 沿 x 负向
        x = np.arange(size - step, -step, -step)
        for xi in x:
            waypoints.append({'x': xi, 'y': size, 'theta': np.pi, 'vx': -0.5, 'vy': 0.0, 'omega': 0.0})

        # 第四段：(0,20) -> (0,0) 沿 y 负向
        y = np.arange(size - step, -step, -step)
        for yi in y:
            waypoints.append({'x': 0.0, 'y': yi, 'theta': -np.pi/2, 'vx': 0.0, 'vy': -0.5, 'omega': 0.0})
    else:
        # 逆时针
        # 第一段：(0,0) -> (0,20) 沿 y 正向
        y = np.arange(0, size + step, step)
        for yi in y:
            waypoints.append({'x': 0.0, 'y': yi, 'theta': np.pi/2, 'vx': 0.0, 'vy': 0.5, 'omega': 0.0})

        # 第二段：(0,20) -> (20,20) 沿 x 正向
        x = np.arange(step, size + step, step)
        for xi in x:
            waypoints.append({'x': xi, 'y': size, 'theta': 0.0, 'vx': 0.5, 'vy': 0.0, 'omega': 0.0})

        # 第三段：(20,20) -> (20,0) 沿 y 负向
        y = np.arange(size - step, -step, -step)
        for yi in y:
            waypoints.append({'x': size, 'y': yi, 'theta': -np.pi/2, 'vx': 0.0, 'vy': -0.5, 'omega': 0.0})

        # 第四段：(20,0) -> (0,0) 沿 x 负向
        x = np.arange(size - step, -step, -step)
        for xi in x:
            waypoints.append({'x': xi, 'y': 0.0, 'theta': np.pi, 'vx': -0.5, 'vy': 0.0, 'omega': 0.0})

    return waypoints


def save_to_file(waypoints: List[dict], filepath: str):
    """Save path to file"""
    with open(filepath, 'w') as f:
        f.write("# 20m x 20m Square Path\n")
        f.write("# Format: x,y,theta,vx,vy,omega\n")
        f.write("# x,y,theta,vx,vy,omega\n")
        for wp in waypoints:
            f.write(f"{wp['x']},{wp['y']},{wp['theta']},{wp['vx']},{wp['vy']},{wp['omega']}\n")
    log.info(f"Path saved to: {filepath}")


def plot_path(waypoints: List[dict], save_path: str = None):
    """绘制路径图"""
    x = [wp['x'] for wp in waypoints]
    y = [wp['y'] for wp in waypoints]
    n = len(waypoints)

    fig, axes = plt.subplots(1, 3, figsize=(15, 5))

    # 2D trajectory
    axes[0].plot(x, y, 'b-', linewidth=1.5, label='Path')
    axes[0].scatter(x[0], y[0], c='green', s=100, marker='o', zorder=5, label='Start')
    axes[0].scatter(x[-1], y[-1], c='red', s=100, marker='x', zorder=5, label='End')
    axes[0].set_xlabel('X (m)')
    axes[0].set_ylabel('Y (m)')
    axes[0].set_title('2D Trajectory')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)
    axes[0].set_aspect('equal')

    # X vs time
    axes[1].plot(range(n), x, 'b-', linewidth=1.5)
    axes[1].scatter(0, x[0], c='green', s=50, zorder=5)
    axes[1].set_xlabel('Point Index')
    axes[1].set_ylabel('X (m)')
    axes[1].set_title('X Coordinate vs Time')
    axes[1].grid(True, alpha=0.3)

    # Y vs time
    axes[2].plot(range(n), y, 'r-', linewidth=1.5)
    axes[2].scatter(0, y[0], c='green', s=50, zorder=5)
    axes[2].set_xlabel('Point Index')
    axes[2].set_ylabel('Y (m)')
    axes[2].set_title('Y Coordinate vs Time')
    axes[2].grid(True, alpha=0.3)

    plt.tight_layout()

    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
        log.info(f"图表已保存到: {save_path}")

    plt.show()


def main():
    """Main function"""
    log.info("=" * 50)
    log.info("Generate 20m x 20m Square Path")
    log.info("=" * 50)

    waypoints = generate_square_path(size=20.0, step=1.0, clockwise=True)

    log.success(f"Generated {len(waypoints)} waypoints")

    filepath = "data/square_path.txt"
    save_to_file(waypoints, filepath)

    log.info("Generating path plots...")
    plot_path(waypoints, save_path='data/square_path.png')
    log.success("Done!")


if __name__ == "__main__":
    main()