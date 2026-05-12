#!/usr/bin/env python
"""
路径跟踪仿真测试
读取 square_path.txt，运行完整闭环仿真，完成后绘制姿态误差图
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common.utils.data_structs import PathWaypoint, SensorData, ControlTarget
from common.dynamics.vessel_model import VesselDynamics
from common.dynamics.rope_model import RopeModel
from control.core.control_engine import ControlEngine
from control.core.path_tracker import PathTracker
from config.vessel_params import vessel_params


def load_path(filepath: str) -> list:
    """加载路径文件"""
    waypoints = []
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(',')
            if len(parts) == 4:
                x, y, theta, v = map(float, parts)
                waypoints.append(PathWaypoint(x=x, y=y, theta=theta, v=v))
    return waypoints


def simulate_path_tracking(waypoints: list, dt: float = 0.1):
    """
    仿真闭环路径跟踪
    """
    rope_model = RopeModel(vessel_params)
    vessel_dynamics = VesselDynamics(vessel_params, rope_model)

    control_engine = ControlEngine({})
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    control_engine.initialize(initial_state)

    path_tracker = PathTracker(lookahead_distance=2.0)
    path_tracker.set_path(waypoints)

    state = initial_state.copy()

    time_list, x_list, y_list, theta_list = [], [], [], []
    error_pos_list, error_theta_list, error_vel_list, error_omega_list = [], [], [], []

    t = 0.0
    max_steps = 10000

    gps_noise_std = 0.1
    imu_noise_std = 0.01

    for step in range(max_steps):
        x, y, theta, vx, vy, omega = state

        dist_to_start = np.sqrt(x**2 + y**2)
        if step > 50 and dist_to_start < 2.0 and t > 20:
            print(f"Lap completed! t={t:.1f}s, dist_to_start={dist_to_start:.2f}m")
            break

        h_angles, v_angles = rope_model.calculate_rope_angles(state)
        rope_lengths = rope_model.calculate_rope_lengths(state)
        angles = np.concatenate([h_angles, v_angles])

        sensor_data = SensorData(
            gps_x=x + np.random.normal(0, gps_noise_std),
            gps_y=y + np.random.normal(0, gps_noise_std),
            gps_theta=theta + np.random.normal(0, np.deg2rad(0.1)),
            imu_accel_x=vx * omega + np.random.normal(0, imu_noise_std),
            imu_accel_y=-vy * omega + np.random.normal(0, imu_noise_std),
            imu_omega=omega + np.random.normal(0, imu_noise_std),
            angles=angles,
            rope_lengths=rope_lengths,
            timestamp=t
        )

        target_vx, target_vy, target_omega = path_tracker.compute_target_velocity(x, y, theta)
        control_target = ControlTarget(target_vx=target_vx, target_vy=target_vy, target_omega=target_omega)

        control_output = control_engine.compute_control(sensor_data, control_target)
        motor_torques = control_output.motor_torques

        rope_tensions = rope_model.compute_tensions_from_torques(motor_torques)

        state = vessel_dynamics.integrate_step(
            state, rope_tensions,
            disturbances=np.zeros(3),
            control_input=np.zeros(3),
            dt=dt,
            integrator='rk4'
        )

        idx = min(path_tracker.current_lookahead_index, len(waypoints) - 1)
        target_x = waypoints[idx].x
        target_y = waypoints[idx].y
        target_theta = waypoints[idx].theta

        time_list.append(t)
        x_list.append(x)
        y_list.append(y)
        theta_list.append(theta)
        error_pos_list.append(np.sqrt((x - target_x)**2 + (y - target_y)**2))
        error_theta_list.append(abs(theta - target_theta))
        error_vel_list.append(np.sqrt((state[3] - target_vx)**2 + (state[4] - target_vy)**2))
        error_omega_list.append(state[5] - target_omega)

        t += dt

        if step % 100 == 0:
            print(f"t={t:.1f}s: pos=({x:.2f}, {y:.2f}), target=({target_x:.2f}, {target_y:.2f})")

    return (time_list, x_list, y_list, theta_list,
            error_pos_list, error_theta_list, error_vel_list, error_omega_list)


def plot_results(time_list, x_list, y_list, theta_list,
                error_pos_list, error_theta_list, error_vel_list, error_omega_list):
    """绘制仿真结果"""
    fig, axes = plt.subplots(2, 2, figsize=(12, 10))

    axes[0, 0].plot(x_list, y_list, 'b-', linewidth=1.5, label='Trajectory')
    axes[0, 0].scatter([x_list[0]], [y_list[0]], c='green', s=100, marker='o', label='Start')
    axes[0, 0].scatter([x_list[-1]], [y_list[-1]], c='red', s=100, marker='x', label='End')
    axes[0, 0].set_xlabel('X (m)')
    axes[0, 0].set_ylabel('Y (m)')
    axes[0, 0].set_title('2D Trajectory')
    axes[0, 0].axis('equal')
    axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].legend()

    # axes[0, 1].plot(time_list, error_pos_list, 'r-', linewidth=1.5)
    # axes[0, 1].plot(time_list, error_vel_list, 'r-', linewidth=1.5)
    # axes[0, 1].set_xlabel('Time (s)')
    # axes[0, 1].set_ylabel('Position Error (m)')
    # axes[0, 1].set_title('Position Error')
    # axes[0, 1].grid(True, alpha=0.3)

    axes[0, 1].plot(time_list, error_vel_list, 'r-', linewidth=1.5)
    axes[0, 1].set_xlabel('Time (s)')
    axes[0, 1].set_ylabel('Velocity Error (m/s)')
    axes[0, 1].set_title('Velocity Error')
    axes[0, 1].grid(True, alpha=0.3)

    # axes[1, 0].plot(time_list, error_theta_list, 'g-', linewidth=1.5)
    # axes[1, 0].plot(time_list, error_omega_list, 'g-', linewidth=1.5)
    # axes[1, 0].set_xlabel('Time (s)')
    # axes[1, 0].set_ylabel('Heading Error (rad)')
    # axes[1, 0].set_title('Heading Error')
    # axes[1, 0].grid(True, alpha=0.3)

    axes[1, 0].plot(time_list, error_omega_list, 'g-', linewidth=1.5)
    axes[1, 0].set_xlabel('Time (s)')
    axes[1, 0].set_ylabel('Angular Velocity Error (rad/s)')
    axes[1, 0].set_title('Angular Velocity Error')
    axes[1, 0].grid(True, alpha=0.3)

    axes[1, 1].plot(time_list, x_list, 'b-', label='X')
    axes[1, 1].plot(time_list, y_list, 'r-', label='Y')
    axes[1, 1].set_xlabel('Time (s)')
    axes[1, 1].set_ylabel('Position (m)')
    axes[1, 1].set_title('X, Y vs Time')
    axes[1, 1].grid(True, alpha=0.3)
    axes[1, 1].legend()

    plt.tight_layout()
    plt.savefig('data/path_tracking_result.png', dpi=150)
    print("Result saved: data/path_tracking_result.png")
    plt.close()


def main():
    print("=" * 50)
    print("Path Tracking Simulation")
    print("=" * 50)

    waypoints = load_path('data/square_path.txt')
    print(f"Loaded path: {len(waypoints)} waypoints")

    print("Starting simulation...")
    results = simulate_path_tracking(waypoints, dt=0.1)

    print("Plotting results...")
    plot_results(*results)

    print("Done!")


if __name__ == "__main__":
    main()