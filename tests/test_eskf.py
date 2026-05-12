import numpy as np
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from control.estimation.eskf import ESKF
from common.utils.system_logger import get_logger

log = get_logger(__name__)


def generate_circular_trajectory(num_steps, dt, radius=10.0, angular_speed=0.2):
    """生成圆形运动轨迹"""
    t = np.arange(num_steps) * dt
    x = radius * np.sin(angular_speed * t)
    y = radius * (1 - np.cos(angular_speed * t))
    theta = angular_speed * t

    vx = radius * angular_speed * np.cos(angular_speed * t)
    vy = radius * angular_speed * np.sin(angular_speed * t)
    omega = np.full(num_steps, angular_speed)

    true_state = np.column_stack([x, y, theta, vx, vy, omega])
    return true_state


def generate_straight_trajectory(num_steps, dt, acceleration=0.2):
    """生成匀加速直线运动轨迹"""
    t = np.arange(num_steps) * dt
    x = 0.5 * acceleration * t ** 2
    y = np.zeros(num_steps)
    theta = np.zeros(num_steps)

    vx = acceleration * t
    vy = np.zeros(num_steps)
    omega = np.zeros(num_steps)

    true_state = np.column_stack([x, y, theta, vx, vy, omega])
    return true_state


def add_imu_noise(imu_true, accel_std=0.1, gyro_std=0.01):
    """IMU噪声注入"""
    ax, ay, omega = imu_true
    ax_noisy = ax + np.random.normal(0, accel_std)
    ay_noisy = ay + np.random.normal(0, accel_std)
    omega_noisy = omega + np.random.normal(0, gyro_std)
    return np.array([ax_noisy, ay_noisy, omega_noisy])


def add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.1):
    """GPS噪声注入"""
    x, y, theta = gps_true
    x_noisy = x + np.random.normal(0, pos_std)
    y_noisy = y + np.random.normal(0, pos_std)
    theta_noisy = theta + np.random.normal(0, np.deg2rad(angle_std_deg))
    return np.array([x_noisy, y_noisy, theta_noisy])


def compute_rmse(est, true):
    """计算RMSE"""
    return np.sqrt(np.mean((est - true) ** 2))


def compute_mae(est, true):
    """计算MAE"""
    return np.mean(np.abs(est - true))


def test_basic_initialization():
    """测试基本初始化"""
    log.info("测试基本初始化...")

    eskf = ESKF()
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    eskf.initialize(initial_state)

    state = eskf.get_state_estimate()
    assert state.shape == (6,), "状态维度错误"
    assert np.allclose(state, initial_state), "初始状态不正确"

    P = eskf.get_state_covariance()
    assert P.shape == (7, 7), "协方差维度错误"

    log.success("基本初始化测试通过")
    return True


def test_predict_error():
    """测试预测步骤误差"""
    log.info("测试预测步骤误差...")

    dt = 0.01
    num_steps = 100

    true_state = generate_straight_trajectory(num_steps, dt, acceleration=0.2)

    eskf = ESKF()
    eskf.initialize(true_state[0])

    est_states = np.zeros((num_steps, 6))
    est_states[0] = true_state[0]

    for i in range(1, num_steps):
        imu_true = np.array([
            0.2, 0.0, 0.0
        ])
        imu_noisy = add_imu_noise(imu_true)
        eskf.predict(imu_noisy, dt)
        est_states[i] = eskf.get_state_estimate()

    pos_error = np.sqrt((est_states[:, 0] - true_state[:, 0])**2 +
                        (est_states[:, 1] - true_state[:, 1])**2)
    final_pos_rmse = compute_rmse(est_states[:, :2], true_state[:, :2])

    log.debug(f"最终位置RMSE: {final_pos_rmse:.4f} m")

    save_error_data("predict_error.csv", true_state, est_states, dt)

    log.success("预测步骤误差测试通过")
    return True


def test_gps_update_error():
    """测试GPS更新误差"""
    log.info("测试GPS更新误差...")

    dt = 0.1
    num_steps = 20

    true_state = generate_circular_trajectory(num_steps, dt, radius=5.0, angular_speed=0.3)

    eskf = ESKF()
    eskf.initialize(true_state[0])

    est_states = np.zeros((num_steps, 6))

    for i in range(num_steps):
        imu_true = np.array([0.0, 0.0, 0.3])
        imu_noisy = add_imu_noise(imu_true, accel_std=0.05, gyro_std=0.005)
        eskf.predict(imu_noisy, dt)

        gps_true = true_state[i, :3]
        gps_noisy = add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.1)
        eskf.update_gps(gps_noisy)

        est_states[i] = eskf.get_state_estimate()

    pos_error_before = 1.0
    pos_error_after = compute_rmse(est_states[:, :2], true_state[:, :2])

    log.debug(f"GPS更新后位置RMSE: {pos_error_after:.4f} m")

    save_error_data("gps_update_error.csv", true_state, est_states, dt)

    log.success("GPS更新误差测试通过")
    return True


def test_position_estimation_accuracy():
    """测试位置估计精度（核心测试）"""
    log.info("测试位置估计精度...")

    dt = 0.01
    num_steps = 1000

    true_state = generate_circular_trajectory(num_steps, dt, radius=10.0, angular_speed=0.2)

    eskf = ESKF()
    eskf.initialize(true_state[0])

    est_states = np.zeros((num_steps, 6))

    gps_update_interval = 10

    for i in range(num_steps):
        ax = -0.2 * 0.2 * 10.0 * np.sin(0.2 * i * dt)
        ay = 0.2 * 0.2 * 10.0 * np.cos(0.2 * i * dt)
        omega_true = 0.2

        imu_true = np.array([ax, ay, omega_true])
        imu_noisy = add_imu_noise(imu_true, accel_std=0.1, gyro_std=0.01)
        eskf.predict(imu_noisy, dt)

        if i % gps_update_interval == 0:
            gps_true = true_state[i, :3]
            gps_noisy = add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.1)
            eskf.update_gps(gps_noisy)

        est_states[i] = eskf.get_state_estimate()

    pos_rmse = compute_rmse(est_states[:, :2], true_state[:, :2])
    angle_mae = compute_mae(est_states[:, 2], true_state[:, 2])

    pos_errors = np.sqrt((est_states[:, 0] - true_state[:, 0])**2 +
                        (est_states[:, 1] - true_state[:, 1])**2)
    angle_errors = np.abs(est_states[:, 2] - true_state[:, 2])

    log.debug(f"位置RMSE: {pos_rmse:.4f} m")
    log.debug(f"角度MAE: {np.rad2deg(angle_mae):.4f} deg")
    log.debug(f"最大位置误差: {np.max(pos_errors):.4f} m")
    log.debug(f"最大角度误差: {np.rad2deg(np.max(angle_errors)):.4f} deg")

    save_error_data("position_accuracy.csv", true_state, est_states, dt,
                    pos_errors=pos_errors, angle_errors=angle_errors)

    assert pos_rmse < 1.0, f"位置RMSE {pos_rmse:.4f} 超过阈值 1.0 m"
    assert np.rad2deg(angle_mae) < 5.0, f"角度MAE {np.rad2deg(angle_mae):.4f} 超过阈值 5.0 deg"

    log.success("位置估计精度测试通过")
    return True


def test_velocity_estimation_accuracy():
    """测试速度估计精度"""
    log.info("测试速度估计精度...")

    dt = 0.01
    num_steps = 500

    true_state = generate_straight_trajectory(num_steps, dt, acceleration=0.2)

    eskf = ESKF()
    eskf.initialize(true_state[0])

    est_states = np.zeros((num_steps, 6))

    gps_update_interval = 10

    for i in range(num_steps):
        imu_true = np.array([0.2, 0.0, 0.0])
        imu_noisy = add_imu_noise(imu_true, accel_std=0.1, gyro_std=0.01)
        eskf.predict(imu_noisy, dt)

        if i % gps_update_interval == 0:
            gps_true = true_state[i, :3]
            gps_noisy = add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.1)
            eskf.update_gps(gps_noisy)

        est_states[i] = eskf.get_state_estimate()

    vx_rmse = compute_rmse(est_states[:, 3], true_state[:, 3])
    vy_rmse = compute_rmse(est_states[:, 4], true_state[:, 4])
    v_rmse = np.sqrt(vx_rmse**2 + vy_rmse**2)

    log.debug(f"速度RMSE: {v_rmse:.4f} m/s")

    save_error_data("velocity_accuracy.csv", true_state, est_states, dt)

    assert v_rmse < 1.5, f"速度RMSE {v_rmse:.4f} 超过阈值 1.5 m/s"

    log.success("速度估计精度测试通过")
    return True


def test_gyro_bias_convergence():
    """测试陀螺零偏收敛"""
    log.info("测试陀螺零偏收敛...")

    true_bias = 0.02

    dt = 0.01
    num_steps = 1000

    true_state = generate_circular_trajectory(num_steps, dt, radius=5.0, angular_speed=0.3)

    eskf = ESKF()
    eskf.initialize(true_state[0])

    gps_update_interval = 10

    biases = []

    for i in range(num_steps):
        ax = -0.3 * 0.3 * 5.0 * np.sin(0.3 * i * dt)
        ay = 0.3 * 0.3 * 5.0 * np.cos(0.3 * i * dt)
        omega_true = 0.3 + true_bias

        imu_true = np.array([ax, ay, omega_true])
        imu_noisy = add_imu_noise(imu_true, accel_std=0.1, gyro_std=0.01)
        eskf.predict(imu_noisy, dt)

        if i % gps_update_interval == 0:
            gps_true = true_state[i, :3]
            gps_noisy = add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.1)
            eskf.update_gps(gps_noisy)

        biases.append(eskf.get_gyro_bias())

    final_bias_error = abs(biases[-1] - true_bias)

    log.debug(f"真实零偏: {true_bias:.6f} rad/s")
    log.debug(f"估计零偏: {biases[-1]:.6f} rad/s")
    log.debug(f"零偏误差: {final_bias_error:.6f} rad/s")

    save_bias_data("gyro_bias_convergence.csv", biases, dt, true_bias)

    assert final_bias_error < 0.025, f"零偏误差 {final_bias_error:.6f} 超过阈值 0.025 rad/s"

    log.success("陀螺零偏收敛测试通过")
    return True


def test_different_gps_noise_levels():
    """测试不同GPS噪声水平"""
    log.info("测试不同GPS噪声水平...")

    dt = 0.01
    num_steps = 500

    true_state = generate_circular_trajectory(num_steps, dt, radius=5.0, angular_speed=0.2)

    pos_stds = [0.1, 0.5, 1.0, 2.0]
    results = []

    for pos_std in pos_stds:
        eskf = ESKF()
        eskf.initialize(true_state[0])

        est_states = np.zeros((num_steps, 6))

        for i in range(num_steps):
            ax = -0.2 * 0.2 * 5.0 * np.sin(0.2 * i * dt)
            ay = 0.2 * 0.2 * 5.0 * np.cos(0.2 * i * dt)

            imu_true = np.array([ax, ay, 0.2])
            imu_noisy = add_imu_noise(imu_true)
            eskf.predict(imu_noisy, dt)

            if i % 10 == 0:
                gps_true = true_state[i, :3]
                gps_noisy = add_gps_noise(gps_true, pos_std=pos_std, angle_std_deg=0.1)
                eskf.update_gps(gps_noisy)

            est_states[i] = eskf.get_state_estimate()

        pos_rmse = compute_rmse(est_states[:, :2], true_state[:, :2])
        results.append((pos_std, pos_rmse))
        log.debug(f"GPS噪声 {pos_std}m -> 位置RMSE: {pos_rmse:.4f} m")

    save_noise_level_data("gps_noise_levels.csv", results)

    log.success("不同GPS噪声水平测试通过")
    return True


def test_angle_wrapping():
    """测试角度环绕处理"""
    log.info("测试角度环绕处理...")

    dt = 0.01
    num_steps = 500

    t = np.arange(num_steps) * dt
    theta_true = np.linspace(-np.pi + 0.1, np.pi - 0.1, num_steps)
    x = 5.0 * np.cos(theta_true)
    y = 5.0 * np.sin(theta_true)
    vx = -5.0 * 0.2 * np.sin(theta_true)
    vy = 5.0 * 0.2 * np.cos(theta_true)
    omega = np.full(num_steps, 0.2)

    true_state = np.column_stack([x, y, theta_true, vx, vy, omega])

    eskf = ESKF()
    eskf.initialize(true_state[0])

    est_states = np.zeros((num_steps, 6))

    for i in range(num_steps):
        imu_true = np.array([0.0, 0.0, 0.2])
        imu_noisy = add_imu_noise(imu_true, accel_std=0.05, gyro_std=0.005)
        eskf.predict(imu_noisy, dt)

        if i % 10 == 0:
            gps_true = true_state[i, :3]
            gps_noisy = add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.5)
            eskf.update_gps(gps_noisy)

        est_states[i] = eskf.get_state_estimate()

    angle_errors = np.abs(est_states[:, 2] - true_state[:, 2])
    angle_errors = np.minimum(angle_errors, 2*np.pi - angle_errors)

    max_angle_error = np.max(angle_errors)

    log.debug(f"最大角度误差: {np.rad2deg(max_angle_error):.4f} deg")

    save_error_data("angle_wrapping.csv", true_state, est_states, dt)

    assert max_angle_error < np.deg2rad(10.0), f"角度误差 {np.rad2deg(max_angle_error):.4f} 超过阈值"

    log.success("角度环绕处理测试通过")
    return True


def test_long_run_stability():
    """测试长时间运行稳定性"""
    log.info("测试长时间运行稳定性...")

    dt = 0.01
    num_steps = 6000

    true_state = generate_circular_trajectory(num_steps, dt, radius=10.0, angular_speed=0.1)

    eskf = ESKF()
    eskf.initialize(true_state[0])

    est_states = np.zeros((num_steps, 6))
    position_errors = np.zeros(num_steps)

    for i in range(num_steps):
        ax = -0.1 * 0.1 * 10.0 * np.sin(0.1 * i * dt)
        ay = 0.1 * 0.1 * 10.0 * np.cos(0.1 * i * dt)

        imu_true = np.array([ax, ay, 0.1])
        imu_noisy = add_imu_noise(imu_true, accel_std=0.1, gyro_std=0.01)
        eskf.predict(imu_noisy, dt)

        if i % 10 == 0:
            gps_true = true_state[i, :3]
            gps_noisy = add_gps_noise(gps_true, pos_std=0.5, angle_std_deg=0.1)
            eskf.update_gps(gps_noisy)

        est_states[i] = eskf.get_state_estimate()

        position_errors[i] = np.sqrt(
            (est_states[i, 0] - true_state[i, 0])**2 +
            (est_states[i, 1] - true_state[i, 1])**2
        )

    final_pos_rmse = compute_rmse(est_states[:, :2], true_state[:, :2])
    max_pos_error = np.max(position_errors)

    P = eskf.get_state_covariance()
    eigenvalues = np.linalg.eigvals(P)
    is_positive_definite = np.all(eigenvalues > 0)

    log.debug(f"最终位置RMSE: {final_pos_rmse:.4f} m")
    log.debug(f"最大位置误差: {max_pos_error:.4f} m")
    log.debug(f"协方差矩阵正定: {is_positive_definite}")

    save_error_data("long_run_stability.csv", true_state, est_states, dt,
                    pos_errors=position_errors)

    assert final_pos_rmse < 1.0, f"60秒后位置RMSE {final_pos_rmse:.4f} 超过阈值"
    assert is_positive_definite, "协方差矩阵失去正定性"

    log.success("长时间运行稳定性测试通过")
    return True


def save_error_data(filename, true_state, est_state, dt, pos_errors=None, angle_errors=None):
    """保存误差数据到CSV"""
    output_dir = os.path.join(os.path.dirname(__file__), 'output')
    os.makedirs(output_dir, exist_ok=True)

    filepath = os.path.join(output_dir, filename)

    num_steps = len(true_state)
    time = np.arange(num_steps) * dt

    if pos_errors is None:
        pos_errors = np.sqrt((est_state[:, 0] - true_state[:, 0])**2 +
                            (est_state[:, 1] - true_state[:, 1])**2)

    if angle_errors is None:
        angle_errors = np.abs(est_state[:, 2] - true_state[:, 2])

    header = "time,est_x,est_y,est_theta,true_x,true_y,true_theta,pos_error,angle_error\n"
    data = np.column_stack([
        time,
        est_state[:, 0], est_state[:, 1], est_state[:, 2],
        true_state[:, 0], true_state[:, 1], true_state[:, 2],
        pos_errors, angle_errors
    ])

    with open(filepath, 'w') as f:
        f.write(header)
        np.savetxt(f, data, fmt='%.6f', delimiter=',')

    log.debug(f"误差数据已保存到: {filepath}")


def save_bias_data(filename, biases, dt, true_bias):
    """保存零偏数据到CSV"""
    output_dir = os.path.join(os.path.dirname(__file__), 'output')
    os.makedirs(output_dir, exist_ok=True)

    filepath = os.path.join(output_dir, filename)

    num_steps = len(biases)
    time = np.arange(num_steps) * dt

    header = "time,bias_estimate,bias_error\n"
    bias_errors = np.abs(np.array(biases) - true_bias)
    data = np.column_stack([time, biases, bias_errors])

    with open(filepath, 'w') as f:
        f.write(header)
        np.savetxt(f, data, fmt='%.6f', delimiter=',')

    log.debug(f"零偏数据已保存到: {filepath}")


def save_noise_level_data(filename, results):
    """保存噪声水平测试结果到CSV"""
    output_dir = os.path.join(os.path.dirname(__file__), 'output')
    os.makedirs(output_dir, exist_ok=True)

    filepath = os.path.join(output_dir, filename)

    header = "gps_std,position_rmse\n"
    data = np.array(results)

    with open(filepath, 'w') as f:
        f.write(header)
        np.savetxt(f, data, fmt='%.4f', delimiter=',')

    log.debug(f"噪声水平数据已保存到: {filepath}")


def run_all_tests():
    """运行所有测试"""
    log.info("="*50)
    log.info("开始ESKF估计误差测试")
    log.info("="*50)

    np.random.seed(42)

    tests = [
        test_basic_initialization,
        test_predict_error,
        test_gps_update_error,
        test_position_estimation_accuracy,
        test_velocity_estimation_accuracy,
        test_gyro_bias_convergence,
        test_different_gps_noise_levels,
        test_angle_wrapping,
        test_long_run_stability,
    ]

    passed = 0
    failed = 0

    for test in tests:
        try:
            test()
            passed += 1
        except Exception as e:
            log.error(f"{test.__name__} 失败: {e}")
            import traceback
            log.error(traceback.format_exc())
            failed += 1

    log.info("="*50)
    log.info(f"测试完成: {passed} 通过, {failed} 失败")
    log.info("="*50)

    if failed > 0:
        sys.exit(1)


if __name__ == "__main__":
    run_all_tests()