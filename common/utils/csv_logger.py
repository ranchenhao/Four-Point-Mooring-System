"""
CSV Logger with buffer and periodic flush
Buffers control data and writes to file once per second
"""

import csv
import os
import datetime
import threading
from typing import Optional

from .system_logger import get_logger

log = get_logger(__name__)


class CSVLogger:
    """
    CSV Logger with buffered writes
    - Collects data in memory (max 100 records)
    - Flushes to file every 1 second
    Thread-safe implementation using Lock
    """

    MAX_BUFFER_SIZE = 100

    FIELDNAMES = [
        'timestamp',
        'gps_x', 'gps_y', 'gps_theta',
        'imu_accel_x', 'imu_accel_y', 'imu_omega',
        'angle_0', 'angle_1', 'angle_2', 'angle_3', 'angle_4', 'angle_5', 'angle_6', 'angle_7',
        'rope_length_0', 'rope_length_1', 'rope_length_2', 'rope_length_3',
        'est_x', 'est_y', 'est_theta', 'est_vx', 'est_vy', 'est_omega',
        'target_vx', 'target_vy', 'target_omega',
        'Fx', 'Fy', 'M',
        'tension_0', 'tension_1', 'tension_2', 'tension_3',
        'torque_0', 'torque_1', 'torque_2', 'torque_3'
    ]

    def __init__(self, data_dir: Optional[str] = None):
        if data_dir is None:
            project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            data_dir = os.path.join(project_root, 'data')
        self.data_dir = data_dir
        os.makedirs(data_dir, exist_ok=True)

        self._lock = threading.Lock()
        self.buffer = []
        self.csv_file = None
        self.csv_writer = None
        self._init_csv_file()

        self._flush_thread = threading.Thread(target=self._periodic_flush, daemon=True)
        self._flush_active = True
        self._flush_thread.start()

        log.info("CSV Logger initialized")

    def _init_csv_file(self):
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_filename = f"{timestamp}_server.csv"
        csv_path = os.path.join(self.data_dir, csv_filename)

        self.csv_file = open(csv_path, 'w', newline='')
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=self.FIELDNAMES)
        self.csv_writer.writeheader()
        self.csv_file.flush()

    def push(self, data: dict):
        with self._lock:
            self.buffer.append(data)
            if len(self.buffer) >= self.MAX_BUFFER_SIZE:
                self._do_flush()

    def flush(self):
        with self._lock:
            self._do_flush()

    def _do_flush(self):
        if not self.buffer:
            return
        for row in self.buffer:
            self.csv_writer.writerow(row)
        self.csv_file.flush()
        log.debug(f"CSV flush: {len(self.buffer)} records written")
        self.buffer.clear()

    def _periodic_flush(self):
        import time
        while self._flush_active:
            time.sleep(1.0)
            with self._lock:
                if self.buffer:
                    self._do_flush()

    def close(self):
        self._flush_active = False
        with self._lock:
            if self.buffer:
                self._do_flush()
            if self.csv_file:
                self.csv_file.close()
        log.info("CSV Logger closed")

    def __del__(self):
        self.close()


def create_csv_data(
    timestamp: float,
    sensor_data,
    estimated_state,
    target_vx: float,
    target_vy: float,
    target_omega: float,
    control_forces,
    rope_tensions,
    motor_torques
) -> dict:
    """Create CSV row data dictionary"""
    return {
        'timestamp': timestamp,
        'gps_x': sensor_data.gps_x,
        'gps_y': sensor_data.gps_y,
        'gps_theta': sensor_data.gps_theta,
        'imu_accel_x': sensor_data.imu_accel_x,
        'imu_accel_y': sensor_data.imu_accel_y,
        'imu_omega': sensor_data.imu_omega,
        'angle_0': sensor_data.angles[0] if len(sensor_data.angles) > 0 else 0.0,
        'angle_1': sensor_data.angles[1] if len(sensor_data.angles) > 1 else 0.0,
        'angle_2': sensor_data.angles[2] if len(sensor_data.angles) > 2 else 0.0,
        'angle_3': sensor_data.angles[3] if len(sensor_data.angles) > 3 else 0.0,
        'angle_4': sensor_data.angles[4] if len(sensor_data.angles) > 4 else 0.0,
        'angle_5': sensor_data.angles[5] if len(sensor_data.angles) > 5 else 0.0,
        'angle_6': sensor_data.angles[6] if len(sensor_data.angles) > 6 else 0.0,
        'angle_7': sensor_data.angles[7] if len(sensor_data.angles) > 7 else 0.0,
        'rope_length_0': sensor_data.rope_lengths[0] if len(sensor_data.rope_lengths) > 0 else 0.0,
        'rope_length_1': sensor_data.rope_lengths[1] if len(sensor_data.rope_lengths) > 1 else 0.0,
        'rope_length_2': sensor_data.rope_lengths[2] if len(sensor_data.rope_lengths) > 2 else 0.0,
        'rope_length_3': sensor_data.rope_lengths[3] if len(sensor_data.rope_lengths) > 3 else 0.0,
        'est_x': estimated_state[0],
        'est_y': estimated_state[1],
        'est_theta': estimated_state[2],
        'est_vx': estimated_state[3],
        'est_vy': estimated_state[4],
        'est_omega': estimated_state[5],
        'target_vx': target_vx,
        'target_vy': target_vy,
        'target_omega': target_omega,
        'Fx': control_forces[0] if control_forces is not None else 0.0,
        'Fy': control_forces[1] if control_forces is not None else 0.0,
        'M': control_forces[2] if control_forces is not None else 0.0,
        'tension_0': rope_tensions[0] if len(rope_tensions) > 0 else 0.0,
        'tension_1': rope_tensions[1] if len(rope_tensions) > 1 else 0.0,
        'tension_2': rope_tensions[2] if len(rope_tensions) > 2 else 0.0,
        'tension_3': rope_tensions[3] if len(rope_tensions) > 3 else 0.0,
        'torque_0': motor_torques[0] if len(motor_torques) > 0 else 0.0,
        'torque_1': motor_torques[1] if len(motor_torques) > 1 else 0.0,
        'torque_2': motor_torques[2] if len(motor_torques) > 2 else 0.0,
        'torque_3': motor_torques[3] if len(motor_torques) > 3 else 0.0,
    }