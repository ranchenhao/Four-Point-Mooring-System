"""
数据库参数配置
"""


class DatabaseParams:
    """数据库参数"""
    def __init__(self):
        # SQLite参数
        self.db_path = 'data/supply_platform.db'
        self.max_file_size = 100  # MB
        
        # 数据表定义
        self.tables = {
            'sensor_data': {
                'columns': [
                    ('timestamp', 'REAL'),
                    ('gps_x', 'REAL'),
                    ('gps_y', 'REAL'),
                    ('gps_theta', 'REAL'),
                    ('imu_accel_x', 'REAL'),
                    ('imu_accel_y', 'REAL'),
                    ('imu_omega', 'REAL'),
                    ('angles', 'TEXT'),  # JSON格式存储
                    ('rope_lengths', 'TEXT')  # JSON格式存储
                ]
            },
            'control_output': {
                'columns': [
                    ('timestamp', 'REAL'),
                    ('motor_torques', 'TEXT'),  # JSON格式存储
                    ('estimated_state', 'TEXT'),  # JSON格式存储
                    ('rope_tensions', 'TEXT')  # JSON格式存储
                ]
            }
        }
        
        # 数据保留策略
        self.retention_days = 30
        self.backup_interval = 86400  # 秒（24小时）


database_params = DatabaseParams()
