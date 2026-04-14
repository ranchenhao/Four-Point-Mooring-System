# 浮体平台三自由度定位控制系统仿真

一个完整的Python仿真项目，用于模拟浮体平台（长方体船体）水面三自由度定位控制系统的仿真与验证。

## 项目概述

本项目实现了船舶三自由度运动（x-纵荡、y-横荡、θ-首摇）的完整仿真系统，包括：

- **物理建模**：三自由度船舶动力学、绳索张力模型、环境扰动
- **传感器系统**：GPS、IMU、角度传感器、编码器（均添加高斯噪声）
- **状态估计**：ESKF误差状态卡尔曼滤波、角度传感器滤波
- **控制算法**：三自由度PID控制、绳索张力分配
- **可视化**：多维度仿真结果展示

## 系统架构

```
mooring_simulation/
├── main.py                  # 主仿真循环
├── config/
│   └── params.py            # 所有参数集中定义
├── dynamics/
│   ├── vessel_model.py      # 船体动力学
│   └── rope_model.py        # 绳索张力模型
├── environment/
│   ├── trajectory.py        # 目标轨迹生成
│   └── disturbance.py       # 环境扰动
├── sensors/
│   ├── gps.py
│   ├── imu.py
│   ├── angle_sensor.py
│   └── encoder.py
├── estimation/
│   ├── eskf.py              # 误差状态卡尔曼滤波
│   └── angle_filter.py      # 角度传感器滤波
├── control/
│   ├── pid_controller.py    # 三自由度PID控制
│   └── force_allocator.py   # 绳索张力分配
├── visualization/
│   └── plot_results.py      # 多图表可视化
├── utils/
│   ├── rotation.py          # 旋转矩阵工具
│   └── data_logger.py       # 数据记录
└── README.md
```

## 物理场景

### 船体参数
- 船体尺寸：25m × 10m
- 质量：10吨
- 三自由度运动：x（纵荡）、y（横荡）、θ（首摇）

### 系泊系统
- 四根系泊绳索，连接船体四角
- 锚点位置：以船体初始中心为原点，四个对角方向各偏移75m
- 锚点水深：10米
- 绳索通过变频电机驱动绞车收放

### 传感器系统
- GPS × 2：位置噪声标准差0.5m
- IMU：角速度噪声标准差0.01 rad/s
- 角度传感器 × 8：角度噪声标准差0.5°
- 绞车编码器 × 4：绳长测量噪声标准差0.02m

### 目标轨迹
- 船体中心沿边长20m正方形轨迹运动
- 朝向保持θ=0
- 恒定速度0.5 m/s
- 转弯段圆弧平滑过渡

## 技术特点

### 数学模型
- **状态方程**：刚体动力学 + 水动力 + 绳索张力
- **观测方程**：多传感器非线性测量模型
- **积分方法**：4阶Runge-Kutta

### 估计算法
- **ESKF**：误差状态卡尔曼滤波，状态量含位置/速度/姿态误差和陀螺零偏
- **角度滤波**：EMA或简单KF滤波，输出平滑角度

### 控制算法
- **PID控制**：三自由度独立PID控制器
- **张力分配**：伪逆法或QP，考虑约束条件
- **电机控制**：一阶惯性模拟电机响应延迟

### 可视化
- 轨迹对比图（真实 vs 估计 vs 目标）
- 位置误差随时间变化
- 姿态角对比
- 绳索张力变化
- 电机转矩变化
- PID控制输出

## 快速开始

### 环境要求
- Python 3.10+
- numpy
- scipy
- matplotlib

### 安装依赖
```bash
pip install numpy scipy matplotlib
```

### 运行仿真
```bash
cd mooring_simulation
python main.py
```

### 查看结果
仿真完成后，结果将保存在`results_mooring_simulation/`目录下，包括：
- 各类图表文件（PNG格式）
- CSV格式的数据文件
- 仿真统计报告

## 参数配置

所有可调参数集中在`config/params.py`文件中：

```python
# 船体物理参数
vessel_params = VesselParams()
vessel_params.length = 25.0        # 船体长度 [m]
vessel_params.width = 10.0         # 船体宽度 [m]
vessel_params.mass = 10000.0       # 船体质量 [kg]

# 绳索参数
rope_params = RopeParams()
rope_params.anchor_depth = 10.0    # 水深 [m]
rope_params.anchor_offset = 75.0   # 水平偏移 [m]

# 传感器参数
sensor_params.gps_std = 0.5         # GPS噪声 [m]
sensor_params.imu_omega_std = 0.01  # IMU角速度噪声 [rad/s]

# 控制器参数
controller_params.pid_x['kp'] = 5000.0   # PID比例增益
```

## 模块说明

### 动力学模块 (`dynamics/`)
- `vessel_model.py`：三自由度船体动力学，包含质量矩阵、阻尼系数、绳索张力
- `rope_model.py`：四根绳索的几何关系和张力计算

### 传感器模块 (`sensors/`)
- `gps.py`：双天线GPS定位解算，计算中心位置和航向
- `imu.py`：IMU角速度和加速度测量，包含零偏模型
- `angle_sensor.py`：8个角度传感器，测量绳索水平方位角和垂直俯仰角
- `encoder.py`：绳索长度编码器测量

### 估计模块 (`estimation/`)
- `eskf.py`：误差状态卡尔曼滤波，实现状态估计和零偏补偿
- `angle_filter.py`：角度传感器滤波，支持EMA、卡尔曼滤波、UKF

### 控制模块 (`control/`)
- `pid_controller.py`：三自由度PID控制器，支持前馈控制
- `force_allocator.py`：绳索张力分配，支持伪逆法和二次规划

### 工具模块 (`utils/`)
- `rotation.py`：旋转矩阵和数学工具函数
- `data_logger.py`：数据记录和格式化保存

## 扩展开发

### 添加新传感器
1. 在`sensors/`目录创建新的传感器类
2. 继承基础传感器类或从头实现
3. 在`main.py`中集成新传感器

### 修改控制算法
1. 在`control/`目录创建新的控制器类
2. 实现`update()`方法
3. 在`main.py`中替换现有控制器

### 调整轨迹
1. 修改`environment/trajectory.py`中的轨迹生成函数
2. 或者创建新的轨迹生成器

### 自定义可视化
1. 修改`visualization/plot_results.py`
2. 添加新的绘图函数
3. 在`main.py`中调用新的可视化函数

## 性能优化

### 计算效率
- 使用向量化运算替代循环
- 优化矩阵运算
- 调整仿真步长和积分器

### 内存管理
- 定期清理历史数据
- 使用生成器替代大数组
- 优化数据结构

### 实时性
- 并行化传感器模拟
- 优化滤波器计算
- 减少不必要的函数调用

## 故障排除

### 常见问题
1. **数值不稳定**：检查质量矩阵是否奇异，调整积分步长
2. **张力分配失败**：检查约束条件，调整分配算法参数
3. **滤波器发散**：调整噪声参数，增加过程噪声

### 调试技巧
1. 使用打印语句检查中间结果
2. 逐步执行仿真代码
3. 保存中间数据进行分析

## 许可证

本项目采用MIT许可证。

## 作者

开发者为系统仿真研究者，致力于船舶控制系统的建模与仿真。

## 联系方式

如有问题或建议，请通过以下方式联系：
- 邮箱：[your-email@example.com]
- 项目地址：[github-link]

## 致谢

感谢所有为该项目提供帮助和贡献的开发者。