# Windows/WSL 环境使用指南

本指南专门针对在Windows系统上使用WSL运行海洋船舶3-DOF定位控制系统。

## 系统要求

- Windows 10/11
- WSL2 (推荐版本 2.0.0+)
- Ubuntu 20.04/22.04
- Python 3.8+
- 现代浏览器 (Chrome/Edge/Firefox)

## 快速启动

### 方法1: 一键启动 (推荐)

1. 在文件资源管理器中导航到项目目录
2. 双击 `scripts\quick_start.bat`
3. 等待服务启动，浏览器会自动打开

### 方法2: 命令行启动

```cmd
cd C:\path\to\supply_platform
scripts\start_server.bat
```

### 方法3: WSL中启动

```bash
cd /home/ubuntu/Documents/supply_platform
bash scripts/start_server.sh
```

## 服务端口说明

系统使用以下端口：

| 端口 | 服务 | 用途 |
|------|------|------|
| 8000 | HTTP | Web UI界面 |
| 8765 | WebSocket | 实时通信 |
| 10502 | ModbusTCP | 仿真服务 |

## 访问方式

### 在Windows浏览器中访问

**主要方式 (推荐):**
```
http://localhost:8000
```

**备用方式 (如果localhost不可用):**
```bash
# 获取WSL IP地址
wsl hostname -I

# 然后访问 (假设IP为172.18.252.184)
http://172.18.252.184:8000
```

### WebSocket连接

系统会自动检测最佳连接地址，支持：

- `ws://localhost:8765` (本地连接)
- `ws://<WSL_IP>:8765` (IP地址连接)

## 常见问题

### 1. 浏览器显示"未连接"

**可能原因:**
- 服务未完全启动
- WSL2 localhost转发问题
- 防火墙阻止

**解决方法:**
```cmd
# 运行诊断工具
scripts\diagnose_network.bat
```

### 2. 服务启动后无法访问

**检查步骤:**

1. **验证服务运行:**
   ```cmd
   # 检查端口占用
   netstat -ano | findstr ":8000"
   netstat -ano | findstr ":8765"
   ```

2. **重启WSL:**
   ```cmd
   wsl --shutdown
   # 然后重新启动WSL并运行启动脚本
   ```

3. **检查WSL网络:**
   ```bash
   # 在WSL中运行
   hostname -I
   curl http://localhost:8000
   ```

### 3. 端口已被占用

**解决方法:**

```cmd
# 停止现有服务
scripts\stop_server.bat

# 手动终止占用端口的进程
netstat -ano | findstr ":8000"
taskkill /PID <进程ID> /F
```

### 4. WSL2 localhost转发问题

**症状:**
- WSL内服务正常，Windows无法访问
- 诊断显示端口监听但无法连接

**解决方法:**

1. **检查WSL配置:**
   在Windows中创建或编辑 `%USERPROFILE%\.wslconfig`:
   ```ini
   [wsl2]
   localhostForwarding=true
   ```

2. **重启WSL:**
   ```cmd
   wsl --shutdown
   ```

3. **防火墙设置:**
   - Windows防火墙允许WSL端口
   - 或临时关闭防火墙测试

## 网络诊断工具

### Windows诊断

```cmd
scripts\diagnose_network.bat
```

输出包括:
- WSL环境检查
- 端口占用状态
- 服务连接测试
- 综合问题诊断

### WSL内部诊断

```bash
bash scripts/diagnose_network.sh
```

输出包括:
- WSL网络接口状态
- 进程运行状态
- 内部连接测试
- 日志文件检查

## 高级配置

### 修改端口

编辑 `config/communication_params.py`:

```python
class CommunicationParams:
    def __init__(self):
        self.websocket_host = '0.0.0.0'
        self.websocket_port = 8765      # 修改WebSocket端口
        self.modbus_host = 'localhost'
        self.modbus_port = 10502          # 修改Modbus端口
```

### 跨网络访问

如需从其他设备访问：

1. **修改绑定地址:**
   ```python
   # config/communication_params.py
   self.websocket_host = '0.0.0.0'  # 已经是默认值
   ```

2. **配置Windows防火墙:**
   - 允许端口8000, 8765, 502的入站连接
   - 或添加防火墙规则

3. **使用WSL IP访问:**
   ```bash
   # 获取WSL IP
   hostname -I
   # 从其他设备访问 http://<WSL_IP>:8000
   ```

## 性能优化

### 减少WSL启动时间

1. **保持WSL运行:** 避免频繁关闭WSL
2. **使用WSL2:** 相比WSL1有更好性能
3. **调整资源分配:**
   ```ini
   # %USERPROFILE%\.wslconfig
   [wsl2]
   memory=4GB
   processors=2
   swap=2GB
   ```

### 优化浏览器性能

- 使用Chrome或Edge (推荐)
- 关闭不必要的浏览器扩展
- 使用硬件加速

## 开发调试

### 查看日志

**服务日志:**
```bash
# 在WSL中查看服务输出
# 服务日志会直接显示在启动终端中
```

**数据库日志:**
```bash
# SQLite数据库位置
ls -lh data/supply_platform.db
```

### 调试模式

**启动详细日志:**

修改 `scripts/start_server.sh`:
```bash
# 添加调试标志
export PYTHONUNBUFFERED=1
export DEBUG=1
```

**浏览器开发者工具:**
- F12 打开开发者工具
- 查看 Console 标签页的WebSocket连接日志
- 查看 Network 标签页的请求状态

## 故障恢复

### 完全重置

如果遇到严重问题，执行完全重置：

```cmd
# 1. 停止所有服务
scripts\stop_server.bat

# 2. 重启WSL
wsl --shutdown

# 3. 清理临时文件 (在WSL中)
cd /home/ubuntu/Documents/supply_platform
rm -rf data/*.db
mkdir -p data

# 4. 重新启动
scripts\start_server.bat
```

### 服务崩溃自动恢复

启动脚本已经包含自动恢复功能：
- 每5秒检查服务状态
- 发现崩溃自动重启
- 无需手动干预

## 文件路径映射

### Windows到WSL路径

```
Windows路径: C:\Users\YourName\Documents\supply_platform
WSL路径:    /mnt/c/Users/YourName/Documents/supply_platform
项目路径:   /home/ubuntu/Documents/supply_platform
```

### 推荐的项目位置

为了避免路径问题，建议将项目放在用户主目录:

```
Windows: C:\Users\YourName\Documents\supply_platform
WSL:     /home/ubuntu/Documents/supply_platform
```

## 更新和维护

### 更新系统依赖

```bash
# 更新Python包
pip install --upgrade numpy scipy matplotlib websockets pymodbus flask

# 更新系统包
sudo apt update
sudo apt upgrade
```

### 备份数据

```bash
# 备份数据库
cp data/supply_platform.db data/supply_platform_backup.db

# 备份配置
cp -r config/ config_backup/
```

## 技术支持

如果遇到本指南未涵盖的问题：

1. 运行诊断工具收集信息
2. 检查浏览器控制台错误
3. 查看服务终端日志
4. 提交Issue并附上诊断结果

## 附加资源

- [主README.md](../README.md) - 项目总体说明
- [AGENTS.md](../AGENTS.md) - 开发者指南
- [interaction/client/README.md](../interaction/client/README.md) - Web UI详细说明