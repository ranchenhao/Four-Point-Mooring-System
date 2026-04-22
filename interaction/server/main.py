"""
Interaction Server Main Entry Point
"""

from ..server.gateway import InteractionGateway
from config import communication_params
import sys


def main():
    """启动交互服务器"""
    print("启动交互服务器...")
    
    # 初始化网关
    gateway = InteractionGateway(communication_params.__dict__)
    
    # 启动网关
    try:
        gateway.start()
        print("交互服务器运行中，按Ctrl+C停止")
        
        # 保持运行
        while True:
            pass
            
    except KeyboardInterrupt:
        print("\n停止交互服务器...")
        gateway.stop()
        print("交互服务器已停止")
        sys.exit(0)


if __name__ == "__main__":
    main()
