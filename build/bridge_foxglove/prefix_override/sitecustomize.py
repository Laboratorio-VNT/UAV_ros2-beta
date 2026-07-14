import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/ignacio/Workspace/UAV_lab/Code/ros2_fox/install/bridge_foxglove'
