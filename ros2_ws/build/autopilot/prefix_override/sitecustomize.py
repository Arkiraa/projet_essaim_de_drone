import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/max/Documents/drone_autonome/ros2_ws/install/autopilot'
