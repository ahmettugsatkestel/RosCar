import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/owner/ros2_workspaces/testing_ws/install/view_robot_pkg'
