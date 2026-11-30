import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/broov/work_spaces/gazebo_ws/install/gazebo_task'
