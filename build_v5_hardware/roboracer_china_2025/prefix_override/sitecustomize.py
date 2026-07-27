import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/jetson/slash_ws/.worktrees/mapless-rh-v5-hardware-a5e24be/install_v5_hardware/roboracer_china_2025'
