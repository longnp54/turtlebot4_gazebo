import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/longnp54/Documents/ROS/Projects/dsp_ekf_fusion_ws/install/dsp_ekf_fusion'
