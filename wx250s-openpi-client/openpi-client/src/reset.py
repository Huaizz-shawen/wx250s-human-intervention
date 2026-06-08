#!/usr/bin/env python3
import time
import numpy as np

from wx250s_ros2_client import WX250sRos2Client   # 就是你贴的那个类所在的模块名

r = WX250sRos2Client()
r.connect()
r.reset_to_home()
time.sleep(1)
r.go_to_sleep()


# a = np.zeros(7)
# a[0] = 0.01  # dx = +10mm
# a[1] = 0.01  # dx = +10mm
# a[2] = 0.03  # dx = +10mm

# a[6] = 1.0    # open gripper
# custom_guess, ok = r.execute_action(a)
r.disconnect()
