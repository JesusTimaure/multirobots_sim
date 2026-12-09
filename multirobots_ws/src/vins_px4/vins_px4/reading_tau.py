#!/usr/bin/env python3
import numpy as np
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG_PATH = '/home/multirobots/multirobots_ws/tau_calibration_x'
TOPIC = '/px4_1/fmu/out/vehicle_local_position'
STEP_VALUE = 1.0
T_STEP_NS = 44040000000  # <-- paste the nanosecond value from the script's "STEP FIRED at t=..." log line here

# Logging tau results for vy (mean 0.6353 s)
#T_STEP_NS = 39440000000  tau = 0.6420 s
#T_STEP_NS = 41020000000  tau = 0.6360 s
#T_STEP_NS = 33660000000  tau = 0.6280 s

# Logging tau results for vx
#T_STEP_NS = 43220000000 tau = 0.6480
def main():
    reader = SequentialReader()
    reader.open(StorageOptions(uri=BAG_PATH, storage_id='sqlite3'), ConverterOptions('', ''))
    msg_type = get_message('px4_msgs/msg/VehicleLocalPosition')

    times, vxs = [], []
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic != TOPIC:
            continue
        msg = deserialize_message(data, msg_type)
        times.append(t)
        vxs.append(msg.vx)

    times_arr = np.array(times)
    vxs_arr = np.array(vxs)

    assert T_STEP_NS is not None, "Paste the STEP FIRED timestamp from the script's console output first."

    after_step = times_arr >= T_STEP_NS
    target = 0.632 * STEP_VALUE
    cross_idx = np.argmax(vxs_arr[after_step] >= target)
    t_63 = times_arr[after_step][cross_idx]

    tau = (t_63 - T_STEP_NS) / 1e9
    print(f"tau = {tau:.4f} s")


if __name__ == '__main__':
    main()

