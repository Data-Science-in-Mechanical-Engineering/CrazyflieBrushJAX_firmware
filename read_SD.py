# -*- coding: utf-8 -*-
"""
Helper to decode binary logged sensor data from crazyflie2 with uSD-Card-Deck
"""
import argparse
from zlib import crc32
import struct
import numpy as np
from scipy.spatial.transform import Rotation as R

# extract null-terminated string
def _get_name(data, idx):
    endIdx = idx
    while data[endIdx] != 0:
        endIdx = endIdx + 1
    return data[idx:endIdx].decode("utf-8"), endIdx + 1

def decode(filename):
    # read file as binary
    with open(filename, 'rb') as f:
        data = f.read()

    # check magic header
    if data[0] != 0xBC:
        print("Unsupported format!")
        return

    # check CRC
    crc = crc32(data[0:-4])
    expected_crc, = struct.unpack('I', data[-4:])
    if crc != expected_crc:
        print("WARNING: CRC does not match!")

    # check version
    version, num_event_types = struct.unpack('HH', data[1:5])
    if version != 1 and version != 2:
        print("Unsupported version!", version)
        return

    result = dict()
    event_by_id = dict()

    # read header with data types
    idx = 5
    for _ in range(num_event_types):
        event_id, = struct.unpack('H', data[idx:idx+2])
        idx += 2
        event_name, idx = _get_name(data, idx)
        result[event_name] = dict()
        result[event_name]["timestamp"] = []
        num_variables, = struct.unpack('H', data[idx:idx+2])
        idx += 2
        fmtStr = "<"
        variables = []
        for _ in range(num_variables):
            var_name_and_type, idx = _get_name(data, idx)
            var_name = var_name_and_type[0:-3]
            var_type = var_name_and_type[-2]
            result[event_name][var_name] = []
            fmtStr += var_type
            variables.append(var_name)
        event_by_id[event_id] = {
            'name': event_name,
            'fmtStr': fmtStr,
            'numBytes': struct.calcsize(fmtStr),
            'variables': variables,
            }

    while idx < len(data) - 4:
        if version == 1:
            event_id, timestamp, = struct.unpack('<HI', data[idx:idx+6])
            idx += 6
        elif version == 2:
            event_id, timestamp, = struct.unpack('<HQ', data[idx:idx+10])
            timestamp = timestamp / 1000.0
            idx += 10
        event = event_by_id[event_id]
        fmtStr = event['fmtStr']
        eventData = struct.unpack(fmtStr, data[idx:idx+event['numBytes']])
        idx += event['numBytes']
        for v,d in zip(event['variables'], eventData):
            result[event['name']][v].append(d)
        result[event['name']]["timestamp"].append(timestamp)

    # remove keys that had no data
    for event_name in list(result.keys()):
        if len(result[event_name]['timestamp']) == 0:
            del result[event_name]

    # convert to numpy arrays
    for event_name in result.keys():
        for var_name in result[event_name]:
            result[event_name][var_name] = np.array(result[event_name][var_name])

    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("filename")
    args = parser.parse_args()
    print(args)
    data = decode(args.filename)
   
    import matplotlib.pyplot as plt
<<<<<<< HEAD
    # Extract data and normalize
    t = data['fixedFrequency']['timestamp']
    t = t - t[0]  # Start from 0

    pwm_m1 = data['fixedFrequency']['stabilizer.pwm_m1']
    acc_z = data['fixedFrequency']['acc.z']

    # Normalize both signals to range [0, 1]
    pwm_m1_norm = (pwm_m1 - pwm_m1.min()) / (pwm_m1.max() - pwm_m1.min())
    acc_z_norm = (acc_z - acc_z.min()) / (acc_z.max() - acc_z.min())

    # Create plot
    plt.figure(figsize=(12, 6))
    plt.plot(t, pwm_m1_norm, label='PWM M1 (normalized)', alpha=0.7)
    plt.plot(t, acc_z_norm, label='Acc Z (normalized)', alpha=0.7)
    plt.xlabel('Time [ms]')
    plt.ylabel('Normalized Value')
    plt.title('Normalized PWM M1 and Acceleration Z')
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.show()


    # fig, axs = plt.subplots(5, 1, figsize=(12, 10), sharex=True)
    # # Shift timestamp so it starts at 0
    # t = data['fixedFrequency']['timestamp']
    # t = t - t[0]
    # # Only use data from t >= 2500
    # mask = t >= 2500
    # t_plot = t[mask]

    # # First row: x, y, z
    # axs[0].plot(t_plot, data['fixedFrequency']['stateEstimate.x'][mask], label='x')
    # axs[0].plot(t_plot, data['fixedFrequency']['stateEstimate.y'][mask], label='y')
    # axs[0].plot(t_plot, data['fixedFrequency']['stateEstimate.z'][mask], label='z')
    # axs[0].set_ylabel('Position [m]')
    # axs[0].legend()
    # axs[0].set_title('Position')

    # # Second row: vx, vy, vz
    # axs[1].plot(t_plot, data['fixedFrequency']['stateEstimate.vx'][mask], label='vx')
    # axs[1].plot(t_plot, data['fixedFrequency']['stateEstimate.vy'][mask], label='vy')
    # axs[1].plot(t_plot, data['fixedFrequency']['stateEstimate.vz'][mask], label='vz')
    # axs[1].set_ylabel('Velocity [m/s]')
    # axs[1].legend()
    # axs[1].set_title('Velocity')
    
    # # Third row: gyro.x
    # axs[2].plot(t_plot, data['fixedFrequency']['gyro.x'][mask], label='gyro.x')
    # axs[2].plot(t_plot, data['fixedFrequency']['gyro.y'][mask], label='gyro.y')
    # axs[2].plot(t_plot, data['fixedFrequency']['gyro.z'][mask], label='gyro.z')
    # axs[2].set_ylabel('Gyro X [deg/s]')
    # axs[2].legend()
    # axs[2].set_title('Gyro X')

    # # Fourth row: yaw, roll, pitch from quaternion

    # qw = data['fixedFrequency']['stateEstimate.qw'][mask]
    # qx = data['fixedFrequency']['stateEstimate.qx'][mask]
    # qy = data['fixedFrequency']['stateEstimate.qy'][mask]
    # qz = data['fixedFrequency']['stateEstimate.qz'][mask]

    # quats = np.stack([qx, qy, qz, qw], axis=1)
    # r = R.from_quat(quats)
    # yaw, pitch, roll = r.as_euler('zyx', degrees=True).T

    # axs[3].plot(t_plot, yaw, label='yaw')
    # axs[3].plot(t_plot, roll, label='roll')
    # axs[3].plot(t_plot, pitch, label='pitch')
    # axs[3].set_ylabel('Angle [deg]')
    # axs[3].legend()
    # axs[3].set_title('Yaw, Roll, Pitch')

    # # Third row: PWM motors
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m1'][mask], label='pwm_m1')
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m2'][mask], label='pwm_m2')
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m3'][mask], label='pwm_m3')
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m4'][mask], label='pwm_m4')
    # axs[4].set_ylabel('PWM')
    # axs[4].set_xlabel('Time [ms]')
    # axs[4].legend()
    # axs[4].set_title('PWM Motors')

=======


    def normalize(x):
        return (x - x.min()) / (x.max() - x.min()) if x.max() != x.min() else x - x.min()

    # Use fixedFrequency timestamps (shifted to start at 0)
    t_fixed = data['fixedFrequency']['timestamp']
    t_fixed = t_fixed - t_fixed[0]
    mask = t_fixed >= 0 # 3450
    t_fixed = t_fixed[mask]
    data['fixedFrequency']['stabilizer.pwm_m4'] = data['fixedFrequency']['stabilizer.pwm_m4'][mask]
    data['fixedFrequency']['acc.z'] = data['fixedFrequency']['acc.z'][mask]

    # Normalize both signals
    # pwm_norm = normalize(data['fixedFrequency']['stabilizer.pwm_m4'])
    # acc_norm = normalize(data['fixedFrequency']['acc.z'])
    
    # pwm_norm -= pwm_norm[0]
    # acc_norm -= acc_norm[0]

    pwm_norm = data['fixedFrequency']['stabilizer.pwm_m4']
    acc_norm = data['fixedFrequency']['acc.z']

    plt.figure(figsize=(10, 6))
    plt.plot(t_fixed, pwm_norm, label='stabilizer.pwm_m1 (normalized)')
    plt.plot(t_fixed, acc_norm, label='acc.z (normalized)')
    plt.xlabel("Time")
    plt.ylabel("Normalized value")
    plt.legend()
    plt.title("stabilizer.pwm_m1 and acc.z")
    plt.show()

    # fig, axs = plt.subplots(5, 1, figsize=(12, 10), sharex=True)
    # # Shift timestamp so it starts at 0
    # t = data['fixedFrequency']['timestamp']
    # t = t - t[0]
    # # Only use data from t >= 2500
    # mask = t >= 2500
    # t_plot = t[mask]

    # # First row: x, y, z
    # axs[0].plot(t_plot, data['fixedFrequency']['stateEstimate.x'][mask], label='x')
    # axs[0].plot(t_plot, data['fixedFrequency']['stateEstimate.y'][mask], label='y')
    # axs[0].plot(t_plot, data['fixedFrequency']['stateEstimate.z'][mask], label='z')
    # axs[0].set_ylabel('Position [m]')
    # axs[0].legend()
    # axs[0].set_title('Position')

    # # Second row: vx, vy, vz
    # axs[1].plot(t_plot, data['fixedFrequency']['stateEstimate.vx'][mask], label='vx')
    # axs[1].plot(t_plot, data['fixedFrequency']['stateEstimate.vy'][mask], label='vy')
    # axs[1].plot(t_plot, data['fixedFrequency']['stateEstimate.vz'][mask], label='vz')
    # axs[1].set_ylabel('Velocity [m/s]')
    # axs[1].legend()
    # axs[1].set_title('Velocity')
    
    # # Third row: gyro.x
    # axs[2].plot(t_plot, data['fixedFrequency']['gyro.x'][mask], label='gyro.x')
    # axs[2].plot(t_plot, data['fixedFrequency']['gyro.y'][mask], label='gyro.y')
    # axs[2].plot(t_plot, data['fixedFrequency']['gyro.z'][mask], label='gyro.z')
    # axs[2].set_ylabel('Gyro X [deg/s]')
    # axs[2].legend()
    # axs[2].set_title('Gyro X')

    # # Fourth row: yaw, roll, pitch from quaternion

    # qw = data['fixedFrequency']['stateEstimate.qw'][mask]
    # qx = data['fixedFrequency']['stateEstimate.qx'][mask]
    # qy = data['fixedFrequency']['stateEstimate.qy'][mask]
    # qz = data['fixedFrequency']['stateEstimate.qz'][mask]

    # quats = np.stack([qx, qy, qz, qw], axis=1)
    # r = R.from_quat(quats)
    # yaw, pitch, roll = r.as_euler('zyx', degrees=True).T

    # axs[3].plot(t_plot, yaw, label='yaw')
    # axs[3].plot(t_plot, roll, label='roll')
    # axs[3].plot(t_plot, pitch, label='pitch')
    # axs[3].set_ylabel('Angle [deg]')
    # axs[3].legend()
    # axs[3].set_title('Yaw, Roll, Pitch')

    # # Third row: PWM motors
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m1'][mask], label='pwm_m1')
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m4'][mask], label='pwm_m4')
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m4'][mask], label='pwm_m4')
    # axs[4].plot(t_plot, data['fixedFrequency']['stabilizer.pwm_m4'][mask], label='pwm_m4')
    # axs[4].set_ylabel('PWM')
    # axs[4].set_xlabel('Time [ms]')
    # axs[4].legend()
    # axs[4].set_title('PWM Motors')

>>>>>>> b8da878499e35ad78f6d676116ef693dac748af0
    # plt.tight_layout()
    # plt.show()