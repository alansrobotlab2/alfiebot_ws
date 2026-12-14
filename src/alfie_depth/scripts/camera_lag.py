#!/usr/bin/env python3
"""Measure how late the camera stamps frames, relative to the joint states.

nvblox and RTAB-Map place each depth frame with the camera pose from TF at the
frame's stamp, so what matters is the camera stamp against the joint-state and
odometry stamps (all are arrival times). This reads recorded bags (the
data_recorder's: left_wide images + /alfie/robotlowstate) and cross-correlates

    image yaw rate  (phase correlation of consecutive left_wide frames / fx)
    state yaw rate  (d head_yaw/dt, minus IMU gyro z or wheel-odometry yaw rate)

over lags of +-300 ms. A positive lag: the image is stamped that much after the
state describing the same motion; stereo_decode's stamp_offset_s takes it back.

    python3 camera_lag.py "~/alfie_data/raw/*/demonstrations/*/*.mcap" out.json

2026-12-11, 218 demo bags (Nov 10-12), fits with r > 0.8: head-gyro median
+19.9 ms (IQR +13.7..+24.9, 177 bags), head alone +20.9 ms (170), head-odom
+13.7 ms (35; wheel odometry fits less well). Sign conventions: head yaw is
positive the other way from gyro z (head - gyro correlates, head + gyro not).
"""
import sys, glob, json, os
import numpy as np, cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FX = 131.5
IMG = '/alfie/stereo_camera/left_wide/image_raw/compressed'
LOW = '/alfie/robotlowstate'


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[IMG, LOW]))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    img_t, dx, low = [], [], []
    prev = None
    win = None
    while r.has_next():
        topic, data, t_rec = r.read_next()
        m = deserialize_message(data, types[topic])
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if topic == IMG:
            g = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE)
            g = np.float32(g)
            if win is None:
                win = cv2.createHanningWindow(g.shape[::-1], cv2.CV_32F)
            if prev is not None:
                (sx, sy), resp = cv2.phaseCorrelate(prev, g, win)
                img_t.append(ts); dx.append((sx, resp, ts - prev_t))
            prev, prev_t = g, ts
        else:
            low.append((ts, m.servo_state[12].current_location, m.imu.angular_velocity.z,
                        t_rec * 1e-9, m.cmd_vel.angular.z))
    return np.array(img_t), np.array(dx), np.array(low)


def analyse(bag, lags):
    it, dx, low = read(bag)
    if len(it) < 30 or len(low) < 30:
        return None
    # image yaw rate (rad/s), sign: scene moves right when the camera turns left
    w_img = -np.arctan(dx[:, 0] / FX) / dx[:, 2]
    ok = (dx[:, 1] > 0.05) & (np.abs(dx[:, 2] - 1 / 30) < 0.02)
    t_img = it - dx[:, 2] / 2           # rate belongs to the middle of the frame pair
    lt, yaw, gz, oz = low[:, 0], low[:, 1], low[:, 2], low[:, 4]
    o = np.argsort(lt); lt, yaw, gz, oz = lt[o], yaw[o], gz[o], oz[o]
    # head yaw rate, smoothed over ~60 ms
    k = 3
    yaw_s = np.convolve(yaw, np.ones(k) / k, mode='same')
    w_head = np.gradient(yaw_s, lt)
    t0, t1 = max(t_img[0], lt[0]) + 0.5, min(t_img[-1], lt[-1]) - 0.5
    grid = np.arange(t0, t1, 0.005)
    res = {}
    for name, w_state in (('head-gyro', w_head - gz), ('head', w_head), ('-gyro', -gz), ('head-odom', w_head - oz)):
        s = np.interp(grid, lt, w_state)
        moving = np.abs(s) > 0.15
        if moving.mean() < 0.05:
            continue
        cs = []
        for lag in lags:
            # image at t+lag vs state at t
            ii = np.interp(grid + lag, t_img[ok], w_img[ok])
            m = moving
            cs.append(np.corrcoef(s[m], ii[m])[0, 1])
        cs = np.array(cs)
        j = int(np.argmax(cs))
        # parabolic refinement
        if 0 < j < len(cs) - 1:
            a, b, c = cs[j - 1], cs[j], cs[j + 1]
            d = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0
        else:
            d = 0
        step = lags[1] - lags[0]
        res[name] = (lags[j] + d * step, cs[j], moving.mean(),
                     float(np.median(np.abs(s[moving]))))
    # transport delay recorder-side (bag receive - header stamp)
    res['low_rec_minus_stamp_ms'] = float(np.median(low[:, 3] - low[:, 0]) * 1e3)
    return res


if __name__ == '__main__':
    bags = sorted(glob.glob(os.path.expanduser(sys.argv[1])))
    lags = np.arange(-0.30, 0.301, 0.005)
    out = []
    for b in bags:
        try:
            r = analyse(b, lags)
        except Exception as e:
            print(os.path.basename(b), 'ERR', e, flush=True); continue
        if not r:
            continue
        line = os.path.basename(b.rstrip('/'))
        for k in ('head-gyro', 'head', '-gyro', 'head-odom'):
            if k in r:
                lag, c, frac, sp = r[k]
                line += f'  {k}: lag {lag*1e3:+6.1f} ms r={c:.2f} mov={frac:.2f} |w|={sp:.2f}'
        print(line, flush=True)
        out.append({'bag': b, **{k: v for k, v in r.items()}})
    json.dump(out, open(sys.argv[2], 'w'), default=float)
