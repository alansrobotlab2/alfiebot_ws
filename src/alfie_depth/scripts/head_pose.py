#!/usr/bin/env python3
"""Hold Alfie's head at a fixed pose, for looking at depth in Foxglove.

    python3 src/alfie_depth/scripts/head_pose.py                 # 15 deg down, straight ahead
    python3 src/alfie_depth/scripts/head_pose.py --pitch 25 --yaw -20 --duration 60   # 20 deg to his left

Pitch is positive DOWN, yaw positive to Alfie's RIGHT (head_pitch_joint and
head_yaw_joint conventions; the joint states read the same as the servos).
Checked 2026-12-16: --yaw 40 put the camera's axis toward base_footprint -y
in TF, and the doorway ahead moved to the left of the image.
Publishes on the command_mux head input `--source` (default agent, priority 30:
above idle's wandering, below nav, GR00T and VR, so those still take over).
Hold lasts until Ctrl+C or --duration; on exit idle gets the head back after the
mux's 0.5 s timeout.
"""
import argparse
import math
import time

import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from alfie_msgs.msg import HeadCmd, RobotLowState, ServoCmd

SPEED, ACCEL, TORQUE = 1.0, 3.0, 500.0     # same gentle profile ab_trial.py uses
HEAD = slice(12, 15)                       # RobotLowState.servo_state: yaw, pitch, roll


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pitch', type=float, default=15.0, help='degrees, + = down (default 15)')
    ap.add_argument('--yaw', type=float, default=0.0, help='degrees, + = right (default 0)')
    ap.add_argument('--roll', type=float, default=0.0, help='degrees (default 0)')
    ap.add_argument('--duration', type=float, default=0.0, help='seconds; 0 = until Ctrl+C')
    ap.add_argument('--source', default='agent', help='command_mux head source (default agent)')
    args = ap.parse_args()

    target = [math.radians(args.yaw), math.radians(args.pitch), math.radians(args.roll)]
    rclpy.init()
    node = rclpy.create_node('head_pose')
    be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST, depth=10)
    pub = node.create_publisher(HeadCmd, f'/alfie/cmd/head/{args.source}', be)
    pose = [None]
    node.create_subscription(
        RobotLowState, '/alfie/robotlowstate',
        lambda m: pose.__setitem__(0, [s.current_location for s in m.servo_state[HEAD]]), be)

    def servo(t):
        s = ServoCmd()
        s.enabled = True
        s.target_location = float(t)
        s.target_speed, s.target_acceleration, s.target_torque = SPEED, ACCEL, TORQUE
        return s

    # Assign, never append: servos is a fixed ServoCmd[3] that already holds three
    # torque-off defaults, and only the first three are sent.
    cmd = HeadCmd()
    cmd.servos = [servo(t) for t in target]

    print(f'holding head yaw {args.yaw:+.1f} pitch {args.pitch:+.1f} roll {args.roll:+.1f} deg '
          f'on /alfie/cmd/head/{args.source}; Ctrl+C to release', flush=True)
    t0 = last = time.monotonic()
    try:
        while not args.duration or time.monotonic() - t0 < args.duration:
            pub.publish(cmd)                       # 20 Hz, well inside the 0.5 s timeout
            rclpy.spin_once(node, timeout_sec=0.05)
            if pose[0] is not None and time.monotonic() - last > 2.0:
                last = time.monotonic()
                y, p, r = (math.degrees(v) for v in pose[0])
                print(f'  head now yaw {y:+.1f} pitch {p:+.1f} roll {r:+.1f} deg', flush=True)
    except KeyboardInterrupt:
        pass
    print('released', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
