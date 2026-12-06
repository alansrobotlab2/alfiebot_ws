#!/usr/bin/env python3
"""
Run the depth pipeline and start it again whenever it ends on its own.

    ros2 run alfie_depth depth [launch args, e.g. rate_hz:=5.0]

depth.launch.py shuts itself down when its component container dies (a crash
costs the nvblox map, not the pipeline); this restarts it after RESTART_S.
Ctrl+C (or SIGTERM) stops it for good. Restarts back off if it keeps dying
straight away.
"""
import signal
import subprocess
import sys
import time

RESTART_S = 5.0
QUICK_S = 60.0          # a run shorter than this counts as failing to start
MAX_BACKOFF_S = 120.0


def main():
    stop = {'now': False}
    child = {'p': None}

    def on_signal(signum, frame):
        stop['now'] = True
        if child['p'] is not None and child['p'].poll() is None:
            child['p'].send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    cmd = ['ros2', 'launch', 'alfie_depth', 'depth.launch.py'] + sys.argv[1:]
    delay, runs = RESTART_S, 0
    while not stop['now']:
        runs += 1
        started = time.monotonic()
        print(f'[depth] start #{runs}: {" ".join(cmd)}', flush=True)
        child['p'] = subprocess.Popen(cmd)
        code = child['p'].wait()
        ran = time.monotonic() - started
        if stop['now']:
            break
        delay = RESTART_S if ran > QUICK_S else min(delay * 2, MAX_BACKOFF_S)
        print(f'[depth] launch ended (code {code}) after {ran:.0f} s; '
              f'restarting in {delay:.0f} s', flush=True)
        end = time.monotonic() + delay
        while not stop['now'] and time.monotonic() < end:
            time.sleep(0.2)
    print('[depth] stopped', flush=True)


if __name__ == '__main__':
    main()
