#!/usr/bin/env python3
"""Exit successfully after a bounded wall-clock Gazebo runtime."""

import argparse
import signal
import time

_STOP = False


def stop(_signum, _frame):
    global _STOP
    _STOP = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=1200.0)
    args = parser.parse_args()
    if args.seconds <= 0:
        while not _STOP:
            time.sleep(1.0)
        return 0
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    deadline = time.monotonic() + args.seconds
    while not _STOP and time.monotonic() < deadline:
        time.sleep(min(1.0, max(0.0, deadline - time.monotonic())))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
