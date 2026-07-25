#!/usr/bin/env python3
"""Stop a sentry launch before logs, disk, or memory become unsafe."""

import argparse
import os
import signal
import shutil
import sys
import time
from pathlib import Path

GIB = 1024**3
MIB = 1024**2
_STOP = False


def request_stop(_signum, _frame):
    global _STOP
    _STOP = True


def directory_size(path: Path, limit: int) -> int:
    """Return directory bytes, stopping once the configured limit is crossed."""
    total = 0
    try:
        for root, _, files in os.walk(path):
            for name in files:
                try:
                    total += (Path(root) / name).stat().st_size
                except (FileNotFoundError, PermissionError):
                    continue
                if total >= limit:
                    return total
    except (FileNotFoundError, PermissionError):
        return 0
    return total


def memory_available_bytes() -> int:
    with open('/proc/meminfo', encoding='utf-8') as meminfo:
        for line in meminfo:
            if line.startswith('MemAvailable:'):
                return int(line.split()[1]) * 1024
    raise RuntimeError('MemAvailable is missing from /proc/meminfo')


def fail(message: str) -> int:
    print(f'[resource_guard] FATAL: {message}', file=sys.stderr, flush=True)
    return 2


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('--monitor-path', required=True)
    parser.add_argument('--log-dir', required=True)
    parser.add_argument('--interval-sec', type=float, default=2.0)
    parser.add_argument('--disk-warning-gib', type=float, default=15.0)
    parser.add_argument('--disk-stop-gib', type=float, default=10.0)
    parser.add_argument('--memory-stop-mib', type=float, default=1024.0)
    parser.add_argument('--memory-low-samples', type=int, default=3)
    parser.add_argument('--log-stop-mib', type=float, default=256.0)
    parser.add_argument('--inode-stop-percent', type=float, default=5.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.interval_sec < 0.5:
        return fail('interval-sec must be at least 0.5 seconds')
    if args.disk_stop_gib < 1.0 or args.disk_warning_gib < args.disk_stop_gib:
        return fail('disk thresholds are invalid')
    if args.memory_stop_mib < 256.0 or args.memory_low_samples < 1:
        return fail('memory thresholds are invalid')
    if args.log_stop_mib < 16.0 or not 0.1 <= args.inode_stop_percent <= 50.0:
        return fail('log or inode thresholds are invalid')

    monitor_path = Path(args.monitor_path).resolve()
    log_dir = Path(args.log_dir).resolve()
    try:
        log_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        return fail(f'cannot create runtime log directory {log_dir}: {exc}')

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    disk_stop = int(args.disk_stop_gib * GIB)
    disk_warning = int(args.disk_warning_gib * GIB)
    memory_stop = int(args.memory_stop_mib * MIB)
    log_stop = int(args.log_stop_mib * MIB)
    low_memory_count = 0
    disk_warned = False

    print(
        f'[resource_guard] monitoring {monitor_path}; logs={log_dir}; '
        f'disk_stop={args.disk_stop_gib:.1f} GiB; '
        f'memory_stop={args.memory_stop_mib:.0f} MiB; '
        f'log_stop={args.log_stop_mib:.0f} MiB',
        flush=True,
    )

    while not _STOP:
        try:
            disk = shutil.disk_usage(monitor_path)
            stat = os.statvfs(monitor_path)
            inode_available = 100.0 * stat.f_favail / max(1, stat.f_files)
            available_memory = memory_available_bytes()
            logs = directory_size(log_dir, log_stop)
        except OSError as exc:
            return fail(f'resource check failed: {exc}')

        if disk.free < disk_stop:
            return fail(f'free disk is {disk.free / GIB:.2f} GiB')
        if disk.free < disk_warning and not disk_warned:
            print(
                f'[resource_guard] WARN: free disk is {disk.free / GIB:.2f} GiB',
                file=sys.stderr,
                flush=True,
            )
            disk_warned = True
        elif disk.free >= disk_warning:
            disk_warned = False

        if inode_available < args.inode_stop_percent:
            return fail(f'free inodes are {inode_available:.2f}%')
        if logs >= log_stop:
            return fail(f'runtime logs reached {logs / MIB:.1f} MiB')

        low_memory_count = low_memory_count + 1 if available_memory < memory_stop else 0
        if low_memory_count >= args.memory_low_samples:
            return fail(
                f'MemAvailable stayed below {args.memory_stop_mib:.0f} MiB '
                f'for {low_memory_count} samples'
            )
        time.sleep(args.interval_sec)

    print('[resource_guard] stopped', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
