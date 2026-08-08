#!/usr/bin/env python3
"""Focused tests for ROS message handling in the preview filter node."""

from pathlib import Path
import sys

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion

SCRIPT_DIRECTORY = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIRECTORY))

from robust_path_filter_node import _copy_orientation, _stamp_nanoseconds  # noqa: E402


def test_orientation_copy_normalizes_and_rejects_zero_quaternion():
    target = Quaternion()
    assert _copy_orientation(
        target, Quaternion(x=0.0, y=0.0, z=0.0, w=2.0)
    )
    assert target.w == 1.0
    assert not _copy_orientation(
        target, Quaternion(x=0.0, y=0.0, z=0.0, w=0.0)
    )


def test_stamp_conversion_uses_nanoseconds():
    assert _stamp_nanoseconds(Time(sec=7, nanosec=123)) == 7_000_000_123
