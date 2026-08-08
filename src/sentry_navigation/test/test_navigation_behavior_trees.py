#!/usr/bin/env python3
"""Structural safety checks for the navigation behavior trees."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


BEHAVIOR_TREE_DIRECTORY = Path(__file__).resolve().parents[1] / "behavior_trees"
NAV2_PARAMS = Path(__file__).resolve().parents[1] / "config" / "nav2" / "params.yaml"


class NavigationBehaviorTreesTest(unittest.TestCase):
    def _assert_smoothing_pipeline(self, filename, planner_tag):
        root = ET.parse(BEHAVIOR_TREE_DIRECTORY / filename).getroot()
        planners = root.findall(".//{}".format(planner_tag))
        smoothers = root.findall(".//SmoothPath")
        followers = root.findall(".//FollowPath")

        self.assertEqual(len(planners), 1)
        self.assertEqual(planners[0].attrib["path"], "{raw_path}")
        self.assertEqual(len(smoothers), 1)
        self.assertEqual(smoothers[0].attrib["unsmoothed_path"], "{raw_path}")
        self.assertEqual(smoothers[0].attrib["smoothed_path"], "{path}")
        self.assertEqual(smoothers[0].attrib["smoother_id"], "simple_smoother")
        self.assertEqual(smoothers[0].attrib["check_for_collisions"], "true")
        self.assertLessEqual(
            float(smoothers[0].attrib["max_smoothing_duration"]), 0.15
        )
        self.assertEqual(len(followers), 1)
        self.assertEqual(followers[0].attrib["path"], "{path}")

    def test_navigate_to_pose_executes_smoothed_path(self):
        self._assert_smoothing_pipeline(
            "navigate_to_pose_with_smoothing.xml", "ComputePathToPose"
        )

    def test_navigate_through_poses_executes_smoothed_path(self):
        self._assert_smoothing_pipeline(
            "navigate_through_poses_with_smoothing.xml",
            "ComputePathThroughPoses",
        )

    def test_behavior_tree_paths_are_rewritable_launch_parameters(self):
        parameters = yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))
        navigator_parameters = parameters["bt_navigator"]["ros__parameters"]

        self.assertIn("default_nav_to_pose_bt_xml", navigator_parameters)
        self.assertIn("default_nav_through_poses_bt_xml", navigator_parameters)


if __name__ == "__main__":
    unittest.main()
