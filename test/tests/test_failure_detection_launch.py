"""launch_testing for mcl_3dl failure detection test."""

from typing import Tuple
import unittest

from launch import LaunchDescription
from launch.launch_description_entity import LaunchDescriptionEntity
from launch_ros.actions import Node
import launch_testing
from launch_testing.actions import ReadyToTest
import launch_testing.markers
from launch_testing.proc_info_handler import ActiveProcInfoHandler
import pytest


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> Tuple[LaunchDescription, dict[str, LaunchDescriptionEntity]]:
    mcl_3dl_node = Node(
        package='mcl_3dl',
        executable='mcl_3dl_exec',
        name='mcl_3dl',
        output='screen',
        parameters=[{
            'likelihood.match_dist_min': 0.3,
            'likelihood.match_dist_flat': 0.05,
            'likelihood.clip_near': 0.0,
            'beam.clip_near': 0.0,
            'lpf_step': 0.0,
            'num_particles': 64,
            'use_mrf_failure_detector': True,
            'mrf_failure_detector.clip_near': 0.0,
            # As narrow as the residuals of the scan points on the map are.
            'mrf_failure_detector.normal_distribution_var': 0.0025,
        }],
    )

    stf_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='stf_base_link',
        arguments=['--x', '1', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'odom', '--child-frame-id', 'base_link'],
    )

    gtest_node = Node(
        package='mcl_3dl',
        executable='ros2_test_failure_detection',
        name='ros2_test_failure_detection',
        output='screen',
    )

    return LaunchDescription([
        mcl_3dl_node,
        stf_base_link,
        gtest_node,
        ReadyToTest(),
    ]), {'gtest_node': gtest_node}


class TestFailureDetection(unittest.TestCase):
    def test_gtest_pass(
        self, proc_info: ActiveProcInfoHandler, gtest_node: Node
    ) -> None:
        proc_info.assertWaitForShutdown(process=gtest_node, timeout=90.0)
        self.assertEqual(proc_info[gtest_node].returncode, 0)
