import unittest

import time

import launch
import launch_ros.actions
import launch_testing
import pytest

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from mako_safety_msgs.msg import RiskScore

from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from rclpy.duration import Duration

from std_msgs.msg import String

@pytest.mark.launch_test
def generate_test_description():
    monitor = launch_ros.actions.Node(
        package='mako_safety_core',
        executable='geometric_safety_monitor_node',
        name='geometric_safety_monitor_test',
        output='screen',
    )

    return launch.LaunchDescription([
        monitor,
        launch_testing.actions.ReadyToTest(),
    ])

class TestGeometricSafetyMonitor(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('geometric_safety_test_client')
        self.tf_broadcaster = StaticTransformBroadcaster(self.node)

        self.pose_publisher = self.node.create_publisher(
            PoseStamped,
            '/perception/tool_pose',
            10
        )

        self.received_risk_scores = []

        self.risk_subscription = self.node.create_subscription(
            RiskScore,
            '/safety/geometric_risk_score',
            self.received_risk_scores.append,
            10
        )

        self.received_tracking_states = []

        tracking_qos = QoSProfile(depth=10)
        tracking_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        tracking_qos.reliability = ReliabilityPolicy.RELIABLE

        self.tracking_subscription = self.node.create_subscription(
            String,
            '/safety/geometric_tracking_status',
            self.received_tracking_states.append,
            tracking_qos
        )

    def tearDown(self):
        self.node.destroy_node()

    def test_pose_transformed_from_camera_frame(self):
        transform = TransformStamped()

        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = 'mako_base'
        transform.child_frame_id = 'test_camera_frame'

        transform.transform.translation.x = 0.1
        transform.transform.translation.y = 0.0
        transform.transform.translation.z = 0.0

        # Identity rotation: no change in orientation.
        transform.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(transform)
        pose = PoseStamped()
        pose.header.frame_id = 'test_camera_frame'
        pose.header.stamp = self.node.get_clock().now().to_msg()

        pose.pose.position.x = 0.4
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        published_timestamps = set()
        deadline = time.monotonic() + 5.0
        matching_result = None

        while time.monotonic() < deadline and matching_result is None:
            # Refresh the timestamp so the monitor considers the pose current.
            pose.header.stamp = self.node.get_clock().now().to_msg()
            published_timestamps.add(
                (pose.header.stamp.sec, pose.header.stamp.nanosec)
            )

            self.pose_publisher.publish(pose)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            for score in self.received_risk_scores:
                timestamp = (
                    score.header.stamp.sec,
                    score.header.stamp.nanosec
                )

                if timestamp in published_timestamps:
                    matching_result = score
                    break
        self.assertIsNotNone(
            matching_result,
            'No RiskScore matched a pose published by this test.'
        )

        result = matching_result

        self.assertEqual(result.header.frame_id, 'mako_base')
        self.assertEqual(result.safety_state, 'NOMINAL')
        self.assertAlmostEqual(result.deviation_mm, 0.0, places=3)

    def test_valid_pose_produces_nominal_risk(self):
        pose = PoseStamped()
        pose.header.frame_id = 'mako_base'
        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        deadline = self.node.get_clock().now().nanoseconds + int(5e9)

        while (
            self.node.get_clock().now().nanoseconds < deadline
            and not self.received_risk_scores
        ):
            pose.header.stamp = self.node.get_clock().now().to_msg()
            self.pose_publisher.publish(pose)
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertTrue(
            self.received_risk_scores,
            'No RiskScore received within 5 seconds.'
        )

        result = self.received_risk_scores[-1]

        self.assertEqual(result.safety_state, 'NOMINAL')
        self.assertAlmostEqual(result.deviation_mm, 0.0, places=3)

    def test_tracking_loss_and_recovery(self):
        def wait_for_state(expected_state, timeout_sec=5.0, start_index=0):
            deadline = time.monotonic() + timeout_sec

            while time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.1)

                if any(
                    msg.data == expected_state
                    for msg in self.received_tracking_states[start_index:]
                ):
                    return True

            return False

        pose = PoseStamped()
        pose.header.frame_id = 'mako_base'
        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        # Wait for ROS 2 discovery before publishing.
        deadline = time.monotonic() + 5.0

        while (
            (
                self.pose_publisher.get_subscription_count() == 0
                or self.node.count_publishers(
                    '/safety/geometric_tracking_status'
                ) == 0
            )
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertGreater(
            self.pose_publisher.get_subscription_count(),
            0,
            'Monitor did not subscribe to tool poses.'
        )

        # The monitor is shared across tests. Allow any previous
        # valid pose to time out before beginning this sequence.
        self.assertTrue(
            wait_for_state('STALE'),
            'Tracking did not reach STALE before the test began.'
        )
        # Record the starting point for this test's transitions.
        initial_state_index = len(self.received_tracking_states)
        # First valid pose: WAITING -> ACTIVE.
        pose.header.stamp = self.node.get_clock().now().to_msg()
        self.pose_publisher.publish(pose)

        self.assertTrue(
            wait_for_state('ACTIVE', start_index=initial_state_index),
            'Tracking did not become ACTIVE.'
        )

        # Only accept a STALE message received after ACTIVE.
        stale_start_index = len(self.received_tracking_states)

        # No additional poses: ACTIVE -> STALE.
        self.assertTrue(
            wait_for_state('STALE', start_index=stale_start_index),
            'Tracking did not become STALE.'
        )

        # Remember where recovery begins without deleting earlier states.
        recovery_start_index = len(self.received_tracking_states)

        # New valid poses: STALE -> ACTIVE.
        recovery_deadline = time.monotonic() + 5.0
        recovered = False

        while time.monotonic() < recovery_deadline:
            pose.header.stamp = self.node.get_clock().now().to_msg()
            self.pose_publisher.publish(pose)

            rclpy.spin_once(self.node, timeout_sec=0.1)

            if any(
                msg.data == 'ACTIVE'
                for msg in self.received_tracking_states[recovery_start_index:]
            ):
                recovered = True
                break

        self.assertTrue(
            recovered,
            'Tracking did not recover to ACTIVE.'
        )

        observed_states = [
            msg.data for msg in self.received_tracking_states
        ]

        expected_sequence = ['ACTIVE', 'STALE', 'ACTIVE']

        transition_index = 0

        for state in observed_states:
            if state == expected_sequence[transition_index]:
                transition_index += 1

                if transition_index == len(expected_sequence):
                    break

        self.assertEqual(
            transition_index,
            len(expected_sequence),
            f'Expected tracking transitions {expected_sequence}, '
            f'but received {observed_states}'
        )

    def test_stale_pose_is_rejected(self):
        pose = PoseStamped()
        pose.header.frame_id = 'mako_base'

        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        # Simulate a measurement captured two seconds ago.
        old_time = self.node.get_clock().now() - Duration(seconds=2.0)
        pose.header.stamp = old_time.to_msg()
        # Wait for the monitor to subscribe to tool poses.
        deadline = time.monotonic() + 5.0

        while (
            self.pose_publisher.get_subscription_count() == 0
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertGreater(
            self.pose_publisher.get_subscription_count(),
            0,
            'Monitor did not subscribe to tool poses.'
        )

        # Publish the deliberately outdated measurement.
        self.pose_publisher.publish(pose)
        # Allow time for the monitor to process the stale pose.
        deadline = time.monotonic() + 1.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertEqual(
            len(self.received_risk_scores),
            0,
            'Monitor published a RiskScore for a stale pose.'
        )

    def test_zero_timestamp_is_rejected(self):
        pose = PoseStamped()
        pose.header.frame_id = 'mako_base'

        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        # Intentionally leave header.stamp at its default zero value.
        # Wait for the monitor to subscribe to tool poses.
        deadline = time.monotonic() + 5.0

        while (
            self.pose_publisher.get_subscription_count() == 0
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertGreater(
            self.pose_publisher.get_subscription_count(),
            0,
            'Monitor did not subscribe to tool poses.'
        )

        # Publish the pose without assigning a timestamp.
        self.pose_publisher.publish(pose)
        # Allow time for the monitor to process the invalid pose.
        deadline = time.monotonic() + 1.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertEqual(
            len(self.received_risk_scores),
            0,
            'Monitor published a RiskScore for a zero-timestamp pose.'
        )

    def test_future_timestamp_is_rejected(self):
        pose = PoseStamped()
        pose.header.frame_id = 'mako_base'

        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.2
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        # Simulate a measurement timestamped two seconds in the future.
        future_time = self.node.get_clock().now() + Duration(seconds=2.0)
        pose.header.stamp = future_time.to_msg()
        # Wait for the monitor to subscribe to tool poses.
        deadline = time.monotonic() + 5.0

        while (
            self.pose_publisher.get_subscription_count() == 0
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertGreater(
            self.pose_publisher.get_subscription_count(),
            0,
            'Monitor did not subscribe to tool poses.'
        )

        # Publish the deliberately future-dated measurement.
        self.pose_publisher.publish(pose)
        # Allow time for the monitor to process the invalid pose.
        deadline = time.monotonic() + 1.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertEqual(
            len(self.received_risk_scores),
            0,
            'Monitor published a RiskScore for a future-dated pose.'
        )
        # Positive control: verify that the monitor accepts a fresh pose.
        pose.header.stamp = self.node.get_clock().now().to_msg()

        deadline = time.monotonic() + 5.0

        while (
            len(self.received_risk_scores) == 0
            and time.monotonic() < deadline
        ):
            pose.header.stamp = self.node.get_clock().now().to_msg()
            self.pose_publisher.publish(pose)
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertGreater(
            len(self.received_risk_scores),
            0,
            'Monitor failed to produce a RiskScore for a fresh pose.'
        )
