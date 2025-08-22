#!/usr/bin/env python3

"""
Integration test for the navigation pipeline
"""

import unittest
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from cable_interfaces.msg import CableDetection, NavigationStatus
from std_msgs.msg import Header
import time
import threading
import math


class NavigationPipelineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.test_node = TestNode()
        cls.executor_thread = threading.Thread(target=cls.spin_executor)
        cls.executor_thread.daemon = True
        cls.executor_thread.start()
        time.sleep(2)  # Allow time for setup
    
    @classmethod
    def tearDownClass(cls):
        cls.test_node.destroy_node()
        rclpy.shutdown()
    
    @classmethod
    def spin_executor(cls):
        rclpy.spin(cls.test_node)
    
    def test_cable_following_command_generation(self):
        """Test that cable following generates appropriate velocity commands"""
        # Set initial position
        self.test_node.publish_odometry(x=0.0, y=0.0, z=-5.0, yaw=0.0)
        time.sleep(0.1)
        
        # Publish cable detection (cable straight ahead, slightly to the right)
        self.test_node.publish_cable_detection(
            confidence=0.8,
            cross_track_error=0.5,  # 0.5m to the right
            direction=[1.0, 0.0, 0.0]  # Forward direction
        )
        time.sleep(0.5)
        
        # Check velocity command
        cmd_vel = self.test_node.last_cmd_vel
        self.assertIsNotNone(cmd_vel, "Should receive velocity command")
        
        # Should command forward motion
        self.assertGreater(cmd_vel.linear.x, 0.0, "Should command forward velocity")
        
        # Should command leftward motion to correct cross-track error
        self.assertLess(cmd_vel.linear.y, 0.0, "Should command left correction")
        
        # Should maintain depth
        self.assertNotEqual(cmd_vel.linear.z, 0.0, "Should command depth control")
    
    def test_cross_track_error_correction(self):
        """Test cross-track error correction behavior"""
        test_cases = [
            {'error': 1.0, 'expected_y_sign': -1},  # Positive error -> left correction
            {'error': -1.0, 'expected_y_sign': 1},  # Negative error -> right correction
            {'error': 0.0, 'expected_y_sign': 0}    # No error -> no correction
        ]
        
        for case in test_cases:
            with self.subTest(error=case['error']):
                # Reset state
                self.test_node.reset_state()
                
                # Set position
                self.test_node.publish_odometry(x=0.0, y=0.0, z=-5.0, yaw=0.0)
                time.sleep(0.1)
                
                # Publish cable detection with specific error
                self.test_node.publish_cable_detection(
                    confidence=0.8,
                    cross_track_error=case['error'],
                    direction=[1.0, 0.0, 0.0]
                )
                time.sleep(0.5)
                
                cmd_vel = self.test_node.last_cmd_vel
                self.assertIsNotNone(cmd_vel)
                
                if case['expected_y_sign'] != 0:
                    actual_sign = np.sign(cmd_vel.linear.y)
                    self.assertEqual(
                        actual_sign, case['expected_y_sign'],
                        f"Wrong correction direction for error {case['error']}"
                    )
                else:
                    self.assertAlmostEqual(
                        cmd_vel.linear.y, 0.0, places=2,
                        "Should not command lateral motion for zero error"
                    )
    
    def test_cable_lost_behavior(self):
        """Test behavior when cable is lost"""
        # Start with good detection
        self.test_node.publish_odometry(x=0.0, y=0.0, z=-5.0, yaw=0.0)
        self.test_node.publish_cable_detection(
            confidence=0.8,
            cross_track_error=0.0,
            direction=[1.0, 0.0, 0.0]
        )
        time.sleep(0.5)
        
        # Verify following mode
        nav_status = self.test_node.last_nav_status
        self.assertIsNotNone(nav_status)
        self.assertEqual(nav_status.mode, NavigationStatus.CABLE_FOLLOWING)
        
        # Simulate cable loss
        self.test_node.publish_cable_detection(
            confidence=0.1,  # Low confidence
            cross_track_error=0.0,
            direction=[0.0, 0.0, 0.0],
            status=CableDetection.LOST
        )
        time.sleep(3.0)  # Wait for state transition
        
        # Check that system switches to search mode
        nav_status = self.test_node.last_nav_status
        self.assertIsNotNone(nav_status)
        self.assertEqual(nav_status.mode, NavigationStatus.SEARCH_PATTERN)
    
    def test_depth_control(self):
        """Test depth control behavior"""
        target_depth = -5.0
        test_depths = [-3.0, -5.0, -7.0]  # Above, at, and below target
        
        for current_depth in test_depths:
            with self.subTest(depth=current_depth):
                self.test_node.reset_state()
                
                # Set position at test depth
                self.test_node.publish_odometry(x=0.0, y=0.0, z=current_depth, yaw=0.0)
                time.sleep(0.1)
                
                # Publish cable detection
                self.test_node.publish_cable_detection(
                    confidence=0.8,
                    cross_track_error=0.0,
                    direction=[1.0, 0.0, 0.0]
                )
                time.sleep(0.5)
                
                cmd_vel = self.test_node.last_cmd_vel
                self.assertIsNotNone(cmd_vel)
                
                depth_error = target_depth - current_depth
                expected_z_sign = np.sign(depth_error)
                
                if abs(depth_error) > 0.1:  # Tolerance
                    actual_z_sign = np.sign(cmd_vel.linear.z)
                    self.assertEqual(
                        actual_z_sign, expected_z_sign,
                        f"Wrong depth correction for depth {current_depth}"
                    )
    
    def test_heading_control(self):
        """Test heading control to follow cable direction"""
        # Test cases: current heading vs cable direction
        test_cases = [
            {'current_yaw': 0.0, 'cable_dir': [0.0, 1.0, 0.0], 'expected_turn': 1},  # Turn left
            {'current_yaw': 0.0, 'cable_dir': [0.0, -1.0, 0.0], 'expected_turn': -1}, # Turn right
            {'current_yaw': 0.0, 'cable_dir': [1.0, 0.0, 0.0], 'expected_turn': 0}   # No turn
        ]
        
        for case in test_cases:
            with self.subTest(case=case):
                self.test_node.reset_state()
                
                # Set position and orientation
                self.test_node.publish_odometry(
                    x=0.0, y=0.0, z=-5.0, yaw=case['current_yaw'])
                time.sleep(0.1)
                
                # Publish cable detection with specific direction
                self.test_node.publish_cable_detection(
                    confidence=0.8,
                    cross_track_error=0.0,
                    direction=case['cable_dir']
                )
                time.sleep(0.5)
                
                cmd_vel = self.test_node.last_cmd_vel
                self.assertIsNotNone(cmd_vel)
                
                if case['expected_turn'] != 0:
                    actual_turn_sign = np.sign(cmd_vel.angular.z)
                    self.assertEqual(
                        actual_turn_sign, case['expected_turn'],
                        f"Wrong turn direction for case {case}"
                    )
    
    def test_safety_limits(self):
        """Test safety limit enforcement"""
        # Test maximum speed limits
        self.test_node.reset_state()
        
        # Set position far from target to command high speed
        self.test_node.publish_odometry(x=0.0, y=0.0, z=-5.0, yaw=0.0)
        time.sleep(0.1)
        
        # Publish cable detection far ahead
        self.test_node.publish_cable_detection(
            confidence=0.8,
            cross_track_error=10.0,  # Large error
            direction=[1.0, 0.0, 0.0]
        )
        time.sleep(0.5)
        
        cmd_vel = self.test_node.last_cmd_vel
        self.assertIsNotNone(cmd_vel)
        
        # Check speed limits
        max_linear_speed = 2.0  # Assume max speed limit
        self.assertLessEqual(
            abs(cmd_vel.linear.x), max_linear_speed,
            "Forward speed should be limited"
        )
        self.assertLessEqual(
            abs(cmd_vel.linear.y), max_linear_speed,
            "Lateral speed should be limited"
        )
        
        max_angular_speed = 2.0  # Assume max angular speed limit
        self.assertLessEqual(
            abs(cmd_vel.angular.z), max_angular_speed,
            "Angular speed should be limited"
        )


class TestNode(Node):
    def __init__(self):
        super().__init__('navigation_test_node')
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.cable_detection_pub = self.create_publisher(CableDetection, '/cable/detection', 10)
        
        # Subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.nav_status_sub = self.create_subscription(
            NavigationStatus, '/navigation/status', self.nav_status_callback, 10)
        self.target_pose_sub = self.create_subscription(
            PoseStamped, '/navigation/target_pose', self.target_pose_callback, 10)
        
        # State
        self.last_cmd_vel = None
        self.last_nav_status = None
        self.last_target_pose = None
        
        self.get_logger().info('Navigation test node initialized')
    
    def publish_odometry(self, x, y, z, yaw, vx=0.0, vy=0.0, vz=0.0, vyaw=0.0):
        """Publish odometry message"""
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # Position
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        
        # Orientation (from yaw)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        
        # Velocity
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.linear.z = vz
        odom.twist.twist.angular.z = vyaw
        
        self.odom_pub.publish(odom)
    
    def publish_cable_detection(self, confidence, cross_track_error, direction, 
                              status=CableDetection.DETECTED):
        """Publish cable detection message"""
        detection = CableDetection()
        detection.header.stamp = self.get_clock().now().to_msg()
        detection.header.frame_id = 'camera_front_optical'
        
        detection.confidence = confidence
        detection.cross_track_error = cross_track_error
        detection.status = status
        
        detection.direction.x = direction[0]
        detection.direction.y = direction[1]
        detection.direction.z = direction[2]
        
        self.cable_detection_pub.publish(detection)
    
    def cmd_vel_callback(self, msg):
        """Handle velocity command messages"""
        self.last_cmd_vel = msg
        self.get_logger().info(
            f'Received cmd_vel: linear=({msg.linear.x:.3f}, {msg.linear.y:.3f}, '
            f'{msg.linear.z:.3f}), angular=({msg.angular.z:.3f})')
    
    def nav_status_callback(self, msg):
        """Handle navigation status messages"""
        self.last_nav_status = msg
        self.get_logger().info(f'Received nav status: mode={msg.mode}')
    
    def target_pose_callback(self, msg):
        """Handle target pose messages"""
        self.last_target_pose = msg
    
    def reset_state(self):
        """Reset test state"""
        self.last_cmd_vel = None
        self.last_nav_status = None
        self.last_target_pose = None


def main():
    unittest.main(argv=[''], exit=False, verbosity=2)


if __name__ == '__main__':
    main()