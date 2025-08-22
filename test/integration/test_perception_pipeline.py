#!/usr/bin/env python3

"""
Integration test for the perception pipeline
"""

import unittest
import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cable_interfaces.msg import CableDetection
from cv_bridge import CvBridge
import time
import threading


class PerceptionPipelineTest(unittest.TestCase):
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
    
    def test_image_publishing(self):
        """Test that test images are properly published"""
        # Send test image
        self.test_node.publish_test_image()
        time.sleep(1)
        
        # Check if image was received by perception system
        self.assertIsNotNone(self.test_node.last_detection)
        self.assertGreater(self.test_node.detection_count, 0)
    
    def test_cable_detection_accuracy(self):
        """Test cable detection with known test images"""
        test_cases = [
            {
                'name': 'clear_cable',
                'expected_confidence': 0.7,
                'expected_detection': True
            },
            {
                'name': 'buried_cable',
                'expected_confidence': 0.4,
                'expected_detection': True
            },
            {
                'name': 'no_cable',
                'expected_confidence': 0.0,
                'expected_detection': False
            }
        ]
        
        for test_case in test_cases:
            with self.subTest(test_case=test_case['name']):
                # Create synthetic test image
                test_image = self.create_test_image(test_case['name'])
                
                # Reset detection state
                self.test_node.reset_detection_state()
                
                # Publish test image
                self.test_node.publish_image(test_image)
                time.sleep(0.5)
                
                # Check results
                detection = self.test_node.last_detection
                self.assertIsNotNone(detection, f"No detection received for {test_case['name']}")
                
                if test_case['expected_detection']:
                    self.assertGreater(
                        detection.confidence,
                        test_case['expected_confidence'],
                        f"Detection confidence too low for {test_case['name']}"
                    )
                    self.assertEqual(
                        detection.status,
                        CableDetection.DETECTED,
                        f"Wrong detection status for {test_case['name']}"
                    )
                else:
                    self.assertEqual(
                        detection.status,
                        CableDetection.LOST,
                        f"False positive detection for {test_case['name']}"
                    )
    
    def test_centerline_extraction(self):
        """Test centerline extraction accuracy"""
        # Create image with known cable line
        test_image = self.create_straight_cable_image()
        
        self.test_node.reset_detection_state()
        self.test_node.publish_image(test_image)
        time.sleep(0.5)
        
        detection = self.test_node.last_detection
        self.assertIsNotNone(detection)
        self.assertGreater(len(detection.centerline), 5, "Centerline should have multiple points")
        
        # Check if centerline is approximately straight
        centerline_points = [(p.x, p.y) for p in detection.centerline]
        straightness = self.calculate_line_straightness(centerline_points)
        self.assertGreater(straightness, 0.8, "Centerline should be approximately straight")
    
    def test_cross_track_error_calculation(self):
        """Test cross-track error calculation"""
        # Create image with cable offset from center
        offset = 100  # pixels
        test_image = self.create_offset_cable_image(offset)
        
        self.test_node.reset_detection_state()
        self.test_node.publish_image(test_image)
        time.sleep(0.5)
        
        detection = self.test_node.last_detection
        self.assertIsNotNone(detection)
        
        # Check cross-track error (should be proportional to offset)
        expected_error_sign = np.sign(offset)
        actual_error_sign = np.sign(detection.cross_track_error)
        self.assertEqual(
            expected_error_sign,
            actual_error_sign,
            "Cross-track error should have correct sign"
        )
    
    def test_detection_consistency(self):
        """Test detection consistency over multiple frames"""
        test_image = self.create_test_image('clear_cable')
        confidences = []
        
        # Publish multiple identical frames
        for _ in range(10):
            self.test_node.reset_detection_state()
            self.test_node.publish_image(test_image)
            time.sleep(0.2)
            
            if self.test_node.last_detection:
                confidences.append(self.test_node.last_detection.confidence)
        
        # Check consistency
        self.assertGreater(len(confidences), 8, "Should detect cable in most frames")
        
        confidence_std = np.std(confidences)
        self.assertLess(confidence_std, 0.1, "Detection confidence should be consistent")
    
    def create_test_image(self, test_type):
        """Create synthetic test images"""
        img = np.zeros((640, 640, 3), dtype=np.uint8)
        
        if test_type == 'clear_cable':
            # Draw a clear cable line
            cv2.line(img, (100, 320), (540, 320), (128, 128, 128), 20)
            
        elif test_type == 'buried_cable':
            # Draw a partially buried cable
            cv2.line(img, (100, 320), (540, 320), (100, 100, 100), 15)
            # Add some sand texture
            noise = np.random.randint(0, 50, (640, 640, 3), dtype=np.uint8)
            img = cv2.addWeighted(img, 0.7, noise, 0.3, 0)
            
        elif test_type == 'no_cable':
            # Just seafloor texture
            noise = np.random.randint(0, 100, (640, 640, 3), dtype=np.uint8)
            img = noise
        
        return img
    
    def create_straight_cable_image(self):
        """Create image with straight cable for centerline testing"""
        img = np.zeros((640, 640, 3), dtype=np.uint8)
        cv2.line(img, (50, 320), (590, 320), (128, 128, 128), 25)
        return img
    
    def create_offset_cable_image(self, offset):
        """Create image with cable offset from center"""
        img = np.zeros((640, 640, 3), dtype=np.uint8)
        center_y = 320 + offset
        cv2.line(img, (50, center_y), (590, center_y), (128, 128, 128), 25)
        return img
    
    def calculate_line_straightness(self, points):
        """Calculate how straight a line is (1.0 = perfectly straight)"""
        if len(points) < 3:
            return 0.0
        
        # Fit line to points
        points_array = np.array(points)
        
        # Calculate correlation coefficient for x,y coordinates
        if len(points_array) > 1:
            correlation = np.corrcoef(points_array[:, 0], points_array[:, 1])[0, 1]
            return abs(correlation) if not np.isnan(correlation) else 0.0
        
        return 0.0


class TestNode(Node):
    def __init__(self):
        super().__init__('perception_test_node')
        
        # Publishers
        self.image_pub = self.create_publisher(Image, '/camera/front/image_raw', 10)
        
        # Subscribers
        self.detection_sub = self.create_subscription(
            CableDetection, '/cable/detection',
            self.detection_callback, 10)
        
        # State
        self.bridge = CvBridge()
        self.last_detection = None
        self.detection_count = 0
        
        self.get_logger().info('Perception test node initialized')
    
    def publish_image(self, cv_image):
        """Publish a CV image"""
        try:
            img_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='rgb8')
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = 'camera_front_optical'
            self.image_pub.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f'Error publishing image: {e}')
    
    def publish_test_image(self):
        """Publish a standard test image"""
        # Create simple test image with cable
        img = np.zeros((640, 640, 3), dtype=np.uint8)
        cv2.line(img, (100, 320), (540, 320), (128, 128, 128), 20)
        self.publish_image(img)
    
    def detection_callback(self, msg):
        """Handle detection messages"""
        self.last_detection = msg
        self.detection_count += 1
        self.get_logger().info(f'Received detection: confidence={msg.confidence:.3f}')
    
    def reset_detection_state(self):
        """Reset detection state for new test"""
        self.last_detection = None


def main():
    unittest.main(argv=[''], exit=False, verbosity=2)


if __name__ == '__main__':
    main()