#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point32, Vector3
from cable_interfaces.msg import CableDetection
from std_msgs.msg import Header
import torch
import torchvision.transforms as transforms
from ultralytics import YOLO
import os
from ament_index_python.packages import get_package_share_directory

class CableDetectorNode(Node):
    def __init__(self):
        super().__init__('cable_detector')
        
        # Parameters
        self.declare_parameter('model_path', 'models/cable_segmentation.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('input_size', [640, 640])
        self.declare_parameter('use_gpu', True)
        
        self.model_path = self.get_parameter('model_path').value
        self.confidence_threshold = self.get_parameter('confidence_threshold').value
        self.input_size = self.get_parameter('input_size').value
        self.use_gpu = self.get_parameter('use_gpu').value
        
        # CV Bridge
        self.bridge = CvBridge()
        
        # Load model
        self.load_model()
        
        # Publishers
        self.detection_pub = self.create_publisher(CableDetection, '/cable/detection', 10)
        self.mask_pub = self.create_publisher(Image, '/cable/mask_overlay', 10)
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image, '/camera/front/image_raw', 
            self.image_callback, 10)
        
        self.get_logger().info('Cable detector initialized')
    
    def load_model(self):
        try:
            # Try to load model from package share directory
            package_share_path = get_package_share_directory('cable_perception')
            full_model_path = os.path.join(package_share_path, self.model_path)
            
            if not os.path.exists(full_model_path):
                # Fallback to relative path
                full_model_path = self.model_path
            
            if os.path.exists(full_model_path):
                self.model = YOLO(full_model_path)
                self.get_logger().info(f'Loaded model from: {full_model_path}')
            else:
                # Use default YOLO model for demonstration
                self.get_logger().warn('Cable model not found, using default YOLO for demonstration')
                self.model = YOLO('yolov8n-seg.pt')
                
        except Exception as e:
            self.get_logger().error(f'Failed to load model: {str(e)}')
            self.model = None
    
    def image_callback(self, msg):
        try:
            # Convert ROS image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
            
            # Run detection
            detection_result = self.detect_cable(cv_image)
            
            # Publish detection
            detection_msg = CableDetection()
            detection_msg.header = msg.header
            detection_msg.confidence = detection_result['confidence']
            detection_msg.centerline = detection_result['centerline']
            detection_msg.direction = detection_result['direction']
            detection_msg.cross_track_error = detection_result['cross_track_error']
            detection_msg.along_track_distance = detection_result['along_track_distance']
            detection_msg.status = detection_result['status']
            
            # Create mask image
            if detection_result['mask'] is not None:
                mask_msg = self.bridge.cv2_to_imgmsg(detection_result['mask'], 'mono8')
                mask_msg.header = msg.header
                detection_msg.mask = mask_msg
                
                # Create overlay for visualization
                overlay = self.create_overlay(cv_image, detection_result['mask'], 
                                            detection_result['centerline'])
                overlay_msg = self.bridge.cv2_to_imgmsg(overlay, 'rgb8')
                overlay_msg.header = msg.header
                self.mask_pub.publish(overlay_msg)
            
            self.detection_pub.publish(detection_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error in image callback: {str(e)}')
    
    def detect_cable(self, image):
        result = {
            'confidence': 0.0,
            'mask': None,
            'centerline': [],
            'direction': Vector3(),
            'cross_track_error': 0.0,
            'along_track_distance': 0.0,
            'status': CableDetection.LOST
        }
        
        if self.model is None:
            return result
        
        try:
            # Run inference
            results = self.model(image, verbose=False)
            
            if len(results) > 0 and results[0].masks is not None:
                # Get the best detection
                best_conf = 0.0
                best_mask = None
                
                for i, conf in enumerate(results[0].boxes.conf):
                    if conf > best_conf:
                        best_conf = float(conf)
                        best_mask = results[0].masks.data[i].cpu().numpy()
                
                if best_conf > self.confidence_threshold:
                    # Resize mask to original image size
                    mask = cv2.resize(best_mask, (image.shape[1], image.shape[0]))
                    mask = (mask * 255).astype(np.uint8)
                    
                    # Extract centerline
                    centerline_points = self.extract_centerline(mask)
                    
                    # Calculate direction and errors
                    direction_vector = self.calculate_direction(centerline_points)
                    cross_track_error = self.calculate_cross_track_error(
                        centerline_points, image.shape)
                    
                    result.update({
                        'confidence': best_conf,
                        'mask': mask,
                        'centerline': centerline_points,
                        'direction': direction_vector,
                        'cross_track_error': cross_track_error,
                        'along_track_distance': 0.0,  # TODO: implement
                        'status': CableDetection.DETECTED
                    })
                else:
                    result['status'] = CableDetection.LOST
            else:
                result['status'] = CableDetection.LOST
                
        except Exception as e:
            self.get_logger().error(f'Error in detection: {str(e)}')
            result['status'] = CableDetection.LOST
        
        return result
    
    def extract_centerline(self, mask):
        centerline_points = []
        
        try:
            # Find contours
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            if len(contours) > 0:
                # Get the largest contour
                largest_contour = max(contours, key=cv2.contourArea)
                
                # Create skeleton
                skeleton = self.skeletonize(mask)
                
                # Extract points along skeleton
                y_coords, x_coords = np.where(skeleton > 0)
                
                if len(x_coords) > 0:
                    # Sort points from top to bottom (or left to right)
                    sorted_indices = np.argsort(y_coords)
                    
                    # Sample points along the centerline
                    num_points = min(20, len(sorted_indices))
                    step = max(1, len(sorted_indices) // num_points)
                    
                    for i in range(0, len(sorted_indices), step):
                        idx = sorted_indices[i]
                        point = Point32()
                        point.x = float(x_coords[idx])
                        point.y = float(y_coords[idx])
                        point.z = 0.0
                        centerline_points.append(point)
                        
        except Exception as e:
            self.get_logger().error(f'Error extracting centerline: {str(e)}')
        
        return centerline_points
    
    def skeletonize(self, mask):
        # Simple skeletonization using morphological operations
        kernel = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
        skeleton = np.zeros_like(mask)
        
        while True:
            eroded = cv2.erode(mask, kernel)
            temp = cv2.dilate(eroded, kernel)
            temp = cv2.subtract(mask, temp)
            skeleton = cv2.bitwise_or(skeleton, temp)
            mask = eroded.copy()
            
            if cv2.countNonZero(mask) == 0:
                break
        
        return skeleton
    
    def calculate_direction(self, centerline_points):
        direction = Vector3()
        
        if len(centerline_points) >= 2:
            # Use first and last points to calculate direction
            start = centerline_points[0]
            end = centerline_points[-1]
            
            dx = end.x - start.x
            dy = end.y - start.y
            
            # Normalize
            length = np.sqrt(dx*dx + dy*dy)
            if length > 0:
                direction.x = dx / length
                direction.y = dy / length
                direction.z = 0.0
        
        return direction
    
    def calculate_cross_track_error(self, centerline_points, image_shape):
        if len(centerline_points) == 0:
            return 0.0
        
        # Calculate error as distance from image center to nearest centerline point
        image_center_x = image_shape[1] / 2.0
        image_center_y = image_shape[0] / 2.0
        
        min_distance = float('inf')
        for point in centerline_points:
            dx = point.x - image_center_x
            dy = point.y - image_center_y
            distance = np.sqrt(dx*dx + dy*dy)
            min_distance = min(min_distance, distance)
        
        # Convert pixels to meters (this needs calibration)
        # Assuming 1 pixel = 0.01 meters as placeholder
        cross_track_error = (centerline_points[len(centerline_points)//2].x - image_center_x) * 0.01
        
        return float(cross_track_error)
    
    def create_overlay(self, image, mask, centerline_points):
        overlay = image.copy()
        
        # Overlay mask
        mask_colored = cv2.applyColorMap(mask, cv2.COLORMAP_JET)
        overlay = cv2.addWeighted(overlay, 0.7, mask_colored, 0.3, 0)
        
        # Draw centerline
        if len(centerline_points) > 1:
            points = []
            for point in centerline_points:
                points.append((int(point.x), int(point.y)))
            
            for i in range(len(points) - 1):
                cv2.line(overlay, points[i], points[i+1], (0, 255, 0), 3)
        
        return overlay

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = CableDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error: {e}')
    finally:
        if 'node' in locals():
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()