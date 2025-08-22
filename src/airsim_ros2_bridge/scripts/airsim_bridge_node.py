#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import airsim
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, Imu, PointCloud2
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from cable_interfaces.msg import ThrusterCommand
import tf2_ros
import tf2_geometry_msgs
from tf_transformations import quaternion_from_euler
import threading
import time

class AirSimBridge(Node):
    def __init__(self):
        super().__init__('airsim_bridge')
        
        # Parameters
        self.declare_parameter('vehicle_name', 'BlueROV2')
        self.declare_parameter('camera_front_name', 'front_center')
        self.declare_parameter('camera_down_name', 'front_down')
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('image_type', airsim.ImageType.Scene)
        
        self.vehicle_name = self.get_parameter('vehicle_name').value
        self.camera_front_name = self.get_parameter('camera_front_name').value
        self.camera_down_name = self.get_parameter('camera_down_name').value
        self.publish_rate = self.get_parameter('publish_rate').value
        
        # AirSim client
        self.client = airsim.MultirotorClient()
        self.client.confirmConnection()
        self.client.enableApiControl(True, self.vehicle_name)
        
        # Publishers
        self.image_front_pub = self.create_publisher(Image, '/camera/front/image_raw', 10)
        self.image_down_pub = self.create_publisher(Image, '/camera/down/image_raw', 10)
        self.depth_front_pub = self.create_publisher(Image, '/camera/front/depth', 10)
        self.depth_down_pub = self.create_publisher(Image, '/camera/down/depth', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/airsim', 10)
        
        # Subscribers
        self.thruster_sub = self.create_subscription(
            ThrusterCommand, '/control/thruster_command', 
            self.thruster_callback, 10)
        
        # CV Bridge
        self.bridge = CvBridge()
        
        # TF broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Timing
        self.timer = self.create_timer(1.0/self.publish_rate, self.publish_data)
        
        self.get_logger().info(f'AirSim Bridge initialized for vehicle: {self.vehicle_name}')
    
    def publish_data(self):
        try:
            # Get timestamp
            now = self.get_clock().now()
            header = Header()
            header.stamp = now.to_msg()
            header.frame_id = 'base_link'
            
            # Get images
            self.publish_cameras(header)
            
            # Get IMU data
            self.publish_imu(header)
            
            # Get pose and publish odometry
            self.publish_odometry(header)
            
            # Publish TF
            self.publish_transforms(header)
            
        except Exception as e:
            self.get_logger().error(f'Error in publish_data: {str(e)}')
    
    def publish_cameras(self, header):
        try:
            # Request images
            responses = self.client.simGetImages([
                airsim.ImageRequest(self.camera_front_name, airsim.ImageType.Scene, False, False),
                airsim.ImageRequest(self.camera_front_name, airsim.ImageType.DepthVis, True, False),
                airsim.ImageRequest(self.camera_down_name, airsim.ImageType.Scene, False, False),
                airsim.ImageRequest(self.camera_down_name, airsim.ImageType.DepthVis, True, False)
            ], self.vehicle_name)
            
            if len(responses) >= 4:
                # Front camera RGB
                if responses[0].pixels_as_float:
                    img_rgb_front = np.array(responses[0].image_data_float, dtype=np.float32)
                    img_rgb_front = img_rgb_front.reshape(responses[0].height, responses[0].width, 3)
                    img_rgb_front = (img_rgb_front * 255).astype(np.uint8)
                else:
                    img_rgb_front = np.frombuffer(responses[0].image_data_uint8, dtype=np.uint8)
                    img_rgb_front = img_rgb_front.reshape(responses[0].height, responses[0].width, 3)
                
                # Convert BGR to RGB
                img_rgb_front = cv2.cvtColor(img_rgb_front, cv2.COLOR_BGR2RGB)
                
                # Publish front RGB
                front_msg = self.bridge.cv2_to_imgmsg(img_rgb_front, encoding='rgb8')
                front_msg.header = header
                front_msg.header.frame_id = 'camera_front_optical'
                self.image_front_pub.publish(front_msg)
                
                # Front camera depth
                img_depth_front = np.array(responses[1].image_data_float, dtype=np.float32)
                img_depth_front = img_depth_front.reshape(responses[1].height, responses[1].width)
                
                depth_front_msg = self.bridge.cv2_to_imgmsg(img_depth_front, encoding='32FC1')
                depth_front_msg.header = header
                depth_front_msg.header.frame_id = 'camera_front_optical'
                self.depth_front_pub.publish(depth_front_msg)
                
                # Down camera RGB
                if responses[2].pixels_as_float:
                    img_rgb_down = np.array(responses[2].image_data_float, dtype=np.float32)
                    img_rgb_down = img_rgb_down.reshape(responses[2].height, responses[2].width, 3)
                    img_rgb_down = (img_rgb_down * 255).astype(np.uint8)
                else:
                    img_rgb_down = np.frombuffer(responses[2].image_data_uint8, dtype=np.uint8)
                    img_rgb_down = img_rgb_down.reshape(responses[2].height, responses[2].width, 3)
                
                img_rgb_down = cv2.cvtColor(img_rgb_down, cv2.COLOR_BGR2RGB)
                
                down_msg = self.bridge.cv2_to_imgmsg(img_rgb_down, encoding='rgb8')
                down_msg.header = header
                down_msg.header.frame_id = 'camera_down_optical'
                self.image_down_pub.publish(down_msg)
                
                # Down camera depth
                img_depth_down = np.array(responses[3].image_data_float, dtype=np.float32)
                img_depth_down = img_depth_down.reshape(responses[3].height, responses[3].width)
                
                depth_down_msg = self.bridge.cv2_to_imgmsg(img_depth_down, encoding='32FC1')
                depth_down_msg.header = header
                depth_down_msg.header.frame_id = 'camera_down_optical'
                self.depth_down_pub.publish(depth_down_msg)
                
        except Exception as e:
            self.get_logger().error(f'Error publishing cameras: {str(e)}')
    
    def publish_imu(self, header):
        try:
            imu_data = self.client.getImuData(imu_name='', vehicle_name=self.vehicle_name)
            
            imu_msg = Imu()
            imu_msg.header = header
            imu_msg.header.frame_id = 'imu_link'
            
            # Orientation
            imu_msg.orientation.w = imu_data.orientation.w_val
            imu_msg.orientation.x = imu_data.orientation.x_val
            imu_msg.orientation.y = imu_data.orientation.y_val
            imu_msg.orientation.z = imu_data.orientation.z_val
            
            # Angular velocity
            imu_msg.angular_velocity.x = imu_data.angular_velocity.x_val
            imu_msg.angular_velocity.y = imu_data.angular_velocity.y_val
            imu_msg.angular_velocity.z = imu_data.angular_velocity.z_val
            
            # Linear acceleration
            imu_msg.linear_acceleration.x = imu_data.linear_acceleration.x_val
            imu_msg.linear_acceleration.y = imu_data.linear_acceleration.y_val
            imu_msg.linear_acceleration.z = imu_data.linear_acceleration.z_val
            
            # Covariances (placeholder values)
            imu_msg.orientation_covariance = [0.1] * 9
            imu_msg.angular_velocity_covariance = [0.1] * 9
            imu_msg.linear_acceleration_covariance = [0.1] * 9
            
            self.imu_pub.publish(imu_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing IMU: {str(e)}')
    
    def publish_odometry(self, header):
        try:
            kinematics = self.client.simGetGroundTruthKinematics(vehicle_name=self.vehicle_name)
            
            odom_msg = Odometry()
            odom_msg.header = header
            odom_msg.header.frame_id = 'odom'
            odom_msg.child_frame_id = 'base_link'
            
            # Position
            odom_msg.pose.pose.position.x = kinematics.position.x_val
            odom_msg.pose.pose.position.y = kinematics.position.y_val
            odom_msg.pose.pose.position.z = kinematics.position.z_val
            
            # Orientation
            odom_msg.pose.pose.orientation.w = kinematics.orientation.w_val
            odom_msg.pose.pose.orientation.x = kinematics.orientation.x_val
            odom_msg.pose.pose.orientation.y = kinematics.orientation.y_val
            odom_msg.pose.pose.orientation.z = kinematics.orientation.z_val
            
            # Velocity
            odom_msg.twist.twist.linear.x = kinematics.linear_velocity.x_val
            odom_msg.twist.twist.linear.y = kinematics.linear_velocity.y_val
            odom_msg.twist.twist.linear.z = kinematics.linear_velocity.z_val
            
            odom_msg.twist.twist.angular.x = kinematics.angular_velocity.x_val
            odom_msg.twist.twist.angular.y = kinematics.angular_velocity.y_val
            odom_msg.twist.twist.angular.z = kinematics.angular_velocity.z_val
            
            # Covariances
            odom_msg.pose.covariance = [0.1] * 36
            odom_msg.twist.covariance = [0.1] * 36
            
            self.odom_pub.publish(odom_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing odometry: {str(e)}')
    
    def publish_transforms(self, header):
        try:
            kinematics = self.client.simGetGroundTruthKinematics(vehicle_name=self.vehicle_name)
            
            # Base link transform
            transform = tf2_geometry_msgs.TransformStamped()
            transform.header = header
            transform.header.frame_id = 'odom'
            transform.child_frame_id = 'base_link'
            
            transform.transform.translation.x = kinematics.position.x_val
            transform.transform.translation.y = kinematics.position.y_val
            transform.transform.translation.z = kinematics.position.z_val
            
            transform.transform.rotation.w = kinematics.orientation.w_val
            transform.transform.rotation.x = kinematics.orientation.x_val
            transform.transform.rotation.y = kinematics.orientation.y_val
            transform.transform.rotation.z = kinematics.orientation.z_val
            
            self.tf_broadcaster.sendTransform(transform)
            
            # Camera transforms (static, but can be dynamic if needed)
            self.publish_camera_transforms(header)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing transforms: {str(e)}')
    
    def publish_camera_transforms(self, header):
        # Front camera transform
        front_transform = tf2_geometry_msgs.TransformStamped()
        front_transform.header = header
        front_transform.header.frame_id = 'base_link'
        front_transform.child_frame_id = 'camera_front'
        
        # Position relative to base_link
        front_transform.transform.translation.x = 0.3
        front_transform.transform.translation.y = 0.0
        front_transform.transform.translation.z = 0.1
        
        # Rotation (forward facing)
        q = quaternion_from_euler(0, 0, 0)
        front_transform.transform.rotation.x = q[0]
        front_transform.transform.rotation.y = q[1]
        front_transform.transform.rotation.z = q[2]
        front_transform.transform.rotation.w = q[3]
        
        self.tf_broadcaster.sendTransform(front_transform)
        
        # Down camera transform
        down_transform = tf2_geometry_msgs.TransformStamped()
        down_transform.header = header
        down_transform.header.frame_id = 'base_link'
        down_transform.child_frame_id = 'camera_down'
        
        # Position relative to base_link
        down_transform.transform.translation.x = 0.0
        down_transform.transform.translation.y = 0.0
        down_transform.transform.translation.z = -0.2
        
        # Rotation (downward facing)
        q = quaternion_from_euler(0, 1.57079632679, 0)  # 90 degrees pitch down
        down_transform.transform.rotation.x = q[0]
        down_transform.transform.rotation.y = q[1]
        down_transform.transform.rotation.z = q[2]
        down_transform.transform.rotation.w = q[3]
        
        self.tf_broadcaster.sendTransform(down_transform)
    
    def thruster_callback(self, msg):
        try:
            if len(msg.pwm_values) >= 8:
                # Convert PWM to normalized values (-1 to 1)
                # PWM range: 1100-1900, center: 1500
                normalized_values = []
                for pwm in msg.pwm_values:
                    normalized = (pwm - 1500) / 400.0
                    normalized = max(-1.0, min(1.0, normalized))
                    normalized_values.append(normalized)
                
                # Map to AirSim thruster configuration
                # This is vehicle-specific and may need adjustment
                self.client.moveByMotorPWMsAsync(
                    normalized_values[0], normalized_values[1], 
                    normalized_values[2], normalized_values[3],
                    normalized_values[4], normalized_values[5],
                    normalized_values[6], normalized_values[7],
                    vehicle_name=self.vehicle_name
                )
                
        except Exception as e:
            self.get_logger().error(f'Error in thruster callback: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = AirSimBridge()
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