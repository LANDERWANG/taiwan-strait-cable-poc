#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from cable_interfaces.msg import CableDetection, NavigationStatus, CableTrackingState
from std_msgs.msg import Header
import tf2_ros
import tf2_geometry_msgs
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import math

class CableFollowerNode(Node):
    def __init__(self):
        super().__init__('cable_follower')
        
        # Parameters
        self.declare_parameter('target_speed', 0.5)  # m/s
        self.declare_parameter('lookahead_distance', 2.0)  # meters
        self.declare_parameter('max_cross_track_error', 1.0)  # meters
        self.declare_parameter('target_depth', -5.0)  # meters (negative for underwater)
        self.declare_parameter('depth_tolerance', 0.5)  # meters
        self.declare_parameter('min_detection_confidence', 0.5)
        
        self.target_speed = self.get_parameter('target_speed').value
        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.max_cross_track_error = self.get_parameter('max_cross_track_error').value
        self.target_depth = self.get_parameter('target_depth').value
        self.depth_tolerance = self.get_parameter('depth_tolerance').value
        self.min_detection_confidence = self.get_parameter('min_detection_confidence').value
        
        # State variables
        self.current_pose = None
        self.current_cable_detection = None
        self.tracking_state = CableTrackingState.SEARCHING
        self.last_detection_time = self.get_clock().now()
        self.search_start_pose = None
        
        # Publishers
        self.target_pose_pub = self.create_publisher(PoseStamped, '/navigation/target_pose', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.nav_status_pub = self.create_publisher(NavigationStatus, '/navigation/status', 10)
        self.tracking_state_pub = self.create_publisher(CableTrackingState, '/cable/tracking_state', 10)
        
        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        self.cable_sub = self.create_subscription(CableDetection, '/cable/detection', self.cable_callback, 10)
        
        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Timer for control loop
        self.control_timer = self.create_timer(0.1, self.control_loop)  # 10 Hz
        
        self.get_logger().info('Cable follower initialized')
    
    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose
        
    def cable_callback(self, msg):
        self.current_cable_detection = msg
        
        if msg.confidence > self.min_detection_confidence:
            self.last_detection_time = self.get_clock().now()
            
            if self.tracking_state == CableTrackingState.SEARCHING:
                self.tracking_state = CableTrackingState.FOLLOWING
                self.get_logger().info('Cable detected, switching to following mode')
        
    def control_loop(self):
        if self.current_pose is None:
            return
            
        try:
            # Update tracking state
            self.update_tracking_state()
            
            # Generate control commands based on state
            if self.tracking_state == CableTrackingState.FOLLOWING:
                self.follow_cable()
            elif self.tracking_state == CableTrackingState.SEARCHING:
                self.search_cable()
            elif self.tracking_state == CableTrackingState.LOST:
                self.recover_cable()
            elif self.tracking_state == CableTrackingState.RECOVERING:
                self.execute_recovery()
            
            # Publish status
            self.publish_status()
            
        except Exception as e:
            self.get_logger().error(f'Error in control loop: {str(e)}')
    
    def update_tracking_state(self):
        current_time = self.get_clock().now()
        time_since_detection = (current_time - self.last_detection_time).nanoseconds / 1e9
        
        # State transitions
        if self.tracking_state == CableTrackingState.FOLLOWING:
            if time_since_detection > 2.0:  # Lost cable for 2 seconds
                self.tracking_state = CableTrackingState.LOST
                self.get_logger().warn('Cable lost, switching to recovery mode')
                
        elif self.tracking_state == CableTrackingState.LOST:
            if time_since_detection > 5.0:  # Lost for 5 seconds
                self.tracking_state = CableTrackingState.RECOVERING
                self.get_logger().warn('Starting active recovery')
    
    def follow_cable(self):
        if self.current_cable_detection is None:
            return
            
        # Calculate target pose based on cable direction
        target_pose = self.calculate_cable_following_target()
        
        if target_pose is not None:
            # Publish target pose
            self.target_pose_pub.publish(target_pose)
            
            # Generate velocity commands
            cmd_vel = self.calculate_velocity_command(target_pose)
            self.cmd_vel_pub.publish(cmd_vel)
    
    def search_cable(self):
        # Implement search pattern (e.g., spiral search, lawn mower)
        if self.search_start_pose is None:
            self.search_start_pose = self.current_pose
        
        # Simple forward search for now
        cmd_vel = Twist()
        cmd_vel.linear.x = self.target_speed * 0.5  # Slower speed while searching
        cmd_vel.linear.z = self.calculate_depth_control()
        
        self.cmd_vel_pub.publish(cmd_vel)
    
    def recover_cable(self):
        # Stop and hover while trying to redetect
        cmd_vel = Twist()
        cmd_vel.linear.z = self.calculate_depth_control()
        self.cmd_vel_pub.publish(cmd_vel)
    
    def execute_recovery(self):
        # Implement recovery strategy (e.g., return to last known position)
        # For now, just execute a search pattern
        self.search_cable()
    
    def calculate_cable_following_target(self):
        if (self.current_cable_detection is None or 
            len(self.current_cable_detection.centerline) < 2):
            return None
        
        try:
            # Get current position
            current_pos = np.array([
                self.current_pose.position.x,
                self.current_pose.position.y,
                self.current_pose.position.z
            ])
            
            # Get cable direction from detection
            cable_direction = np.array([
                self.current_cable_detection.direction.x,
                self.current_cable_detection.direction.y,
                0.0
            ])
            
            # Normalize direction
            if np.linalg.norm(cable_direction) > 0:
                cable_direction = cable_direction / np.linalg.norm(cable_direction)
            else:
                # Default forward direction
                cable_direction = np.array([1.0, 0.0, 0.0])
            
            # Calculate lookahead point
            lookahead_point = current_pos + cable_direction * self.lookahead_distance
            
            # Apply cross-track error correction
            cross_track_correction = -self.current_cable_detection.cross_track_error
            
            # Calculate perpendicular vector for correction
            perp_vector = np.array([-cable_direction[1], cable_direction[0], 0.0])
            correction = perp_vector * cross_track_correction
            
            # Final target position
            target_position = lookahead_point + correction
            target_position[2] = self.target_depth  # Maintain target depth
            
            # Create target pose message
            target_pose = PoseStamped()
            target_pose.header.frame_id = 'odom'
            target_pose.header.stamp = self.get_clock().now().to_msg()
            
            target_pose.pose.position.x = target_position[0]
            target_pose.pose.position.y = target_position[1]
            target_pose.pose.position.z = target_position[2]
            
            # Calculate target orientation (face cable direction)
            yaw = math.atan2(cable_direction[1], cable_direction[0])
            q = quaternion_from_euler(0, 0, yaw)
            target_pose.pose.orientation.x = q[0]
            target_pose.pose.orientation.y = q[1]
            target_pose.pose.orientation.z = q[2]
            target_pose.pose.orientation.w = q[3]
            
            return target_pose
            
        except Exception as e:
            self.get_logger().error(f'Error calculating target: {str(e)}')
            return None
    
    def calculate_velocity_command(self, target_pose):
        cmd_vel = Twist()
        
        try:
            # Calculate position errors
            pos_error = np.array([
                target_pose.pose.position.x - self.current_pose.position.x,
                target_pose.pose.position.y - self.current_pose.position.y,
                target_pose.pose.position.z - self.current_pose.position.z
            ])
            
            # Calculate current orientation
            current_quat = [
                self.current_pose.orientation.x,
                self.current_pose.orientation.y,
                self.current_pose.orientation.z,
                self.current_pose.orientation.w
            ]
            _, _, current_yaw = euler_from_quaternion(current_quat)
            
            # Calculate target orientation
            target_quat = [
                target_pose.pose.orientation.x,
                target_pose.pose.orientation.y,
                target_pose.pose.orientation.z,
                target_pose.pose.orientation.w
            ]
            _, _, target_yaw = euler_from_quaternion(target_quat)
            
            # Yaw error
            yaw_error = target_yaw - current_yaw
            # Normalize to [-pi, pi]
            while yaw_error > math.pi:
                yaw_error -= 2 * math.pi
            while yaw_error < -math.pi:
                yaw_error += 2 * math.pi
            
            # Simple proportional control
            kp_linear = 1.0
            kp_angular = 2.0
            
            # Transform position error to body frame
            cos_yaw = math.cos(current_yaw)
            sin_yaw = math.sin(current_yaw)
            
            forward_error = pos_error[0] * cos_yaw + pos_error[1] * sin_yaw
            lateral_error = -pos_error[0] * sin_yaw + pos_error[1] * cos_yaw
            
            # Set velocities
            cmd_vel.linear.x = min(kp_linear * forward_error, self.target_speed)
            cmd_vel.linear.y = kp_linear * lateral_error
            cmd_vel.linear.z = self.calculate_depth_control()
            cmd_vel.angular.z = kp_angular * yaw_error
            
            # Apply limits
            cmd_vel.linear.x = max(-self.target_speed, min(self.target_speed, cmd_vel.linear.x))
            cmd_vel.linear.y = max(-self.target_speed/2, min(self.target_speed/2, cmd_vel.linear.y))
            cmd_vel.angular.z = max(-1.0, min(1.0, cmd_vel.angular.z))
            
        except Exception as e:
            self.get_logger().error(f'Error calculating velocity: {str(e)}')
        
        return cmd_vel
    
    def calculate_depth_control(self):
        if self.current_pose is None:
            return 0.0
        
        depth_error = self.target_depth - self.current_pose.position.z
        kp_depth = 0.5
        
        return kp_depth * depth_error
    
    def publish_status(self):
        # Navigation status
        nav_status = NavigationStatus()
        nav_status.header.stamp = self.get_clock().now().to_msg()
        nav_status.header.frame_id = 'base_link'
        
        if self.tracking_state == CableTrackingState.FOLLOWING:
            nav_status.mode = NavigationStatus.CABLE_FOLLOWING
        elif self.tracking_state == CableTrackingState.SEARCHING:
            nav_status.mode = NavigationStatus.SEARCH_PATTERN
        else:
            nav_status.mode = NavigationStatus.SEARCH_PATTERN
        
        if self.current_cable_detection is not None:
            nav_status.cross_track_error = self.current_cable_detection.cross_track_error
        
        nav_status.safety_limits_active = False
        nav_status.communication_ok = True
        nav_status.localization_ok = self.current_pose is not None
        nav_status.control_ok = True
        nav_status.emergency_stop = False
        
        self.nav_status_pub.publish(nav_status)
        
        # Tracking state
        tracking_msg = CableTrackingState()
        tracking_msg.header.stamp = self.get_clock().now().to_msg()
        tracking_msg.header.frame_id = 'base_link'
        tracking_msg.mode = self.tracking_state
        
        time_since_detection = (self.get_clock().now() - self.last_detection_time)
        tracking_msg.time_since_detection = time_since_detection.to_msg()
        
        if self.current_cable_detection is not None:
            tracking_msg.tracking_confidence = self.current_cable_detection.confidence
        
        self.tracking_state_pub.publish(tracking_msg)

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = CableFollowerNode()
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