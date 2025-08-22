#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from cable_interfaces.msg import ThrusterCommand
from std_msgs.msg import Header
import scipy.optimize as opt
from tf_transformations import euler_from_quaternion
import math

class NMPCControllerNode(Node):
    def __init__(self):
        super().__init__('nmpc_controller')
        
        # Parameters
        self.declare_parameter('prediction_horizon', 10)
        self.declare_parameter('control_horizon', 5)
        self.declare_parameter('dt', 0.1)
        self.declare_parameter('max_thrust', 1.0)
        self.declare_parameter('vehicle_mass', 11.5)  # kg
        self.declare_parameter('vehicle_length', 0.457)  # meters
        self.declare_parameter('drag_coefficients', [0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
        
        self.N = self.get_parameter('prediction_horizon').value
        self.M = self.get_parameter('control_horizon').value
        self.dt = self.get_parameter('dt').value
        self.max_thrust = self.get_parameter('max_thrust').value
        self.mass = self.get_parameter('vehicle_mass').value
        self.length = self.get_parameter('vehicle_length').value
        self.drag_coeffs = self.get_parameter('drag_coefficients').value
        
        # State variables [x, y, z, roll, pitch, yaw, vx, vy, vz, wx, wy, wz]
        self.state_size = 12
        self.control_size = 6  # [fx, fy, fz, tx, ty, tz]
        
        # Current state
        self.current_state = np.zeros(self.state_size)
        self.reference_trajectory = None
        
        # Control constraints
        self.force_limits = [-50.0, 50.0]  # Newtons
        self.torque_limits = [-10.0, 10.0]  # Newton-meters
        
        # Publishers
        self.thruster_cmd_pub = self.create_publisher(ThrusterCommand, '/control/thruster_command', 10)
        
        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.target_pose_sub = self.create_subscription(PoseStamped, '/navigation/target_pose', self.target_pose_callback, 10)
        
        # Control timer
        self.control_timer = self.create_timer(self.dt, self.control_loop)
        
        # Initialize thruster configuration (BlueROV2 Heavy)
        self.setup_thruster_configuration()
        
        self.get_logger().info('NMPC Controller initialized')
    
    def setup_thruster_configuration(self):
        # BlueROV2 Heavy thruster configuration
        # 8 thrusters: 4 horizontal (vectored), 4 vertical
        
        # Thruster positions relative to center of mass [x, y, z]
        self.thruster_positions = np.array([
            [0.22, 0.22, 0.0],   # Thruster 0: Front-right horizontal
            [0.22, -0.22, 0.0],  # Thruster 1: Front-left horizontal  
            [-0.22, 0.22, 0.0],  # Thruster 2: Rear-right horizontal
            [-0.22, -0.22, 0.0], # Thruster 3: Rear-left horizontal
            [0.15, 0.15, 0.0],   # Thruster 4: Front-right vertical
            [0.15, -0.15, 0.0],  # Thruster 5: Front-left vertical
            [-0.15, 0.15, 0.0],  # Thruster 6: Rear-right vertical
            [-0.15, -0.15, 0.0]  # Thruster 7: Rear-left vertical
        ])
        
        # Thruster force directions [fx, fy, fz]
        self.thruster_directions = np.array([
            [0.707, -0.707, 0.0],  # Thruster 0: 45° angle
            [0.707, 0.707, 0.0],   # Thruster 1: -45° angle
            [-0.707, -0.707, 0.0], # Thruster 2: 135° angle
            [-0.707, 0.707, 0.0],  # Thruster 3: -135° angle
            [0.0, 0.0, 1.0],       # Thruster 4: Vertical up
            [0.0, 0.0, 1.0],       # Thruster 5: Vertical up
            [0.0, 0.0, 1.0],       # Thruster 6: Vertical up
            [0.0, 0.0, 1.0]        # Thruster 7: Vertical up
        ])
        
        # Build thruster allocation matrix
        self.build_allocation_matrix()
    
    def build_allocation_matrix(self):
        # Build the 6DOF allocation matrix for force/torque to thruster mapping
        num_thrusters = len(self.thruster_positions)
        self.allocation_matrix = np.zeros((6, num_thrusters))
        
        for i in range(num_thrusters):
            pos = self.thruster_positions[i]
            direction = self.thruster_directions[i]
            
            # Force components
            self.allocation_matrix[0, i] = direction[0]  # Fx
            self.allocation_matrix[1, i] = direction[1]  # Fy
            self.allocation_matrix[2, i] = direction[2]  # Fz
            
            # Torque components (cross product of position and force)
            torque = np.cross(pos, direction)
            self.allocation_matrix[3, i] = torque[0]  # Tx (roll)
            self.allocation_matrix[4, i] = torque[1]  # Ty (pitch)
            self.allocation_matrix[5, i] = torque[2]  # Tz (yaw)
    
    def odom_callback(self, msg):
        # Extract state from odometry
        pos = msg.pose.pose.position
        orient = msg.pose.pose.orientation
        lin_vel = msg.twist.twist.linear
        ang_vel = msg.twist.twist.angular
        
        # Convert quaternion to euler angles
        euler = euler_from_quaternion([orient.x, orient.y, orient.z, orient.w])
        
        # Update state vector
        self.current_state = np.array([
            pos.x, pos.y, pos.z,           # Position
            euler[0], euler[1], euler[2],  # Orientation (roll, pitch, yaw)
            lin_vel.x, lin_vel.y, lin_vel.z, # Linear velocity
            ang_vel.x, ang_vel.y, ang_vel.z  # Angular velocity
        ])
    
    def cmd_vel_callback(self, msg):
        # Convert velocity command to reference trajectory
        self.generate_reference_from_velocity(msg)
    
    def target_pose_callback(self, msg):
        # Generate reference trajectory to target pose
        self.generate_reference_from_pose(msg)
    
    def generate_reference_from_velocity(self, cmd_vel):
        # Simple velocity-based reference generation
        current_pos = self.current_state[:6]
        
        self.reference_trajectory = np.zeros((self.N, self.state_size))
        
        for i in range(self.N):
            # Propagate forward with constant velocity
            dt_ahead = i * self.dt
            
            # Position integration
            ref_state = current_pos.copy()
            ref_state[0] += cmd_vel.linear.x * dt_ahead   # x
            ref_state[1] += cmd_vel.linear.y * dt_ahead   # y
            ref_state[2] += cmd_vel.linear.z * dt_ahead   # z
            ref_state[5] += cmd_vel.angular.z * dt_ahead  # yaw
            
            # Velocity reference
            ref_vel = np.array([cmd_vel.linear.x, cmd_vel.linear.y, cmd_vel.linear.z,
                               cmd_vel.angular.x, cmd_vel.angular.y, cmd_vel.angular.z])
            
            self.reference_trajectory[i] = np.concatenate([ref_state, ref_vel])
    
    def generate_reference_from_pose(self, target_pose):
        # Generate smooth trajectory to target pose
        if len(self.current_state) == 0:
            return
            
        # Extract target state
        target_euler = euler_from_quaternion([
            target_pose.pose.orientation.x,
            target_pose.pose.orientation.y,
            target_pose.pose.orientation.z,
            target_pose.pose.orientation.w
        ])
        
        target_state = np.array([
            target_pose.pose.position.x,
            target_pose.pose.position.y,
            target_pose.pose.position.z,
            target_euler[0], target_euler[1], target_euler[2],
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0  # Zero velocity at target
        ])
        
        # Generate smooth trajectory
        self.reference_trajectory = np.zeros((self.N, self.state_size))
        
        for i in range(self.N):
            alpha = min(1.0, i / float(self.N - 1))
            self.reference_trajectory[i] = (1 - alpha) * self.current_state + alpha * target_state
    
    def control_loop(self):
        if self.reference_trajectory is None:
            return
            
        try:
            # Solve NMPC optimization problem
            optimal_controls = self.solve_nmpc()
            
            if optimal_controls is not None:
                # Convert to thruster commands
                thruster_forces = self.allocate_thrusters(optimal_controls[0])
                
                # Publish thruster commands
                self.publish_thruster_commands(thruster_forces)
                
        except Exception as e:
            self.get_logger().error(f'Error in control loop: {str(e)}')
    
    def solve_nmpc(self):
        # Define optimization variables
        # Controls: [fx, fy, fz, tx, ty, tz] for each control step
        num_controls = self.M * self.control_size
        
        # Initial guess
        u0 = np.zeros(num_controls)
        
        # Bounds
        bounds = []
        for _ in range(self.M):
            bounds.extend([self.force_limits] * 3)  # Force limits
            bounds.extend([self.torque_limits] * 3)  # Torque limits
        
        # Solve optimization
        try:
            result = opt.minimize(
                self.cost_function,
                u0,
                method='SLSQP',
                bounds=bounds,
                options={'maxiter': 50, 'ftol': 1e-6}
            )
            
            if result.success:
                controls = result.x.reshape((self.M, self.control_size))
                return controls
            else:
                self.get_logger().warn('NMPC optimization failed')
                return None
                
        except Exception as e:
            self.get_logger().error(f'NMPC optimization error: {str(e)}')
            return None
    
    def cost_function(self, u_flat):
        # Reshape control inputs
        controls = u_flat.reshape((self.M, self.control_size))
        
        # Simulate forward
        states = self.simulate_forward(controls)
        
        # Calculate cost
        cost = 0.0
        
        # State tracking cost
        Q = np.diag([10, 10, 10, 1, 1, 5, 1, 1, 1, 0.1, 0.1, 0.1])  # State weights
        
        for i in range(min(self.N, len(states))):
            if i < len(self.reference_trajectory):
                state_error = states[i] - self.reference_trajectory[i]
                cost += state_error.T @ Q @ state_error
        
        # Control effort cost
        R = np.diag([0.1, 0.1, 0.1, 0.01, 0.01, 0.01])  # Control weights
        
        for i in range(self.M):
            cost += controls[i].T @ R @ controls[i]
        
        # Control smoothness cost
        for i in range(1, self.M):
            control_diff = controls[i] - controls[i-1]
            cost += 0.1 * (control_diff.T @ control_diff)
        
        return cost
    
    def simulate_forward(self, controls):
        # Simulate vehicle dynamics forward
        states = []
        current_state = self.current_state.copy()
        
        for i in range(self.N):
            # Get control input (repeat last control if needed)
            control_idx = min(i, self.M - 1)
            u = controls[control_idx] if i < self.M else np.zeros(self.control_size)
            
            # Integrate dynamics
            current_state = self.integrate_dynamics(current_state, u, self.dt)
            states.append(current_state.copy())
        
        return np.array(states)
    
    def integrate_dynamics(self, state, control, dt):
        # Simple Euler integration of 6DOF underwater vehicle dynamics
        
        # Extract state components
        pos = state[:3]
        euler = state[3:6]
        lin_vel = state[6:9]
        ang_vel = state[9:12]
        
        # Forces and torques
        forces = control[:3]
        torques = control[3:6]
        
        # Add drag forces
        drag_forces = -np.array(self.drag_coeffs[:3]) * lin_vel * np.abs(lin_vel)
        drag_torques = -np.array(self.drag_coeffs[3:6]) * ang_vel * np.abs(ang_vel)
        
        total_forces = forces + drag_forces
        total_torques = torques + drag_torques
        
        # Acceleration (simplified, ignoring Coriolis and added mass effects)
        lin_acc = total_forces / self.mass
        ang_acc = total_torques / (self.mass * self.length * self.length / 12.0)  # Simplified inertia
        
        # Integration
        new_pos = pos + lin_vel * dt
        new_euler = euler + ang_vel * dt
        new_lin_vel = lin_vel + lin_acc * dt
        new_ang_vel = ang_vel + ang_acc * dt
        
        # Normalize angles
        new_euler[0] = self.normalize_angle(new_euler[0])  # roll
        new_euler[1] = self.normalize_angle(new_euler[1])  # pitch
        new_euler[2] = self.normalize_angle(new_euler[2])  # yaw
        
        return np.concatenate([new_pos, new_euler, new_lin_vel, new_ang_vel])
    
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def allocate_thrusters(self, desired_wrench):
        # Solve thruster allocation: minimize ||T * f - w||^2 + λ||f||^2
        # where T is allocation matrix, f is thruster forces, w is desired wrench
        
        try:
            # Use pseudo-inverse for initial solution
            pinv_T = np.linalg.pinv(self.allocation_matrix)
            thruster_forces = pinv_T @ desired_wrench
            
            # Apply thruster limits
            max_force = self.max_thrust * 50.0  # Convert to Newtons (approximate)
            thruster_forces = np.clip(thruster_forces, -max_force, max_force)
            
            return thruster_forces
            
        except Exception as e:
            self.get_logger().error(f'Thruster allocation error: {str(e)}')
            return np.zeros(8)
    
    def publish_thruster_commands(self, thruster_forces):
        # Convert forces to PWM values
        pwm_values = []
        
        for force in thruster_forces:
            # Convert force to normalized value (-1 to 1)
            max_force = self.max_thrust * 50.0
            normalized = force / max_force
            normalized = max(-1.0, min(1.0, normalized))
            
            # Convert to PWM (1100-1900, center at 1500)
            pwm = int(1500 + normalized * 400)
            pwm_values.append(pwm)
        
        # Create thruster command message
        cmd_msg = ThrusterCommand()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.header.frame_id = 'base_link'
        
        cmd_msg.pwm_values = pwm_values
        cmd_msg.thruster_names = [
            'thruster_front_right', 'thruster_front_left',
            'thruster_rear_right', 'thruster_rear_left',
            'thruster_vertical_front_right', 'thruster_vertical_front_left',
            'thruster_vertical_rear_right', 'thruster_vertical_rear_left'
        ]
        
        # Set timeout
        cmd_msg.timeout.sec = 0
        cmd_msg.timeout.nanosec = 500000000  # 0.5 seconds
        cmd_msg.emergency_stop = False
        
        self.thruster_cmd_pub.publish(cmd_msg)

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = NMPCControllerNode()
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