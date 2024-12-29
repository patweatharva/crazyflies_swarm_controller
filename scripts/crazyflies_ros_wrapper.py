#!/usr/bin/env python3

from crazyflies_swarm_controller_python.boid import Boid
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist, Point, PoseStamped
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterEvent
from visualization_msgs.msg import MarkerArray, Marker
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Float64
import numpy as np
from crazyflies_swarm_controller.msg import PerceptiveField
import os
import yaml


class BoidROSWrapper(Node):
    def __init__(self):
        # Initialize the node with its namespace
        super().__init__('boid_ros_wrapper')

        # Get namespace and parse robot_id
        namespace = self.get_namespace().strip('/')
        try:
            # Assuming the namespace format is `<robot_name>_<robot_id>`
            self.robot_id = int(namespace.split('_')[-1])
        except (ValueError, IndexError):
            self.get_logger().error(f"Namespace '{namespace}' does not contain a valid robot_id.")
            raise ValueError("Invalid namespace format. Expected format: '<robot_name>_<robot_id>'")

        # Use robot_id
        self.name = namespace
        self.get_logger().info(f"Initializing BoidROSWrapper for robot_id: {self.robot_id}")

        # Get the YAML file path from the package's config directory
        yaml_file = os.path.join(
            get_package_share_directory('crazyflies_swarm_controller'), 'config', 'swarm.yaml'
        )

        # Load parameters from the YAML file
        try:
            params = self.load_yaml_params(yaml_file)
            if not params:
                raise ValueError("YAML file is empty or parameters not found.")
        except Exception as e:
            self.get_logger().error(f"Failed to load parameters: {e}")
            return

        # Validate critical parameters
        try:
            self.max_speed = params['max_speed']
        except KeyError:
            self.get_logger().error("Missing 'max_speed' parameter in YAML configuration.")
            raise

        initial_vel = np.array([[0, 0]])

        # Initialize Boid
        self.robot = Boid(id=self.robot_id, initial_vel=initial_vel, cmd_vel_freq=None, max_speed=self.max_speed)

        # Update params
        try:
            self.robot.update_params(params)
        except Exception as e:
            self.get_logger().error(f"Error updating Boid parameters: {e}")
            return

        # Path tracking
        self.path_points = []
        self.path_update_threshold = 0.1
        self.max_path_length = 1000

        # Generate random color
        np.random.seed(self.robot_id)
        self.color = np.random.rand(3)

        # Subscribers
        # self.odom_sub = self.create_subscription(Odometry, f'/{self.name}/odom', self.odom_callback, 10)
        self.pf_sub = self.create_subscription(PerceptiveField, f'/{self.name}/pf', self.pf_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        
        # Subscribe to parameter events
        qos_profile = QoSProfile(
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST
        )
        self.create_subscription(ParameterEvent, '/parameter_events', self.param_callback, qos_profile)


        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, f'/{self.name}/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, f'/{self.name}/markers', 10)

        # Timer
        self.timer = self.create_timer(0.1, self.publish_visualizations)
        self.velocities = None

    def load_yaml_params(self, yaml_file):
        """
        Load parameters from a YAML file located in the config directory.

        Args:
            yaml_file (str): Path to the YAML file.

        Returns:
            dict: Parameters loaded from the YAML file.
        """
        try:
            with open(yaml_file, 'r') as file:
                params = yaml.safe_load(file)
                return params.get('boid_params', {}).get('ros__parameters', {})
        except Exception as e:
            self.get_logger().error(f"Error reading YAML file: {e}")
            return {}


    def publish_cmd_vel(self, vel: np.ndarray):
        """
        Publish the velocity command to the topic

        Args:
            vel (1 by 2 array): np.ndarray
        """

        cmd = Twist()
        cmd.linear.x = vel[0, 0]
        cmd.linear.y = vel[0, 1]
        self.cmd_vel_pub.publish(cmd)

    def param_callback(self, msg: ParameterEvent):
        """
        Callback to handle parameter changes from the /parameter_events topic.
        """
        updated_params = {}

        for parameter in msg.changed_parameters:
            if parameter.name == 'separation_weight':
                updated_params['separation_weight'] = parameter.value.double_value
            elif parameter.name == 'alignment_weight':
                updated_params['alignment_weight'] = parameter.value.double_value
            elif parameter.name == 'cohesion_weight':
                updated_params['cohesion_weight'] = parameter.value.double_value
            elif parameter.name == 'move_to_point_weight':
                updated_params['move_to_point_weight'] = parameter.value.double_value
            elif parameter.name == 'avoid_obstacles_weight':
                updated_params['avoid_obstacles_weight'] = parameter.value.double_value
            elif parameter.name == 'max_speed':
                updated_params['max_speed'] = parameter.value.double_value
            elif parameter.name == 'obstacle_pf_weight':
                updated_params['obstacle_pf_weight'] = parameter.value.double_value

        if updated_params:
            self.robot.update_params(updated_params)
            self.get_logger().info(f"Updated parameters: {updated_params}")

    def goal_callback(self, msg: PoseStamped):
        """
        Updates goal for robot
        """

        goal = np.array([[msg.pose.position.x, msg.pose.position.y]])
        self.robot.set_goal(goal)

    def odom_callback(self, msg: Odometry):
        """
        Callback for odometry
        """

        # self.get_logger().info(f"Received {msg.pose.pose.position.x} , {msg.pose.pose.position.y} for robot {self.robot_id}")
        position = np.array([[msg.pose.pose.position.x, msg.pose.pose.position.y]])
        velocity = np.array([[msg.twist.twist.linear.x, msg.twist.twist.linear.y]])
        self.robot.set_pos(position)
        self.robot.set_vel(velocity)

    def pf_callback(self, msg):
        """
        Callback of the perceptive field topic. It contains odom of the robot and its neighbours and obstacles.
        This will be used as the main control loop.
        
        """

        self.get_logger().info(f"All weight parameters: {self.robot.alignment_weight}")
        

        odom = msg.neighbours[0]
        self.odom_callback(odom)

        neighbours = np.array([
            [n.pose.pose.position.x, n.pose.pose.position.y, n.twist.twist.linear.x, n.twist.twist.linear.y]
            for n in msg.neighbours[1:]
        ])
        self.robot.set_neighbours(neighbours)

        obstacles = np.array([[o.position.x, o.position.y] for o in msg.obstacles])
        self.robot.set_obstacles(obstacles)

        total_vel, vels = self.robot.compute_velocity()
        # self.publish_cmd_vel(total_vel)
        self.velocities = vels

    def publish_visualizations(self):
        if self.velocities is not None:
            self.publish_velocity_markers(self.velocities)

    def publish_velocity_markers(self, vels):
        marker_array = MarkerArray()
        frame_id = f"{self.name}/base_link"

        for idx, (key, vel) in enumerate(vels.items()):
            marker = Marker()
            marker.header.frame_id = frame_id
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'velocity'
            marker.id = idx
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            start = Point(x=0.0, y=0.0, z=0.0)
            end = Point(x=vel[0, 0], y=vel[0, 1], z=0.0)
            marker.points = [start, end]
            marker.scale.x = 0.05
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = BoidROSWrapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
