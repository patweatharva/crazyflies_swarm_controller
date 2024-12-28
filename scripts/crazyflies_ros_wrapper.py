#!/usr/bin/env python3

from crazyflies_swarm_controller_python.boid import Boid
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist, Point, PoseStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray, Marker
from std_msgs.msg import Float64
import numpy as np
from crazyflies_swarm_controller.msg import PerceptiveField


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

        # Parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('view_radius', 0.5),
                ('max_speed', 3.0),
                ('init_vel_x', 0.0),
                ('init_vel_y', 0.0)
            ]
        )

        # self.number_of_robots = self.get_parameter('num_of_robots').get_parameter_value().integer_value
        self.view_radius = self.get_parameter('view_radius').get_parameter_value().double_value
        self.max_speed = self.get_parameter('max_speed').get_parameter_value().double_value
        initial_vel = np.array([[
            self.get_parameter('init_vel_x').get_parameter_value().double_value,
            self.get_parameter('init_vel_y').get_parameter_value().double_value
        ]])

        # Initialize Boid
        self.robot = Boid(id=self.robot_id, initial_vel=initial_vel, cmd_vel_freq=None, max_speed=self.max_speed)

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
        self.goal_sub = self.create_subscription(PoseStamped, '/move_base_simple/goal', self.goal_callback, 10)
        self.param_sub = self.create_subscription(Float64, '/parameter_updates', self.param_callback, 10)

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, f'/{self.name}/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, f'/{self.name}/markers', 10)

        # Timer
        self.timer = self.create_timer(0.1, self.publish_visualizations)
        self.velocities = None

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

    def param_callback(self, msg):
        """
        Updates flocking parameters
        """

        pass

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

        self.get_logger().info(f"Received {msg.pose.pose.position.x} , {msg.pose.pose.position.y} for robot {self.robot_id}")
        position = np.array([[msg.pose.pose.position.x, msg.pose.pose.position.y]])
        velocity = np.array([[msg.twist.twist.linear.x, msg.twist.twist.linear.y]])
        self.robot.set_pos(position)
        self.robot.set_vel(velocity)

    def pf_callback(self, msg):
        """
        Callback of the perceptive field topic. It contains odom of the robot and its neighbours and obstacles.
        This will be used as the main control loop.
        
        """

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
        self.publish_cmd_vel(total_vel)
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
