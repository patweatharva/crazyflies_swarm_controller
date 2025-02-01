#!/usr/bin/env python3

from crazyflies_swarm_controller_python.boid import Boid
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import Twist, Point, PoseStamped
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterEvent
from visualization_msgs.msg import MarkerArray, Marker
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Header
import numpy as np
from crazyflies_swarm_controller.msg import PerceptiveField
import os
import yaml
from crazyflie_interfaces.srv import Takeoff, Land, NotifySetpointsStop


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

        self.hover = False

        # Load parameters from the YAML file
        try:
            params, self.view_radius = self.load_yaml_params(yaml_file)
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

        # Get params from the global server
        #! TODO: Use this service method to get all the params i.e. all weights, view radius, ...
        self.mode = None
        self.params_client = self.create_client(GetParameters,
                                         '/boid_params/get_parameters')
        
        while not self.params_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not available, waiting again...')

        self.land_client = self.create_client(Land, f"/{self.name}/land")
        self.notify_client = self.create_client(NotifySetpointsStop, f"/{self.name}/notify_setpoints_stop")

        self.land_client.wait_for_service()
        
        request = GetParameters.Request()
        request.names = ['mode']
        
        future = self.params_client.call_async(request)
        # future.add_done_callback(self.callback_param_service)
        rclpy.spin_until_future_complete(self, future)
        self.callback_param_service(future)

        # Declare and retrieve the 'is_stubborn' parameter
        self.declare_parameter('is_stubborn', False)  # Default to False if not set
        self.is_stubborn = self.get_parameter('is_stubborn').get_parameter_value().bool_value

        # Initialize Boid
        self.robot = Boid(id=self.robot_id, initial_vel=initial_vel, cmd_vel_freq=None, 
                          max_speed=self.max_speed, mode= self.mode, is_stubborn = self.is_stubborn, logging=True, logger=self.get_logger().info)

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
        self.initial_position = None

        self.land = False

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
        self.timer = self.create_timer(0.05, self.publish_visualizations)
        self.velocities = None

    def load_yaml_params(self, yaml_file):
        """
        Load parameters from a YAML file located in the config directory.

        Args:
            yaml_file (str): Path to the YAML file.

        Returns:
            dict: Parameters loaded from the YAML file.
            view_radius
        """
        try:
            with open(yaml_file, 'r') as file:
                params = yaml.safe_load(file)
                boid_params = params.get('boid_params', {}).get('ros__parameters', {})
                view_radius = params.get('perceptive_field_node', {}).get('ros__parameters', {}).get('view_radius', 5.0)
                return boid_params, view_radius
            
        except Exception as e:
            self.get_logger().error(f"Error reading YAML file: {e}")
            return {}, 5.0
        
    def callback_param_service(self, future):
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().warn("service call failed %r" % (e,))
        else:
            self.mode = result.values[0].string_value
            # self.get_logger().info("Got global param: %s" % (self.mode,))


    def publish_cmd_vel(self, vel: np.ndarray):
        """
        Publish the velocity command to the topic

        Args:
            vel (1 by 2 array): np.ndarray
        """
        cmd = Twist()
        if not self.hover:
            cmd.linear.z = 0.1
            self.cmd_vel_pub.publish(cmd)
            self.hover = True
            
        if not self.land:
            cmd.linear.x = vel[0, 0]
            cmd.linear.y = vel[0, 1]
            self.cmd_vel_pub.publish(cmd)
        else:
            # self.get_logger().info(f"Landing {self.name}")
            # req = NotifySetpointsStop.Request()
            # self.notify_client.call_async(req)
            # req = Land.Request()
            # req.height = 0.0
            # req.duration = rclpy.duration.Duration(seconds=2.0).to_msg()
            # self.land_client.call_async(req)
            # self.cf_has_taken_off = False
            # self.received_first_cmd_vel = False
            cmd.linear.x = 0
            cmd.linear.y = 0
            cmd.linear.z = -0.5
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
            elif parameter.name == 'rendezvous_toogle':
                updated_params['rendezvous_toogle'] = parameter.value.bool_value
            elif parameter.name == 'landing':
                self.land = parameter.value.bool_value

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
        Callback of the perceptive field topic. This is the main control loop.
        
        """
        
        if self.mode == "swarm":
            self.run_swarm(msg)
        elif self.mode == "formation_control" or self.mode == "rendezvous":
            self.run_consensus(msg)

    def run_swarm(self, msg):
        """
        Main control loop for the swarm behaviour.
        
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

        self.update_path(odom.pose.pose.position)
        self.velocities = vels

    def run_consensus(self, msg):
        """
        Main control loop for consensus mode.
        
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

        des_offset = np.array([[msg.formation_pose[0].position.x, msg.formation_pose[0].position.y]])
        self.robot.set_desired_offset(des_offset)

        offsets = np.array([[f.position.x, f.position.y] for f in msg.formation_pose[1:]])
        self.robot.set_neighbours_offsets(offsets)

        # self.get_logger().info("Got global param: %s" % (self.robot.mode,))
        total_vel, vels = self.robot.compute_velocity()
        self.publish_cmd_vel(total_vel)

        self.update_path(odom.pose.pose.position)
        self.velocities = vels

    def update_path(self, current_position):
        """
        Update the list of path points with the current position if it has moved
        more than a certain threshold distance.
        """

        if self.initial_position is None:
            self.initial_position = Point(x=current_position.x, y=current_position.y, z=0.0)
            return

        # If the path is empty, add the first point
        if not self.path_points:
            distance = np.sqrt(
            (current_position.x - self.initial_position.x) ** 2 +
            (current_position.y - self.initial_position.y) ** 2
            )
            
            if distance > self.path_update_threshold:
                self.path_points.append(Point(x=current_position.x, y=current_position.y, z=0.0))
            return

        # Calculate the distance from the last point
        last_point = self.path_points[-1]
        distance = np.sqrt(
            (current_position.x - last_point.x) ** 2 + (current_position.y - last_point.y) ** 2
        )

        # Add the point only if the distance exceeds the threshold
        if distance > self.path_update_threshold:
            self.path_points.append(Point(x=current_position.x, y=current_position.y, z=0.0))

            if len(self.path_points) > self.max_path_length:
                self.path_points.pop(0)

    def publish_path_marker(self):
        """
        Publish a line strip marker representing the boid's path.
        """
        
        path_marker = Marker()
        path_marker.header = Header(frame_id="world", stamp=self.get_clock().now().to_msg())
        path_marker.ns = "path"
        path_marker.id = 0
        path_marker.type = Marker.LINE_STRIP
        path_marker.action = Marker.ADD

        # Assign the accumulated path points
        path_marker.points = self.path_points

        # Configure marker appearance
        path_marker.scale.x = 0.05
        path_marker.color.r = self.color[0]
        path_marker.color.g = self.color[1]
        path_marker.color.b = self.color[2]
        path_marker.color.a = 0.5

        self.marker_pub.publish(MarkerArray(markers=[path_marker]))

    def publish_velocity_markers(self, vels):
        """
        Visualizes the boid's velocities in RViz, relative to the robot's base_link frame.

        Args:
            vels (dict): Dictionary of velocities for individual behaviours and overall velocity.
                        Example: {"alignment": [vx, vy], "cohesion": [vx, vy], "separation": [vx, vy], "overall": [vx, vy]}
        """
        # Clear marker array

        marker_array = MarkerArray()
        frame_id = self.get_namespace()

        # Boid's position marker (circle)
        position_marker = Marker()
        position_marker.header.frame_id = frame_id
        position_marker.header.stamp = self.get_clock().now().to_msg()
        position_marker.ns = "boid_range"
        position_marker.id = 0
        position_marker.type = Marker.SPHERE
        position_marker.action = Marker.ADD
        position_marker.pose.position.x = 0.0
        position_marker.pose.position.y = 0.0
        position_marker.pose.position.z = 0.0
        position_marker.scale.x = 0.15
        position_marker.scale.y = 0.15
        position_marker.scale.z = 0.15
        position_marker.color.r = self.color[0]
        position_marker.color.g = self.color[1]
        position_marker.color.b = self.color[2]
        position_marker.color.a = 1.0
        marker_array.markers.append(position_marker)

        # Velocity markers (arrows for each behaviour)
        marker_id = 1
        colors = {
            "alignment": (1.0, 0.0, 0.0),  # Red
            "cohesion": (0.0, 1.0, 0.0),  # Green
            "separation": (0.0, 0.0, 1.0),  # Blue
            "move_to_point": (1.0, 0.5, 0.0),  # Orange
            "obstacle_s2a": (0.5, 0.0, 0.5),  # Purple
            "obstacle_pf": (0.82, 0.77, 0.91), # Light Purple
            "overall": (1.0, 1.0, 0.0),  # Yellow
        }

        for behaviour, velocity in vels.items():
            velocity_marker = Marker()
            velocity_marker.header.frame_id = frame_id
            velocity_marker.header.stamp = self.get_clock().now().to_msg()
            velocity_marker.ns = "boid_velocity"
            velocity_marker.id = marker_id
            velocity_marker.type = Marker.ARROW
            velocity_marker.action = Marker.ADD

            # Start and end points of the arrow
            start_point = Point()
            start_point.x = 0.0 # Always relative to the base_link frame
            start_point.y = 0.0
            start_point.z = 0.0

            end_point = Point()
            end_point.x = velocity[0, 0]
            end_point.y = velocity[0, 1] # Velocity determines the length and direction of the arrow
            end_point.z = 0.0

            velocity_marker.points = [start_point, end_point]
            velocity_marker.scale.x = 0.05  # Shaft diameter
            velocity_marker.scale.y = 0.1  # Head diameter
            velocity_marker.scale.z = 0.1  # Head length

            # Assign color based on behaviour
            color = colors.get(
                behaviour, (0.5, 0.5, 0.5)
            )  # Default to gray if behaviour is unrecognized
            velocity_marker.color.r = color[0]
            velocity_marker.color.g = color[1]
            velocity_marker.color.b = color[2]
            velocity_marker.color.a = 0.8

            marker_array.markers.append(velocity_marker)
            marker_id += 1

        # Publish the marker array
        self.marker_pub.publish(marker_array)

    def publish_visualizations(self):
        """
        Publish all visualization markers (path and velocities) periodically.
        """

        self.publish_path_marker()
        if self.velocities is not None:
            self.publish_velocity_markers(self.velocities)



def main(args=None):
    """
    Main function to initialize the ROS wrapper for one robot
    """

    rclpy.init(args=args)
    node = BoidROSWrapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
