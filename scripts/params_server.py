#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterEvent

class BoidParametersNode(Node):
    def __init__(self):
        super().__init__('boid_parameters_node')

        # Declare parameters
        self.declare_parameter('separation_weight', 0.5)
        self.declare_parameter('alignment_weight', 0.2)
        self.declare_parameter('cohesion_weight', 0.2)
        self.declare_parameter('move_to_point_weight', 0.4)
        self.declare_parameter('avoid_obstacles_weight', 0.5)
        self.declare_parameter('obstacle_pf_weight', 0.0)
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('min_distance', 1.0)
        self.declare_parameter('perceptive_radius', 1.5)
        self.declare_parameter('fov_alpha', 1.0)
        self.declare_parameter('fov_azimuth', 1.0)

        # Log parameters
        self.log_parameters()

    def log_parameters(self):
        self.get_logger().info(f"separation_weight: {self.get_parameter('separation_weight').value}")
        self.get_logger().info(f"alignment_weight: {self.get_parameter('alignment_weight').value}")
        self.get_logger().info(f"cohesion_weight: {self.get_parameter('cohesion_weight').value}")
        self.get_logger().info(f"move_to_point_weight: {self.get_parameter('move_to_point_weight').value}")
        self.get_logger().info(f"avoid_obstacles_weight: {self.get_parameter('avoid_obstacles_weight').value}")
        self.get_logger().info(f"obstacle_pf_weight: {self.get_parameter('obstacle_pf_weight').value}")
        self.get_logger().info(f"max_speed: {self.get_parameter('max_speed').value}")
        self.get_logger().info(f"min_distance: {self.get_parameter('min_distance').value}")
        self.get_logger().info(f"perceptive_radius: {self.get_parameter('perceptive_radius').value}")
        self.get_logger().info(f"fov_alpha: {self.get_parameter('fov_alpha').value}")
        self.get_logger().info(f"fov_azimuth: {self.get_parameter('fov_azimuth').value}")

def main(args=None):
    rclpy.init(args=args)

    node = BoidParametersNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
