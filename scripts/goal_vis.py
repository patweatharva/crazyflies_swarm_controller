#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker

class GoalMarkerPublisher(Node):
    def __init__(self):
        super().__init__('goal_marker_publisher')

        # Parameters
        self.marker_ns = self.declare_parameter('marker_namespace', 'goal_marker').get_parameter_value().string_value
        self.marker_topic = self.declare_parameter('marker_topic', '/goal_marker').get_parameter_value().string_value
        self.goal_topic = self.declare_parameter('goal_topic', '/goal_pose').get_parameter_value().string_value

        # Publisher
        self.marker_pub = self.create_publisher(Marker, self.marker_topic, 10)

        # Subscriber
        self.create_subscription(PoseStamped, self.goal_topic, self.goal_callback, 10)

        self.get_logger().info("Goal Marker Publisher initialized.")

    def goal_callback(self, msg):
        """
        Callback for the goal topic. Publishes a visualization marker.
        """
        self.get_logger().info(f"Received goal at: x={msg.pose.position.x}, y={msg.pose.position.y}")
        marker = self.create_marker(msg)
        self.marker_pub.publish(marker)

    def create_marker(self, goal_msg):
        """
        Create a visualization marker for the goal.
        """
        marker = Marker()
        marker.header.frame_id = goal_msg.header.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = self.marker_ns
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Position
        marker.pose.position = goal_msg.pose.position
        marker.pose.orientation = goal_msg.pose.orientation

        # Marker size
        marker.scale.x = 0.5
        marker.scale.y = 0.5
        marker.scale.z = 0.5

        # Marker color
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.4

        # Lifetime of the marker (set to 0 for persistence)
        marker.lifetime = rclpy.duration.Duration(seconds=0).to_msg()

        return marker

def main(args=None):
    rclpy.init(args=args)

    try:
        node = GoalMarkerPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
