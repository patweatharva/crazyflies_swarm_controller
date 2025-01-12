#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult



class BoidParametersNode(Node):
    def __init__(self):
        super().__init__('boid_parameters_node', allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides = True)

        # Log parameters
        self.log_parameters()
        self.add_on_set_parameters_callback(self.parameter_callback)

    def log_parameters(self):
        """
        Log all dynamically loaded parameters.
        """

        # Retrieve all parameters dynamically
        parameters = self._parameters.items()
        for name, param in parameters:
            self.get_logger().info(f"{name}: {param.value}")
        self.get_logger().info("Param Server Node Initialized")
    
    def parameter_callback(self, params):
        """
        Callback to handle parameter changes.
        """
        for param in params:
            if param.name in self._parameters:
                old_value = self._parameters[param.name].value
                new_value = param.value
                # Log the parameter change
                self.get_logger().info(
                    f"Parameter '{param.name}' changed from {old_value} to {new_value}"
                )
                # Update the parameter value in the node
                self._parameters[param.name] = param
            else:
                # If the parameter is new, log its addition
                self.get_logger().info(f"New parameter '{param.name}' added with value {param.value}")
                self._parameters[param.name] = param

        return SetParametersResult(successful=True)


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
