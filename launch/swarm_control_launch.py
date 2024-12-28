from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

def generate_launch_description():
    # Number of robots
    num_instances = 4

    # Path to the other launch file (relative to this file's directory)
    current_dir = os.path.dirname(os.path.realpath(__file__))
    other_launch_file_path = os.path.join(current_dir, 'simulation_launch.py')

    # Include the other launch file with arguments
    include_other_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(other_launch_file_path),
        launch_arguments={'num_rob': str(num_instances)}.items()  # Pass num_instances as num_rob
    )

    # Create a list of Node actions for crazyflies controllers
    crazyflies_nodes = [
        Node(
            package='crazyflies_swarm_controller',
            executable='crazyflies_ros_wrapper.py',
            name=f'crazyfly_controller{i}',    # Unique name for each instance
            namespace=f'cf_{i}',   # Namespace for isolation
            # parameters=[{'param_name': f'value_{i}'}]  
        )
        for i in range(1, num_instances+1)
    ]

    # Add the Perceptive Field Node
    perceptive_field_node = Node(
        package='crazyflies_swarm_controller',
        executable='perceptive_field_node',
        name='perceptive_field_node',
        # namespace='',  
        output='screen',  # Ensures logs appear in the terminal
        parameters=[
            {'num_of_robots': num_instances},
            {'view_radius': 5.0},  
            {'view_fov_alpha': 3.14},  
            {'view_fov_azimuth': 1.57},  
            {'obstacle_threshold': 50.0},  
            {'num_rays': 36},
            {'robot_config': 1}  
        ]
    )
    # Combine all nodes with the included launch file
    return LaunchDescription([include_other_launch] + crazyflies_nodes + [perceptive_field_node])
