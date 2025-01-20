from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
import yaml
import numpy as np

def load_num_of_robots(yaml_file):
    """Load the number of robots from a YAML configuration file."""
    with open(yaml_file, 'r') as file:
        params = yaml.safe_load(file)
        return params.get('perceptive_field_node', {}).get('ros__parameters', {}).get('num_of_robots', 1)

def load_swarm_params(yaml_file):
    """Load swarm parameters from a YAML configuration file."""
    with open(yaml_file, 'r') as file:
        params = yaml.safe_load(file)
        perceptive_field_params = params.get('perceptive_field_node', {}).get('ros__parameters', {})
        num_of_robots = perceptive_field_params.get('num_of_robots', 1)
        mode = params.get('boid_params', {}).get('ros__parameters', {}).get('mode', 'default')

        # Only load and reshape adjMatrix if the mode is not "swarm"
        zero_column_index = None
        adj_matrix_raw = perceptive_field_params.get('adjMatrix', [])
        if len(adj_matrix_raw) != num_of_robots * num_of_robots:
            raise ValueError(f"Adjacency matrix size {len(adj_matrix_raw)} does not match expected size {num_of_robots * num_of_robots}")
        
        adj_matrix = np.array(adj_matrix_raw).reshape(num_of_robots, num_of_robots)

        # Find the first column with all zeros using NumPy's axis reduction
        zero_columns = np.where(np.all(adj_matrix == 0, axis=0))[0]
        zero_column_index = zero_columns[0] if zero_columns.size > 0 else None
        
        return num_of_robots, mode, zero_column_index

def generate_launch_description():
    # Path to the YAML configuration file
    config_dir = os.path.join(get_package_share_directory('crazyflies_swarm_controller'), 'config')
    swarm_param_file = os.path.join(config_dir, 'rendezvous.yaml')
    
    # Load the number of robots dynamically from YAML
    num_instances, mode, stubborn_node = load_swarm_params(swarm_param_file)

    # Path to the other launch file (relative to this file's directory)
    other_launch_file_path = os.path.join(get_package_share_directory('crazyflies_swarm_controller'), 'launch', 'simulation_launch.py')

    # Include the other launch file with arguments
    include_other_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(other_launch_file_path),
        launch_arguments={'num_rob': str(num_instances)}.items()  # Pass num_instances as num_rob
    )

    if stubborn_node is None:
        # Create a list of Node actions for crazyflies controllers
        crazyflies_nodes = [
            Node(
                package='crazyflies_swarm_controller',
                executable='crazyflies_ros_wrapper.py',
                name=f'crazyfly_controller{i}',    # Unique name for each instance
                namespace=f'cf_{i}',   # Namespace for isolation

            )
            for i in range(1, num_instances+1)
        ]
    else:
        # Handle the stubborn node case
        crazyflies_nodes = []
        for i in range(1, num_instances+1):
            node_parameters = {
                'is_stubborn': True if (i - 1) == stubborn_node else False  # Mark the stubborn node
            }
            crazyflies_nodes.append(
                Node(
                    package='crazyflies_swarm_controller',
                    executable='crazyflies_ros_wrapper.py',
                    name=f'crazyfly_controller{i}',    # Unique name for each instance
                    namespace=f'cf_{i}',               # Namespace for isolation
                    parameters=[node_parameters],
                    
                )
            )

    goal_vis_node = Node(package="crazyflies_swarm_controller", executable='goal_vis.py', name='goal_vis')
    
    params_server_node = Node(package="crazyflies_swarm_controller", executable='params_server.py', name='boid_params',
                              parameters=[swarm_param_file], output='screen')

    # Add the Perceptive Field Node
    perceptive_field_node = Node(
        package='crazyflies_swarm_controller',
        executable='perceptive_field_node',
        name='perceptive_field_node',
        output='screen',  # Ensures logs appear in the terminal
        parameters=[swarm_param_file]  # Load parameters from YAML
    )

    # Combine all nodes with the included launch file
    return LaunchDescription([include_other_launch] + crazyflies_nodes + 
                             [perceptive_field_node, goal_vis_node, params_server_node])
