from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Launch configuration variables
    # spawn_pose_doc = LaunchConfiguration('spawn_pose_doc', default='four_example.txt')
    # env_name = LaunchConfiguration('env_name', default='empty_10x10')
    num_rob = LaunchConfiguration('num_rob', default='3')

    # Shell script logic for waiting for Crazyflies in Gazebo
    # wait_for_cf_gazebo_function = """
    # until gz service -l | grep cf > /dev/null 2>&1; do
    #     echo "waiting for crazyflies in gazebo";
    #     sleep 1;
    # done;
    # """

    # Start Gazebo simulation
    # gazebo_command = [
    #     'bash', '-c',
    #     f"/home/ros/ros_ws/src/mrs_crazyflies/launch/sitl_multiagent_text.sh -m crazyflie -f $(echo $SPAWN_POSE_DOC) -w $(echo $ENV_NAME)"
    # ]
    # gazebo_process = ExecuteProcess(
    #     cmd=gazebo_command,
    #     output='screen'
    # )

    # Start ROS 2 crazyflies server, RViz, and Crazyflie nodes
    crazyflies_command = [
        'bash', '-c',
        "ros2 launch mrs_crazyflies_exp cf_velmux_launch.py"
    ]
    crazyflies_process = ExecuteProcess(
        cmd=crazyflies_command,
        output='screen'
    )

    rosbridge = [
        'bash', '-c',
        "sleep 5; ros2 launch rosbridge_server rosbridge_websocket_launch.xml"
    ]
    rosbridge_process = ExecuteProcess(
        cmd=rosbridge,
        output='screen'
    )

    # Start the map server
    # map_server_command = [
    #     'bash', '-c',
    #     f"{wait_for_cf_gazebo_function} ros2 launch mrs_crazyflies map_server_launch.py map_yaml:=/home/ros/ros_ws/src/mrs_crazyflies/maps/$(echo $ENV_NAME)/$(echo $ENV_NAME).yaml"
    # ]
    # map_server_process = ExecuteProcess(
    #     cmd=map_server_command,
    #     output='screen'
    # )

    return LaunchDescription([
        # Set environment variables
        # SetEnvironmentVariable('SPAWN_POSE_DOC', spawn_pose_doc),
        # SetEnvironmentVariable('ENV_NAME', env_name),
        SetEnvironmentVariable('NUM_ROBOTS', num_rob),

        # Add the processes to the launch description
        # gazebo_process,
        crazyflies_process,
        rosbridge_process
        # map_server_process
    ])
