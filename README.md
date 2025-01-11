# Crazyflies Swarm Controller

## Overview
This ROS2 package is used for controlling a swarm of crazyflies using Reynolds' rules and consensus protocol

## Configuration File
Specify the mode you want to use in the `config/swarm.yaml` file. Valid mode parameters are `swarm`, `formation_control`, and `rendezvous`. 
You can also specify other parameters such as behaviour weights, adjacency matrix, and perceptive field radius in the config file. You may need to specify some parameter twice, but this will be fixed in later commits.

## How To Run
> [!NOTE]
> Before running the command shown below, make sure that the absolute paths in `launch/simulation_launch.py` are correct.
Build the package using

```
colcon build --merge-install --symlink-install --packages-select crazyflies_swarm_controller 
```

Start the simulator and the swarm controller using the following command
```bash
ros2 launch crazyflies_swarm_controller swarm_control_launch.py 
```

