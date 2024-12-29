# Crazyflies Swarm Controller

## Overview
This ROS2 package is used for controlling a swarm of crazyflies using Reynolds' rules and consensus protocol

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

