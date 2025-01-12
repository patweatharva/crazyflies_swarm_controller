# Crazyflies Swarm Controller

## Overview
This ROS2 package is used for controlling a swarm of crazyflies using Reynolds' rules and consensus protocol

## Configuration File
There are three configuration files available, `config/swarm.yaml`, `config/formation.yaml`, and `config/rendezvous.yaml`.
If you want to modify swarming parameters, edit the `config/swarm.yaml` file.
If you want to modify formation control parameters, edit the `config/formation.yaml` file.
If you want to modify rendezvous parameters, edit the `config/rendezvous.yaml` file.

You may need to specify some parameter twice, but this will be fixed in later commits.

## How To Run
> [!NOTE]
> Before running the command shown below, make sure that the absolute paths in `launch/simulation_launch.py` are correct.

Go to your workspace:
```bash
cd <ros_workspace>
```

Build the package using

```bash
colcon build --merge-install --symlink-install --packages-select crazyflies_swarm_controller 
```

Source your workspace after building
```bash
source install/setup.bash
```


Start the simulator and the swarm controller using the following command
```bash
ros2 launch crazyflies_swarm_controller swarm_control_launch.py 
```

If you want to use a consensus-based rendezvous protocol, use the following command
```bash
ros2 launch crazyflies_swarm_controller rendezvous_launch.py 
```

If you want to perform consensus-based formation control, use the following command
```bash
ros2 launch crazyflies_swarm_controller formation_control_launch.py 
```

## Visualization

The communication topology can be visualized in RViz as a marker. Blue edges represent bi-directional communication, where nodes \( i \) and \( j \) both send and receive information. A red edge, depicted as an arrow from node \( i \) to node \( j \), indicates that node \( i \) sends information to node \( j \) without receiving in return.