std_msgs/Header header
# Odometry of the robot and neighbouring boids in the perceptive field in the boid frame
nav_msgs/Odometry[] neighbours
# Obstacles in the perceptive field in the boid frame
geometry_msgs/Pose[] obstacles
# Desired formation pose of the robot in the Tau frame
geometry_msgs/Pose[] formation_pose
