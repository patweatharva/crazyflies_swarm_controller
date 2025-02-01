#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
Implementation of the behaviours of a single boid.
"""


import numpy as np
from .navigation_control import ProportionalController

class Boid:
    def __init__(self, *args, **kwargs):
        self.id = kwargs["id"]
        self.init_vel = kwargs["initial_vel"]  # 1x2 array
        self.pos = np.empty((1, 2))  # Initialize as 1x2 array

        self.env = None
        self.neighbours = None
        self.obstacles = None
        self.goal = None
        self.des_neighbours_offsets = None
        self.des_offset = None
        self.tolerance = 0.2  # Tolerance threshold to reach goal
        self.crowd_radius = 0.55
        self.obstacle_detection_threshold = 0.35
        self.max_speed = kwargs["max_speed"]
        self.nav_controller = ProportionalController(self.max_speed, self.tolerance)

        # Behavior scaling factors (can be updated through update_params)
        self.separation_weight = 0.5
        self.alignment_weight = 0.1
        self.cohesion_weight = 0.1
        self.goal_weight = 0.3
        self.obstacle_weight = 0.5
        self.obstacles_pf_weight = 0.2
        self.rendezvous_toogle = False

        self.mode = kwargs.get('mode', 'swarm') # swarm, rendezvous, or formation_control
        self.is_stubborn = kwargs.get('is_stubborn', False) # swarm, rendezvous, or formation_control
        self.logger = kwargs.get('logger', print) # stdout
        self.logging = kwargs.get('logging', False) # Flag to specify if you want to see terminal outputs

    def get_pos(self):
        """
        Get the position of the boid.

        Returns:
        pos: np.ndarray
        """
        return self.pos

    def get_vel(self):
        """
        Get the velocity of the boid.

        Returns:
        vel: np.ndarray
        """
        return self.vel

    def set_pos(self, pos: np.ndarray):
        """
        Set the position of the boid.

        Args:
        pos: np.ndarray
        """
        self.pos = pos

    def set_vel(self, vel: np.ndarray):
        """
        Set the velocity of the boid.

        Args:
        vel: np.ndarray
        """
        self.vel = vel

    def set_env(self, env: np.ndarray):
        """
        Set the map of the environment as seen by boid.

        Args:
        env: np.ndarray
        """
        self.env = env

    def set_neighbours(self, neighbours: np.ndarray):
        """
        Set the neighbours of the boid.

        Args:
        neighbours: np.ndarray
        """
        self.neighbours = neighbours
        # self.update_weights('neighbours')

    def set_obstacles(self, obstacle_positions: np.ndarray):
        """
        Set the obstacles position wrt the local frame of the boid

        Args:
        obstacle_positions: np.ndarray
        """
        self.obstacles = obstacle_positions
        # self.update_weights('obstacles')

    def set_desired_offset(self, des_offset: np.ndarray):
        """
        Set the desired offset of the boid.

        Args:
        neighbours: np.ndarray
        """
        self.des_offset = des_offset
    
    def set_neighbours_offsets(self, offsets: np.ndarray):
        """
        Set the offsets of neighbours of the boid.

        Args:
        neighbours: np.ndarray
        """
        self.des_neighbours_offsets = offsets

    def set_goal(self, goal: np.ndarray):
        """
        Set the goal of the boid

        Args:
        goal: np.ndarray
        """
        self.goal = goal

    def distance_to_goal(self):
        """Computes the euclidean distance between the current pose and the goal"""
        if self.goal is not None:
            return np.linalg.norm(self.pos - self.goal)

    def get_obstacles_in_fov(self, boid_direction:np.float64, obs_directions:np.ndarray, angle_view=np.deg2rad(5)):
        """
        Count the obstacles within the field of view (FOV) of the boid's direction.

        Args:
            boid_direction (float): The current direction of the boid in radians, in the range [0, 2π).
            obs_directions (np.ndarray): 1D array of obstacle directions in radians, in the range [0, 2π).
            angle_view (float, optional): Half of the FOV angle in radians.

        Returns:
            int: The count of obstacles within the FOV of the boid's direction.
        """
        upper_bound = (boid_direction + angle_view) % (2 * np.pi)
        lower_bound = (boid_direction - angle_view) % (2 * np.pi)

        if lower_bound < upper_bound:
            mask = (obs_directions < upper_bound) & (obs_directions > lower_bound)
        else:
            # Wraparound case: range crosses 0
            mask = (obs_directions < upper_bound) | (obs_directions > lower_bound)
        return np.sum(mask)
    
    def angular_difference(self, angle1:np.float64, angle2:np.float64):
        """
        Calculate the smallest angular difference between two angles.

        Args:
            angle1 (np.float64): The first angle in radians.
            angle2 (np.float64): The second angle in radians.

        Returns:
            float: The smallest angular difference between the two angles in radians, 
                always in the range [0, π].
        """
        diff = abs(angle1 - angle2) % (2 * np.pi)
        return min(diff, 2 * np.pi - diff)
    
    def update_weights(self, tag:str):
        cases = {'neighbours': self.neighbours, 'obstacles': self.obstacles}
        obj = cases[tag]

        if obj is None or obj.shape[0] <= 0:
            return
        
        red_zone_radius = 0.2
        green_zone_radius = red_zone_radius + 0.2
        weights = [0.1, 0.5, 0.8]
        
        # Find the distance to the closest object
        closest_obj = np.linalg.norm(obj, axis=1).min()
        
        # Determine new weights based on distance
        if closest_obj < red_zone_radius:
            weight_idx = 2  # Maximum weight
            goal_weight_idx = 0  # Minimum weight for goal
        elif closest_obj < green_zone_radius:
            weight_idx = 1  # Medium weight
            goal_weight_idx = 1  # Medium weight for goal
        else:
            weight_idx = 0  # Minimum weight for collisions
            goal_weight_idx = 2  # Maximum weight for goal

        # Update weights based on tag
        if tag == 'neighbours':
            self.separation_weight = weights[weight_idx]
        else:
            self.obstacle_weight = self.obstacles_pf_weight = weights[weight_idx]
        
        self.goal_weight = weights[goal_weight_idx]

    def compute_velocity(self):
        """
        Calculate the velocity of the boid depending on the selected mode.

        Returns:
        total_vel: np.ndarray (1x2)
        vels: dict
        """

        if self.mode == "swarm":
            # total_vel, vels = self.compute_swarm_velocity()
            total_vel, vels = self._cmd_vel_total()

        elif self.mode == "rendezvous":
            total_vel, vels = self.compute_rendezvous_velocity()

        elif self.mode == "formation_control":
            total_vel, vels = self.compute_formation_velocity()

        return total_vel, vels
    
    def compute_swarm_velocity(self):
        """
        Calculate the swarm velocity of the boid. Combines all behavior velocities.

        Returns:
        total_vel: np.ndarray (1x2)
        vels: dict
        """

        # Naive approach used for testing purposes.
        separation = self.separation_weight * self._cmd_vel_separation()
        alignment = self.alignment_weight * self._cmd_vel_alignment()
        cohesion = self.cohesion_weight * self._cmd_vel_cohesion()
        goal = self.goal_weight * self._cmd_vel_goal_swarm()
        obstacle_pf = self.obstacles_pf_weight * self._cmd_vel_avoid_obstacle_pf()
        obstacle_s2a = self.obstacle_weight * self._cmd_vel_avoid_obstacle_s2a()

        total_vel = separation + alignment + cohesion + goal + obstacle_pf + obstacle_s2a
        # total_vel += self.vel

        # Limit the magnitude of total_vel to self.max_speed
        magnitude = np.linalg.norm(total_vel)
        # self.logger(self.max_speed)
        if magnitude > self.max_speed:
            total_vel = (total_vel / magnitude) * self.max_speed

        vels = {
            "alignment": alignment,
            "cohesion": cohesion,
            "separation": separation,
            "move_to_point": goal,
            "obstacle_s2a": obstacle_s2a,
            "obstacle_pf": obstacle_pf,
            "overall": total_vel,
        }

        return total_vel, vels
    
    def compute_rendezvous_velocity(self):
        """
        Calculate the velocity of the boid for the rendezvous mode.

        Returns:
        total_vel: np.ndarray (1x2)
        vels: dict
        """
        if not self.rendezvous_toogle:
            # This allow to separete agents and tests rendezvous again if needed 
            # return self.compute_formation_velocity()
            return np.zeros((1,2)), None

        if self.is_stubborn:
            rendezvous = self.goal_weight * self._cmd_vel_goal()
        else:
            rendezvous = self.goal_weight * self._cmd_vel_rendezvous()

        separation = self.separation_weight * self._cmd_vel_separation()
    
        total_vel = rendezvous + separation
        magnitude = np.linalg.norm(total_vel)
        
        if magnitude > self.max_speed:
            total_vel = (total_vel / magnitude) * self.max_speed
        return total_vel, None

    def _cmd_vel_rendezvous(self):
        rendezvous_velocity = np.zeros((1,2))
        if self.neighbours is not None and len(self.neighbours) > 0:
            rendezvous_velocity = np.sum(self.neighbours[:,:2] - self.pos, axis=0, keepdims=True)
        return rendezvous_velocity

    def compute_formation_velocity(self):
        """
        Calculate the formation control velocity of the boid.

        Returns:
        total_vel: np.ndarray (1x2)
        vels: dict
        """

        if self.is_stubborn:
            com = self.goal_weight * self._cmd_vel_goal()
        else:
            com = self.goal_weight * self._cmd_vel_consensus()

        mag_com = np.linalg.norm(com)
        if mag_com > self.max_speed:
            com = (com/mag_com) * self.max_speed

        separation = self.separation_weight * self._cmd_vel_separation()

        total_vel = com + separation
        # Limit the magnitude of total_vel to self.max_speed
        magnitude = np.linalg.norm(total_vel)

        if magnitude > self.max_speed:
            total_vel = (total_vel / magnitude) * self.max_speed

        vels = None

        vels = {
            "separation": separation,
            "move_to_point": com,
            "overall": total_vel,
        }

        return total_vel, vels
    
    def _cmd_vel_consensus(self):

        consensus_velocity = np.zeros((1, 2))  # Initialize as 1x2 array
        if self.neighbours is not None and len(self.neighbours) > 0:
            vels = (self.neighbours[:,:2] - self.pos) - (self.des_neighbours_offsets - self.des_offset)
            consensus_velocity = np.sum(vels, axis=0, keepdims=True)
        return consensus_velocity


    def _cmd_vel_separation(self):
        """
        Calculate the velocity component for the separation behavior.
        Makes the boid move away from nearby neighbors to avoid collisions.

        Returns:
        separation_velocity: np.ndarray (1x2)
        """
        separation_velocity = np.zeros((1, 2))  # Initialize as 1x2 array
        epsilon = 1e-6
        count=0

        if self.neighbours is not None and len(self.neighbours) > 0:
            for neighbour in self.neighbours:
                neighbour_pos = np.array(neighbour[:2]).reshape((1, 2))  # Ensure neighbour_pos is (1x2)
                direction = self.pos.reshape((1, 2)) - neighbour_pos  # Compute direction as (1x2)
                distance = np.linalg.norm(direction)  # Compute the distance

                if distance > epsilon and distance < self.crowd_radius:  # Avoid division by zero and too large distances
                    separation_velocity += direction / (distance**2 + epsilon)  # Inverse square law with epsilon
                    count+=1
            # Normalize by the number of neighbors to get the average velocity component
            if count > 0:
                separation_velocity /= count

        return separation_velocity

    def _cmd_vel_cohesion(self):
        """
        Calculate the velocity component for the cohesion behavior.
        Makes the boid move towards the average position of nearby neighbors.

        Returns:
        cohesion_velocity: np.ndarray (1x2)
        """
        cohesion_velocity = np.zeros((1, 2))  # Initialize as 1x2 array
        if self.neighbours is not None and len(self.neighbours) > 0:
            avg_pos = np.mean(
                [neighbour[:2] for neighbour in self.neighbours], axis=0
            )  # Average position
            avg_pos = avg_pos.reshape(1, 2)  # Ensure 1x2 shape
            cohesion_velocity = (
                avg_pos - self.pos
            )  # Vector towards the average position

        return cohesion_velocity

    def _cmd_vel_alignment(self):
        """
        Calculate the velocity component for the alignment behavior.
        Aligns the boid's velocity with the average velocity of nearby neighbors.

        Returns:
        alignment_velocity: np.ndarray (1x2)
        """
        alignment_velocity = np.zeros((1, 2))  # Initialize as 1x2 array
        if self.neighbours is not None and len(self.neighbours) > 0:
            avg_vel = np.mean(
                [neighbour[2:] for neighbour in self.neighbours], axis=0
            )  # Average velocity
            avg_vel = avg_vel.reshape(1, 2)  # Ensure 1x2 shape
            alignment_velocity = (
                avg_vel - self.vel
            )  # Vector towards aligning velocities

        return alignment_velocity

    def _cmd_vel_goal_swarm(self):
        """
        Calculates the velocity component for reaching the goal.
        Using a proportional controller and arrival method.

        Returns:
        goal_velocity: np.ndarray (1x2)
        """
        if self.goal is not None and self.pos is not None:
            d2g = self.distance_to_goal()
            if d2g < self.tolerance:
                self.goal = None
                return np.zeros((1, 2))
            return self.nav_controller.compute_vel(self.pos, self.goal, d2g)
        else:
            return np.zeros((1, 2))
    
    def _cmd_vel_goal(self):
        """
        Calculates the velocity component for reaching the goal.
        Using a proportional controller and arrival method.

        Returns:
        goal_velocity: np.ndarray (1x2)
        """
        if self.goal is not None and self.pos is not None:
            d2g = self.distance_to_goal()
            return self.nav_controller.compute_vel(self.pos, self.goal, d2g)
        else:
            return np.zeros((1, 2))

    def _cmd_vel_avoid_obstacle_s2a(self):
        """
        Calculates the velocity component for steer the obstacle with less time of collision
        
        Returns:
        avoid_obs_velocity: np.ndarray (1x2)
        """
        avoid_obs_velocity = np.zeros((1, 2))
        angle_step = np.deg2rad(10)

        if self.goal is not None:
            if np.linalg.norm(self.goal - self.pos)  <= self.crowd_radius:
                return avoid_obs_velocity

        if self.obstacles is not None and self.obstacles.shape[0] > 0 and np.any(self.vel != 0) and self.goal is not None:
            min_distance = np.min(np.linalg.norm(self.obstacles, axis=1))
            if min_distance > self.obstacle_detection_threshold * 2:
                return avoid_obs_velocity
            
            boid_direction = np.arctan2(self.vel[0,1], self.vel[0,0]) % (2 * np.pi) # np.float64
            obs_directions = np.arctan2(self.obstacles[:, 1], self.obstacles[:, 0]) % (2 * np.pi) # (N,) 1D np.ndarray

            # Find the best direction with the least obstacles in FOV
            min_count = float('inf')
            best_direction = boid_direction
            for i in range(int(2*np.pi/angle_step)):
                new_direction = (boid_direction + i*angle_step) % (2 * np.pi)
                count = self.get_obstacles_in_fov(new_direction, obs_directions)
                
                if count < min_count:
                    min_count = count
                    best_direction = new_direction
                elif count == min_count:
                    new_diff = self.angular_difference(new_direction, boid_direction)
                    best_diff = self.angular_difference(best_direction, boid_direction)
                    if new_diff < best_diff:
                        best_direction = new_direction

            avoid_obs_velocity = 1/(min_distance + 1e-6) * np.array([[np.cos(best_direction), np.sin(best_direction)]])
        return avoid_obs_velocity
    
    def _cmd_vel_avoid_obstacle_pf(self):
        """
        Calculates the velocity component for avoiding obstacles using the inverse cube law. Creating
        a Potential Field around obstacles

        Returns:
        avoid_obs_velocity: np.ndarray (1x2)
        """
        avoid_obs_velocity = np.zeros((1, 2))
        epsilon = 1e-6

        if self.obstacles is not None and self.obstacles.shape[0] > 0:
            for obstacle in self.obstacles:
                obstacle_pos = np.array(obstacle[:2]).reshape((1, 2))  # Ensure obstacle_pos is (1x2)
                direction = - obstacle_pos  # Compute direction as (1x2)
                distance = np.linalg.norm(direction)  # Compute the distance

                if distance > epsilon and distance < self.obstacle_detection_threshold:  # Avoid division by zero and too large distances
                    avoid_obs_velocity += direction / (distance**2 + epsilon)  # Inverse square law with epsilon

            # Normalize by the number of neighbors to get the average velocity component
            avoid_obs_velocity /= len(self.obstacles)

        return avoid_obs_velocity

    def _cmd_vel_total(self):
        """
        Calculate the total velocity with flexible budgets for obstacle avoidance, separation, and other behaviors.
        Behaviors are grouped into categories, and leftover budget from one group is passed to the next.

        Returns:
        total_vel: np.ndarray (1x2)
        vels: dict containing individual and combined velocities
        """
        def compute_group_velocity(behaviors, budget, vels_dict):
            """
            Compute the total velocity for a group of behaviors with a given budget.

            Args:
            behaviors: list of tuples [(name, behavior_func, weight)]
            budget: float, maximum magnitude for this group
            vels_dict: dict to store individual behavior velocities

            Returns:
            group_vel: np.ndarray (1x2), combined velocity for the group
            remaining_budget: float, unused budget
            """
            group_vel = np.zeros((1, 2))
            for name, behavior_func, weight in behaviors:
                # Compute desired velocity for the behavior
                desired_vel = behavior_func() * weight
                desired_magnitude = np.linalg.norm(desired_vel)

                # Scale if it exceeds the group's budget
                if desired_magnitude > budget:
                    desired_vel = (desired_vel / desired_magnitude) * budget

                # Add to the group's total velocity
                group_vel += desired_vel
                group_magnitude = np.linalg.norm(group_vel)

                # Ensure the group's total velocity does not exceed the budget
                if group_magnitude > budget:
                    group_vel = (group_vel / group_magnitude) * budget

                # Store the scaled velocity for this behavior
                vels_dict[name] = desired_vel

            # Calculate remaining budget
            used_budget = np.linalg.norm(group_vel)
            remaining_budget = max(0, budget - used_budget)

            return group_vel, remaining_budget, vels_dict

        # Initialize total velocity and budgets
        total_vel = np.zeros((1, 2))
        maximum_velocity = self.max_speed
        budget1 = (2 / 3) * maximum_velocity  # Initial budget for obstacle avoidance
        budget2 = (1 / 3) * maximum_velocity  # Initial budget for rest behaviors

        # Define behavior groups
        obstacle_behaviors = [
            ('obstacle_pf', self._cmd_vel_avoid_obstacle_pf, self.obstacles_pf_weight),
            ('separation', self._cmd_vel_separation, self.separation_weight),
            ('obstacle_s2a', self._cmd_vel_avoid_obstacle_s2a, self.obstacle_weight)
        ]
        rest_behaviors = [
            ('move_to_point', self._cmd_vel_goal_swarm, self.goal_weight),
            ('alignment', self._cmd_vel_alignment, self.alignment_weight),
            ('cohesion', self._cmd_vel_cohesion, self.cohesion_weight)
        ]

        # Dictionary to store individual velocities
        vels = {}

        # Compute velocities for the first group (obstacle avoidance)
        obstacle_vel, remaining_budget1, vels = compute_group_velocity(obstacle_behaviors, budget1, vels)

        # Add leftover budget from the first group to the second group's budget
        total_budget2 = budget2 + remaining_budget1

        # Compute velocities for the second group (rest behaviors)
        other_vel, _, vels = compute_group_velocity(rest_behaviors, total_budget2, vels)

        # Combine all the velocities
        total_vel = obstacle_vel + other_vel

        # Ensure the total velocity does not exceed the maximum speed
        total_magnitude = np.linalg.norm(total_vel)
        if total_magnitude > maximum_velocity:
            total_vel = (total_vel / total_magnitude) * maximum_velocity

        # Store the overall velocity
        vels['overall'] = total_vel
        return total_vel, vels
    
    def _cmd_vel_obstacle_helper(self):
        return (self.obstacle_weight * self._cmd_vel_avoid_obstacle_s2a()) + (self.obstacles_pf_weight * self._cmd_vel_avoid_obstacle_pf())

    def update_params(self, params: dict) -> None:
        """
        Update the behavior parameters dynamically.

        Args:
        params: dict
        """
        if "separation_weight" in params:
            self.separation_weight = params["separation_weight"]
        if "alignment_weight" in params:
            self.alignment_weight = params["alignment_weight"]
        if "cohesion_weight" in params:
            self.cohesion_weight = params["cohesion_weight"]
        if "move_to_point_weight" in params:
            self.goal_weight = params["move_to_point_weight"]
        if "avoid_obstacles_weight" in params:
            self.obstacle_weight = params["avoid_obstacles_weight"]
        if "max_speed" in params:
            self.max_speed = params["max_speed"]
        if "obstacle_pf_weight" in params:
            self.obstacles_pf_weight = params["obstacle_pf_weight"]
        if "rendezvous_toogle" in params:
            self.rendezvous_toogle = params['rendezvous_toogle']
