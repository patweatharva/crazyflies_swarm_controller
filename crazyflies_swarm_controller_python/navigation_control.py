#!/usr/bin/env python
import numpy as np


class ProportionalController:
    def __init__(self, max_vel=10.0, threshold = 2):
        self.max_vel = max_vel
        self.threshold = threshold
        

    def compute_vel(self, pose: np.ndarray, goal: np.ndarray, distance_to_goal: float):
        """
        Computes the error between goal and current pose and calculates the velocity for
        x, y using a proportional controller

        Args:
        pose: np.ndarray
        goal: np.ndarray
        distance_to_goal: float

        Returns:
        vel: np.ndarray
        """

        if distance_to_goal > self.threshold:
            err = (goal - pose)/ distance_to_goal
        
        else:
            err = (goal - pose)/self.threshold
        return self.max_vel * err