#!/usr/bin/env python3

"""
    # {student Agata Mazzani}
    # {student mazzani}
    # {student mazzani@kth.se}
"""

# Python standard library
from math import cos, sin, atan2, fabs

# Numpy
import numpy as np

# "Local version" of ROS messages
from local.geometry_msgs import PoseStamped, Quaternion
from local.sensor_msgs import LaserScan
from local.nav_msgs import OccupancyGrid
from local.map_msgs import OccupancyGridUpdate

from grid_map import GridMap


class Mapping:
    def __init__(self, unknown_space, free_space, c_space, occupied_space, radius, optional=None):
        self.unknown_space = unknown_space
        self.free_space = free_space
        self.c_space = c_space
        self.occupied_space = occupied_space
        self.allowed_values_in_map = {
            "self.unknown_space": self.unknown_space,
            "self.free_space": self.free_space,
            "self.c_space": self.c_space,
            "self.occupied_space": self.occupied_space
        }
        self.radius = radius
        self.__optional = optional
        self.update_min_x = None
        self.update_max_x = None
        self.update_min_y = None
        self.update_max_y = None

    def get_yaw(self, q):
        """Returns the Euler yaw from a quaternion."""
        return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def raytrace(self, start, end):
        """Returns all cells in the grid map that have been traversed from start to end."""
        (start_x, start_y) = start
        (end_x, end_y) = end
        x = start_x
        y = start_y
        (dx, dy) = (fabs(end_x - start_x), fabs(end_y - start_y))
        n = dx + dy
        x_inc = -1 if end_x <= start_x else 1
        y_inc = -1 if end_y <= start_y else 1
        error = dx - dy
        dx *= 2
        dy *= 2

        traversed = []
        for i in range(0, int(n)):
            traversed.append((int(x), int(y)))
            if error > 0:
                x += x_inc
                error -= dy
            else:
                if error == 0: 
                    traversed.append((int(x + x_inc), int(y)))
                y += y_inc
                error += dx
        return traversed

    def add_to_map(self, grid_map, x, y, value):
        """Adds value to index (x, y) in grid_map if index is in bounds."""
        if value not in self.allowed_values_in_map.values():
            raise Exception(f"{value} is not an allowed value to be added to the map. "
                            f"Allowed values are: {self.allowed_values_in_map.keys()}.")
        if self.is_in_bounds(grid_map, x, y):
            grid_map[x, y] = value
            return True
        return False

    def is_in_bounds(self, grid_map, x, y):
        """Returns whether (x, y) is inside grid_map or not."""
        return 0 <= x < grid_map.get_width() and 0 <= y < grid_map.get_height()

    def update_map(self, grid_map, pose, scan):
        robot_yaw = self.get_yaw(pose.pose.orientation)
        robot_x = pose.pose.position.x
        robot_y = pose.pose.position.y
        origin = grid_map.get_origin()
        resolution = grid_map.get_resolution()

        all_x = []
        all_y = []
        celle_occ = []

        for i in range(len(scan.ranges)):
            if scan.ranges[i] <= scan.range_min or scan.ranges[i] >= scan.range_max or scan.ranges[i] is None:
                continue

            teta = scan.angle_min + scan.angle_increment * i
            xr = scan.ranges[i] * cos(teta)
            yr = scan.ranges[i] * sin(teta)

            xg = robot_x + cos(robot_yaw) * xr - sin(robot_yaw) * yr
            yg = robot_y + sin(robot_yaw) * xr + cos(robot_yaw) * yr

            x = int((xg - origin.position.x) / resolution)
            y = int((yg - origin.position.y) / resolution)

            if not self.is_in_bounds(grid_map, x, y):
                continue

            startx = int((robot_x - origin.position.x) / resolution)
            starty = int((robot_y - origin.position.y) / resolution)
            start = (startx, starty)
            end = (x, y)
            celleLibere = self.raytrace(start, end)

            for cella in celleLibere:
                if self.add_to_map(grid_map, cella[0], cella[1], self.free_space):
                    all_x.append(cella[0])
                    all_y.append(cella[1])

            celle_occ.append(end)
            all_x.append(x)
            all_y.append(y)

        for ostacolo in celle_occ:
            self.add_to_map(grid_map, ostacolo[0], ostacolo[1], self.occupied_space)

        all_x = np.array(all_x)
        all_y = np.array(all_y)

        self.update_min_x = int(np.min(all_x))
        self.update_max_x = int(np.max(all_x))
        self.update_min_y = int(np.min(all_y))
        self.update_max_y = int(np.max(all_y))

        update = OccupancyGridUpdate()
        update.x = self.update_min_x
        update.y = self.update_min_y
        update.width = self.update_max_x - self.update_min_x + 1
        update.height = self.update_max_y - self.update_min_y + 1

        update.data = []
        for y in range(update.y, update.y + update.height):
            for x in range(update.x, update.x + update.width):
                update.data.append(grid_map[x, y])

        return grid_map, update

    def inflate_map(self, grid_map):    
        for x in range(grid_map.get_width()):
            for y in range(grid_map.get_height()):
                if grid_map[x, y] == self.occupied_space:
                    for i in range (-self.radius , self.radius + 1):
                        for j in range (-self.radius , self.radius + 1):
                            if (i**2 + j**2) <= self.radius**2:
                                nx = x + i 
                                ny = y + j
                                if self.is_in_bounds(grid_map , nx, ny):
                                    if grid_map[nx, ny] != self.occupied_space:
                                        self.add_to_map(grid_map, nx, ny, self.c_space)

        # Return the inflated map
        return grid_map