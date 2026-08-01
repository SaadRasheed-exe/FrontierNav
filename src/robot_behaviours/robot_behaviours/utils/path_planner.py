"""
Grid-based path planning utilities.

Pure computation with no ROS dependencies.
"""

import heapq
import math

import numpy as np


class AStarPlanner:
    """Plans paths on occupancy grids using A*."""

    def __init__(
        self,
        obstacle_threshold: int = 50,
        obstacle_inflation_radius: int = 1,
    ):
        """
        Initialize planner.

        Parameters
        ----------
        obstacle_threshold : int
            Occupancy values greater than or equal to this are blocked.
        obstacle_inflation_radius : int
            Inflation radius in grid cells used to expand obstacles so
            planned paths include clearance for robot footprint.
        """
        self.obstacle_threshold = obstacle_threshold
        self.obstacle_inflation_radius = max(0, obstacle_inflation_radius)
        self._inflation_offsets = self._build_inflation_offsets(
            self.obstacle_inflation_radius
        )

    @staticmethod
    def _build_inflation_offsets(radius: int):
        """Return circular neighbor offsets used for obstacle inflation."""
        offsets = []

        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy <= radius * radius:
                    offsets.append((dx, dy))

        return offsets

    def inflate_obstacles(self, grid):
        """Inflate occupied and unknown cells by obstacle_inflation_radius."""
        radius = self.obstacle_inflation_radius

        if radius <= 0:
            return grid

        blocked = (grid < 0) | (grid >= self.obstacle_threshold)
        # blocked = (grid >= self.obstacle_threshold)
        if not blocked.any():
            return grid

        height, width = grid.shape
        inflated = blocked.copy()

        blocked_y, blocked_x = np.nonzero(blocked)

        for y, x in zip(blocked_y, blocked_x):
            for dx, dy in self._inflation_offsets:
                nx = x + dx
                ny = y + dy

                if nx < 0 or nx >= width:
                    continue

                if ny < 0 or ny >= height:
                    continue

                inflated[ny, nx] = True

        inflated_grid = grid.copy()
        inflated_grid[inflated] = self.obstacle_threshold
        return inflated_grid

    def plan(self, grid, start, goal):
        """
        Plan a path using A*.

        Parameters
        ----------
        grid : 2D numpy array
            Occupancy grid.
        start : tuple
            (x, y) grid coordinates.
        goal : tuple
            (x, y) grid coordinates.

        Returns
        -------
        list
            List of (x, y) grid coordinates.

        Raises
        ------
        ValueError
            If no path exists.
        """
        planning_grid = self.inflate_obstacles(grid)

        if not self.is_valid_cell(start, planning_grid):
            raise ValueError(f'Start cell {start} is invalid.')

        if not self.is_valid_cell(goal, planning_grid):
            raise ValueError(f'Goal cell {goal} is invalid.')

        open_set = []
        heapq.heappush(open_set, (0.0, start))

        g_cost = {start: 0.0}
        came_from = {}

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal:
                return self.reconstruct_path(came_from, current)

            for neighbor, movement_cost in self.get_neighbors(
                current,
                planning_grid,
            ):
                tentative_g = g_cost[current] + movement_cost

                if neighbor not in g_cost or tentative_g < g_cost[neighbor]:
                    came_from[neighbor] = current
                    g_cost[neighbor] = tentative_g

                    f_cost = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_cost, neighbor))

        raise ValueError(f'No path found from {start} to {goal}.')

    def get_neighbors(self, cell, grid):
        """Return valid 8-connected neighbors for a grid cell."""
        x, y = cell
        height, width = grid.shape

        neighbor_offsets = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)),
            (1, 1, math.sqrt(2)),
        ]

        neighbors = []

        for dx, dy, cost in neighbor_offsets:
            nx = x + dx
            ny = y + dy

            if nx < 0 or nx >= width:
                continue

            if ny < 0 or ny >= height:
                continue

            if not self.is_valid_cell((nx, ny), grid):
                continue

            neighbors.append(((nx, ny), cost))

        return neighbors

    def is_valid_cell(self, cell, grid):
        """Check whether a cell is inside the map and traversable."""
        x, y = cell
        height, width = grid.shape

        if x < 0 or x >= width:
            return False

        if y < 0 or y >= height:
            return False

        value = grid[y, x]

        if value < 0:
            return False

        if value >= self.obstacle_threshold:
            return False

        return True

    @staticmethod
    def heuristic(a, b):
        """Return Euclidean distance heuristic."""
        dx = a[0] - b[0]
        dy = a[1] - b[1]
        return math.sqrt(dx * dx + dy * dy)

    @staticmethod
    def reconstruct_path(came_from, current):
        """Rebuild path from the predecessor map."""
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()
        return path