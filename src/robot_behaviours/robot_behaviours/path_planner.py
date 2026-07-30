#!/usr/bin/env python3

import heapq
import math


class AStarPlanner:

    def __init__(self, obstacle_threshold=50):
        """
        obstacle_threshold:
            Occupancy values >= this are considered occupied.

        OccupancyGrid:
            -1   unknown
             0   free
            100  occupied
        """

        self.obstacle_threshold = obstacle_threshold

    # ------------------------------------------------------------------
    # Main planner
    # ------------------------------------------------------------------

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

            Raises ValueError if no path exists.
        """

        height, width = grid.shape

        # Validate start and goal
        if not self.is_valid_cell(start, grid):
            raise ValueError(
                f'Start cell {start} is invalid.'
            )

        if not self.is_valid_cell(goal, grid):
            raise ValueError(
                f'Goal cell {goal} is invalid.'
            )

        # Priority queue
        open_set = []

        heapq.heappush(
            open_set,
            (0.0, start)
        )

        # Cost from start
        g_cost = {
            start: 0.0
        }

        # Parent relationship
        came_from = {}

        while open_set:

            _, current = heapq.heappop(open_set)

            # Goal reached
            if current == goal:
                return self.reconstruct_path(
                    came_from,
                    current
                )

            for neighbor, movement_cost in self.get_neighbors(
                current,
                grid
            ):

                tentative_g = (
                    g_cost[current]
                    + movement_cost
                )

                if (
                    neighbor not in g_cost
                    or tentative_g < g_cost[neighbor]
                ):

                    came_from[neighbor] = current
                    g_cost[neighbor] = tentative_g

                    f_cost = (
                        tentative_g
                        + self.heuristic(
                            neighbor,
                            goal
                        )
                    )

                    heapq.heappush(
                        open_set,
                        (f_cost, neighbor)
                    )

        # No path found
        raise ValueError(
            f'No path found from {start} to {goal}.'
        )

    # ------------------------------------------------------------------
    # Neighbor generation
    # ------------------------------------------------------------------

    def get_neighbors(self, cell, grid):

        x, y = cell

        neighbors = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),

            (-1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)),
            (1, 1, math.sqrt(2)),
        ]

        result = []

        height, width = grid.shape

        for dx, dy, cost in neighbors:

            nx = x + dx
            ny = y + dy

            if nx < 0 or nx >= width:
                continue

            if ny < 0 or ny >= height:
                continue

            if not self.is_valid_cell(
                (nx, ny),
                grid
            ):
                continue

            result.append(
                ((nx, ny), cost)
            )

        return result

    # ------------------------------------------------------------------
    # Cell validation
    # ------------------------------------------------------------------

    def is_valid_cell(self, cell, grid):

        x, y = cell

        height, width = grid.shape

        if x < 0 or x >= width:
            return False

        if y < 0 or y >= height:
            return False

        value = grid[y, x]

        # IMPORTANT:
        # Unknown cells are NOT traversable.
        if value < 0:
            return False

        # Occupied cells are NOT traversable.
        if value >= self.obstacle_threshold:
            return False

        return True

    # ------------------------------------------------------------------
    # Heuristic
    # ------------------------------------------------------------------

    def heuristic(self, a, b):

        dx = a[0] - b[0]
        dy = a[1] - b[1]

        return math.sqrt(
            dx * dx + dy * dy
        )

    # ------------------------------------------------------------------
    # Path reconstruction
    # ------------------------------------------------------------------

    def reconstruct_path(self, came_from, current):

        path = [current]

        while current in came_from:

            current = came_from[current]
            path.append(current)

        path.reverse()

        return path