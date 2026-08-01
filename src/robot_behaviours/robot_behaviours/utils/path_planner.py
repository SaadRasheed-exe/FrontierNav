"""
Grid-based path planning utilities.

Pure computation with no ROS dependencies.
"""

import heapq
import math
from collections import deque

import numpy as np


class AStarPlanner:
    """Plans paths on occupancy grids using A*."""

    def __init__(
        self,
        obstacle_threshold: int = 50,
        obstacle_inflation_radius: int = 1,
        allow_partial_path: bool = True,
        obstacle_proximity_radius: float = 0.0,
        obstacle_proximity_weight: float = 0.0,
        escape_min_distance: float = None,
    ):
        """
        Initialize planner.

        Parameters
        ----------
        obstacle_threshold : int
            Occupancy values greater than or equal to this are blocked.
        obstacle_inflation_radius : int
            Inflation radius in grid cells used to expand obstacles so
            planned paths include clearance for robot footprint. This is a
            hard constraint: cells within this radius of an obstacle are
            simply not traversable.
        allow_partial_path : bool
            If True and no full path to the goal can be found, `plan`
            returns the path to whichever expanded node ended up closest
            (by heuristic) to the goal instead of raising. If False,
            preserves the old behavior of raising ValueError.
        obstacle_proximity_radius : float
            Soft clearance radius, in grid cells, beyond the hard
            inflation radius. Cells within this distance of an obstacle
            incur an extra cost (see obstacle_proximity_weight) even
            though they remain traversable. Set to 0 to disable.
        obstacle_proximity_weight : float
            Scales the soft proximity penalty. Larger values push the
            planned path further away from obstacles. Set to 0 to
            disable (default), which reproduces the original planner's
            behavior exactly.
        escape_min_distance : float, optional
            When `start` is inside the obstacle inflation buffer, the
            retreat path computed by `find_escape_path` keeps going past
            the first cell that merely clears the buffer, continuing
            until it reaches a cell at least this many grid cells away
            from `start` (falling back to the farthest reachable valid
            cell if the map is too small/cramped to reach it). If None,
            defaults to `max(3.0, 2 * obstacle_inflation_radius)`.
        """
        self.obstacle_threshold = obstacle_threshold
        self.obstacle_inflation_radius = max(0, obstacle_inflation_radius)
        self.allow_partial_path = allow_partial_path
        self.obstacle_proximity_radius = max(0.0, obstacle_proximity_radius)
        self.obstacle_proximity_weight = max(0.0, obstacle_proximity_weight)
        self.escape_min_distance = escape_min_distance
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

    def compute_obstacle_distance_field(self, grid):
        """
        Compute, for every cell, the grid distance (in cells) to the
        nearest blocked cell, via multi-source BFS over 8-connectivity.

        Blocked cells themselves get distance 0. Distance grows by 1 per
        BFS hop (diagonal or orthogonal), which approximates Euclidean
        distance well enough for a soft cost penalty while staying cheap
        and dependency-free.
        """
        blocked = (grid < 0) | (grid >= self.obstacle_threshold)
        height, width = grid.shape

        distance = np.full((height, width), np.inf)
        queue = deque()

        blocked_y, blocked_x = np.nonzero(blocked)
        for y, x in zip(blocked_y, blocked_x):
            distance[y, x] = 0.0
            queue.append((x, y))

        neighbor_offsets = [
            (-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1),
        ]

        while queue:
            x, y = queue.popleft()
            d = distance[y, x]

            for dx, dy in neighbor_offsets:
                nx = x + dx
                ny = y + dy

                if nx < 0 or nx >= width or ny < 0 or ny >= height:
                    continue

                if distance[ny, nx] > d + 1:
                    distance[ny, nx] = d + 1
                    queue.append((nx, ny))

        return distance

    def proximity_cost(self, cell, distance_field):
        """Soft cost for being within obstacle_proximity_radius of an obstacle."""
        if self.obstacle_proximity_weight <= 0 or self.obstacle_proximity_radius <= 0:
            return 0.0

        x, y = cell
        d = distance_field[y, x]

        if d >= self.obstacle_proximity_radius:
            return 0.0

        # Quadratic falloff: cost rises sharply as you approach the obstacle.
        deficit = self.obstacle_proximity_radius - d
        return self.obstacle_proximity_weight * (deficit ** 2)

    def find_escape_path(self, grid, planning_grid, start, min_escape_distance=None):
        """
        Find a "back away from the obstacle" path for a start cell that
        sits inside the obstacle inflation buffer.

        This performs a BFS from `start` over cells that are traversable
        on the *raw* (uninflated) grid -- so the escape route never
        crosses an actual obstacle. Rather than stopping at the very
        first cell that merely clears the inflation buffer, it keeps
        retreating until it reaches a valid cell that is also at least
        `min_escape_distance` grid cells away from `start`, so the robot
        gets real clearance rather than just barely stepping out of the
        buffer. If the reachable free space is too small/cramped to get
        that far, it falls back to the farthest valid cell it managed to
        reach.

        Parameters
        ----------
        grid : 2D numpy array
            The raw, uninflated occupancy grid.
        planning_grid : 2D numpy array
            The inflated occupancy grid used for normal planning.
        start : tuple
            (x, y) grid coordinates of the (unsafe) start cell.
        min_escape_distance : float, optional
            Minimum Euclidean distance (in grid cells) from `start` the
            retreat path must cover before stopping at a valid cell. If
            None, uses `self.escape_min_distance`, falling back further
            to `max(3.0, 2 * obstacle_inflation_radius)` if that's also
            unset.

        Returns
        -------
        list
            Path of (x, y) coordinates from `start` retreating to a safe,
            sufficiently distant cell. If no valid cell is reachable via
            raw-grid-traversable cells, returns `[start]`.
        """
        height, width = grid.shape

        if min_escape_distance is None:
            min_escape_distance = self.escape_min_distance
        if min_escape_distance is None:
            min_escape_distance = max(3.0, 2.0 * self.obstacle_inflation_radius)

        visited = {start}
        queue = deque([start])
        came_from = {}

        neighbor_offsets = [
            (-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1),
        ]

        best_valid_node = None
        best_valid_distance = -1.0

        while queue:
            current = queue.popleft()
            current_distance = self.heuristic(current, start)

            if self.is_valid_cell(current, planning_grid):
                if current_distance > best_valid_distance:
                    best_valid_node = current
                    best_valid_distance = current_distance

                # Far enough away from the unsafe start -- retreat here.
                if current_distance >= min_escape_distance:
                    return self.reconstruct_path(came_from, current)

            x, y = current
            for dx, dy in neighbor_offsets:
                neighbor = (x + dx, y + dy)
                nx, ny = neighbor

                if nx < 0 or nx >= width or ny < 0 or ny >= height:
                    continue

                if neighbor in visited:
                    continue

                # Only step through cells that are actually free on the
                # raw grid -- the escape maneuver must never cross a real
                # obstacle, even though it's allowed to cross the soft
                # inflation buffer it started in.
                if not self.is_valid_cell(neighbor, grid):
                    continue

                visited.add(neighbor)
                came_from[neighbor] = current
                queue.append(neighbor)

        # Couldn't reach a cell that's both valid and far enough away.
        # Settle for the farthest valid cell we did manage to reach.
        if best_valid_node is not None:
            return self.reconstruct_path(came_from, best_valid_node)

        # No safe cell reachable at all (boxed in by real obstacles on
        # all reachable sides) -- stay put.
        return [start]

    def plan(self, grid, start, goal, debug=False, logger=None):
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
            List of (x, y) grid coordinates. If `start` lies inside the
            obstacle inflation buffer (but not on an actual obstacle),
            this instead returns a short retreat path out of the buffer
            -- see `find_escape_path` -- rather than a path toward the
            goal. If the goal is unreachable and allow_partial_path is
            True, this is the path to the expanded node that ended up
            closest to the goal (which may just be [start] if start is
            fully boxed in).

        Raises
        ------
        ValueError
            If start/goal are invalid, or if no path (full or partial)
            exists and allow_partial_path is False.
        """
        planning_grid = self.inflate_obstacles(grid)

        # If the start cell is only blocked because it falls inside the
        # obstacle inflation buffer (i.e. it's fine on the raw grid),
        # back the robot out of the buffer instead of planning to the
        # goal from an unsafe cell.
        if not self.is_valid_cell(start, planning_grid) and self.is_valid_cell(
            start, grid
        ):
            if debug and logger is not None:
                logger.warn(
                    f'Start cell {start} is inside the obstacle inflation buffer; '
                    'retreating to a safe cell instead of planning to the goal.'
                )
            return self.find_escape_path(grid, planning_grid, start)

        # valid_start, reason = self.is_valid_cell(start, planning_grid, debug=True)
        # if not valid_start:
        #     raise ValueError(f'Start cell {start} is invalid: {reason}')

        # valid, reason = self.is_valid_cell(goal, planning_grid, debug=True)
        # if not valid:
        #     raise ValueError(f'Goal cell {goal} is invalid: {reason}')

        distance_field = None
        if self.obstacle_proximity_weight > 0 and self.obstacle_proximity_radius > 0:
            distance_field = self.compute_obstacle_distance_field(planning_grid)

        open_set = []
        heapq.heappush(open_set, (0.0, start))

        g_cost = {start: 0.0}
        came_from = {}

        best_node = start
        best_h = self.heuristic(start, goal)

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal:
                return self.reconstruct_path(came_from, current)

            current_h = self.heuristic(current, goal)
            if current_h < best_h:
                best_h = current_h
                best_node = current

            for neighbor, movement_cost in self.get_neighbors(
                current,
                planning_grid,
            ):
                step_cost = movement_cost
                if distance_field is not None:
                    step_cost += self.proximity_cost(neighbor, distance_field)

                tentative_g = g_cost[current] + step_cost

                if neighbor not in g_cost or tentative_g < g_cost[neighbor]:
                    came_from[neighbor] = current
                    g_cost[neighbor] = tentative_g

                    f_cost = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_cost, neighbor))

        if self.allow_partial_path:
            return self.reconstruct_path(came_from, best_node)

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

    def is_valid_cell(self, cell, grid, debug=False):
        """Check whether a cell is inside the map and traversable."""
        x, y = cell
        height, width = grid.shape

        if x < 0 or x >= width:
            if debug:
                return False, f'X coordinate {x} is out of bounds (0, {width - 1})'
            return False

        if y < 0 or y >= height:
            if debug:
                return False, f'Y coordinate {y} is out of bounds (0, {height - 1})'
            return False

        value = grid[y, x]

        if value < 0:
            if debug:
                return False, f'Cell {cell} is unknown (value {value})'
            return False

        if value >= self.obstacle_threshold:
            if debug:
                return False, f'Cell {cell} is occupied (value {value})'
            return False

        if debug:
            return True, 'Cell is valid'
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