# robot_behaviours/algorithms/frontier_detection/frontier_algorithms.py
"""
Pure frontier detection algorithms with NO ROS dependencies.

These can be unit tested easily and used independently.
"""

from typing import List, Tuple, Set
from collections import deque
import numpy as np
from scipy.spatial import cKDTree


class FrontierDetectionAlgorithm:
    """Detects frontier cells in an occupancy grid."""

    def detect(self, grid: np.ndarray) -> List[Tuple[int, int]]:
        """
        Find free cells adjacent to unknown cells.

        OccupancyGrid values:
            -1   -> unknown
             0   -> free
            100  -> occupied

        Parameters
        ----------
        grid : np.ndarray
            2D occupancy grid (height, width)

        Returns
        -------
        List[Tuple[int, int]]
            List of (x, y) grid coordinates of frontier cells.
        """
        height, width = grid.shape
        frontier_cells = []

        for y in range(height):
            for x in range(width):

                # Frontier must be a free cell
                if grid[y, x] != 0:
                    continue

                # Check neighboring cells
                for nx, ny in self._get_neighbors(x, y):

                    # Bounds check
                    if nx < 0 or nx >= width:
                        continue
                    if ny < 0 or ny >= height:
                        continue

                    # Unknown neighbor -> frontier
                    if grid[ny, nx] == -1:
                        frontier_cells.append((x, y))
                        break

        return frontier_cells

    @staticmethod
    def _get_neighbors(x: int, y: int) -> List[Tuple[int, int]]:
        """Get 8-connected neighbors."""
        return [
            (x - 1, y),
            (x + 1, y),
            (x, y - 1),
            (x, y + 1),
            (x - 1, y - 1),
            (x - 1, y + 1),
            (x + 1, y - 1),
            (x + 1, y + 1),
        ]


class FrontierClusterer:
    """Groups neighboring frontier cells into clusters."""

    def __init__(
            self,
            min_cluster_size: int = 5,
            merge_distance: int = 20.0,
        ):
        """
        Initialize clusterer.

        Parameters
        ----------
        min_cluster_size : int
            Minimum cells required for a cluster to be kept.
        """
        self.min_cluster_size = min_cluster_size
        self.merge_distance = merge_distance

    def cluster(
        self,
        frontier_cells: List[Tuple[int, int]],
    ) -> List[List[Tuple[int, int]]]:
        """
        Group frontier cells into clusters using BFS.

        Parameters
        ----------
        frontier_cells : List[Tuple[int, int]]
            List of frontier cell coordinates.

        Returns
        -------
        List[List[Tuple[int, int]]]
            List of clusters, where each cluster is a list of cells.
        """
        frontier_set: Set[Tuple[int, int]] = set(frontier_cells)
        visited: Set[Tuple[int, int]] = set()
        raw_clusters: List[List[Tuple[int, int]]] = []

        for cell in frontier_cells:

            if cell in visited:
                continue

            current_cluster = []
            queue = deque([cell])
            visited.add(cell)

            while queue:
                current = queue.popleft()
                current_cluster.append(current)

                x, y = current

                for neighbor in self._get_neighbors(x, y):
                    if (
                        neighbor in frontier_set
                        and neighbor not in visited
                    ):
                        visited.add(neighbor)
                        queue.append(neighbor)

            # Filter by minimum size
            if len(current_cluster) >= self.min_cluster_size:
                raw_clusters.append(current_cluster)

        clusters = self._merge_nearby_clusters(raw_clusters)
        return clusters

    def _merge_nearby_clusters(self, clusters):
        """Merge clusters whose nearest cells are within merge_distance."""
        if len(clusters) <= 1:
            return [c for c in clusters if len(c) >= self.min_cluster_size]

        # Union-Find
        parent = list(range(len(clusters)))
        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        def union(i, j):
            pi, pj = find(i), find(j)
            if pi != pj:
                parent[pi] = pj

        # Build KD-trees per cluster, check nearest cross-cluster distance
        trees = [cKDTree(np.array(c)) for c in clusters]
        for i in range(len(clusters)):
            for j in range(i + 1, len(clusters)):
                dist, _ = trees[i].query(clusters[j], k=1)
                if dist.min() <= self.merge_distance:
                    union(i, j)

        merged = {}
        for i, cluster in enumerate(clusters):
            root = find(i)
            merged.setdefault(root, []).extend(cluster)

        return [c for c in merged.values() if len(c) >= self.min_cluster_size]

    @staticmethod
    def _get_neighbors(x: int, y: int) -> List[Tuple[int, int]]:
        """Get 8-connected neighbors."""
        return [
            (x - 1, y),
            (x + 1, y),
            (x, y - 1),
            (x, y + 1),
            (x - 1, y - 1),
            (x - 1, y + 1),
            (x + 1, y - 1),
            (x + 1, y + 1),
        ]


class CentroidCalculator:
    """Calculates centroids of frontier clusters."""

    def calculate_centroid(
        self,
        cluster: List[Tuple[int, int]],
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> Tuple[float, float]:
        """
        Calculate geometric centroid of a frontier cluster.

        Parameters
        ----------
        cluster : List[Tuple[int, int]]
            List of (grid_x, grid_y) cells in cluster.
        resolution : float
            Grid resolution (meters/cell).
        origin_x : float
            Map origin X coordinate.
        origin_y : float
            Map origin Y coordinate.

        Returns
        -------
        Tuple[float, float]
            (world_x, world_y) of centroid.
        """
        if not cluster:
            raise ValueError("Cannot compute centroid of empty cluster")

        # Calculate mean grid coordinates
        grid_x = sum(cell[0] for cell in cluster) / len(cluster)
        grid_y = sum(cell[1] for cell in cluster) / len(cluster)

        # Convert to world coordinates
        world_x = origin_x + (grid_x + 0.5) * resolution
        world_y = origin_y + (grid_y + 0.5) * resolution

        return world_x, world_y

    def calculate_nearest_cell(
        self,
        cluster: List[Tuple[int, int]],
        grid: np.ndarray,
    ) -> Tuple[int, int]:
        """
        Find frontier cell closest to geometric centroid.

        Parameters
        ----------
        cluster : List[Tuple[int, int]]
            List of (grid_x, grid_y) cells.
        grid : np.ndarray
            Occupancy grid for validation.

        Returns
        -------
        Tuple[int, int]
            (grid_x, grid_y) of nearest free cell.

        Raises
        ------
        ValueError
            If cluster is empty or no valid cells found.
        """
        if not cluster:
            raise ValueError("Cannot find nearest cell in empty cluster")

        # Calculate centroid in grid coordinates
        centroid_x = sum(cell[0] for cell in cluster) / len(cluster)
        centroid_y = sum(cell[1] for cell in cluster) / len(cluster)

        closest_cell = None
        closest_distance = float('inf')

        for x, y in cluster:

            # Verify cell is free
            if grid[y, x] != 0:
                continue

            # Calculate distance to centroid
            dx = x - centroid_x
            dy = y - centroid_y
            distance_squared = dx * dx + dy * dy

            if distance_squared < closest_distance:
                closest_distance = distance_squared
                closest_cell = (x, y)

        if closest_cell is None:
            raise ValueError(
                f"No valid free cells found in cluster of size {len(cluster)}"
            )

        return closest_cell


# Example usage:
# detector = FrontierDetectionAlgorithm()
# frontiers = detector.detect(grid)
#
# clusterer = FrontierClusterer(min_cluster_size=5)
# clusters = clusterer.cluster(frontiers)
#
# calculator = CentroidCalculator()
# for cluster in clusters:
#     centroid = calculator.calculate_centroid(
#         cluster, 0.05, -10.0, -10.0
#     )
#     nearest = calculator.calculate_nearest_cell(cluster, grid)