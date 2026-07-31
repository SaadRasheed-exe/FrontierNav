# robot_behaviours/utils/coordinate_transforms.py
"""
Coordinate transformation utilities.

Centralizes all grid ↔ world coordinate conversions.
Used by multiple nodes to avoid duplication.
"""

from typing import Tuple
from dataclasses import dataclass


@dataclass
class MapMetadata:
    """Extracted map metadata for easier passing around."""
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    @classmethod
    def from_occupancy_grid(cls, msg):
        """Create from OccupancyGrid message."""
        return cls(
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            width=msg.info.width,
            height=msg.info.height,
        )


class CoordinateTransform:
    """Grid ↔ World coordinate transformations."""

    def __init__(self, metadata: MapMetadata):
        """
        Initialize with map metadata.
        
        Parameters
        ----------
        metadata : MapMetadata
            Map resolution, origin, and dimensions.
        """
        self.metadata = metadata

    def grid_to_world(self, grid_x: int, grid_y: int) -> Tuple[float, float]:
        """
        Convert grid coordinates to world coordinates.
        
        Parameters
        ----------
        grid_x : int
            Grid X coordinate (column)
        grid_y : int
            Grid Y coordinate (row)
            
        Returns
        -------
        Tuple[float, float]
            (world_x, world_y)
        """
        world_x = (
            self.metadata.origin_x
            + (grid_x + 0.5) * self.metadata.resolution
        )
        
        world_y = (
            self.metadata.origin_y
            + (grid_y + 0.5) * self.metadata.resolution
        )
        
        return world_x, world_y

    def world_to_grid(self, world_x: float, world_y: float) -> Tuple[int, int]:
        """
        Convert world coordinates to grid coordinates.
        
        Parameters
        ----------
        world_x : float
            World X position
        world_y : float
            World Y position
            
        Returns
        -------
        Tuple[int, int]
            (grid_x, grid_y)
        """
        grid_x = int(
            (world_x - self.metadata.origin_x) / self.metadata.resolution
        )
        
        grid_y = int(
            (world_y - self.metadata.origin_y) / self.metadata.resolution
        )
        
        return grid_x, grid_y

    def is_valid_grid_cell(self, grid_x: int, grid_y: int) -> bool:
        """
        Check if grid coordinates are within bounds.
        
        Parameters
        ----------
        grid_x : int
            Grid X coordinate
        grid_y : int
            Grid Y coordinate
            
        Returns
        -------
        bool
            True if cell is within map bounds.
        """
        if grid_x < 0 or grid_x >= self.metadata.width:
            return False
        if grid_y < 0 or grid_y >= self.metadata.height:
            return False
        return True

    def clamp_to_grid(self, grid_x: int, grid_y: int) -> Tuple[int, int]:
        """
        Clamp coordinates to valid grid range.
        
        Parameters
        ----------
        grid_x : int
            Grid X coordinate
        grid_y : int
            Grid Y coordinate
            
        Returns
        -------
        Tuple[int, int]
            Clamped (grid_x, grid_y)
        """
        clamped_x = max(0, min(grid_x, self.metadata.width - 1))
        clamped_y = max(0, min(grid_y, self.metadata.height - 1))
        return clamped_x, clamped_y


# Example usage:
# metadata = MapMetadata.from_occupancy_grid(occupancy_grid_msg)
# transform = CoordinateTransform(metadata)
# world_x, world_y = transform.grid_to_world(10, 20)
# grid_x, grid_y = transform.world_to_grid(5.5, 3.2)