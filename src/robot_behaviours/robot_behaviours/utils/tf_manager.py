# robot_behaviours/utils/tf_manager.py
"""
Transform management utilities.

Centralizes TF lookups and conversions.
"""

import math
from typing import Optional, Tuple

import rclpy
from tf2_ros import TransformException


class TransformManager:
    """Centralized transform lookups and conversions."""

    def __init__(self, tf_buffer, logger=None):
        """
        Initialize with TF buffer.
        
        Parameters
        ----------
        tf_buffer : tf2_ros.Buffer
            TF2 buffer for looking up transforms.
        logger : optional
            ROS logger for warnings.
        """
        self.tf_buffer = tf_buffer
        self.logger = logger

    def lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
    ) -> Optional[dict]:
        """
        Lookup transform between frames.
        
        Parameters
        ----------
        target_frame : str
            Target frame ID
        source_frame : str
            Source frame ID
            
        Returns
        -------
        dict or None
            Dictionary with 'translation' and 'rotation' keys,
            or None if lookup failed.
        """
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time()
            )
            
            return {
                'translation': {
                    'x': transform.transform.translation.x,
                    'y': transform.transform.translation.y,
                    'z': transform.transform.translation.z,
                },
                'rotation': {
                    'x': transform.transform.rotation.x,
                    'y': transform.transform.rotation.y,
                    'z': transform.transform.rotation.z,
                    'w': transform.transform.rotation.w,
                }
            }
        except TransformException as ex:
            if self.logger:
                self.logger.warn(
                    f'Could not lookup transform from {source_frame} '
                    f'to {target_frame}: {ex}',
                    throttle_duration_sec=5.0
                )
            return None

    def get_position(
        self,
        target_frame: str,
        source_frame: str,
    ) -> Optional[Tuple[float, float, float]]:
        """
        Get position from transform.
        
        Parameters
        ----------
        target_frame : str
            Target frame ID
        source_frame : str
            Source frame ID
            
        Returns
        -------
        Tuple[float, float, float] or None
            (x, y, z) position or None if lookup failed.
        """
        transform = self.lookup_transform(target_frame, source_frame)
        if transform is None:
            return None
        
        trans = transform['translation']
        return trans['x'], trans['y'], trans['z']

    def get_position_2d(
        self,
        target_frame: str,
        source_frame: str,
    ) -> Optional[Tuple[float, float]]:
        """
        Get 2D position (x, y) from transform.
        
        Parameters
        ----------
        target_frame : str
            Target frame ID
        source_frame : str
            Source frame ID
            
        Returns
        -------
        Tuple[float, float] or None
            (x, y) position or None if lookup failed.
        """
        position = self.get_position(target_frame, source_frame)
        if position is None:
            return None
        return position[0], position[1]

    def get_yaw_from_quaternion(
        self,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> float:
        """
        Convert quaternion to yaw angle.
        
        Parameters
        ----------
        qx, qy, qz, qw : float
            Quaternion components
            
        Returns
        -------
        float
            Yaw angle in radians [-π, π]
        """
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        return math.atan2(siny_cosp, cosy_cosp)

    def get_pose_2d(
        self,
        target_frame: str,
        source_frame: str,
    ) -> Optional[Tuple[float, float, float]]:
        """
        Get 2D pose (x, y, yaw) from transform.
        
        Parameters
        ----------
        target_frame : str
            Target frame ID
        source_frame : str
            Source frame ID
            
        Returns
        -------
        Tuple[float, float, float] or None
            (x, y, yaw) or None if lookup failed.
        """
        transform = self.lookup_transform(target_frame, source_frame)
        if transform is None:
            return None
        
        trans = transform['translation']
        rot = transform['rotation']
        
        x = trans['x']
        y = trans['y']
        yaw = self.get_yaw_from_quaternion(
            rot['x'],
            rot['y'],
            rot['z'],
            rot['w']
        )
        
        return x, y, yaw


# Example usage:
# tf_manager = TransformManager(tf_buffer, node.get_logger())
# robot_x, robot_y, robot_yaw = tf_manager.get_pose_2d('map', 'base_link')