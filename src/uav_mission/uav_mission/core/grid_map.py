"""Occupancy grid with metric <-> cell conversion (formulas (5), (6) of the methodology)."""

import math
from typing import Iterable, Sequence, Tuple

import numpy as np

from .frames import yaw_from_quaternion

Cell = Tuple[int, int]  # (row, col)

UNKNOWN_VALUE = -1
MAX_OCCUPANCY_VALUE = 100
ROTATION_TOLERANCE_RAD = 1e-6


class GridMap:
    """Immutable 2D occupancy grid in row-major order, row 0 at origin_y.

    Cell values follow nav_msgs/OccupancyGrid: -1 unknown, 0..100 occupancy probability.
    """

    def __init__(self, width: int, height: int, resolution: float,
                 origin_x: float, origin_y: float, values: Sequence[int],
                 occupied_threshold: int) -> None:
        if width <= 0 or height <= 0:
            raise ValueError('Map width and height must be positive')
        if resolution <= 0.0:
            raise ValueError('Map resolution must be positive')
        if not 0 < occupied_threshold <= MAX_OCCUPANCY_VALUE:
            raise ValueError('Occupied threshold must be in (0, 100]')
        if len(values) != width * height:
            raise ValueError(
                f'Expected {width * height} cell values, got {len(values)}')
        self._values = np.asarray(values, dtype=np.int16).reshape(height, width)
        self._values.setflags(write=False)
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.occupied_threshold = occupied_threshold

    @classmethod
    def from_occupancy_grid(cls, message, occupied_threshold: int) -> 'GridMap':
        """Build from a nav_msgs/OccupancyGrid-like object (duck-typed, no ROS import)."""
        info = message.info
        orientation = info.origin.orientation
        yaw = yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w)
        if abs(yaw) > ROTATION_TOLERANCE_RAD:
            raise ValueError('Rotated map origins are not supported')
        return cls(info.width, info.height, info.resolution,
                   info.origin.position.x, info.origin.position.y,
                   list(message.data), occupied_threshold)

    @property
    def values(self) -> np.ndarray:
        """Read-only (height, width) array of cell values."""
        return self._values

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Formulas (5), (6): col = floor((x - x0) / res), row = floor((y - y0) / res)."""
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, cell: Cell) -> Tuple[float, float]:
        """Return the metric coordinates of the cell centre."""
        row, col = cell
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def contains(self, cell: Cell) -> bool:
        """True if the cell index lies inside the map."""
        return 0 <= cell[0] < self.height and 0 <= cell[1] < self.width

    def occupied_mask(self) -> np.ndarray:
        """Boolean array, True where the cell is considered an obstacle."""
        return self._values >= self.occupied_threshold

    def unknown_mask(self) -> np.ndarray:
        """Boolean array, True where the cell has never been observed."""
        return self._values < 0

    def is_occupied(self, cell: Cell) -> bool:
        """Occupied cell; cells outside the map count as occupied."""
        return not self.contains(cell) or bool(self._values[cell] >= self.occupied_threshold)

    def is_unknown(self, cell: Cell) -> bool:
        """Unknown cell inside the map."""
        return self.contains(cell) and bool(self._values[cell] < 0)

    def with_marked_obstacles(self, points: Iterable[Tuple[float, float]]) -> 'GridMap':
        """Copy of the map with the cells containing the given points set to occupied.

        Used to overlay fresh LiDAR returns on the SLAM map; points outside are ignored.
        """
        values = self._values.copy()
        for x, y in points:
            cell = self.world_to_cell(x, y)
            if self.contains(cell):
                values[cell] = MAX_OCCUPANCY_VALUE
        return GridMap(self.width, self.height, self.resolution, self.origin_x,
                       self.origin_y, values.ravel(), self.occupied_threshold)

    def is_free(self, cell: Cell) -> bool:
        """Observed cell below the occupied threshold."""
        return self.contains(cell) and 0 <= self._values[cell] < self.occupied_threshold
